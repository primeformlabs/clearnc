//! Deterministic evaluator & macro/loop/transform expander for ClearNC v1.

use std::collections::HashMap;

use crate::ast::*;
use crate::diagnostics::{SourceSpan, ValidationReport};
use crate::units::{apply_math_func, Dimension, Quantity};

pub const MAX_LOOP_ITERATIONS: usize = 1000;
pub const MAX_MACRO_DEPTH: usize = 16;

#[derive(Debug, Clone)]
pub enum EvalVal {
    Qty(Quantity),
    Str(String),
    Bool(bool),
    Ident(String),
    Tuple(Vec<EvalVal>),
    List(Vec<EvalVal>),
    Range(Box<EvalVal>, Box<EvalVal>),
    LinePath { start: (f64, f64), end: (f64, f64) },
    Call {
        name: String,
        args: Vec<EvalVal>,
        kwargs: HashMap<String, EvalVal>,
    },
}

impl EvalVal {
    pub fn as_qty(&self) -> Option<Quantity> {
        match self {
            EvalVal::Qty(q) => Some(*q),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            EvalVal::Str(s) | EvalVal::Ident(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            EvalVal::Bool(b) => Some(*b),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Transform2D {
    pub a: f64,
    pub b: f64,
    pub tx: f64,
    pub c: f64,
    pub d: f64,
    pub ty: f64,
    pub dz: f64,
    pub label: String,
}

impl Default for Transform2D {
    fn default() -> Self {
        Self {
            a: 1.0,
            b: 0.0,
            tx: 0.0,
            c: 0.0,
            d: 1.0,
            ty: 0.0,
            dz: 0.0,
            label: String::new(),
        }
    }
}

impl Transform2D {
    pub fn is_reflected(&self) -> bool {
        (self.a * self.d - self.b * self.c) < 0.0
    }

    pub fn apply_xy(&self, x: f64, y: f64) -> (f64, f64) {
        (self.a * x + self.b * y + self.tx, self.c * x + self.d * y + self.ty)
    }

    pub fn compose(&self, other: &Self) -> Self {
        let lbl = match (self.label.is_empty(), other.label.is_empty()) {
            (true, _) => other.label.clone(),
            (_, true) => self.label.clone(),
            _ => format!("{}+{}", self.label, other.label),
        };
        Self {
            a: self.a * other.a + self.b * other.c,
            b: self.a * other.b + self.b * other.d,
            tx: self.a * other.tx + self.b * other.ty + self.tx,
            c: self.c * other.a + self.d * other.c,
            d: self.c * other.b + self.d * other.d,
            ty: self.c * other.tx + self.d * other.ty + self.ty,
            dz: self.dz + other.dz,
            label: lbl,
        }
    }
}

#[derive(Debug, Clone)]
pub struct EvaluatedProfileSeg {
    pub kind: String,
    pub dia_mm: f64,
    pub z_mm: f64,
    pub radius_mm: Option<f64>,
    pub chamfer_mm: Option<f64>,
    pub fillet_mm: Option<f64>,
    pub direction: Option<String>,
}

#[derive(Debug, Clone)]
pub struct EvaluatedProfile {
    pub name: String,
    pub side: String,
    pub segments: Vec<EvaluatedProfileSeg>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct EvaluatedContourItem {
    pub kind: String,
    pub fields: HashMap<String, EvalVal>,
}

#[derive(Debug, Clone)]
pub struct EvaluatedContour {
    pub name: String,
    pub items: Vec<EvaluatedContourItem>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone, PartialEq)]
pub struct WorkPlaneSpec {
    pub name: String,
    pub tilt_a_deg: f64,
    pub tilt_b_deg: f64,
    pub rotate_c_deg: f64,
    pub origin_mm: [f64; 3],
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ExpandedOp {
    pub kind: String,
    pub fields: HashMap<String, EvalVal>,
    pub setup_title: String,
    pub step_title: String,
    pub step_index: usize,
    pub op_index: usize,
    pub transform: Transform2D,
    pub work_plane: Option<WorkPlaneSpec>,
    pub macro_trace: Vec<String>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ExpandedStep {
    pub index: usize,
    pub title: String,
    pub order: Option<String>,
    pub already_done: bool,
    pub ops: Vec<ExpandedOp>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ExpandedSetup {
    pub index: usize,
    pub title: String,
    pub orientation: String,
    pub workholding: HashMap<String, EvalVal>,
    pub datum: HashMap<String, EvalVal>,
    pub safety: HashMap<String, EvalVal>,
    pub steps: Vec<ExpandedStep>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ExpandedProgram {
    pub spec_version: String,
    pub name: String,
    pub flavor: String,
    pub units: String,
    pub material: String,
    pub hardness_hb: Option<f64>,
    pub author: String,
    pub tool_order: Option<String>,
    pub params: HashMap<String, EvalVal>,
    pub machine: HashMap<String, EvalVal>,
    pub stock: HashMap<String, EvalVal>,
    pub tools: HashMap<String, HashMap<String, EvalVal>>,
    /// Tool names in their exact declaration order inside `tools { ... }` (1-indexed fallback).
    pub tools_declared: Vec<String>,
    /// Explicit tool station/pocket & offset assignments declared directly on `tool { station/pocket/tool_number/index, offset/h_offset/d_offset }`.
    pub tool_declared_slots: HashMap<String, crate::motion::ToolSlot>,
    pub profiles: HashMap<String, EvaluatedProfile>,
    pub contours: HashMap<String, EvaluatedContour>,
    pub points: HashMap<String, Vec<(f64, f64)>>,
    pub setups: Vec<ExpandedSetup>,
}

struct EvalErr {
    code: &'static str,
    rule: &'static str,
    msg: String,
    span: SourceSpan,
}

impl ExpandedProgram {
    /// Strip internal `_span` / `_span_*` validation-only keys after static validation
    /// so downstream optimizer, multi-stage cloning, compiler, and WASM simulation
    /// hash maps stay completely lean.
    pub fn strip_span_metadata(&mut self) {
        let strip_map = |m: &mut HashMap<String, EvalVal>| {
            m.retain(|k, _| k != "_span" && !k.starts_with("_span_"));
        };
        strip_map(&mut self.machine);
        strip_map(&mut self.stock);
        for tf in self.tools.values_mut() {
            strip_map(tf);
        }
        for c in self.contours.values_mut() {
            for it in &mut c.items {
                strip_map(&mut it.fields);
            }
        }
        for su in &mut self.setups {
            strip_map(&mut su.workholding);
            strip_map(&mut su.datum);
            strip_map(&mut su.safety);
            for st in &mut su.steps {
                for op in &mut st.ops {
                    strip_map(&mut op.fields);
                }
            }
        }
    }
}

pub fn expand_program(ast: &ProgramAst, report: &mut ValidationReport) -> ExpandedProgram {
    let mut macros = HashMap::new();
    for m in &ast.macros {
        macros.insert(m.name.clone(), m.clone());
    }
    let mut exp = Expander {
        global_env: HashMap::new(),
        macros,
        points: HashMap::new(),
        contours: HashMap::new(),
        contour_mirrors: HashMap::new(),
        coord_origin: (0.0, 0.0),
        op_counter: 0,
        mc_group_counter: 0,
        prog_tool_order: ast.tool_order.clone(),
        cur_setup_tool_order: None,
        cur_step_order: None,
        last_op_centroid: None,
    };
    exp.run(ast, report)
}

struct Expander {
    global_env: HashMap<String, EvalVal>,
    macros: HashMap<String, MacroDecl>,
    points: HashMap<String, Vec<(f64, f64)>>,
    contours: HashMap<String, EvaluatedContour>,
    contour_mirrors: HashMap<String, Vec<Transform2D>>,
    coord_origin: (f64, f64),
    op_counter: usize,
    mc_group_counter: usize,
    prog_tool_order: Option<String>,
    cur_setup_tool_order: Option<String>,
    cur_step_order: Option<String>,
    last_op_centroid: Option<(f64, f64)>,
}

impl Expander {
    fn run(&mut self, ast: &ProgramAst, report: &mut ValidationReport) -> ExpandedProgram {
        for (name, expr) in &ast.params {
            match self.eval_expr(expr, &self.global_env) {
                Ok(v) => {
                    self.global_env.insert(name.clone(), v);
                }
                Err(e) => report.add_error(e.code, e.rule, e.msg, Some(e.span), None, None, None),
            }
        }
        for a in &ast.asserts {
            self.check_assert(a, &self.global_env, None, None, report);
        }

        let coords_fields = self.eval_fields(&ast.coords, &self.global_env, None, None, report);
        let coord_origin = resolve_coord_origin(&coords_fields, ast.span, report);
        self.coord_origin = coord_origin;
        let global_safety = self.eval_fields(&ast.safety, &self.global_env, None, None, report);
        let global_defaults = self.eval_fields(&ast.defaults, &self.global_env, None, None, report);

        let machine = self.eval_fields(&ast.machine, &self.global_env, None, None, report);
        let stock = self.eval_fields(&ast.stock, &self.global_env, None, None, report);

        let mut tools = HashMap::new();
        let mut tools_declared = Vec::new();
        let mut tool_declared_slots = HashMap::new();
        for t in &ast.tools {
            let mut tf = self.eval_fields(&t.fields, &self.global_env, None, None, report);
            tf.insert("_span".into(), encode_span_eval(t.span));
            if !tools.contains_key(&t.name) {
                tools_declared.push(t.name.clone());
            }
            let parse_pos_int = |key: &str| -> Option<usize> {
                tf.get(key)
                    .and_then(EvalVal::as_qty)
                    .filter(|q| q.dimension == crate::units::Dimension::Count && q.value >= 1.0 && (q.value - q.value.round()).abs() < 1e-6)
                    .map(|q| q.value.round() as usize)
            };
            let explicit_num = parse_pos_int("station")
                .or_else(|| parse_pos_int("pocket"))
                .or_else(|| parse_pos_int("tool_number"))
                .or_else(|| parse_pos_int("index"));
            let explicit_h = parse_pos_int("offset").or_else(|| parse_pos_int("h_offset"));
            let explicit_d = parse_pos_int("d_offset");
            if let Some(tnum) = explicit_num {
                tool_declared_slots.insert(
                    t.name.clone(),
                    crate::motion::ToolSlot {
                        tool_number: tnum,
                        length_offset_number: explicit_h,
                        diameter_offset_number: explicit_d,
                    },
                );
            } else if explicit_h.is_some() || explicit_d.is_some() {
                let fallback_num = tools_declared
                    .iter()
                    .position(|n| n == &t.name)
                    .map(|i| i + 1)
                    .unwrap_or(1);
                tool_declared_slots.insert(
                    t.name.clone(),
                    crate::motion::ToolSlot {
                        tool_number: fallback_num,
                        length_offset_number: explicit_h,
                        diameter_offset_number: explicit_d,
                    },
                );
            }
            tools.insert(t.name.clone(), tf);
        }

        let mut profiles = HashMap::new();
        for p in &ast.profiles {
            let mut segs: Vec<EvaluatedProfileSeg> = Vec::new();
            for s in &p.segments {
                match self.eval_profile_seg_into(&p.name, s, &mut segs) {
                    Ok(()) => {}
                    Err(e) => report.add_error(e.code, e.rule, e.msg, Some(e.span), None, None, None),
                }
            }
            profiles.insert(
                p.name.clone(),
                EvaluatedProfile {
                    name: p.name.clone(),
                    side: p.side.clone(),
                    segments: segs,
                    span: p.span,
                },
            );
        }

        let mut contours = HashMap::new();
        for c in &ast.contours {
            let use_shift = !is_centered_coords_mode(c.coords.as_deref(), c.span, report);
            let (ox, oy) = if use_shift { coord_origin } else { (0.0, 0.0) };
            let mut items = Vec::new();
            for it in &c.items {
                let mut f = self.eval_fields(&it.fields, &self.global_env, None, None, report);
                if ox.abs() > 1e-9 || oy.abs() > 1e-9 {
                    shift_contour_item_fields(&mut f, ox, oy);
                }
                items.push(normalize_contour_item(&c.name, &it.kind, f, it.span, report));
            }
            let items = blend_path_contour_if_needed(&c.name, items, c.span, report);
            let evaluated = EvaluatedContour {
                name: c.name.clone(),
                items,
                span: c.span,
            };
            if let Some(ref mirror_expr) = c.mirror {
                match self.eval_expr(mirror_expr, &self.global_env) {
                    Ok(mv) => {
                        let (mx, my) = parse_mirror_axes(&mv);
                        if mx || my {
                            let variants = build_contour_mirror_variants(&evaluated, mx, my);
                            if variants.len() > 1 {
                                self.contour_mirrors.insert(c.name.clone(), variants);
                            }
                        }
                    }
                    Err(e) => report.add_error(e.code, e.rule, e.msg, Some(e.span), None, None, None),
                }
            }
            contours.insert(c.name.clone(), evaluated);
        }
        self.contours = contours.clone();

        let mut points = HashMap::new();
        for pd in &ast.points {
            let use_shift = !is_centered_coords_mode(pd.coords.as_deref(), pd.span, report);
            let (ox, oy) = if use_shift { coord_origin } else { (0.0, 0.0) };
            let mut pts = Vec::new();
            for pe in &pd.points {
                match self.eval_expr(pe, &self.global_env).and_then(|v| as_xy_mm(&v, pe.span())) {
                    Ok((x, y)) => pts.push((x - ox, y - oy)),
                    Err(e) => report.add_error(e.code, e.rule, e.msg, Some(e.span), None, None, None),
                }
            }
            if let Some(ref mirror_expr) = pd.mirror {
                match self.eval_expr(mirror_expr, &self.global_env) {
                    Ok(mv) => {
                        let (mx, my) = parse_mirror_axes(&mv);
                        if mx || my {
                            pts = expand_points_mirrors(&pts, mx, my);
                        }
                    }
                    Err(e) => report.add_error(e.code, e.rule, e.msg, Some(e.span), None, None, None),
                }
            }
            points.insert(pd.name.clone(), pts);
        }
        self.points = points.clone();

        let mut setups: Vec<ExpandedSetup> = Vec::new();
        for (s_idx, sdecl) in ast.setups.iter().enumerate() {
            let mut wh = self.eval_fields(&sdecl.workholding, &self.global_env, Some(&sdecl.title), None, report);
            if wh.get("stages").and_then(EvalVal::as_str) == Some("inherit") {
                let from_idx = wh
                    .get("from_setup")
                    .and_then(EvalVal::as_qty)
                    .and_then(|q| q.as_int().ok())
                    .filter(|&n| n >= 1)
                    .map(|n| n as usize);
                match from_idx.and_then(|n| setups.get(n - 1)) {
                    Some(src_setup) => {
                        if let Some(src_stages @ EvalVal::List(_)) = src_setup.workholding.get("stages") {
                            wh.insert("stages".into(), src_stages.clone());
                            for inherit_key in ["type", "clamp_clearance", "clamp_force_kn", "blend_overlap", "allow_overlapping_stages"] {
                                if !wh.contains_key(inherit_key) {
                                    if let Some(v) = src_setup.workholding.get(inherit_key) {
                                        wh.insert(inherit_key.into(), v.clone());
                                    }
                                }
                            }
                        } else {
                            report.add_error(
                                "CNC-M06",
                                "invalid_stages_inherit",
                                format!(
                                    "Setup '{}' specifies `stages: inherit` from Setup {}, but Setup {} does not define `stages`.",
                                    sdecl.title, src_setup.index, src_setup.index
                                ),
                                Some(sdecl.span),
                                Some(&sdecl.title),
                                None,
                                Some("Define `stages: [...]` in the referenced setup, or declare explicit stages here."),
                            );
                        }
                    }
                    None => {
                        report.add_error(
                            "CNC-M06",
                            "invalid_stages_inherit",
                            format!(
                                "Setup '{}' specifies `stages: inherit`, which requires a valid `from_setup: N` referencing an earlier setup.",
                                sdecl.title
                            ),
                            Some(sdecl.span),
                            Some(&sdecl.title),
                            None,
                            Some("Add `from_setup: 1` (referencing an earlier setup that defines `stages`) in `workholding { ... }`."),
                        );
                    }
                }
            }
            expand_workholding_mirrors(&mut wh);
            let datum = self.eval_fields(&sdecl.datum, &self.global_env, Some(&sdecl.title), None, report);
            let mut safety = global_safety.clone();
            let setup_safety = self.eval_fields(&sdecl.safety, &self.global_env, Some(&sdecl.title), None, report);
            for (k, v) in setup_safety {
                safety.insert(k, v);
            }
            let mut setup_defaults = global_defaults.clone();
            let local_defaults = self.eval_fields(&sdecl.defaults, &self.global_env, Some(&sdecl.title), None, report);
            for (k, v) in local_defaults {
                setup_defaults.insert(k, v);
            }
            let orient = sdecl
                .orientation
                .clone()
                .unwrap_or_else(|| if matches!(ast.flavor.as_str(), "lathe" | "mill_turn") { "Z".into() } else { "+Z".into() });

            let mut steps = Vec::new();
            self.cur_setup_tool_order = safety
                .get("tool_order")
                .and_then(EvalVal::as_str)
                .map(str::to_string);
            self.last_op_centroid = None;
            for (st_idx, st) in sdecl.steps.iter().enumerate() {
                let mut ops = Vec::new();
                let env = self.global_env.clone();
                self.cur_step_order = st.order.clone();
                self.expand_stmts(
                    &st.body,
                    &env,
                    &setup_defaults,
                    &Transform2D::default(),
                    None,
                    &[],
                    &sdecl.title,
                    &st.title,
                    st_idx + 1,
                    &mut ops,
                    report,
                );
                let step_stages = st
                    .stages
                    .as_ref()
                    .and_then(|e| self.eval_expr(e, &env).ok());
                let step_skip_stages = st
                    .skip_stages
                    .as_ref()
                    .and_then(|e| self.eval_expr(e, &env).ok());
                let step_already_done = st
                    .already_done
                    .as_ref()
                    .and_then(|e| self.eval_expr(e, &env).ok())
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                steps.push(ExpandedStep {
                    index: st_idx + 1,
                    title: st.title.clone(),
                    order: st.order.clone(),
                    already_done: step_already_done,
                    ops: ops
                        .into_iter()
                        .map(|mut op| {
                            if op.kind == "clamp_swap" {
                                if let Some(EvalVal::List(items)) = op.fields.get_mut("install_clamps") {
                                    *items = expand_clamp_list_mirrors(items);
                                }
                            }
                            if let Some(ref ss) = step_stages {
                                if !op.fields.contains_key("stages") {
                                    op.fields.insert("stages".into(), ss.clone());
                                } else {
                                    op.fields.insert("_step_stages".into(), ss.clone());
                                }
                            }
                            if let Some(ref sk) = step_skip_stages {
                                if !op.fields.contains_key("skip_stages") {
                                    op.fields.insert("skip_stages".into(), sk.clone());
                                } else {
                                    op.fields.insert("_step_skip_stages".into(), sk.clone());
                                }
                            }
                            if step_already_done {
                                op.fields.insert("_already_done".into(), EvalVal::Bool(true));
                            }
                            op
                        })
                        .collect(),
                    span: st.span,
                });
            }
            setups.push(ExpandedSetup {
                index: s_idx + 1,
                title: sdecl.title.clone(),
                orientation: orient,
                workholding: wh,
                datum,
                safety,
                steps,
                span: sdecl.span,
            });
        }

        let mut prog = ExpandedProgram {
            spec_version: ast.spec_version.clone(),
            name: ast.name.clone(),
            flavor: ast.flavor.clone(),
            units: ast.units.clone(),
            material: ast.material.clone(),
            hardness_hb: ast.hardness_hb,
            author: ast.author.clone(),
            tool_order: ast.tool_order.clone(),
            params: self.global_env.clone(),
            machine,
            stock,
            tools,
            tools_declared,
            tool_declared_slots,
            profiles,
            contours,
            points,
            setups,
        };
        crate::workholding_stages::resolve_edge_clamps_in_program(&mut prog, report);
        prog
    }

    fn eval_profile_seg_into(
        &self,
        pname: &str,
        seg: &ProfileSegment,
        out: &mut Vec<EvaluatedProfileSeg>,
    ) -> Result<(), EvalErr> {
        let tol_mm = match &seg.tol {
            Some(t) => as_length_mm(&self.eval_expr(t, &self.global_env)?, seg.span)?
                .clamp(0.001, 0.5),
            None => 0.005,
        };

        if matches!(seg.kind.as_str(), "spline" | "curve") {
            let Some(ref pts_expr) = seg.points else {
                return Err(EvalErr {
                    code: "CNC-U14",
                    rule: "invalid_profile_curve",
                    msg: format!("Profile '{}' '{}' segment requires a points list [(dia ..., z ...), ...]", pname, seg.kind),
                    span: seg.span,
                });
            };
            let ev = self.eval_expr(pts_expr, &self.global_env)?;
            let EvalVal::List(items) = ev else {
                return Err(EvalErr {
                    code: "CNC-U14",
                    rule: "invalid_profile_curve",
                    msg: format!("Profile '{}' '{}' points must evaluate to a list of (dia, z) tuples", pname, seg.kind),
                    span: seg.span,
                });
            };
            let mut raw_pts: Vec<crate::lathe_path::P> = Vec::with_capacity(items.len() + 1);
            if let Some(prev) = out.last() {
                raw_pts.push(crate::lathe_path::P {
                    z: prev.z_mm,
                    r: prev.dia_mm * 0.5,
                });
            }
            for item in items {
                let EvalVal::Tuple(pair) = item else {
                    return Err(EvalErr {
                        code: "CNC-U14",
                        rule: "invalid_profile_curve",
                        msg: format!("Profile '{}' '{}' point must be a (dia, z) tuple", pname, seg.kind),
                        span: seg.span,
                    });
                };
                if pair.len() != 2 {
                    return Err(EvalErr {
                        code: "CNC-U14",
                        rule: "invalid_profile_curve",
                        msg: format!("Profile '{}' '{}' point tuple must have 2 elements (dia, z)", pname, seg.kind),
                        span: seg.span,
                    });
                }
                let dia_mm = match pair[0].as_qty() {
                    Some(q) if matches!(q.dimension, Dimension::Diameter | Dimension::Length) => q.value,
                    _ => {
                        return Err(EvalErr {
                            code: "CNC-L09",
                            rule: "lathe_explicit_diameter",
                            msg: format!("Profile '{pname}' curve point diameter must be in mm (e.g. dia 24mm)"),
                            span: seg.span,
                        });
                    }
                };
                let z_mm = match pair[1].as_qty() {
                    Some(q) if q.dimension == Dimension::Length => q.value,
                    _ => {
                        return Err(EvalErr {
                            code: "CNC-U01",
                            rule: "unit_mismatch",
                            msg: format!("Profile '{pname}' curve point z coordinate must be in mm"),
                            span: seg.span,
                        });
                    }
                };
                let pt = crate::lathe_path::P { z: z_mm, r: dia_mm * 0.5 };
                if raw_pts.last().is_none_or(|p| (p.z - pt.z).hypot(p.r - pt.r) > 1e-6) {
                    raw_pts.push(pt);
                }
            }
            if raw_pts.len() < 2 {
                return Err(EvalErr {
                    code: "CNC-U14",
                    rule: "invalid_profile_curve",
                    msg: format!("Profile '{}' '{}' requires at least 2 distinct (dia, z) points", pname, seg.kind),
                    span: seg.span,
                });
            }
            // If this is the very first segment in the profile, emit a `start` vertex at raw_pts[0].
            if out.is_empty() {
                out.push(EvaluatedProfileSeg {
                    kind: "start".into(),
                    dia_mm: raw_pts[0].r * 2.0,
                    z_mm: raw_pts[0].z,
                    radius_mm: None,
                    chamfer_mm: None,
                    fillet_mm: None,
                    direction: None,
                });
            }
            let sampled = if seg.kind == "spline" {
                crate::lathe_path::sample_catmull_rom_zr(&raw_pts, tol_mm)
            } else {
                raw_pts
            };
            let fitted = crate::lathe_path::fit_curve_to_profile_segs(&sampled, tol_mm);
            out.extend(fitted);
            return Ok(());
        }

        if seg.kind == "ellipse" {
            let Some(prev) = out.last() else {
                return Err(EvalErr {
                    code: "CNC-U14",
                    rule: "invalid_profile_curve",
                    msg: format!("Profile '{pname}' ellipse segment must follow a start/line/arc segment"),
                    span: seg.span,
                });
            };
            let dv = self.eval_expr(&seg.dia, &self.global_env)?;
            let dia_mm = match dv.as_qty() {
                Some(q) if q.dimension == Dimension::Diameter => q.value,
                _ => {
                    return Err(EvalErr {
                        code: "CNC-L09",
                        rule: "lathe_explicit_diameter",
                        msg: format!("Profile '{pname}' ellipse requires explicit 'dia ... mm' target"),
                        span: seg.span,
                    });
                }
            };
            let zv = self.eval_expr(&seg.z, &self.global_env)?;
            let z_mm = match zv.as_qty() {
                Some(q) if q.dimension == Dimension::Length => q.value,
                _ => {
                    return Err(EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: format!("Profile '{pname}' ellipse z coordinate must be in mm"),
                        span: seg.span,
                    });
                }
            };
            let rx_mm = match &seg.rx {
                Some(e) => as_radius_mm(&self.eval_expr(e, &self.global_env)?, seg.span)?,
                None => ((dia_mm * 0.5 - prev.dia_mm * 0.5).abs()).max(1.0),
            };
            let rz_mm = match &seg.rz {
                Some(e) => as_radius_mm(&self.eval_expr(e, &self.global_env)?, seg.span)?,
                None => (z_mm - prev.z_mm).abs().max(1.0),
            };
            let cw = seg.direction.as_deref() != Some("ccw");
            let p0 = crate::lathe_path::P { z: prev.z_mm, r: prev.dia_mm * 0.5 };
            let p1 = crate::lathe_path::P { z: z_mm, r: dia_mm * 0.5 };
            let Some(sampled) = crate::lathe_path::sample_ellipse_zr(p0, p1, rx_mm, rz_mm, cw, tol_mm) else {
                return Err(EvalErr {
                    code: "CNC-U14",
                    rule: "invalid_profile_curve",
                    msg: format!("Profile '{pname}' ellipse has degenerate endpoints or semi-axes"),
                    span: seg.span,
                });
            };
            let fitted = crate::lathe_path::fit_curve_to_profile_segs(&sampled, tol_mm);
            out.extend(fitted);
            return Ok(());
        }

        let es = self.eval_profile_seg(pname, seg)?;
        out.push(es);
        Ok(())
    }

    fn eval_profile_seg(&self, pname: &str, seg: &ProfileSegment) -> Result<EvaluatedProfileSeg, EvalErr> {
        let dv = self.eval_expr(&seg.dia, &self.global_env)?;
        let dia_mm = match dv.as_qty() {
            Some(q) if q.dimension == Dimension::Diameter => q.value,
            _ => {
                return Err(EvalErr {
                    code: "CNC-L09",
                    rule: "lathe_explicit_diameter",
                    msg: format!("Profile '{pname}' requires explicit 'dia ... mm' coordinates"),
                    span: seg.span,
                });
            }
        };
        let zv = self.eval_expr(&seg.z, &self.global_env)?;
        let z_mm = match zv.as_qty() {
            Some(q) if q.dimension == Dimension::Length => q.value,
            _ => {
                return Err(EvalErr {
                    code: "CNC-U01",
                    rule: "unit_mismatch",
                    msg: format!("Profile '{pname}' z coordinate must be in mm"),
                    span: seg.span,
                });
            }
        };
        let radius_mm = match &seg.radius {
            Some(r) => Some(as_radius_mm(&self.eval_expr(r, &self.global_env)?, seg.span)?),
            None => None,
        };
        let chamfer_mm = match &seg.chamfer {
            Some(c) => Some(as_length_mm(&self.eval_expr(c, &self.global_env)?, seg.span)?),
            None => None,
        };
        let fillet_mm = match &seg.fillet {
            Some(f) => Some(as_radius_mm(&self.eval_expr(f, &self.global_env)?, seg.span)?),
            None => None,
        };
        Ok(EvaluatedProfileSeg {
            kind: seg.kind.clone(),
            dia_mm,
            z_mm,
            radius_mm,
            chamfer_mm,
            fillet_mm,
            direction: seg.direction.clone(),
        })
    }

    fn eval_fields(
        &self,
        raw: &[(String, Expr)],
        env: &HashMap<String, EvalVal>,
        setup: Option<&str>,
        step: Option<&str>,
        report: &mut ValidationReport,
    ) -> HashMap<String, EvalVal> {
        let mut out = HashMap::with_capacity(raw.len() * 2);
        for (k, expr) in raw {
            out.insert(format!("_span_{k}"), encode_span_eval(expr.span()));
            match self.eval_expr(expr, env) {
                Ok(v) => {
                    out.insert(k.clone(), v);
                }
                Err(e) => report.add_error(e.code, e.rule, e.msg, Some(e.span), setup, step, None),
            }
        }
        out
    }

    fn check_assert(
        &self,
        stmt: &AssertStmt,
        env: &HashMap<String, EvalVal>,
        setup: Option<&str>,
        step: Option<&str>,
        report: &mut ValidationReport,
    ) {
        match self.eval_expr(&stmt.condition, env) {
            Ok(EvalVal::Bool(true)) => {}
            Ok(EvalVal::Bool(false)) => report.add_error(
                "CNC-U05",
                "assert_failed",
                format!("Assertion failed: {}", stmt.message),
                Some(stmt.span),
                setup,
                step,
                None,
            ),
            Ok(_) => report.add_error(
                "CNC-U04",
                "assert_boolean",
                "Assertion condition must evaluate to a boolean comparison.",
                Some(stmt.span),
                setup,
                step,
                None,
            ),
            Err(e) => report.add_error(e.code, e.rule, e.msg, Some(e.span), setup, step, None),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn expand_stmts(
        &mut self,
        stmts: &[Stmt],
        env: &HashMap<String, EvalVal>,
        defaults: &HashMap<String, EvalVal>,
        transform: &Transform2D,
        work_plane: Option<&WorkPlaneSpec>,
        macro_stack: &[String],
        setup_title: &str,
        step_title: &str,
        step_index: usize,
        out_ops: &mut Vec<ExpandedOp>,
        report: &mut ValidationReport,
    ) {
        let mut scope_defaults = defaults.clone();
        for stmt in stmts {
            match stmt {
                Stmt::Assert(a) => self.check_assert(a, env, Some(setup_title), Some(step_title), report),
                Stmt::Defaults { fields, .. } => {
                    let ev = self.eval_fields(fields, env, Some(setup_title), Some(step_title), report);
                    for (k, v) in ev {
                        scope_defaults.insert(k, v);
                    }
                }
                Stmt::Op { kind, fields, span } => {
                    let mut ev = self.eval_fields(fields, env, Some(setup_title), Some(step_title), report);
                    if self.coord_origin.0.abs() > 1e-9 || self.coord_origin.1.abs() > 1e-9 {
                        let (ox, oy) = self.coord_origin;
                        if kind == "engrave" {
                            if let Some(v) = ev.get_mut("at") {
                                shift_xy_tuple(v, ox, oy);
                            }
                        } else if kind == "t_slot" {
                            for key in ["from", "to", "center", "entry_at"] {
                                if let Some(v) = ev.get_mut(key) {
                                    shift_xy_tuple(v, ox, oy);
                                }
                            }
                            if let Some(EvalVal::Call { kwargs, .. }) = ev.get_mut("entry") {
                                if let Some(v) = kwargs.get_mut("at") {
                                    shift_xy_tuple(v, ox, oy);
                                }
                            }
                        }
                    }
                    if !scope_defaults.is_empty() {
                        let allowed = crate::validator::allowed_op_keys(kind);
                        for (k, v) in &scope_defaults {
                            if !k.starts_with('_')
                                && !ev.contains_key(k)
                                && allowed.map_or(true, |keys| keys.contains(&k.as_str()))
                            {
                                ev.insert(k.clone(), v.clone());
                            }
                        }
                    }

                    // Unified multi-contour expansion & validation:
                    // Supports singular list (`contour: [a, b]`, `boundary: [p1, p2]`) and plural aliases
                    // (`contours: [a, b]`, `boundaries: [p1, p2]`, with `contours` mapping cleanly to
                    // `boundary` on boundary ops including `face_mill`).
                    let op_variants = self.expand_multi_contour_variants(
                        kind,
                        ev,
                        transform,
                        *span,
                        setup_title,
                        step_title,
                        report,
                    );

                    for op_ev in op_variants {
                        let cname = op_ev
                            .get("contour")
                            .or_else(|| op_ev.get("boundary"))
                            .and_then(EvalVal::as_str);
                        if let Some(mirror_xforms) = cname.and_then(|n| self.contour_mirrors.get(n)).cloned() {
                            for mxform in &mirror_xforms {
                                let comp_tf = transform.compose(mxform);
                                if let Some(cent) = cname
                                    .and_then(|n| self.contours.get(n))
                                    .and_then(|c| contour_world_centroid(c, &comp_tf))
                                {
                                    self.last_op_centroid = Some(cent);
                                }
                                self.op_counter += 1;
                                out_ops.push(ExpandedOp {
                                    kind: kind.clone(),
                                    fields: op_ev.clone(),
                                    setup_title: setup_title.to_string(),
                                    step_title: step_title.to_string(),
                                    step_index,
                                    op_index: self.op_counter,
                                    transform: comp_tf,
                                    work_plane: work_plane.cloned(),
                                    macro_trace: macro_stack.to_vec(),
                                    span: *span,
                                });
                            }
                        } else {
                            if let Some(cent) = cname
                                .and_then(|n| self.contours.get(n))
                                .and_then(|c| contour_world_centroid(c, transform))
                            {
                                self.last_op_centroid = Some(cent);
                            } else if let Some(at_v) = op_ev.get("at") {
                                if let Some(pt) = self.eval_op_anchor_xy(at_v, transform) {
                                    self.last_op_centroid = Some(pt);
                                }
                            }
                            self.op_counter += 1;
                            out_ops.push(ExpandedOp {
                                kind: kind.clone(),
                                fields: op_ev,
                                setup_title: setup_title.to_string(),
                                step_title: step_title.to_string(),
                                step_index,
                                op_index: self.op_counter,
                                transform: transform.clone(),
                                work_plane: work_plane.cloned(),
                                macro_trace: macro_stack.to_vec(),
                                span: *span,
                            });
                        }
                    }
                }
                Stmt::Repeat {
                    count,
                    var_name,
                    body,
                    span,
                } => {
                    let c_res = self.eval_expr(count, env).and_then(|v| {
                        let q = v.as_qty().ok_or_else(|| EvalErr {
                            code: "CNC-U03",
                            rule: "bounded_loop",
                            msg: "repeat count must be an integer".into(),
                            span: *span,
                        })?;
                        let n = q.as_int().map_err(|m| EvalErr {
                            code: "CNC-U03",
                            rule: "bounded_loop",
                            msg: m,
                            span: *span,
                        })?;
                        if n < 0 || (n as usize) > MAX_LOOP_ITERATIONS {
                            return Err(EvalErr {
                                code: "CNC-U03",
                                rule: "bounded_loop",
                                msg: format!("repeat count {n} out of safe bounds (0..{MAX_LOOP_ITERATIONS})"),
                                span: *span,
                            });
                        }
                        Ok(n as usize)
                    });
                    match c_res {
                        Ok(n) => {
                            for idx in 0..n {
                                let mut loop_env = env.clone();
                                if let Some(vn) = var_name {
                                    loop_env.insert(vn.clone(), EvalVal::Qty(Quantity::count(idx as f64)));
                                }
                                self.expand_stmts(
                                    body,
                                    &loop_env,
                                    &scope_defaults,
                                    transform,
                                    work_plane,
                                    macro_stack,
                                    setup_title,
                                    step_title,
                                    step_index,
                                    out_ops,
                                    report,
                                );
                            }
                        }
                        Err(e) => report.add_error(
                            e.code,
                            e.rule,
                            e.msg,
                            Some(e.span),
                            Some(setup_title),
                            Some(step_title),
                            None,
                        ),
                    }
                }
                Stmt::For {
                    var_name,
                    start,
                    end,
                    step,
                    body,
                    span,
                } => {
                    let bounds = (|| -> Result<(Quantity, Quantity, Quantity), EvalErr> {
                        let sq = self.eval_expr(start, env)?.as_qty().ok_or_else(|| EvalErr {
                            code: "CNC-U03",
                            rule: "bounded_loop",
                            msg: "for-loop start must be a quantity".into(),
                            span: *span,
                        })?;
                        let eq = self.eval_expr(end, env)?.as_qty().ok_or_else(|| EvalErr {
                            code: "CNC-U03",
                            rule: "bounded_loop",
                            msg: "for-loop end must be a quantity".into(),
                            span: *span,
                        })?;
                        let stq = match step {
                            Some(se) => self.eval_expr(se, env)?.as_qty().ok_or_else(|| EvalErr {
                                code: "CNC-U03",
                                rule: "bounded_loop",
                                msg: "for-loop step must be a quantity".into(),
                                span: *span,
                            })?,
                            None => Quantity::new(1.0, sq.dimension),
                        };
                        if sq.dimension != eq.dimension || sq.dimension != stq.dimension {
                            return Err(EvalErr {
                                code: "CNC-U01",
                                rule: "unit_mismatch",
                                msg: "for-loop start, end, and step must share the same unit".into(),
                                span: *span,
                            });
                        }
                        if stq.value.abs() < 1e-9 {
                            return Err(EvalErr {
                                code: "CNC-U03",
                                rule: "bounded_loop",
                                msg: "for-loop step cannot be zero".into(),
                                span: *span,
                            });
                        }
                        Ok((sq, eq, stq))
                    })();
                    match bounds {
                        Ok((sq, eq, stq)) => {
                            let mut cur = sq.value;
                            let asc = stq.value > 0.0;
                            let mut iters = 0usize;
                            while if asc { cur <= eq.value + 1e-9 } else { cur >= eq.value - 1e-9 } {
                                iters += 1;
                                if iters > MAX_LOOP_ITERATIONS {
                                    report.add_error(
                                        "CNC-U03",
                                        "bounded_loop",
                                        format!("for-loop exceeded safe iteration cap ({MAX_LOOP_ITERATIONS})"),
                                        Some(*span),
                                        Some(setup_title),
                                        Some(step_title),
                                        None,
                                    );
                                    break;
                                }
                                let mut loop_env = env.clone();
                                loop_env.insert(var_name.clone(), EvalVal::Qty(Quantity::new(cur, sq.dimension)));
                                self.expand_stmts(
                                    body,
                                    &loop_env,
                                    &scope_defaults,
                                    transform,
                                    work_plane,
                                    macro_stack,
                                    setup_title,
                                    step_title,
                                    step_index,
                                    out_ops,
                                    report,
                                );
                                cur += stq.value;
                            }
                        }
                        Err(e) => report.add_error(
                            e.code,
                            e.rule,
                            e.msg,
                            Some(e.span),
                            Some(setup_title),
                            Some(step_title),
                            None,
                        ),
                    }
                }
                Stmt::ForIn {
                    var_name,
                    iterable,
                    body,
                    span,
                } => {
                    match self.eval_for_in_items(iterable, env, *span) {
                        Ok(items) => {
                            if items.len() > MAX_LOOP_ITERATIONS {
                                report.add_error(
                                    "CNC-U03",
                                    "bounded_loop",
                                    format!("for-in loop exceeded safe iteration cap ({MAX_LOOP_ITERATIONS})"),
                                    Some(*span),
                                    Some(setup_title),
                                    Some(step_title),
                                    None,
                                );
                            } else {
                                for item in items {
                                    let mut loop_env = env.clone();
                                    loop_env.insert(var_name.clone(), item);
                                    self.expand_stmts(
                                        body,
                                        &loop_env,
                                        &scope_defaults,
                                        transform,
                                        work_plane,
                                        macro_stack,
                                        setup_title,
                                        step_title,
                                        step_index,
                                        out_ops,
                                        report,
                                    );
                                }
                            }
                        }
                        Err(e) => report.add_error(
                            e.code,
                            e.rule,
                            e.msg,
                            Some(e.span),
                            Some(setup_title),
                            Some(step_title),
                            None,
                        ),
                    }
                }
                Stmt::MacroCall {
                    name,
                    args,
                    kwargs,
                    span,
                } => {
                    let Some(mdecl) = self.macros.get(name).cloned() else {
                        report.add_error(
                            "CNC-U06",
                            "unknown_macro",
                            format!("Macro '{name}' is not defined."),
                            Some(*span),
                            Some(setup_title),
                            Some(step_title),
                            None,
                        );
                        continue;
                    };
                    if macro_stack.iter().any(|m| m == name) {
                        report.add_error(
                            "CNC-U07",
                            "macro_recursion",
                            format!("Recursive macro call to '{name}' is forbidden."),
                            Some(*span),
                            Some(setup_title),
                            Some(step_title),
                            None,
                        );
                        continue;
                    }
                    if macro_stack.len() >= MAX_MACRO_DEPTH {
                        report.add_error(
                            "CNC-U07",
                            "macro_depth",
                            format!("Macro nesting depth exceeded maximum ({MAX_MACRO_DEPTH})."),
                            Some(*span),
                            Some(setup_title),
                            Some(step_title),
                            None,
                        );
                        continue;
                    }
                    let mut call_env = self.global_env.clone();
                    let mut ok_args = true;
                    for (idx, a) in args.iter().enumerate() {
                        if idx >= mdecl.params.len() {
                            report.add_error(
                                "CNC-U06",
                                "macro_args",
                                format!("Macro '{name}' received too many positional arguments."),
                                Some(*span),
                                Some(setup_title),
                                Some(step_title),
                                None,
                            );
                            ok_args = false;
                            break;
                        }
                        match self.eval_expr(a, env) {
                            Ok(v) => {
                                call_env.insert(mdecl.params[idx].clone(), v);
                            }
                            Err(e) => {
                                report.add_error(e.code, e.rule, e.msg, Some(e.span), Some(setup_title), Some(step_title), None);
                                ok_args = false;
                            }
                        }
                    }
                    for (k, v_expr) in kwargs {
                        if !mdecl.params.iter().any(|p| p == k) {
                            report.add_error(
                                "CNC-U06",
                                "macro_args",
                                format!("Macro '{name}' has no parameter named '{k}'."),
                                Some(*span),
                                Some(setup_title),
                                Some(step_title),
                                None,
                            );
                            ok_args = false;
                            continue;
                        }
                        match self.eval_expr(v_expr, env) {
                            Ok(v) => {
                                call_env.insert(k.clone(), v);
                            }
                            Err(e) => {
                                report.add_error(e.code, e.rule, e.msg, Some(e.span), Some(setup_title), Some(step_title), None);
                                ok_args = false;
                            }
                        }
                    }
                    let missing: Vec<&str> = mdecl
                        .params
                        .iter()
                        .filter(|p| !call_env.contains_key(*p))
                        .map(String::as_str)
                        .collect();
                    if !missing.is_empty() {
                        report.add_error(
                            "CNC-U06",
                            "macro_args",
                            format!("Macro '{name}' missing required argument(s): {}", missing.join(", ")),
                            Some(*span),
                            Some(setup_title),
                            Some(step_title),
                            None,
                        );
                        ok_args = false;
                    }
                    if ok_args {
                        let mut next_stack = macro_stack.to_vec();
                        next_stack.push(name.clone());
                        self.expand_stmts(
                            &mdecl.body,
                            &call_env,
                            &scope_defaults,
                            transform,
                            work_plane,
                            &next_stack,
                            setup_title,
                            step_title,
                            step_index,
                            out_ops,
                            report,
                        );
                    }
                }
                Stmt::Apply { transforms, body, .. } => {
                    let mut instances = vec![transform.clone()];
                    let mut ok_t = true;
                    for ts in transforms {
                        match self.build_transform_variants(ts, env) {
                            Ok(variants) => {
                                let mut next = Vec::new();
                                for base in &instances {
                                    for v in &variants {
                                        next.push(base.compose(v));
                                    }
                                }
                                instances = next;
                            }
                            Err(e) => {
                                report.add_error(
                                    e.code,
                                    e.rule,
                                    e.msg,
                                    Some(e.span),
                                    Some(setup_title),
                                    Some(step_title),
                                    None,
                                );
                                ok_t = false;
                                break;
                            }
                        }
                    }
                    if ok_t {
                        for inst in &instances {
                            self.expand_stmts(
                                body,
                                env,
                                &scope_defaults,
                                inst,
                                work_plane,
                                macro_stack,
                                setup_title,
                                step_title,
                                step_index,
                                out_ops,
                                report,
                            );
                        }
                    }
                }
                Stmt::WorkPlane {
                    name,
                    fields,
                    body,
                    span,
                } => {
                    let ev = self.eval_fields(fields, env, Some(setup_title), Some(step_title), report);
                    let tilt_a_deg = ev
                        .get("tilt_a")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(0.0);
                    let tilt_b_deg = ev
                        .get("tilt_b")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(0.0);
                    let rotate_c_deg = ev
                        .get("rotate_c")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(0.0);
                    let origin_mm = match ev.get("origin") {
                        Some(EvalVal::Tuple(items)) if items.len() == 3 => [
                            items[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                            items[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                            items[2].as_qty().map(|q| q.value).unwrap_or(0.0),
                        ],
                        Some(EvalVal::Tuple(items)) if items.len() == 2 => [
                            items[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                            items[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                            0.0,
                        ],
                        _ => [0.0, 0.0, 0.0],
                    };
                    let wp_name = if !name.is_empty() {
                        name.clone()
                    } else if let Some(n) = ev.get("name").and_then(EvalVal::as_str) {
                        n.to_string()
                    } else {
                        format!(
                            "A{:.0}_B{:.0}_C{:.0}",
                            tilt_a_deg, tilt_b_deg, rotate_c_deg
                        )
                    };
                    let spec = WorkPlaneSpec {
                        name: wp_name,
                        tilt_a_deg,
                        tilt_b_deg,
                        rotate_c_deg,
                        origin_mm,
                        span: *span,
                    };
                    self.expand_stmts(
                        body,
                        env,
                        &scope_defaults,
                        transform,
                        Some(&spec),
                        macro_stack,
                        setup_title,
                        step_title,
                        step_index,
                        out_ops,
                        report,
                    );
                }
            }
        }
    }

    fn eval_for_in_items(
        &self,
        iterable: &Expr,
        env: &HashMap<String, EvalVal>,
        span: SourceSpan,
    ) -> Result<Vec<EvalVal>, EvalErr> {
        let val = self.eval_expr(iterable, env)?;
        match val {
            EvalVal::List(items) => Ok(items),
            EvalVal::Ident(name) | EvalVal::Str(name) => {
                if let Some(pts) = self.points.get(&name) {
                    Ok(pts
                        .iter()
                        .map(|&(x, y)| {
                            EvalVal::Tuple(vec![
                                EvalVal::Qty(Quantity::mm(x)),
                                EvalVal::Qty(Quantity::mm(y)),
                            ])
                        })
                        .collect())
                } else {
                    Err(EvalErr {
                        code: "CNC-U13",
                        rule: "unknown_points",
                        msg: format!("for-in loop references unknown points list '{name}'."),
                        span,
                    })
                }
            }
            _ => Err(EvalErr {
                code: "CNC-U03",
                rule: "invalid_for_iterable",
                msg: "for-in loop expects a literal list `[...]` or a declared `points` name.".into(),
                span,
            }),
        }
    }

    fn build_transform_variants(
        &self,
        ts: &TransformSpec,
        env: &HashMap<String, EvalVal>,
    ) -> Result<Vec<Transform2D>, EvalErr> {
        let mut kw = HashMap::new();
        for (k, v) in &ts.kwargs {
            kw.insert(k.clone(), self.eval_expr(v, env)?);
        }
        match ts.name.as_str() {
            "mirror_x" => Ok(vec![
                Transform2D {
                    label: "orig".into(),
                    ..Default::default()
                },
                Transform2D {
                    a: -1.0,
                    d: 1.0,
                    label: "mirror_x".into(),
                    ..Default::default()
                },
            ]),
            "mirror_y" => Ok(vec![
                Transform2D {
                    label: "orig".into(),
                    ..Default::default()
                },
                Transform2D {
                    a: 1.0,
                    d: -1.0,
                    label: "mirror_y".into(),
                    ..Default::default()
                },
            ]),
            "rotate" => {
                let ang = kw
                    .get("angle")
                    .and_then(EvalVal::as_qty)
                    .filter(|q| q.dimension == Dimension::Angle)
                    .ok_or_else(|| EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: "rotate() requires angle in deg".into(),
                        span: ts.span,
                    })?;
                let (cx, cy) = match kw.get("around") {
                    Some(v) => as_xy_mm(v, ts.span)?,
                    None => (0.0, 0.0),
                };
                let r = ang.value.to_radians();
                let (ca, sa) = (r.cos(), r.sin());
                Ok(vec![Transform2D {
                    a: ca,
                    b: -sa,
                    tx: cx - (ca * cx - sa * cy),
                    c: sa,
                    d: ca,
                    ty: cy - (sa * cx + ca * cy),
                    dz: 0.0,
                    label: format!("rot({}deg)", ang.value),
                }])
            }
            "grid" => {
                let (ox, oy) = match kw.get("origin") {
                    Some(v) => as_xy_mm(v, ts.span)?,
                    None => (0.0, 0.0),
                };
                let nx = kw_int(&kw, "nx", ts.span)?;
                let ny = kw_int(&kw, "ny", ts.span)?;
                let dx = kw_len(&kw, "dx", ts.span)?;
                let dy = kw_len(&kw, "dy", ts.span)?;
                if nx < 1 || ny < 1 || ((nx * ny) as usize) > MAX_LOOP_ITERATIONS {
                    return Err(EvalErr {
                        code: "CNC-U03",
                        rule: "bounded_loop",
                        msg: "grid() count out of safe bounds".into(),
                        span: ts.span,
                    });
                }
                let mut out = Vec::new();
                for ix in 0..nx {
                    for iy in 0..ny {
                        out.push(Transform2D {
                            tx: ox + (ix as f64) * dx,
                            ty: oy + (iy as f64) * dy,
                            label: format!("grid({ix},{iy})"),
                            ..Default::default()
                        });
                    }
                }
                Ok(out)
            }
            "bolt_circle" => {
                let (cx, cy) = match kw.get("center") {
                    Some(v) => as_xy_mm(v, ts.span)?,
                    None => (0.0, 0.0),
                };
                let dia = kw
                    .get("dia")
                    .and_then(EvalVal::as_qty)
                    .filter(|q| matches!(q.dimension, Dimension::Length | Dimension::Diameter))
                    .ok_or_else(|| EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: "bolt_circle() requires dia in mm".into(),
                        span: ts.span,
                    })?
                    .value;
                let count = kw_int(&kw, "count", ts.span)?;
                let start_deg = kw
                    .get("start_angle")
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value)
                    .unwrap_or(0.0);
                if count <= 0 || (count as usize) > MAX_LOOP_ITERATIONS {
                    return Err(EvalErr {
                        code: "CNC-U03",
                        rule: "bounded_loop",
                        msg: "bolt_circle() count out of safe bounds".into(),
                        span: ts.span,
                    });
                }
                let rad = dia / 2.0;
                let mut out = Vec::new();
                for idx in 0..count {
                    let ang = (start_deg + (idx as f64) * (360.0 / (count as f64))).to_radians();
                    out.push(Transform2D {
                        tx: cx + rad * ang.cos(),
                        ty: cy + rad * ang.sin(),
                        label: format!("bc({}/{count})", idx + 1),
                        ..Default::default()
                    });
                }
                Ok(out)
            }
            "axial_repeat" => {
                let count = kw_int(&kw, "count", ts.span)?;
                let pitch_z = kw_len(&kw, "pitch_z", ts.span)?;
                if count <= 0 || (count as usize) > MAX_LOOP_ITERATIONS {
                    return Err(EvalErr {
                        code: "CNC-U03",
                        rule: "bounded_loop",
                        msg: "axial_repeat() count out of safe bounds".into(),
                        span: ts.span,
                    });
                }
                Ok((0..count)
                    .map(|i| Transform2D {
                        dz: (i as f64) * pitch_z,
                        label: format!("axial({}/{count})", i + 1),
                        ..Default::default()
                    })
                    .collect())
            }
            other => Err(EvalErr {
                code: "CNC-U08",
                rule: "unknown_transform",
                msg: format!("Unknown transform '{other}'"),
                span: ts.span,
            }),
        }
    }

    fn eval_expr(&self, expr: &Expr, env: &HashMap<String, EvalVal>) -> Result<EvalVal, EvalErr> {
        match expr {
            Expr::Quantity(q, _) => Ok(EvalVal::Qty(*q)),
            Expr::Str(s, _) => Ok(EvalVal::Str(s.clone())),
            Expr::Bool(b, _) => Ok(EvalVal::Bool(*b)),
            Expr::Ident(name, _) => {
                if let Some(v) = env.get(name) {
                    Ok(v.clone())
                } else {
                    Ok(EvalVal::Ident(name.clone()))
                }
            }
            Expr::Unary { op, operand, span } => {
                let v = self.eval_expr(operand, env)?;
                let q = v.as_qty().ok_or_else(|| EvalErr {
                    code: "CNC-U01",
                    rule: "unit_mismatch",
                    msg: format!("Cannot apply unary '{op}' to non-quantity"),
                    span: *span,
                })?;
                Ok(EvalVal::Qty(if *op == '-' { q.neg() } else { q }))
            }
            Expr::Binary {
                op,
                left,
                right,
                span,
            } => {
                let lv = self.eval_expr(left, env)?;
                let rv = self.eval_expr(right, env)?;
                let (Some(lq), Some(rq)) = (lv.as_qty(), rv.as_qty()) else {
                    return Err(EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: format!("Cannot apply '{op}' to non-numeric operands"),
                        span: *span,
                    });
                };
                match op.as_str() {
                    "+" => lq.add(rq).map(EvalVal::Qty).map_err(|m| EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: m,
                        span: *span,
                    }),
                    "-" => lq.sub(rq).map(EvalVal::Qty).map_err(|m| EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: m,
                        span: *span,
                    }),
                    "*" => lq.mul(rq).map(EvalVal::Qty).map_err(|m| EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: m,
                        span: *span,
                    }),
                    "/" => lq.div(rq).map(EvalVal::Qty).map_err(|m| EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: m,
                        span: *span,
                    }),
                    ">=" | "<=" | ">" | "<" | "==" | "!=" => {
                        if lq.dimension != rq.dimension {
                            return Err(EvalErr {
                                code: "CNC-U01",
                                rule: "unit_mismatch",
                                msg: format!("Cannot compare {} with {}", lq, rq),
                                span: *span,
                            });
                        }
                        let b = match op.as_str() {
                            ">=" => lq.value >= rq.value - 1e-9,
                            "<=" => lq.value <= rq.value + 1e-9,
                            ">" => lq.value > rq.value + 1e-9,
                            "<" => lq.value < rq.value - 1e-9,
                            "==" => (lq.value - rq.value).abs() <= 1e-9,
                            _ => (lq.value - rq.value).abs() > 1e-9,
                        };
                        Ok(EvalVal::Bool(b))
                    }
                    _ => Err(EvalErr {
                        code: "CNC-U01",
                        rule: "unit_mismatch",
                        msg: format!("Unknown binary operator '{op}'"),
                        span: *span,
                    }),
                }
            }
            Expr::Range { start, end, .. } => Ok(EvalVal::Range(
                Box::new(self.eval_expr(start, env)?),
                Box::new(self.eval_expr(end, env)?),
            )),
            Expr::Tuple(items, _) => {
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    out.push(self.eval_expr(it, env)?);
                }
                Ok(EvalVal::Tuple(out))
            }
            Expr::List(items, _) => {
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    out.push(self.eval_expr(it, env)?);
                }
                Ok(EvalVal::List(out))
            }
            Expr::LinePath { start, end, span } => {
                let s = as_xy_mm(&self.eval_expr(start, env)?, *span)?;
                let e = as_xy_mm(&self.eval_expr(end, env)?, *span)?;
                Ok(EvalVal::LinePath { start: s, end: e })
            }
            Expr::Call {
                name,
                args,
                kwargs,
                span,
            } => {
                if name == "__dia__" {
                    let v = self.eval_expr(&args[0], env)?;
                    let q = v
                        .as_qty()
                        .filter(|q| matches!(q.dimension, Dimension::Length | Dimension::Diameter))
                        .ok_or_else(|| EvalErr {
                            code: "CNC-U01",
                            rule: "unit_mismatch",
                            msg: "'dia' requires a mm quantity".into(),
                            span: *span,
                        })?;
                    return Ok(EvalVal::Qty(Quantity::dia(q.value)));
                }
                if name == "__rad__" {
                    let v = self.eval_expr(&args[0], env)?;
                    let q = v
                        .as_qty()
                        .filter(|q| matches!(q.dimension, Dimension::Length | Dimension::Radius))
                        .ok_or_else(|| EvalErr {
                            code: "CNC-U01",
                            rule: "unit_mismatch",
                            msg: "'rad' requires a mm quantity".into(),
                            span: *span,
                        })?;
                    return Ok(EvalVal::Qty(Quantity::rad(q.value)));
                }
                if matches!(
                    name.as_str(),
                    "sin" | "cos" | "tan" | "abs" | "sqrt" | "min" | "max" | "dia_to_rad" | "rad_to_dia"
                ) {
                    let mut qargs = Vec::with_capacity(args.len());
                    for a in args {
                        let q = self.eval_expr(a, env)?.as_qty().ok_or_else(|| EvalErr {
                            code: "CNC-U01",
                            rule: "unit_mismatch",
                            msg: format!("{name}() requires numeric quantities"),
                            span: *span,
                        })?;
                        qargs.push(q);
                    }
                    return apply_math_func(name, &qargs)
                        .map(EvalVal::Qty)
                        .map_err(|m| EvalErr {
                            code: "CNC-U01",
                            rule: "unit_mismatch",
                            msg: m,
                            span: *span,
                        });
                }
                let mut ev_args = Vec::with_capacity(args.len());
                for a in args {
                    ev_args.push(self.eval_expr(a, env)?);
                }
                let mut ev_kw = HashMap::new();
                for (k, v) in kwargs {
                    ev_kw.insert(k.clone(), self.eval_expr(v, env)?);
                }
                Ok(EvalVal::Call {
                    name: name.clone(),
                    args: ev_args,
                    kwargs: ev_kw,
                })
            }
        }
    }
}

fn as_length_mm(v: &EvalVal, span: SourceSpan) -> Result<f64, EvalErr> {
    match v.as_qty() {
        Some(q) if q.dimension == Dimension::Length => Ok(q.value),
        _ => Err(EvalErr {
            code: "CNC-U01",
            rule: "unit_mismatch",
            msg: "Expected length in mm".into(),
            span,
        }),
    }
}

fn as_radius_mm(v: &EvalVal, span: SourceSpan) -> Result<f64, EvalErr> {
    match v.as_qty() {
        Some(q) if matches!(q.dimension, Dimension::Radius | Dimension::Length) => Ok(q.value),
        _ => Err(EvalErr {
            code: "CNC-U01",
            rule: "unit_mismatch",
            msg: "Expected radius in mm".into(),
            span,
        }),
    }
}

fn eval_xy_opt(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    if let Some(EvalVal::Tuple(items)) = v {
        if items.len() == 2 {
            let x = items[0].as_qty()?.value;
            let y = items[1].as_qty()?.value;
            return Some((x, y));
        }
    }
    None
}

fn eval_num_opt(v: Option<&EvalVal>) -> Option<f64> {
    v.and_then(EvalVal::as_qty).map(|q| q.value)
}

fn pt_eval(x: f64, y: f64) -> EvalVal {
    EvalVal::Tuple(vec![
        EvalVal::Qty(Quantity::mm((x * 10000.0).round() / 10000.0)),
        EvalVal::Qty(Quantity::mm((y * 10000.0).round() / 10000.0)),
    ])
}

fn pt_bulge_eval(x: f64, y: f64, bulge: f64) -> EvalVal {
    let rx = (x * 10000.0).round() / 10000.0;
    let ry = (y * 10000.0).round() / 10000.0;
    if bulge.abs() > 1e-9 {
        let rb = (bulge * 1_000_000.0).round() / 1_000_000.0;
        EvalVal::Tuple(vec![
            EvalVal::Qty(Quantity::mm(rx)),
            EvalVal::Qty(Quantity::mm(ry)),
            EvalVal::Qty(Quantity::count(rb)),
        ])
    } else {
        EvalVal::Tuple(vec![
            EvalVal::Qty(Quantity::mm(rx)),
            EvalVal::Qty(Quantity::mm(ry)),
        ])
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum ContourCornerBlend {
    None,
    Fillet(f64),
    Chamfer(f64),
}

/// Convert an explicit 2D arc from `p0` to `p1` with `radius` and `cw` flag into exact DXF bulge.
fn arc_rad_to_bulge(p0: (f64, f64), p1: (f64, f64), radius: f64, cw: bool) -> Option<f64> {
    let chord = (p1.0 - p0.0).hypot(p1.1 - p0.1);
    let r = radius.abs();
    if chord < 1e-9 || r < chord * 0.5 - 1e-4 {
        return None;
    }
    let half_minor = (chord / (2.0 * r.max(chord * 0.5))).clamp(-1.0, 1.0).asin();
    let sweep_mag = if radius < 0.0 {
        2.0 * std::f64::consts::PI - 2.0 * half_minor
    } else {
        2.0 * half_minor
    };
    let signed_sweep = if cw { -sweep_mag } else { sweep_mag };
    Some((signed_sweep * 0.25).tan())
}

/// Apply tangent corner fillets and/or equal-leg chamfers to a closed loop of 2D vertices
/// `(x, y, outgoing_bulge, corner_blend)`. Returns exact bulged vertices `(x, y, bulge)` so
/// downstream milling emits true G02/G03 arcs, CAD solids, voxels, and profile overlays.
fn blend_closed_loop_vertices(
    contour_name: &str,
    raw_verts: &[(f64, f64, f64, ContourCornerBlend)],
    span: SourceSpan,
    report: &mut ValidationReport,
) -> Option<Vec<(f64, f64, f64)>> {
    // Dedup consecutive coincident points; if closing point equals start, merge its blend onto vertex 0.
    let mut verts: Vec<(f64, f64, f64, ContourCornerBlend)> = Vec::with_capacity(raw_verts.len());
    for &(x, y, b, bl) in raw_verts {
        if let Some(last) = verts.last_mut() {
            if (x - last.0).hypot(y - last.1) <= 1e-5 {
                if last.3 == ContourCornerBlend::None && bl != ContourCornerBlend::None {
                    last.3 = bl;
                }
                if b.abs() > 1e-9 {
                    last.2 = b;
                }
                continue;
            }
        }
        verts.push((x, y, b, bl));
    }
    while verts.len() > 1 {
        let first = verts[0];
        let last = *verts.last().unwrap();
        if (first.0 - last.0).hypot(first.1 - last.1) <= 1e-5 {
            let popped = verts.pop().unwrap();
            if verts[0].3 == ContourCornerBlend::None && popped.3 != ContourCornerBlend::None {
                verts[0].3 = popped.3;
            }
        } else {
            break;
        }
    }

    let n = verts.len();
    if n < 3 {
        report.add_error(
            "CNC-G01",
            "degenerate_contour_blend",
            format!("Contour '{contour_name}' requires at least 3 distinct corners for fillet/chamfer blending (got {n})."),
            Some(span),
            None,
            None,
            None,
        );
        return None;
    }

    let mut edge_len = vec![0.0_f64; n];
    let mut edge_dir = vec![(0.0_f64, 0.0_f64); n];
    for i in 0..n {
        let j = (i + 1) % n;
        let dx = verts[j].0 - verts[i].0;
        let dy = verts[j].1 - verts[i].1;
        let l = dx.hypot(dy);
        edge_len[i] = l;
        if l > 1e-9 {
            edge_dir[i] = (dx / l, dy / l);
        }
    }

    // Per-corner computed trim distance `d` along incoming & outgoing straight edges, and arc bulge.
    let mut trim_d = vec![0.0_f64; n];
    let mut arc_bulge = vec![0.0_f64; n];

    for i in 0..n {
        let blend = verts[i].3;
        if blend == ContourCornerBlend::None {
            continue;
        }
        let prev = (i + n - 1) % n;
        let incoming_straight = verts[prev].2.abs() <= 1e-9;
        let outgoing_straight = verts[i].2.abs() <= 1e-9;
        if !incoming_straight || !outgoing_straight {
            report.add_error(
                "CNC-G01",
                "contour_blend_on_arc",
                format!("Contour '{contour_name}' corner {} cannot apply inline fillet/chamfer where an adjacent segment is already an arc.", i + 1),
                Some(span),
                None,
                None,
                Some("Use fillet/chamfer on straight line corners, or specify explicit arc tangent endpoints."),
            );
            return None;
        }
        let u_in = edge_dir[prev];
        let u_out = edge_dir[i];
        let cross = u_in.0 * u_out.1 - u_in.1 * u_out.0;
        let dot = (u_in.0 * u_out.0 + u_in.1 * u_out.1).clamp(-1.0, 1.0);
        let theta = cross.atan2(dot); // signed turn angle in (-PI, PI)
        if theta.abs() < 1e-4 || (std::f64::consts::PI - theta.abs()).abs() < 1e-4 {
            // Collinear or 180-deg reversal: no corner to blend.
            continue;
        }
        match blend {
            ContourCornerBlend::Fillet(r) => {
                if r <= 0.0 {
                    continue;
                }
                trim_d[i] = r * (theta.abs() * 0.5).tan();
                arc_bulge[i] = (theta * 0.25).tan();
            }
            ContourCornerBlend::Chamfer(c) => {
                if c <= 0.0 {
                    continue;
                }
                trim_d[i] = c;
                arc_bulge[i] = 0.0;
            }
            ContourCornerBlend::None => {}
        }
    }

    // Validate that adjacent corner trims fit cleanly on every edge without overlapping.
    for i in 0..n {
        let j = (i + 1) % n;
        let need = trim_d[i] + trim_d[j];
        if need > edge_len[i] + 1e-4 {
            report.add_error(
                "CNC-G01",
                "contour_fillet_too_large",
                format!(
                    "Contour '{contour_name}' fillet/chamfer trim ({need:.3}mm total) exceeds edge {} length ({:.3}mm).",
                    i + 1,
                    edge_len[i]
                ),
                Some(span),
                None,
                None,
                Some("Reduce the fillet radius or chamfer size so adjacent corner blends fit along the edge."),
            );
            return None;
        }
    }

    // Emit trimmed tangent vertices + bulges, collapsing zero-length spans where two blends meet.
    let mut raw_out: Vec<(f64, f64, f64)> = Vec::with_capacity(n * 2);
    for i in 0..n {
        let (px, py, orig_b, _) = verts[i];
        let d = trim_d[i];
        if d > 1e-6 {
            let prev = (i + n - 1) % n;
            let u_in = edge_dir[prev];
            let u_out = edge_dir[i];
            let t1 = (px - d * u_in.0, py - d * u_in.1);
            let t2 = (px + d * u_out.0, py + d * u_out.1);
            raw_out.push((t1.0, t1.1, arc_bulge[i]));
            raw_out.push((t2.0, t2.1, 0.0));
        } else {
            raw_out.push((px, py, orig_b));
        }
    }

    // Merge consecutive coincident vertices (keeping the second vertex's outgoing bulge).
    let mut out: Vec<(f64, f64, f64)> = Vec::with_capacity(raw_out.len());
    for v in raw_out {
        if let Some(last) = out.last_mut() {
            if (v.0 - last.0).hypot(v.1 - last.1) <= 1e-5 {
                last.2 = v.2;
                continue;
            }
        }
        out.push(v);
    }
    while out.len() > 2 {
        let first = out[0];
        let last = *out.last().unwrap();
        if (first.0 - last.0).hypot(first.1 - last.1) <= 1e-5 {
            out.pop();
        } else {
            break;
        }
    }

    (out.len() >= 2).then_some(out)
}

/// If a `start` / `line` / `arc` contour carries any inline `fillet` or `chamfer` modifiers,
/// blend its corners into an exact bulged `polygon` contour item.
fn blend_path_contour_if_needed(
    contour_name: &str,
    items: Vec<EvaluatedContourItem>,
    span: SourceSpan,
    report: &mut ValidationReport,
) -> Vec<EvaluatedContourItem> {
    if items.is_empty()
        || !items
            .iter()
            .all(|it| matches!(it.kind.as_str(), "start" | "line" | "arc"))
    {
        return items;
    }
    let has_blend = items
        .iter()
        .any(|it| it.fields.contains_key("fillet") || it.fields.contains_key("chamfer"));
    if !has_blend {
        return items;
    }

    let mut verts: Vec<(f64, f64, f64, ContourCornerBlend)> = Vec::with_capacity(items.len());
    for it in &items {
        let Some((x, y)) = eval_xy_opt(it.fields.get("point")) else {
            continue;
        };
        let fillet = eval_num_opt(it.fields.get("fillet"));
        let chamfer = eval_num_opt(it.fields.get("chamfer"));
        if fillet.is_some() && chamfer.is_some() {
            report.add_error(
                "CNC-G01",
                "contour_conflicting_blend",
                format!("Contour '{contour_name}' cannot specify both 'fillet' and 'chamfer' on the same corner."),
                Some(span),
                None,
                None,
                Some("Choose either 'fillet' or 'chamfer' for each corner."),
            );
            return items;
        }
        if let Some(f) = fillet {
            if f <= 0.0 {
                report.add_error(
                    "CNC-G01",
                    "invalid_contour_fillet",
                    format!("Contour '{contour_name}' fillet radius must be positive (got {f}mm)."),
                    Some(span),
                    None,
                    None,
                    None,
                );
                return items;
            }
        }
        if let Some(c) = chamfer {
            if c <= 0.0 {
                report.add_error(
                    "CNC-G01",
                    "invalid_contour_chamfer",
                    format!("Contour '{contour_name}' chamfer size must be positive (got {c}mm)."),
                    Some(span),
                    None,
                    None,
                    None,
                );
                return items;
            }
        }
        let blend = if let Some(f) = fillet {
            ContourCornerBlend::Fillet(f)
        } else if let Some(c) = chamfer {
            ContourCornerBlend::Chamfer(c)
        } else {
            ContourCornerBlend::None
        };

        // If this segment is an explicit `arc`, assign its exact DXF bulge to the PREVIOUS vertex.
        if it.kind == "arc" {
            if let Some(prev) = verts.last_mut() {
                let b = if let Some(bulge_v) = eval_num_opt(it.fields.get("bulge")) {
                    Some(bulge_v)
                } else if let Some(r) = eval_num_opt(it.fields.get("rad")) {
                    // Same default as `geom2d::contour_to_polygon` (counter-clockwise, the DXF
                    // bulge convention): adding a fillet elsewhere must not flip this arc.
                    let cw = it.fields.get("direction").and_then(EvalVal::as_str) == Some("cw");
                    arc_rad_to_bulge((prev.0, prev.1), (x, y), r, cw)
                } else {
                    None
                };
                if let Some(bv) = b {
                    prev.2 = bv;
                }
            }
        }

        verts.push((x, y, 0.0, blend));
    }

    if let Some(blended) = blend_closed_loop_vertices(contour_name, &verts, span, report) {
        let mut out_fields = HashMap::new();
        out_fields.insert(
            "points".into(),
            EvalVal::List(
                blended
                    .into_iter()
                    .map(|(x, y, b)| pt_bulge_eval(x, y, b))
                    .collect(),
            ),
        );
        vec![EvaluatedContourItem {
            kind: "polygon".into(),
            fields: out_fields,
        }]
    } else {
        items
    }
}

fn rotated_rect_points(cx: f64, cy: f64, w: f64, h: f64, corner_rad: f64, angle_rad: f64) -> Vec<(f64, f64)> {
    let hx = w / 2.0;
    let hy = h / 2.0;
    let cr = corner_rad.clamp(0.0, (hx.min(hy) - 0.05).max(0.0));
    let mut local = Vec::new();
    if cr > 0.25 {
        let segs = 6usize;
        let pi = std::f64::consts::PI;
        let corners = [
            (hx - cr, -hy + cr, -pi / 2.0, 0.0),
            (hx - cr, hy - cr, 0.0, pi / 2.0),
            (-hx + cr, hy - cr, pi / 2.0, pi),
            (-hx + cr, -hy + cr, pi, 1.5 * pi),
        ];
        for (acx, acy, a0, a1) in corners {
            for s in 0..=segs {
                let a = a0 + (a1 - a0) * (s as f64) / (segs as f64);
                local.push((acx + cr * a.cos(), acy + cr * a.sin()));
            }
        }
    } else {
        local = vec![(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)];
    }
    let ca = angle_rad.cos();
    let sa = angle_rad.sin();
    local
        .into_iter()
        .map(|(lx, ly)| (cx + lx * ca - ly * sa, cy + lx * sa + ly * ca))
        .collect()
}

fn obround_slot_points(p1: (f64, f64), p2: (f64, f64), width: f64) -> Vec<(f64, f64)> {
    let r = (width / 2.0).max(0.25);
    let dx = p2.0 - p1.0;
    let dy = p2.1 - p1.1;
    let len = dx.hypot(dy);
    let pi = std::f64::consts::PI;
    if len < 1e-4 {
        let n = 24usize;
        return (0..n)
            .map(|k| {
                let a = 2.0 * pi * (k as f64) / (n as f64);
                (p1.0 + r * a.cos(), p1.1 + r * a.sin())
            })
            .collect();
    }
    let base_ang = dy.atan2(dx);
    let segs = 10usize;
    let mut pts = Vec::with_capacity(2 * (segs + 1));
    // Semicircle around p2 from base_ang - pi/2 to base_ang + pi/2
    for s in 0..=segs {
        let a = base_ang - pi / 2.0 + pi * (s as f64) / (segs as f64);
        pts.push((p2.0 + r * a.cos(), p2.1 + r * a.sin()));
    }
    // Semicircle around p1 from base_ang + pi/2 to base_ang + 3*pi/2
    for s in 0..=segs {
        let a = base_ang + pi / 2.0 + pi * (s as f64) / (segs as f64);
        pts.push((p1.0 + r * a.cos(), p1.1 + r * a.sin()));
    }
    pts
}

/// Contour sizes are read as plain numbers further on, so a value tagged with the wrong kind of
/// length would be used as-is: `corner_rad: dia 10mm` became a 10 mm radius. Reject those here.
fn check_contour_item_units(
    contour_name: &str,
    kind: &str,
    fields: &HashMap<String, EvalVal>,
    span: SourceSpan,
    report: &mut ValidationReport,
) {
    const RADII: &[&str] = &["rad", "corner_rad", "fillet"];
    const DIAMETERS: &[&str] = &["dia"];
    const LENGTHS: &[&str] = &["across_flats", "corner_chamfer", "chamfer", "width"];
    let mut keys: Vec<&String> = fields.keys().collect();
    keys.sort();
    for key in keys {
        let Some(q) = fields[key].as_qty() else { continue };
        let (allowed, expected): (&[Dimension], &str) = if RADII.contains(&key.as_str()) {
            (&[Dimension::Length, Dimension::Radius], "a radius (e.g. 5mm or rad 5mm)")
        } else if DIAMETERS.contains(&key.as_str()) {
            (&[Dimension::Length, Dimension::Diameter], "a diameter (e.g. 10mm or dia 10mm)")
        } else if LENGTHS.contains(&key.as_str()) {
            (&[Dimension::Length], "a plain length in mm")
        } else {
            continue;
        };
        if !allowed.contains(&q.dimension) {
            report.add_error(
                "CNC-U01",
                "unit_mismatch",
                format!("Contour '{contour_name}' {kind} '{key}' is {q}, but it must be {expected}."),
                Some(span),
                None,
                None,
                Some("A dia value given for a radius is not halved: write the radius itself."),
            );
        }
    }
}

fn encode_span_eval(span: SourceSpan) -> EvalVal {
    let packed = ((span.line as u64) << 20) | ((span.column.min(0xFFFFF)) as u64);
    EvalVal::Qty(Quantity::count(packed as f64))
}

fn decode_span_eval(val: &EvalVal) -> Option<SourceSpan> {
    let packed = val.as_qty()?.value.round() as u64;
    let line = (packed >> 20) as usize;
    let col = (packed & 0xFFFFF) as usize;
    if line > 0 {
        Some(SourceSpan::new(line, col.max(1)))
    } else {
        None
    }
}

/// Retrieve the exact source span recorded for field `key` (or fallback `_span` on the enclosing block).
pub fn field_span(fields: &HashMap<String, EvalVal>, key: &str) -> Option<SourceSpan> {
    fields
        .get(&format!("_span_{key}"))
        .and_then(decode_span_eval)
        .or_else(|| block_span(fields))
}

/// Retrieve the source span of the first recorded field or `_span` on a block map.
pub fn block_span(fields: &HashMap<String, EvalVal>) -> Option<SourceSpan> {
    if let Some(sp) = fields.get("_span").and_then(decode_span_eval) {
        return Some(sp);
    }
    let mut best: Option<SourceSpan> = None;
    for (k, v) in fields {
        if k.starts_with("_span_") {
            if let Some(sp) = decode_span_eval(v) {
                if best.is_none_or(|b| (sp.line, sp.column) < (b.line, b.column)) {
                    best = Some(sp);
                }
            }
        }
    }
    best
}

fn validate_contour_item_keys(
    contour_name: &str,
    kind: &str,
    fields: &HashMap<String, EvalVal>,
    span: SourceSpan,
    report: &mut ValidationReport,
) {
    let allowed: &[&str] = match kind {
        "circle" => &["center", "dia", "rad", "through", "p1", "p2", "p3"],
        "rect" => &[
            "center", "size", "from", "to", "corner", "origin",
            "p1", "p2", "p3", "width", "corner_rad", "chamfer", "corner_chamfer", "angle",
        ],
        "slot" => &["from", "to", "center", "length", "width", "angle"],
        "polygon" | "polyline" => &[
            "points", "vertices", "bulges", "sides", "center", "angle",
            "across_flats", "dia", "rad", "corner_rad", "corner_chamfer",
        ],
        _ => return,
    };
    let mut keys: Vec<&String> = fields.keys().filter(|k| !k.starts_with('_')).collect();
    keys.sort();
    for k in keys {
        if !allowed.contains(&k.as_str()) {
            let hint = match (kind, k.as_str()) {
                ("rect", "height" | "w" | "h" | "len" | "length") => {
                    "Use `size: (width, height)` on `rect` (e.g. `rect center: (0mm, 0mm), size: (80mm, 50mm)`).".into()
                }
                ("circle", "radius" | "r") => {
                    "Use `rad: 15mm` or `dia: 30mm` on `circle` (e.g. `circle center: (0mm, 0mm), dia: 30mm`).".into()
                }
                ("circle", "diameter" | "d") => {
                    "Use `dia: 30mm` on `circle` (e.g. `circle center: (0mm, 0mm), dia: 30mm`).".into()
                }
                (_, "x" | "y") => {
                    format!("Use `center: (x, y)` on `{kind}` instead of separate `x`/`y` fields.")
                }
                _ => format!("Allowed `{kind}` fields: {}.", allowed.join(", ")),
            };
            report.add_error(
                "CNC-U00",
                "unknown_contour_parameter",
                format!("Unknown parameter '{k}' on contour '{contour_name}' {kind}."),
                Some(field_span(fields, k).unwrap_or(span)),
                None,
                None,
                Some(&hint),
            );
        }
    }
    if kind == "rect" && fields.contains_key("width") && !(fields.contains_key("p1") && fields.contains_key("p2")) {
        report.add_error(
            "CNC-U00",
            "invalid_rect_width_without_p1_p2",
            format!("Contour '{contour_name}' `rect` only accepts `width` with 2-point `p1`/`p2` angled rectangles."),
            Some(field_span(fields, "width").unwrap_or(span)),
            None,
            None,
            Some("For an axis-aligned or rotated rectangle, write `rect center: (0mm, 0mm), size: (80mm, 50mm)`.") ,
        );
    }
}

fn normalize_contour_item(
    contour_name: &str,
    kind: &str,
    mut fields: HashMap<String, EvalVal>,
    span: SourceSpan,
    report: &mut ValidationReport,
) -> EvaluatedContourItem {
    validate_contour_item_keys(contour_name, kind, &fields, span, report);
    check_contour_item_units(contour_name, kind, &fields, span, report);
    match kind {
        "circle" => {
            if let (Some((x1, y1)), Some((x2, y2)), Some((x3, y3))) = (
                eval_xy_opt(fields.get("p1")),
                eval_xy_opt(fields.get("p2")),
                eval_xy_opt(fields.get("p3")),
            ) {
                let d = 2.0 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2));
                if d.abs() < 1e-6 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_circle",
                        format!("Contour '{contour_name}' 3-point circle points p1/p2/p3 are collinear or coincident."),
                        Some(span),
                        None,
                        None,
                        Some("Provide three non-collinear points to define a circumcircle."),
                    );
                } else {
                    let a2 = x1 * x1 + y1 * y1;
                    let b2 = x2 * x2 + y2 * y2;
                    let c2 = x3 * x3 + y3 * y3;
                    let ux = (a2 * (y2 - y3) + b2 * (y3 - y1) + c2 * (y1 - y2)) / d;
                    let uy = (a2 * (x3 - x2) + b2 * (x1 - x3) + c2 * (x2 - x1)) / d;
                    let dia = 2.0 * (x1 - ux).hypot(y1 - uy);
                    fields.insert("center".into(), pt_eval(ux, uy));
                    fields.insert("dia".into(), EvalVal::Qty(Quantity::mm((dia * 10000.0).round() / 10000.0)));
                }
            } else if let (Some((x1, y1)), Some((x2, y2))) =
                (eval_xy_opt(fields.get("p1")), eval_xy_opt(fields.get("p2")))
            {
                let dia = (x2 - x1).hypot(y2 - y1);
                if dia < 1e-6 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_circle",
                        format!("Contour '{contour_name}' 2-point circle endpoints p1 and p2 are coincident."),
                        Some(span),
                        None,
                        None,
                        Some("Specify two distinct opposite diameter points p1 and p2."),
                    );
                } else {
                    fields.insert("center".into(), pt_eval(0.5 * (x1 + x2), 0.5 * (y1 + y2)));
                    fields.insert("dia".into(), EvalVal::Qty(Quantity::mm((dia * 10000.0).round() / 10000.0)));
                }
            } else if let (Some((cx, cy)), Some((px, py))) =
                (eval_xy_opt(fields.get("center")), eval_xy_opt(fields.get("through")))
            {
                let r = (px - cx).hypot(py - cy);
                if r < 1e-6 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_circle",
                        format!("Contour '{contour_name}' circle 'through' point coincides with 'center'."),
                        Some(span),
                        None,
                        None,
                        Some("Provide a perimeter point distinct from center."),
                    );
                } else {
                    fields.insert("dia".into(), EvalVal::Qty(Quantity::mm((2.0 * r * 10000.0).round() / 10000.0)));
                }
            } else if fields.get("dia").is_none() {
                if let Some(rad) = eval_num_opt(fields.get("rad")) {
                    if rad <= 1e-6 {
                        report.add_error(
                            "CNC-G01",
                            "degenerate_circle",
                            format!("Contour '{contour_name}' circle radius must be positive (got {rad:.3}mm)."),
                            Some(span),
                            None,
                            None,
                            None,
                        );
                    } else {
                        fields.insert("dia".into(), EvalVal::Qty(Quantity::mm((2.0 * rad * 10000.0).round() / 10000.0)));
                    }
                }
            } else if let Some(dia) = eval_num_opt(fields.get("dia")) {
                if dia <= 1e-6 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_circle",
                        format!("Contour '{contour_name}' circle diameter must be positive (got {dia:.3}mm)."),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                }
            }
            if !fields.contains_key("dia") && !fields.contains_key("rad") {
                report.add_error(
                    "CNC-G01",
                    "missing_circle_dimension",
                    format!("Contour '{contour_name}' circle is missing a diameter or radius."),
                    Some(span),
                    None,
                    None,
                    Some("Specify `dia: 20mm` (or `rad: 10mm`, `through: (x, y)`, or `p1`/`p2`)."),
                );
            }
            EvaluatedContourItem {
                kind: "circle".into(),
                fields,
            }
        }
        "rect" => {
            let cr = eval_num_opt(fields.get("corner_rad")).unwrap_or(0.0);
            // 3-point or p1/p2 + width angled rectangle
            if let (Some((x1, y1)), Some((x2, y2))) =
                (eval_xy_opt(fields.get("p1")), eval_xy_opt(fields.get("p2")))
            {
                let has_p3 = eval_xy_opt(fields.get("p3"));
                let has_width = eval_num_opt(fields.get("width"));
                if has_p3.is_some() || has_width.is_some() {
                    let e1 = (x2 - x1, y2 - y1);
                    let len1 = e1.0.hypot(e1.1);
                    if len1 < 1e-6 {
                        report.add_error(
                            "CNC-G01",
                            "degenerate_rect",
                            format!("Contour '{contour_name}' rectangle points p1 and p2 are coincident."),
                            Some(span),
                            None,
                            None,
                            None,
                        );
                        return EvaluatedContourItem { kind: "rect".into(), fields };
                    }
                    let ux = e1.0 / len1;
                    let uy = e1.1 / len1;
                    let vx = -uy;
                    let vy = ux;
                    let h_signed = if let Some(w) = has_width {
                        w
                    } else {
                        let (x3, y3) = has_p3.unwrap();
                        (x3 - x2) * vx + (y3 - y2) * vy
                    };
                    if h_signed.abs() < 1e-6 {
                        report.add_error(
                            "CNC-G01",
                            "degenerate_rect",
                            format!("Contour '{contour_name}' 3-point rectangle has zero area (collinear p1/p2/p3 or zero width)."),
                            Some(span),
                            None,
                            None,
                            None,
                        );
                        return EvaluatedContourItem { kind: "rect".into(), fields };
                    }
                    let cx = x1 + 0.5 * len1 * ux + 0.5 * h_signed * vx;
                    let cy = y1 + 0.5 * len1 * uy + 0.5 * h_signed * vy;
                    let ang = uy.atan2(ux);
                    let pts = rotated_rect_points(cx, cy, len1, h_signed.abs(), cr, ang);
                    let mut out = HashMap::new();
                    out.insert("points".into(), EvalVal::List(pts.into_iter().map(|(x, y)| pt_eval(x, y)).collect()));
                    return EvaluatedContourItem { kind: "polygon".into(), fields: out };
                } else {
                    // 2 opposite corners via p1/p2
                    let w = (x2 - x1).abs();
                    let h = (y2 - y1).abs();
                    if w < 1e-6 || h < 1e-6 {
                        report.add_error(
                            "CNC-G01",
                            "degenerate_rect",
                            format!("Contour '{contour_name}' 2-corner rectangle has zero width or height."),
                            Some(span),
                            None,
                            None,
                            None,
                        );
                    } else {
                        fields.insert("center".into(), pt_eval(0.5 * (x1 + x2), 0.5 * (y1 + y2)));
                        fields.insert("size".into(), pt_eval(w, h));
                    }
                }
            } else if let (Some((x1, y1)), Some((x2, y2))) =
                (eval_xy_opt(fields.get("from")), eval_xy_opt(fields.get("to")))
            {
                let w = (x2 - x1).abs();
                let h = (y2 - y1).abs();
                if w < 1e-6 || h < 1e-6 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_rect",
                        format!("Contour '{contour_name}' from/to rectangle has zero width or height."),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                } else {
                    fields.insert("center".into(), pt_eval(0.5 * (x1 + x2), 0.5 * (y1 + y2)));
                    fields.insert("size".into(), pt_eval(w, h));
                }
            } else if let (Some((x0, y0)), Some((w, h))) = (
                eval_xy_opt(fields.get("corner")).or_else(|| eval_xy_opt(fields.get("origin"))),
                eval_xy_opt(fields.get("size")),
            ) {
                if w <= 1e-6 || h <= 1e-6 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_rect",
                        format!("Contour '{contour_name}' rectangle size must be positive."),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                } else {
                    fields.insert("center".into(), pt_eval(x0 + 0.5 * w, y0 + 0.5 * h));
                    fields.insert("size".into(), pt_eval(w, h));
                }
            } else if let Some((w, h)) = eval_xy_opt(fields.get("size")) {
                if w <= 1e-6 || h <= 1e-6 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_rect",
                        format!("Contour '{contour_name}' rectangle size must be positive."),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                }
            } else {
                report.add_error(
                    "CNC-G01",
                    "missing_rect_dimension",
                    format!("Contour '{contour_name}' rectangle requires `size: (w, h)` (or `from`/`to` or `p1`/`p2`)."),
                    Some(span),
                    None,
                    None,
                    Some("Write `rect center: (0mm, 0mm), size: (80mm, 50mm)` or `rect from: (-40mm, -25mm), to: (40mm, 25mm)`."),
                );
            }

            let angle_deg = eval_num_opt(fields.get("angle")).unwrap_or(0.0);
            if angle_deg.abs() >= 1e-6 {
                if let (Some((cx, cy)), Some((w, h))) =
                    (eval_xy_opt(fields.get("center")), eval_xy_opt(fields.get("size")))
                {
                    if w > 1e-6 && h > 1e-6 {
                        let pts = rotated_rect_points(cx, cy, w, h, cr, angle_deg.to_radians());
                        let mut out = HashMap::new();
                        out.insert("points".into(), EvalVal::List(pts.into_iter().map(|(x, y)| pt_eval(x, y)).collect()));
                        return EvaluatedContourItem { kind: "polygon".into(), fields: out };
                    }
                }
            }
            EvaluatedContourItem {
                kind: "rect".into(),
                fields,
            }
        }
        "slot" => {
            let width = eval_num_opt(fields.get("width")).unwrap_or(0.0);
            if width <= 1e-6 {
                report.add_error(
                    "CNC-G01",
                    "degenerate_slot",
                    format!("Contour '{contour_name}' slot width must be positive."),
                    Some(span),
                    None,
                    None,
                    None,
                );
                return EvaluatedContourItem { kind: "slot".into(), fields };
            }
            let (p1, p2) = if let (Some(a), Some(b)) =
                (eval_xy_opt(fields.get("from")), eval_xy_opt(fields.get("to")))
            {
                (a, b)
            } else if let (Some((cx, cy)), Some(len)) =
                (eval_xy_opt(fields.get("center")), eval_num_opt(fields.get("length")))
            {
                if len < width - 1e-6 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_slot",
                        format!("Contour '{contour_name}' slot length ({len:.2}mm) must be >= width ({width:.2}mm)."),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                }
                let ang = eval_num_opt(fields.get("angle")).unwrap_or(0.0).to_radians();
                let half = ((len - width) * 0.5).max(0.0);
                let dx = half * ang.cos();
                let dy = half * ang.sin();
                ((cx - dx, cy - dy), (cx + dx, cy + dy))
            } else {
                report.add_error(
                    "CNC-G01",
                    "degenerate_slot",
                    format!("Contour '{contour_name}' slot requires either 'from'/'to'/'width' or 'center'/'length'/'width'."),
                    Some(span),
                    None,
                    None,
                    None,
                );
                return EvaluatedContourItem { kind: "slot".into(), fields };
            };
            let pts = obround_slot_points(p1, p2, width);
            fields.insert("from".into(), pt_eval(p1.0, p1.1));
            fields.insert("to".into(), pt_eval(p2.0, p2.1));
            fields.insert("points".into(), EvalVal::List(pts.into_iter().map(|(x, y)| pt_eval(x, y)).collect()));
            EvaluatedContourItem {
                kind: "polygon".into(),
                fields,
            }
        }
        "polygon" => {
            if let Some(EvalVal::List(pts)) = fields.get("points") {
                // D2O v2 supports closed 2-vertex bulged contours (e.g., two 180-deg arcs forming a circle).
                let has_bulge = pts.iter().any(|p| {
                    matches!(p, EvalVal::Tuple(items) if items.len() == 3
                        && items[2].as_qty().is_some_and(|q| q.value.abs() > 1e-9))
                });
                if pts.len() < 2 || (pts.len() == 2 && !has_bulge) {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_polygon",
                        format!("Contour '{contour_name}' polygon requires at least 3 vertices (got {}).", pts.len()),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                }
            } else if let Some(sides_f) = eval_num_opt(fields.get("sides")) {
                let n = sides_f.round() as i64;
                if n < 3 {
                    report.add_error(
                        "CNC-G01",
                        "degenerate_polygon",
                        format!("Contour '{contour_name}' regular polygon requires sides >= 3 (got {n})."),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                } else {
                    let (cx, cy) = eval_xy_opt(fields.get("center")).unwrap_or((0.0, 0.0));
                    let angle_deg = eval_num_opt(fields.get("angle")).unwrap_or(0.0);
                    let pi = std::f64::consts::PI;
                    let (rad, phase) = if let Some(af) = eval_num_opt(fields.get("across_flats")) {
                        (af / (2.0 * (pi / (n as f64)).cos()), pi / (n as f64))
                    } else if let Some(dia) = eval_num_opt(fields.get("dia")) {
                        (dia / 2.0, 0.0)
                    } else if let Some(r) = eval_num_opt(fields.get("rad")) {
                        (r, 0.0)
                    } else {
                        (0.0, 0.0)
                    };
                    if rad <= 1e-6 {
                        report.add_error(
                            "CNC-G01",
                            "degenerate_polygon",
                            format!("Contour '{contour_name}' regular polygon requires positive 'across_flats', 'dia', or 'rad'."),
                            Some(span),
                            None,
                            None,
                            None,
                        );
                    } else {
                        let base = angle_deg.to_radians() + phase;
                        let pts: Vec<EvalVal> = (0..(n as usize))
                            .map(|k| {
                                let a = base + 2.0 * pi * (k as f64) / (n as f64);
                                pt_eval(cx + rad * a.cos(), cy + rad * a.sin())
                            })
                            .collect();
                        fields.insert("points".into(), EvalVal::List(pts));
                    }
                }
            }
            // Apply optional uniform `corner_rad` or `corner_chamfer` across all straight polygon corners.
            let corner_rad = eval_num_opt(fields.get("corner_rad"));
            let corner_chamfer = eval_num_opt(fields.get("corner_chamfer"));
            if corner_rad.is_some() && corner_chamfer.is_some() {
                report.add_error(
                    "CNC-G01",
                    "contour_conflicting_blend",
                    format!("Contour '{contour_name}' polygon cannot specify both 'corner_rad' and 'corner_chamfer'."),
                    Some(span),
                    None,
                    None,
                    Some("Use either 'corner_rad' or 'corner_chamfer' on a polygon."),
                );
            } else if let Some(blend) = match (corner_rad, corner_chamfer) {
                (Some(r), None) if r > 1e-6 => Some(ContourCornerBlend::Fillet(r)),
                (Some(r), None) if r < 0.0 => {
                    report.add_error(
                        "CNC-G01",
                        "invalid_contour_fillet",
                        format!("Contour '{contour_name}' polygon corner_rad must be non-negative (got {r}mm)."),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                    None
                }
                (None, Some(c)) if c > 1e-6 => Some(ContourCornerBlend::Chamfer(c)),
                (None, Some(c)) if c < 0.0 => {
                    report.add_error(
                        "CNC-G01",
                        "invalid_contour_chamfer",
                        format!("Contour '{contour_name}' polygon corner_chamfer must be non-negative (got {c}mm)."),
                        Some(span),
                        None,
                        None,
                        None,
                    );
                    None
                }
                _ => None,
            } {
                if let Some(EvalVal::List(pts)) = fields.get("points") {
                    let mut raw_verts: Vec<(f64, f64, f64, ContourCornerBlend)> = Vec::with_capacity(pts.len());
                    for p in pts {
                        if let EvalVal::Tuple(t) = p {
                            if t.len() >= 2 {
                                if let (Some(x), Some(y)) = (t[0].as_qty(), t[1].as_qty()) {
                                    let b = t.get(2).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(0.0);
                                    raw_verts.push((x.value, y.value, b, blend));
                                }
                            }
                        }
                    }
                    // Only blend corners whose adjacent edges are straight lines.
                    let m = raw_verts.len();
                    for i in 0..m {
                        let prev = (i + m - 1) % m;
                        if raw_verts[prev].2.abs() > 1e-9 || raw_verts[i].2.abs() > 1e-9 {
                            raw_verts[i].3 = ContourCornerBlend::None;
                        }
                    }
                    if let Some(blended) = blend_closed_loop_vertices(contour_name, &raw_verts, span, report) {
                        fields.insert(
                            "points".into(),
                            EvalVal::List(
                                blended
                                    .into_iter()
                                    .map(|(x, y, b)| pt_bulge_eval(x, y, b))
                                    .collect(),
                            ),
                        );
                        fields.remove("corner_rad");
                        fields.remove("corner_chamfer");
                    }
                }
            }
            EvaluatedContourItem {
                kind: "polygon".into(),
                fields,
            }
        }
        _ => EvaluatedContourItem {
            kind: kind.to_string(),
            fields,
        },
    }
}

fn as_xy_mm(v: &EvalVal, span: SourceSpan) -> Result<(f64, f64), EvalErr> {
    if let EvalVal::Tuple(items) = v {
        if items.len() == 2 {
            return Ok((as_length_mm(&items[0], span)?, as_length_mm(&items[1], span)?));
        }
    }
    Err(EvalErr {
        code: "CNC-U01",
        rule: "unit_mismatch",
        msg: "Expected (x mm, y mm) coordinate tuple".into(),
        span,
    })
}

fn kw_int(kw: &HashMap<String, EvalVal>, name: &str, span: SourceSpan) -> Result<i64, EvalErr> {
    kw.get(name)
        .and_then(EvalVal::as_qty)
        .ok_or_else(|| EvalErr {
            code: "CNC-U01",
            rule: "unit_mismatch",
            msg: format!("Missing integer parameter '{name}'"),
            span,
        })?
        .as_int()
        .map_err(|m| EvalErr {
            code: "CNC-U01",
            rule: "unit_mismatch",
            msg: m,
            span,
        })
}

fn kw_len(kw: &HashMap<String, EvalVal>, name: &str, span: SourceSpan) -> Result<f64, EvalErr> {
    let v = kw.get(name).ok_or_else(|| EvalErr {
        code: "CNC-U01",
        rule: "unit_mismatch",
        msg: format!("Missing mm parameter '{name}'"),
        span,
    })?;
    as_length_mm(v, span)
}

/// Expand `mirror: [x] | [y] | [x, y]` (or `x`/`y`/`xy`/`horizontal`/`vertical`/`both`)
/// on any `clamp(...)` or `polygon_clamp(...)` inside `workholding.keep_out` and
/// `workholding.stages[*].keep_out`.
pub(crate) fn expand_workholding_mirrors(wh: &mut HashMap<String, EvalVal>) {
    if let Some(EvalVal::List(items)) = wh.get_mut("keep_out") {
        let expanded = expand_clamp_list_mirrors(items);
        *items = expanded;
    }
    if let Some(EvalVal::List(stages)) = wh.get_mut("stages") {
        for st in stages.iter_mut() {
            if let EvalVal::Call { name, kwargs, .. } = st {
                if name == "stage" {
                    if let Some(EvalVal::List(items)) = kwargs.get_mut("keep_out") {
                        let expanded = expand_clamp_list_mirrors(items);
                        *items = expanded;
                    }
                }
            }
        }
    }
}

fn parse_mirror_axes(val: &EvalVal) -> (bool, bool) {
    let mut mx = false;
    let mut my = false;
    let mut handle_tok = |s: &str| match s.to_ascii_lowercase().as_str() {
        "x" | "mirror_x" | "horizontal" | "h" | "left_right" => mx = true,
        "y" | "mirror_y" | "vertical" | "v" | "front_rear" => my = true,
        "xy" | "yx" | "both" | "all" | "corners" | "4way" => {
            mx = true;
            my = true;
        }
        _ => {}
    };
    match val {
        EvalVal::Str(s) | EvalVal::Ident(s) => handle_tok(s),
        EvalVal::List(items) | EvalVal::Tuple(items) => {
            for it in items {
                if let Some(s) = it.as_str() {
                    handle_tok(s);
                }
            }
        }
        _ => {}
    }
    (mx, my)
}

fn resolve_coord_origin(
    fields: &HashMap<String, EvalVal>,
    span: SourceSpan,
    report: &mut ValidationReport,
) -> (f64, f64) {
    if fields.is_empty() {
        return (0.0, 0.0);
    }
    for k in fields.keys() {
        if k.starts_with('_') {
            continue;
        }
        if !matches!(k.as_str(), "origin" | "size") {
            report.add_error(
                "CNC-U00",
                "unknown_coords_field",
                format!("Unknown field '{k}' in `coords` block. Expected 'origin' or 'size'."),
                Some(field_span(fields, k).unwrap_or(span)),
                None,
                None,
                None,
            );
        }
    }
    match fields.get("origin") {
        None => (0.0, 0.0),
        Some(v @ EvalVal::Tuple(_)) => match as_xy_mm(v, span) {
            Ok((ox, oy)) => (ox, oy),
            Err(e) => {
                report.add_error(e.code, e.rule, e.msg, Some(e.span), None, None, None);
                (0.0, 0.0)
            }
        },
        Some(EvalVal::Ident(s) | EvalVal::Str(s)) => match s.to_ascii_lowercase().as_str() {
            "center" | "centered" | "stock_center" => (0.0, 0.0),
            "bottom_left" | "lower_left" => match fields.get("size").map(|v| as_xy_mm(v, span)) {
                Some(Ok((w, h))) if w > 0.0 && h > 0.0 => (w * 0.5, h * 0.5),
                _ => {
                    report.add_error(
                        "CNC-U01",
                        "invalid_coords_origin",
                        "`coords { origin: bottom_left }` requires positive `size: (part_x, part_y)` (or use `origin: (cx, cy)` directly).",
                        Some(span),
                        None,
                        None,
                        Some("Add `size: (part_x, part_y)` inside `coords { ... }`, or write `origin: (part_x / 2, part_y / 2)`."),
                    );
                    (0.0, 0.0)
                }
            },
            other => {
                report.add_error(
                    "CNC-U00",
                    "invalid_coords_origin",
                    format!(
                        "Unknown `coords.origin` value '{other}'. Expected `(cx, cy)`, `bottom_left`, or `center`."
                    ),
                    Some(span),
                    None,
                    None,
                    None,
                );
                (0.0, 0.0)
            }
        },
        Some(_) => {
            report.add_error(
                "CNC-U01",
                "invalid_coords_origin",
                "`coords.origin` must be a `(x mm, y mm)` tuple or `bottom_left` / `center`.",
                Some(span),
                None,
                None,
                None,
            );
            (0.0, 0.0)
        }
    }
}

fn is_centered_coords_mode(
    mode: Option<&str>,
    span: SourceSpan,
    report: &mut ValidationReport,
) -> bool {
    let Some(m) = mode else {
        return false;
    };
    match m.to_ascii_lowercase().as_str() {
        "centered" | "center" | "stock_center" => true,
        "drawing" | "part" | "origin" => false,
        other => {
            report.add_error(
                "CNC-U00",
                "invalid_coords_mode",
                format!("Unknown `coords:` mode '{other}'. Expected `centered` or `drawing`."),
                Some(span),
                None,
                None,
                None,
            );
            false
        }
    }
}

fn shift_xy_tuple(val: &mut EvalVal, ox: f64, oy: f64) {
    if let EvalVal::Tuple(items) = val {
        if items.len() >= 2 {
            if let (Some(mut qx), Some(mut qy)) = (items[0].as_qty(), items[1].as_qty()) {
                if qx.dimension == Dimension::Length && qy.dimension == Dimension::Length {
                    qx.value -= ox;
                    qy.value -= oy;
                    items[0] = EvalVal::Qty(qx);
                    items[1] = EvalVal::Qty(qy);
                }
            }
        }
    }
}

fn shift_contour_item_fields(fields: &mut HashMap<String, EvalVal>, ox: f64, oy: f64) {
    for key in [
        "center", "p1", "p2", "p3", "through", "from", "to", "corner", "origin", "point",
    ] {
        if let Some(v) = fields.get_mut(key) {
            shift_xy_tuple(v, ox, oy);
        }
    }
    for list_key in ["points", "vertices"] {
        if let Some(EvalVal::List(pts)) = fields.get_mut(list_key) {
            for pt in pts.iter_mut() {
                shift_xy_tuple(pt, ox, oy);
            }
        }
    }
}

fn expand_points_mirrors(pts: &[(f64, f64)], mx: bool, my: bool) -> Vec<(f64, f64)> {
    let x_signs: &[f64] = if mx { &[1.0, -1.0] } else { &[1.0] };
    let y_signs: &[f64] = if my { &[1.0, -1.0] } else { &[1.0] };
    let mut out = Vec::with_capacity(pts.len() * x_signs.len() * y_signs.len());
    let mut seen: Vec<(i64, i64)> = Vec::new();
    for &(x, y) in pts {
        for &sx in x_signs {
            for &sy in y_signs {
                let nx = if (x * sx).abs() < 1e-9 { 0.0 } else { x * sx };
                let ny = if (y * sy).abs() < 1e-9 { 0.0 } else { y * sy };
                let key = ((nx * 10000.0).round() as i64, (ny * 10000.0).round() as i64);
                if seen.contains(&key) {
                    continue;
                }
                seen.push(key);
                out.push((nx, ny));
            }
        }
    }
    out
}

fn build_contour_mirror_variants(
    cont: &EvaluatedContour,
    mx: bool,
    my: bool,
) -> Vec<Transform2D> {
    let x_signs: &[f64] = if mx { &[1.0, -1.0] } else { &[1.0] };
    let y_signs: &[f64] = if my { &[1.0, -1.0] } else { &[1.0] };
    let base_poly = crate::geom2d::contour_to_polygon(cont);
    let mut out = Vec::new();
    let mut seen_sigs: Vec<Vec<(i64, i64)>> = Vec::new();
    for &sx in x_signs {
        for &sy in y_signs {
            let label = match (sx < 0.0, sy < 0.0) {
                (false, false) => "orig".to_string(),
                (true, false) => "mirror_x".to_string(),
                (false, true) => "mirror_y".to_string(),
                (true, true) => "mirror_xy".to_string(),
            };
            let xf = Transform2D {
                a: sx,
                d: sy,
                label,
                ..Default::default()
            };
            if let Some(ref poly) = base_poly {
                let mut sig: Vec<(i64, i64)> = poly
                    .iter()
                    .map(|&(x, y)| {
                        let (tx, ty) = xf.apply_xy(x, y);
                        ((tx * 100.0).round() as i64, (ty * 100.0).round() as i64)
                    })
                    .collect();
                sig.sort_unstable();
                sig.dedup();
                if seen_sigs.contains(&sig) {
                    continue;
                }
                seen_sigs.push(sig);
            }
            out.push(xf);
        }
    }
    out
}

pub(crate) fn expand_clamp_list_mirrors(items: &[EvalVal]) -> Vec<EvalVal> {
    let mut out = Vec::with_capacity(items.len());
    for (idx, it) in items.iter().enumerate() {
        let EvalVal::Call { name, args, kwargs } = it else {
            out.push(it.clone());
            continue;
        };
        if name != "clamp" && name != "polygon_clamp" {
            out.push(it.clone());
            continue;
        }
        let Some(mirror_val) = kwargs.get("mirror") else {
            out.push(it.clone());
            continue;
        };
        let (mx, my) = parse_mirror_axes(mirror_val);
        if !mx && !my {
            let mut kw = kwargs.clone();
            kw.remove("mirror");
            out.push(EvalVal::Call {
                name: name.clone(),
                args: args.clone(),
                kwargs: kw,
            });
            continue;
        }

        let base_name = kwargs
            .get("name")
            .and_then(EvalVal::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| format!("clamp_{}", idx + 1));

        let x_signs: &[f64] = if mx { &[1.0, -1.0] } else { &[1.0] };
        let y_signs: &[f64] = if my { &[1.0, -1.0] } else { &[1.0] };

        // Detect edge-relative clamps (`edge: "+y", at: ...`) so mirroring flips the edge
        // cleanly (`+y` <-> `-y`, `+x` <-> `-x`) while preserving exact inward `bite` & outward `overhang`.
        let edge_spec = kwargs
            .get("edge")
            .and_then(EvalVal::as_str)
            .and_then(crate::workholding_stages::ClampEdge::parse);
        if let Some(edge) = edge_spec {
            let at_qty = kwargs
                .get("at")
                .and_then(EvalVal::as_qty)
                .unwrap_or(Quantity::new(0.0, Dimension::Length));
            let mut seen_edges: Vec<(crate::workholding_stages::ClampEdge, i64)> = Vec::new();
            for &sx in x_signs {
                for &sy in y_signs {
                    let (new_edge, new_at, eff_x, eff_y) = if edge.is_x_edge() {
                        let ne = if sx < 0.0 { edge.flip_x() } else { edge };
                        let na = at_qty.value * sy;
                        let ex = if ne == crate::workholding_stages::ClampEdge::PosX { 1.0 } else { -1.0 };
                        (ne, na, ex, na)
                    } else {
                        let ne = if sy < 0.0 { edge.flip_y() } else { edge };
                        let na = at_qty.value * sx;
                        let ey = if ne == crate::workholding_stages::ClampEdge::PosY { 1.0 } else { -1.0 };
                        (ne, na, na, ey)
                    };
                    let key = (new_edge, (new_at * 1000.0).round() as i64);
                    if seen_edges.contains(&key) {
                        continue;
                    }
                    seen_edges.push(key);

                    let mut kw = kwargs.clone();
                    kw.remove("mirror");
                    let mut suffix = String::new();
                    if mx && eff_x.abs() > 1e-6 {
                        suffix.push_str(if eff_x >= 0.0 { "_px" } else { "_mx" });
                    }
                    if my && eff_y.abs() > 1e-6 {
                        suffix.push_str(if eff_y >= 0.0 { "_py" } else { "_my" });
                    }
                    let final_name = if suffix.is_empty() {
                        base_name.clone()
                    } else {
                        format!("{base_name}{suffix}")
                    };
                    kw.insert("name".into(), EvalVal::Str(final_name));
                    kw.insert("edge".into(), EvalVal::Str(new_edge.canonical_str().into()));
                    let mut nat_q = at_qty;
                    nat_q.value = new_at;
                    kw.insert("at".into(), EvalVal::Qty(nat_q));

                    out.push(EvalVal::Call {
                        name: name.clone(),
                        args: args.clone(),
                        kwargs: kw,
                    });
                }
            }
            continue;
        }

        // Detect on-axis centers so mirroring does not create duplicate overlapping clamps
        let center_xy = match kwargs.get("center") {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => {
                match (t[0].as_qty(), t[1].as_qty()) {
                    (Some(x), Some(y)) => Some((x, y)),
                    _ => None,
                }
            }
            _ => None,
        };

        let mut seen_centers: Vec<(i64, i64)> = Vec::new();
        for &sx in x_signs {
            for &sy in y_signs {
                if let Some((qx, qy)) = center_xy {
                    let nx = qx.value * sx;
                    let ny = qy.value * sy;
                    let key = ((nx * 1000.0).round() as i64, (ny * 1000.0).round() as i64);
                    if seen_centers.contains(&key) {
                        continue;
                    }
                    seen_centers.push(key);
                }

                let mut kw = kwargs.clone();
                kw.remove("mirror");

                let mut suffix = String::new();
                if mx {
                    let eff_x = center_xy.map_or(sx, |(qx, _)| qx.value * sx);
                    if eff_x.abs() > 1e-6 {
                        suffix.push_str(if eff_x >= 0.0 { "_px" } else { "_mx" });
                    }
                }
                if my {
                    let eff_y = center_xy.map_or(sy, |(_, qy)| qy.value * sy);
                    if eff_y.abs() > 1e-6 {
                        suffix.push_str(if eff_y >= 0.0 { "_py" } else { "_my" });
                    }
                }
                let final_name = if suffix.is_empty() {
                    base_name.clone()
                } else {
                    format!("{base_name}{suffix}")
                };
                kw.insert("name".into(), EvalVal::Str(final_name));

                if let Some((qx, qy)) = center_xy {
                    let mut nqx = qx;
                    nqx.value *= sx;
                    let mut nqy = qy;
                    nqy.value *= sy;
                    kw.insert("center".into(), EvalVal::Tuple(vec![EvalVal::Qty(nqx), EvalVal::Qty(nqy)]));
                }

                // Also mirror polygon vertices if polygon_clamp
                for pkey in ["polygon", "points"] {
                    if let Some(EvalVal::List(pts)) = kwargs.get(pkey) {
                        let mut mpts: Vec<EvalVal> = pts
                            .iter()
                            .map(|pt| {
                                if let EvalVal::Tuple(t) = pt {
                                    if t.len() >= 2 {
                                        let mut nt = t.clone();
                                        if let Some(mut qx) = t[0].as_qty() {
                                            qx.value *= sx;
                                            nt[0] = EvalVal::Qty(qx);
                                        }
                                        if let Some(mut qy) = t[1].as_qty() {
                                            qy.value *= sy;
                                            nt[1] = EvalVal::Qty(qy);
                                        }
                                        return EvalVal::Tuple(nt);
                                    }
                                }
                                pt.clone()
                            })
                            .collect();
                        if sx * sy < 0.0 {
                            mpts.reverse();
                        }
                        kw.insert(pkey.into(), EvalVal::List(mpts));
                    }
                }

                out.push(EvalVal::Call {
                    name: name.clone(),
                    args: args.clone(),
                    kwargs: kw,
                });
            }
        }
    }
    out
}

/// Returns `(is_supported, canonical_target_key, accepts_boundaries_key)` for multi-contour ops.
fn multi_contour_op_spec(kind: &str) -> Option<(&'static str, bool)> {
    match kind {
        "pocket" | "rest_pocket" | "level_rough" | "face_mill" | "surface_finish" => {
            Some(("boundary", true))
        }
        "profile_outside" | "profile_inside" | "edge_break" | "engrave" => {
            Some(("contour", false))
        }
        _ => None,
    }
}

fn eval_val_short_desc(v: &EvalVal) -> String {
    match v {
        EvalVal::Qty(q) => format!("{:.3}", q.value),
        EvalVal::Str(s) => format!("\"{s}\""),
        EvalVal::Ident(s) => s.clone(),
        EvalVal::Bool(b) => b.to_string(),
        EvalVal::Tuple(_) => "<tuple>".into(),
        EvalVal::List(_) => "<list>".into(),
        EvalVal::Range(_, _) => "<range>".into(),
        EvalVal::LinePath { .. } => "<line_path>".into(),
        EvalVal::Call { name, .. } => format!("{name}(...)"),
    }
}

/// Compute the world-space 2D centroid `(cx, cy)` of an evaluated contour under `tf`.
pub(crate) fn contour_world_centroid(
    cont: &EvaluatedContour,
    tf: &Transform2D,
) -> Option<(f64, f64)> {
    if let Some(poly) = crate::geom2d::contour_to_polygon(cont) {
        if !poly.is_empty() {
            let mut min_x = f64::INFINITY;
            let mut max_x = f64::NEG_INFINITY;
            let mut min_y = f64::INFINITY;
            let mut max_y = f64::NEG_INFINITY;
            for &(vx, vy) in &poly {
                let (wx, wy) = tf.apply_xy(vx, vy);
                min_x = min_x.min(wx);
                max_x = max_x.max(wx);
                min_y = min_y.min(wy);
                max_y = max_y.max(wy);
            }
            if min_x.is_finite() && min_y.is_finite() {
                return Some((0.5 * (min_x + max_x), 0.5 * (min_y + max_y)));
            }
        }
    }
    // Fallback for open/raw contour items (e.g. start/line/arc or circle/rect with explicit center)
    let mut sum_x = 0.0;
    let mut sum_y = 0.0;
    let mut count = 0usize;
    for it in &cont.items {
        for key in ["center", "at", "from", "to"] {
            if let Some(EvalVal::Tuple(t)) = it.fields.get(key) {
                if t.len() >= 2 {
                    if let (Some(qx), Some(qy)) = (t[0].as_qty(), t[1].as_qty()) {
                        let (wx, wy) = tf.apply_xy(qx.value, qy.value);
                        sum_x += wx;
                        sum_y += wy;
                        count += 1;
                    }
                }
            }
        }
    }
    if count > 0 {
        Some((sum_x / (count as f64), sum_y / (count as f64)))
    } else {
        None
    }
}

/// Nearest-neighbor shortest-travel ordering over contour names given their world-space centroids.
/// When `anchor` is `Some((ax, ay))`, starts at the contour closest to `anchor`; otherwise starts
/// at index 0 (the first written contour). Ties break deterministically by original written index.
fn sequence_contours_nearest_neighbor(
    names: &[String],
    centroids: &[Option<(f64, f64)>],
    anchor: Option<(f64, f64)>,
) -> Vec<String> {
    if names.len() <= 1 || centroids.iter().any(Option::is_none) {
        return names.to_vec();
    }
    let pts: Vec<(f64, f64)> = centroids.iter().map(|c| c.unwrap()).collect();
    let n = names.len();
    let mut used = vec![false; n];
    let mut order: Vec<usize> = Vec::with_capacity(n);

    let first_idx = if let Some((ax, ay)) = anchor {
        (0..n)
            .min_by(|&i, &j| {
                let di = (pts[i].0 - ax).powi(2) + (pts[i].1 - ay).powi(2);
                let dj = (pts[j].0 - ax).powi(2) + (pts[j].1 - ay).powi(2);
                di.total_cmp(&dj).then_with(|| i.cmp(&j))
            })
            .unwrap_or(0)
    } else {
        0
    };
    used[first_idx] = true;
    order.push(first_idx);

    while order.len() < n {
        let cur = pts[*order.last().unwrap()];
        let next_idx = (0..n)
            .filter(|&i| !used[i])
            .min_by(|&i, &j| {
                let di = (pts[i].0 - cur.0).powi(2) + (pts[i].1 - cur.1).powi(2);
                let dj = (pts[j].0 - cur.0).powi(2) + (pts[j].1 - cur.1).powi(2);
                di.total_cmp(&dj).then_with(|| i.cmp(&j))
            })
            .unwrap();
        used[next_idx] = true;
        order.push(next_idx);
    }

    order.into_iter().map(|i| names[i].clone()).collect()
}

impl Expander {
    fn eval_op_anchor_xy(&self, at_val: &EvalVal, tf: &Transform2D) -> Option<(f64, f64)> {
        match at_val {
            EvalVal::Tuple(t) if t.len() >= 2 => {
                let qx = t[0].as_qty()?;
                let qy = t[1].as_qty()?;
                Some(tf.apply_xy(qx.value, qy.value))
            }
            EvalVal::Ident(name) | EvalVal::Str(name) => {
                let pts = self.points.get(name)?;
                let last = pts.last()?;
                Some(tf.apply_xy(last.0, last.1))
            }
            EvalVal::List(items) => items.last().and_then(|v| self.eval_op_anchor_xy(v, tf)),
            _ => None,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn expand_multi_contour_variants(
        &mut self,
        kind: &str,
        mut ev: HashMap<String, EvalVal>,
        transform: &Transform2D,
        span: SourceSpan,
        setup_title: &str,
        step_title: &str,
        report: &mut ValidationReport,
    ) -> Vec<HashMap<String, EvalVal>> {
        let Some((target_key, accepts_boundaries)) = multi_contour_op_spec(kind) else {
            return vec![ev];
        };

        let has_contour = ev.contains_key("contour");
        let has_contours = ev.contains_key("contours");
        let has_boundary = accepts_boundaries && ev.contains_key("boundary");
        let has_boundaries = accepts_boundaries && ev.contains_key("boundaries");

        // 1. Reject conflicting singular + plural contour/boundary specifications on the same op
        let active_keys: Vec<&'static str> = [
            has_contour.then_some("contour"),
            has_contours.then_some("contours"),
            has_boundary.then_some("boundary"),
            has_boundaries.then_some("boundaries"),
        ]
        .into_iter()
        .flatten()
        .collect();

        if active_keys.len() > 1 {
            report.add_error(
                "CNC-U12",
                "conflicting_contour_fields",
                format!(
                    "Operation '{}' specifies conflicting contour/boundary fields ({}). Use only one.",
                    kind,
                    active_keys.join(" and ")
                ),
                Some(span),
                Some(setup_title),
                Some(step_title),
                Some("Specify either a single contour or one list field (e.g. `contour: [a, b]` or `contours: [a, b]`)."),
            );
            return Vec::new();
        }

        // Determine if this op uses a list or plural alias
        let source_key: Option<&'static str> = if has_contours {
            Some("contours")
        } else if has_boundaries {
            Some("boundaries")
        } else if matches!(ev.get("contour"), Some(EvalVal::List(_))) {
            Some("contour")
        } else if accepts_boundaries && matches!(ev.get("boundary"), Some(EvalVal::List(_))) {
            Some("boundary")
        } else {
            None
        };

        let Some(src_key) = source_key else {
            // Normalize singular `contour: foo` -> `boundary: foo` on ops whose canonical target is `boundary`
            // (e.g. `pocket`, `rest_pocket`, `level_rough`, `surface_finish`, `face_mill`).
            if accepts_boundaries && has_contour && !has_boundary {
                if let Some(cval) = ev.remove("contour") {
                    ev.insert("boundary".into(), cval);
                }
            }
            return vec![ev];
        };

        let raw_val = ev.remove(src_key).unwrap();
        let raw_items: Vec<EvalVal> = match raw_val {
            EvalVal::List(items) => items,
            EvalVal::Ident(s) => vec![EvalVal::Ident(s)],
            EvalVal::Str(s) => vec![EvalVal::Str(s)],
            other => {
                report.add_error(
                    "CNC-U12",
                    "invalid_contour_list",
                    format!(
                        "Operation '{}' field '{}' must be a list of contour names, got '{}'.",
                        kind,
                        src_key,
                        eval_val_short_desc(&other)
                    ),
                    Some(span),
                    Some(setup_title),
                    Some(step_title),
                    Some("Pass a non-empty list of declared contour identifiers, e.g. `[boss_a, boss_b]`."),
                );
                return Vec::new();
            }
        };

        // 2. Reject empty lists (NEVER silently drop ops!)
        if raw_items.is_empty() {
            report.add_error(
                "CNC-U12",
                "empty_contour_list",
                format!(
                    "Operation '{}' field '{}' cannot be an empty list.",
                    kind, src_key
                ),
                Some(span),
                Some(setup_title),
                Some(step_title),
                Some("Provide at least one declared contour name in the list, e.g. `[contour_a, contour_b]`."),
            );
            return Vec::new();
        }

        // 3. Validate each element is an identifier/string & deduplicate with warning
        let mut names: Vec<String> = Vec::with_capacity(raw_items.len());
        let mut seen: std::collections::HashSet<String> = std::collections::HashSet::new();
        let mut had_invalid_item = false;
        for item in raw_items {
            match item.as_str() {
                Some(s) if !s.trim().is_empty() => {
                    let s_owned = s.to_string();
                    if !seen.insert(s_owned.clone()) {
                        report.add_warning(
                            "CNC-U12",
                            "duplicate_contour_in_list",
                            format!(
                                "Operation '{}' lists duplicate contour '{}' in '{}'; deduplicating so it is not machined twice.",
                                kind, s_owned, src_key
                            ),
                            Some(span),
                            Some(setup_title),
                            Some(step_title),
                            Some("Remove the duplicate contour name from the list."),
                        );
                    } else {
                        names.push(s_owned);
                    }
                }
                _ => {
                    had_invalid_item = true;
                    report.add_error(
                        "CNC-U12",
                        "invalid_contour_list_entry",
                        format!(
                            "Operation '{}' field '{}' contains invalid entry '{}' — expected a declared contour name.",
                            kind,
                            src_key,
                            eval_val_short_desc(&item)
                        ),
                        Some(span),
                        Some(setup_title),
                        Some(step_title),
                        Some("Every entry in a multi-contour list must be a contour identifier (e.g. `[boss_a, boss_b]`)."),
                    );
                }
            }
        }

        if names.is_empty() {
            if !had_invalid_item {
                report.add_error(
                    "CNC-U12",
                    "empty_contour_list",
                    format!(
                        "Operation '{}' field '{}' resolved to zero contours.",
                        kind, src_key
                    ),
                    Some(span),
                    Some(setup_title),
                    Some(step_title),
                    None,
                );
            }
            return Vec::new();
        }

        // 4. Shortest-travel nearest-neighbor sequencing for >= 2 contours unless strict order is active
        let op_order = ev.get("order").and_then(EvalVal::as_str);
        let is_strict = self.prog_tool_order.as_deref() == Some("strict")
            || self.cur_setup_tool_order.as_deref() == Some("strict")
            || self.cur_step_order.as_deref() == Some("strict")
            || op_order.is_some_and(|s| s.eq_ignore_ascii_case("strict"));

        let sequenced = if !is_strict && names.len() >= 2 {
            let centroids: Vec<Option<(f64, f64)>> = names
                .iter()
                .map(|n| {
                    self.contours
                        .get(n)
                        .and_then(|c| contour_world_centroid(c, transform))
                })
                .collect();
            sequence_contours_nearest_neighbor(&names, &centroids, self.last_op_centroid)
        } else {
            names
        };

        // 5. Stamp internal multi-contour metadata so downstream planner, validator, compiler, and process_health
        //    know all expanded ops originated from one multi-contour list.
        self.mc_group_counter += 1;
        let group_id = format!("mc_{}", self.mc_group_counter);
        let siblings_val = EvalVal::List(
            sequenced
                .iter()
                .map(|n| EvalVal::Str(n.clone()))
                .collect(),
        );
        let count_val = EvalVal::Qty(Quantity::count(sequenced.len() as f64));

        // Note: on boundary ops where user wrote `contour: [p1, p2]`, map cleanly to `boundary`
        // (canonical key for boundary ops) while preserving `contour` on contour ops.
        let mut variants = Vec::with_capacity(sequenced.len());
        for (idx, cname) in sequenced.iter().enumerate() {
            let mut sub = ev.clone();
            sub.insert(target_key.into(), EvalVal::Ident(cname.clone()));
            sub.insert("_mc_group_id".into(), EvalVal::Str(group_id.clone()));
            sub.insert("_mc_contour".into(), EvalVal::Str(cname.clone()));
            sub.insert("_mc_siblings".into(), siblings_val.clone());
            sub.insert("_mc_index".into(), EvalVal::Qty(Quantity::count(idx as f64)));
            sub.insert("_mc_count".into(), count_val.clone());
            variants.push(sub);
        }
        variants
    }
}
