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

pub fn expand_program(ast: &ProgramAst, report: &mut ValidationReport) -> ExpandedProgram {
    let mut macros = HashMap::new();
    for m in &ast.macros {
        macros.insert(m.name.clone(), m.clone());
    }
    let mut exp = Expander {
        global_env: HashMap::new(),
        macros,
        op_counter: 0,
    };
    exp.run(ast, report)
}

struct Expander {
    global_env: HashMap<String, EvalVal>,
    macros: HashMap<String, MacroDecl>,
    op_counter: usize,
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

        let machine = self.eval_fields(&ast.machine, &self.global_env, None, None, report);
        let stock = self.eval_fields(&ast.stock, &self.global_env, None, None, report);

        let mut tools = HashMap::new();
        for t in &ast.tools {
            let tf = self.eval_fields(&t.fields, &self.global_env, None, None, report);
            tools.insert(t.name.clone(), tf);
        }

        let mut profiles = HashMap::new();
        for p in &ast.profiles {
            let mut segs = Vec::new();
            for s in &p.segments {
                match self.eval_profile_seg(&p.name, s) {
                    Ok(es) => segs.push(es),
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
            let mut items = Vec::new();
            for it in &c.items {
                let f = self.eval_fields(&it.fields, &self.global_env, None, None, report);
                items.push(normalize_contour_item(&c.name, &it.kind, f, it.span, report));
            }
            contours.insert(
                c.name.clone(),
                EvaluatedContour {
                    name: c.name.clone(),
                    items,
                    span: c.span,
                },
            );
        }

        let mut points = HashMap::new();
        for pd in &ast.points {
            let mut pts = Vec::new();
            for pe in &pd.points {
                match self.eval_expr(pe, &self.global_env).and_then(|v| as_xy_mm(&v, pe.span())) {
                    Ok(xy) => pts.push(xy),
                    Err(e) => report.add_error(e.code, e.rule, e.msg, Some(e.span), None, None, None),
                }
            }
            points.insert(pd.name.clone(), pts);
        }

        let mut setups = Vec::new();
        for (s_idx, sdecl) in ast.setups.iter().enumerate() {
            let wh = self.eval_fields(&sdecl.workholding, &self.global_env, Some(&sdecl.title), None, report);
            let datum = self.eval_fields(&sdecl.datum, &self.global_env, Some(&sdecl.title), None, report);
            let safety = self.eval_fields(&sdecl.safety, &self.global_env, Some(&sdecl.title), None, report);
            let orient = sdecl
                .orientation
                .clone()
                .unwrap_or_else(|| if matches!(ast.flavor.as_str(), "lathe" | "mill_turn") { "Z".into() } else { "+Z".into() });

            let mut steps = Vec::new();
            for (st_idx, st) in sdecl.steps.iter().enumerate() {
                let mut ops = Vec::new();
                let env = self.global_env.clone();
                self.expand_stmts(
                    &st.body,
                    &env,
                    &Transform2D::default(),
                    None,
                    &[],
                    &sdecl.title,
                    &st.title,
                    st_idx + 1,
                    &mut ops,
                    report,
                );
                steps.push(ExpandedStep {
                    index: st_idx + 1,
                    title: st.title.clone(),
                    order: st.order.clone(),
                    ops,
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

        ExpandedProgram {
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
            profiles,
            contours,
            points,
            setups,
        }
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
        let mut out = HashMap::new();
        for (k, expr) in raw {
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
        transform: &Transform2D,
        work_plane: Option<&WorkPlaneSpec>,
        macro_stack: &[String],
        setup_title: &str,
        step_title: &str,
        step_index: usize,
        out_ops: &mut Vec<ExpandedOp>,
        report: &mut ValidationReport,
    ) {
        for stmt in stmts {
            match stmt {
                Stmt::Assert(a) => self.check_assert(a, env, Some(setup_title), Some(step_title), report),
                Stmt::Op { kind, fields, span } => {
                    let ev = self.eval_fields(fields, env, Some(setup_title), Some(step_title), report);
                    self.op_counter += 1;
                    out_ops.push(ExpandedOp {
                        kind: kind.clone(),
                        fields: ev,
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

fn normalize_contour_item(
    contour_name: &str,
    kind: &str,
    mut fields: HashMap<String, EvalVal>,
    span: SourceSpan,
    report: &mut ValidationReport,
) -> EvaluatedContourItem {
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
