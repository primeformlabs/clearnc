//! Programmatic Typed Rust AST Builder for ClearNC v2.
//!
//! Enables external CAM systems (such as D2O's pure-Rust milling & turning planners)
//! to construct valid [`ProgramAst`] trees directly in memory and either:
//! - render canonical human-readable `.cnc` source via [`ProgramBuilder::to_source`], or
//! - validate/simulate/compile directly via [`crate::compile_ast`].

use serde::{Deserialize, Serialize};

use crate::ast::*;
use crate::diagnostics::SourceSpan;
use crate::geom2d::PolyVertex;
use crate::pretty::format_program;
use crate::units::{Dimension, Quantity};

const ZERO_SPAN: SourceSpan = SourceSpan::new(0, 0);

/// Typed expression constructors for building ClearNC AST fields without string concatenation.
pub mod expr {
    use super::*;

    pub fn mm(v: f64) -> Expr {
        Expr::Quantity(Quantity::mm(v), ZERO_SPAN)
    }
    pub fn dia(v: f64) -> Expr {
        Expr::Quantity(Quantity::dia(v), ZERO_SPAN)
    }
    pub fn rad(v: f64) -> Expr {
        Expr::Quantity(Quantity::rad(v), ZERO_SPAN)
    }
    pub fn deg(v: f64) -> Expr {
        Expr::Quantity(Quantity::deg(v), ZERO_SPAN)
    }
    pub fn rpm(v: f64) -> Expr {
        Expr::Quantity(Quantity::new(v, Dimension::SpindleSpeed), ZERO_SPAN)
    }
    pub fn m_min(v: f64) -> Expr {
        Expr::Quantity(Quantity::new(v, Dimension::SurfaceSpeed), ZERO_SPAN)
    }
    pub fn mm_min(v: f64) -> Expr {
        Expr::Quantity(Quantity::new(v, Dimension::FeedPerMin), ZERO_SPAN)
    }
    pub fn mm_rev(v: f64) -> Expr {
        Expr::Quantity(Quantity::new(v, Dimension::FeedPerRev), ZERO_SPAN)
    }
    pub fn mm_tooth(v: f64) -> Expr {
        Expr::Quantity(Quantity::new(v, Dimension::FeedPerTooth), ZERO_SPAN)
    }
    pub fn pct(v: f64) -> Expr {
        Expr::Quantity(Quantity::new(v, Dimension::Percent), ZERO_SPAN)
    }
    pub fn count(v: f64) -> Expr {
        Expr::Quantity(Quantity::count(v), ZERO_SPAN)
    }
    pub fn str(s: impl Into<String>) -> Expr {
        Expr::Str(s.into(), ZERO_SPAN)
    }
    pub fn ident(s: impl Into<String>) -> Expr {
        Expr::Ident(s.into(), ZERO_SPAN)
    }
    pub fn bool(b: bool) -> Expr {
        Expr::Bool(b, ZERO_SPAN)
    }
    pub fn xy(x: f64, y: f64) -> Expr {
        Expr::Tuple(vec![mm(x), mm(y)], ZERO_SPAN)
    }
    pub fn xyz(x: f64, y: f64, z: f64) -> Expr {
        Expr::Tuple(vec![mm(x), mm(y), mm(z)], ZERO_SPAN)
    }
    pub fn dia_z(d: f64, z: f64) -> Expr {
        Expr::Tuple(vec![dia(d), mm(z)], ZERO_SPAN)
    }
    pub fn list(items: Vec<Expr>) -> Expr {
        Expr::List(items, ZERO_SPAN)
    }
    pub fn tuple(items: Vec<Expr>) -> Expr {
        Expr::Tuple(items, ZERO_SPAN)
    }
    pub fn range(start: Expr, end: Expr) -> Expr {
        Expr::Range {
            start: Box::new(start),
            end: Box::new(end),
            span: ZERO_SPAN,
        }
    }
    pub fn call(name: impl Into<String>, args: Vec<Expr>, kwargs: Vec<(String, Expr)>) -> Expr {
        Expr::Call {
            name: name.into(),
            args,
            kwargs,
            span: ZERO_SPAN,
        }
    }
    pub fn line_path(start: (f64, f64), end: (f64, f64)) -> Expr {
        Expr::LinePath {
            start: Box::new(xy(start.0, start.1)),
            end: Box::new(xy(end.0, end.1)),
            span: ZERO_SPAN,
        }
    }
    pub fn helix(dia_mm: f64, ramp_deg: f64) -> Expr {
        call(
            "helix",
            vec![],
            vec![("dia".into(), mm(dia_mm)), ("ramp".into(), deg(ramp_deg))],
        )
    }
    pub fn ramp(angle_deg: f64) -> Expr {
        call("ramp", vec![], vec![("angle".into(), deg(angle_deg))])
    }
    pub fn lead_arc(rad_mm: f64) -> Expr {
        call("arc", vec![], vec![("rad".into(), mm(rad_mm))])
    }
    pub fn clamp_box(name: impl Into<String>, center: (f64, f64), size: (f64, f64), z_top: f64) -> Expr {
        call(
            "clamp",
            vec![],
            vec![
                ("name".into(), str(name)),
                ("center".into(), xy(center.0, center.1)),
                ("size".into(), xy(size.0, size.1)),
                ("z_top".into(), mm(z_top)),
            ],
        )
    }
    pub fn clamp_polygon(name: impl Into<String>, vertices: &[PolyVertex], z_top: f64) -> Expr {
        let pts = vertices
            .iter()
            .map(|v| {
                if v.bulge.abs() > 1e-6 {
                    tuple(vec![mm(v.x), mm(v.y), count(v.bulge)])
                } else {
                    xy(v.x, v.y)
                }
            })
            .collect();
        call(
            "clamp",
            vec![],
            vec![
                ("name".into(), str(name)),
                ("polygon".into(), list(pts)),
                ("z_top".into(), mm(z_top)),
            ],
        )
    }
}

/// Strongly-typed verbatim move for `sampled_surface` / `raw_toolpath` blocks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum RawMove {
    Rapid {
        x: Option<f64>,
        y: Option<f64>,
        z: Option<f64>,
    },
    Linear {
        x: Option<f64>,
        y: Option<f64>,
        z: Option<f64>,
        feed: Option<f64>,
    },
    ArcCw {
        x: f64,
        y: f64,
        z: Option<f64>,
        i: Option<f64>,
        j: Option<f64>,
        r: Option<f64>,
        feed: Option<f64>,
    },
    ArcCcw {
        x: f64,
        y: f64,
        z: Option<f64>,
        i: Option<f64>,
        j: Option<f64>,
        r: Option<f64>,
        feed: Option<f64>,
    },
    Dwell {
        seconds: f64,
    },
}

impl RawMove {
    pub fn to_expr(&self) -> Expr {
        match *self {
            Self::Rapid { x, y, z } => {
                let mut kw = Vec::new();
                if let Some(v) = x { kw.push(("x".into(), expr::mm(v))); }
                if let Some(v) = y { kw.push(("y".into(), expr::mm(v))); }
                if let Some(v) = z { kw.push(("z".into(), expr::mm(v))); }
                expr::call("rapid", vec![], kw)
            }
            Self::Linear { x, y, z, feed } => {
                let mut kw = Vec::new();
                if let Some(v) = x { kw.push(("x".into(), expr::mm(v))); }
                if let Some(v) = y { kw.push(("y".into(), expr::mm(v))); }
                if let Some(v) = z { kw.push(("z".into(), expr::mm(v))); }
                if let Some(f) = feed { kw.push(("feed".into(), expr::mm_min(f))); }
                expr::call("line", vec![], kw)
            }
            Self::ArcCw { x, y, z, i, j, r, feed } => {
                let mut kw = vec![("x".into(), expr::mm(x)), ("y".into(), expr::mm(y))];
                if let Some(v) = z { kw.push(("z".into(), expr::mm(v))); }
                if let Some(v) = i { kw.push(("i".into(), expr::mm(v))); }
                if let Some(v) = j { kw.push(("j".into(), expr::mm(v))); }
                if let Some(v) = r { kw.push(("r".into(), expr::mm(v))); }
                if let Some(f) = feed { kw.push(("feed".into(), expr::mm_min(f))); }
                expr::call("arc_cw", vec![], kw)
            }
            Self::ArcCcw { x, y, z, i, j, r, feed } => {
                let mut kw = vec![("x".into(), expr::mm(x)), ("y".into(), expr::mm(y))];
                if let Some(v) = z { kw.push(("z".into(), expr::mm(v))); }
                if let Some(v) = i { kw.push(("i".into(), expr::mm(v))); }
                if let Some(v) = j { kw.push(("j".into(), expr::mm(v))); }
                if let Some(v) = r { kw.push(("r".into(), expr::mm(v))); }
                if let Some(f) = feed { kw.push(("feed".into(), expr::mm_min(f))); }
                expr::call("arc_ccw", vec![], kw)
            }
            Self::Dwell { seconds } => {
                expr::call("dwell", vec![], vec![("seconds".into(), expr::count(seconds))])
            }
        }
    }
}

/// Top-level builder for constructing a complete ClearNC [`ProgramAst`].
#[derive(Debug, Clone)]
pub struct ProgramBuilder {
    ast: ProgramAst,
}

impl ProgramBuilder {
    pub fn new(
        name: impl Into<String>,
        flavor: impl Into<String>,
        material: impl Into<String>,
    ) -> Self {
        Self {
            ast: ProgramAst {
                spec_version: "v1".into(),
                name: name.into(),
                flavor: flavor.into(),
                units: "metric".into(),
                material: material.into(),
                hardness_hb: None,
                author: "auto_cam".into(),
                tool_order: None,
                params: Vec::new(),
                asserts: Vec::new(),
                coords: Vec::new(),
                safety: Vec::new(),
                defaults: Vec::new(),
                machine: Vec::new(),
                stock: Vec::new(),
                tools: Vec::new(),
                profiles: Vec::new(),
                contours: Vec::new(),
                points: Vec::new(),
                macros: Vec::new(),
                setups: Vec::new(),
                span: ZERO_SPAN,
            },
        }
    }

    pub fn spec_version(&mut self, v: impl Into<String>) -> &mut Self {
        self.ast.spec_version = v.into();
        self
    }

    pub fn hardness_hb(&mut self, hb: f64) -> &mut Self {
        self.ast.hardness_hb = Some(hb);
        self
    }

    pub fn author(&mut self, author: impl Into<String>) -> &mut Self {
        self.ast.author = author.into();
        self
    }

    pub fn tool_order(&mut self, order: impl Into<String>) -> &mut Self {
        self.ast.tool_order = Some(order.into());
        self
    }

    pub fn param(&mut self, name: impl Into<String>, value: Expr) -> &mut Self {
        self.ast.params.push((name.into(), value));
        self
    }

    pub fn assert_expr(&mut self, condition: Expr, message: impl Into<String>) -> &mut Self {
        self.ast.asserts.push(AssertStmt {
            condition,
            message: message.into(),
            span: ZERO_SPAN,
        });
        self
    }

    pub fn stock_field(&mut self, key: impl Into<String>, val: Expr) -> &mut Self {
        self.ast.stock.push((key.into(), val));
        self
    }

    pub fn stock_block(&mut self, sx: f64, sy: f64, sz: f64) -> &mut Self {
        self.ast.stock.push(("form".into(), expr::ident("block")));
        self.ast.stock.push(("size".into(), expr::xyz(sx, sy, sz)));
        self
    }

    pub fn stock_polygon(&mut self, vertices: &[PolyVertex], thickness: f64) -> &mut Self {
        let pts = vertices_to_expr_list(vertices);
        self.ast.stock.push(("form".into(), expr::ident("polygon")));
        self.ast.stock.push(("points".into(), pts));
        self.ast.stock.push(("thickness".into(), expr::mm(thickness)));
        self
    }

    pub fn stock_round_bar(
        &mut self,
        dia: f64,
        stick_out: f64,
        pre_bore: Option<f64>,
    ) -> &mut Self {
        self.ast.stock.push(("form".into(), expr::ident("round_bar")));
        self.ast.stock.push(("dia".into(), expr::mm(dia)));
        self.ast.stock.push(("stick_out".into(), expr::mm(stick_out)));
        if let Some(pb) = pre_bore {
            if pb > 0.0 {
                self.ast.stock.push(("pre_bore".into(), expr::mm(pb)));
            }
        }
        self
    }

    pub fn stock_hex_bar(&mut self, across_flats: f64, stick_out: f64) -> &mut Self {
        self.ast.stock.push(("form".into(), expr::ident("hex_bar")));
        self.ast.stock.push(("across_flats".into(), expr::mm(across_flats)));
        self.ast.stock.push(("stick_out".into(), expr::mm(stick_out)));
        self
    }

    pub fn stock_round_blank(&mut self, dia: f64, thickness: f64, pre_bore: Option<f64>) -> &mut Self {
        self.ast.stock.push(("form".into(), expr::ident("round_blank")));
        self.ast.stock.push(("dia".into(), expr::mm(dia)));
        self.ast.stock.push(("thickness".into(), expr::mm(thickness)));
        if let Some(pb) = pre_bore {
            if pb > 0.0 {
                self.ast.stock.push(("pre_bore".into(), expr::mm(pb)));
            }
        }
        self
    }

    pub fn stock_tube(&mut self, od: f64, id: f64, stick_out: f64) -> &mut Self {
        self.ast.stock.push(("form".into(), expr::ident("tube")));
        self.ast.stock.push(("od".into(), expr::mm(od)));
        self.ast.stock.push(("id".into(), expr::mm(id)));
        self.ast.stock.push(("stick_out".into(), expr::mm(stick_out)));
        self
    }

    pub fn tool<F>(&mut self, name: impl Into<String>, tool_type: impl Into<String>, f: F) -> &mut Self
    where
        F: FnOnce(&mut ToolBuilder),
    {
        let mut tb = ToolBuilder {
            fields: vec![("type".into(), expr::ident(tool_type))],
        };
        f(&mut tb);
        self.ast.tools.push(ToolDecl {
            name: name.into(),
            fields: tb.fields,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn profile<F>(&mut self, name: impl Into<String>, side: impl Into<String>, f: F) -> &mut Self
    where
        F: FnOnce(&mut ProfileBuilder),
    {
        let mut pb = ProfileBuilder { segments: Vec::new() };
        f(&mut pb);
        self.ast.profiles.push(ProfileDecl {
            name: name.into(),
            side: side.into(),
            segments: pb.segments,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn contour_rect(
        &mut self,
        name: impl Into<String>,
        cx: f64,
        cy: f64,
        w: f64,
        h: f64,
        corner_rad: Option<f64>,
    ) -> &mut Self {
        let mut fields = vec![
            ("center".into(), expr::xy(cx, cy)),
            ("size".into(), expr::xy(w, h)),
        ];
        if let Some(cr) = corner_rad {
            if cr > 0.0 {
                fields.push(("corner_rad".into(), expr::mm(cr)));
            }
        }
        self.ast.contours.push(ContourDecl {
            name: name.into(),
            mirror: None,
            coords: None,
            items: vec![ContourItem {
                kind: "rect".into(),
                fields,
                span: ZERO_SPAN,
            }],
            span: ZERO_SPAN,
        });
        self
    }

    pub fn contour_circle(&mut self, name: impl Into<String>, cx: f64, cy: f64, dia: f64) -> &mut Self {
        self.ast.contours.push(ContourDecl {
            name: name.into(),
            mirror: None,
            coords: None,
            items: vec![ContourItem {
                kind: "circle".into(),
                fields: vec![
                    ("center".into(), expr::xy(cx, cy)),
                    ("dia".into(), expr::mm(dia)),
                ],
                span: ZERO_SPAN,
            }],
            span: ZERO_SPAN,
        });
        self
    }

    pub fn contour_polygon(&mut self, name: impl Into<String>, vertices: &[(f64, f64)]) -> &mut Self {
        let pverts: Vec<PolyVertex> = vertices.iter().map(|&(x, y)| PolyVertex::new(x, y)).collect();
        self.contour_polyline(name, &pverts, false)
    }

    pub fn contour_polyline(
        &mut self,
        name: impl Into<String>,
        vertices: &[PolyVertex],
        pre_offset: bool,
    ) -> &mut Self {
        let mut fields = vec![("points".into(), vertices_to_expr_list(vertices))];
        if pre_offset {
            fields.push(("pre_offset".into(), expr::bool(true)));
        }
        self.ast.contours.push(ContourDecl {
            name: name.into(),
            mirror: None,
            coords: None,
            items: vec![ContourItem {
                kind: "polygon".into(),
                fields,
                span: ZERO_SPAN,
            }],
            span: ZERO_SPAN,
        });
        self
    }

    pub fn points(&mut self, name: impl Into<String>, pts: &[(f64, f64)]) -> &mut Self {
        self.ast.points.push(PointsDecl {
            name: name.into(),
            mirror: None,
            coords: None,
            points: pts.iter().map(|&(x, y)| expr::xy(x, y)).collect(),
            span: ZERO_SPAN,
        });
        self
    }

    pub fn macro_decl<F>(&mut self, name: impl Into<String>, params: Vec<String>, f: F) -> &mut Self
    where
        F: FnOnce(&mut StepBuilder),
    {
        let mut sb = StepBuilder { body: Vec::new() };
        f(&mut sb);
        self.ast.macros.push(MacroDecl {
            name: name.into(),
            params,
            body: sb.body,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn setup<F>(
        &mut self,
        title: impl Into<String>,
        orientation: Option<&str>,
        f: F,
    ) -> &mut Self
    where
        F: FnOnce(&mut SetupBuilder),
    {
        let mut sb = SetupBuilder {
            workholding: Vec::new(),
            datum: Vec::new(),
            safety: Vec::new(),
            defaults: Vec::new(),
            steps: Vec::new(),
        };
        f(&mut sb);
        self.ast.setups.push(SetupDecl {
            title: title.into(),
            orientation: orientation.map(str::to_string),
            workholding: sb.workholding,
            datum: sb.datum,
            safety: sb.safety,
            defaults: sb.defaults,
            steps: sb.steps,
            span: ZERO_SPAN,
        });
        self
    }

    /// Consume the builder and return the constructed [`ProgramAst`].
    pub fn build(self) -> ProgramAst {
        self.ast
    }

    /// Render canonical ClearNC `.cnc` source text without consuming the builder.
    pub fn to_source(&self) -> String {
        format_program(&self.ast)
    }
}

pub struct ToolBuilder {
    fields: Vec<(String, Expr)>,
}

impl ToolBuilder {
    pub fn field(&mut self, key: impl Into<String>, val: Expr) -> &mut Self {
        self.fields.push((key.into(), val));
        self
    }
    pub fn dia(&mut self, mm: f64) -> &mut Self {
        self.field("dia", expr::mm(mm))
    }
    pub fn flutes(&mut self, n: u32) -> &mut Self {
        self.field("flutes", expr::count(n as f64))
    }
    pub fn flute_len(&mut self, mm: f64) -> &mut Self {
        self.field("flute_len", expr::mm(mm))
    }
    pub fn reach(&mut self, mm: f64) -> &mut Self {
        self.field("reach", expr::mm(mm))
    }
    pub fn max_depth(&mut self, mm: f64) -> &mut Self {
        self.field("max_depth", expr::mm(mm))
    }
    pub fn max_reach(&mut self, mm: f64) -> &mut Self {
        self.field("max_reach", expr::mm(mm))
    }
    pub fn min_bore(&mut self, mm: f64) -> &mut Self {
        self.field("min_bore", expr::mm(mm))
    }
    pub fn width(&mut self, mm: f64) -> &mut Self {
        self.field("width", expr::mm(mm))
    }
    pub fn max_dia(&mut self, mm: f64) -> &mut Self {
        self.field("max_dia", expr::mm(mm))
    }
    pub fn center_cutting(&mut self, cc: bool) -> &mut Self {
        self.field("center_cutting", expr::bool(cc))
    }
    pub fn nose_rad(&mut self, mm: f64) -> &mut Self {
        self.field("nose_rad", expr::mm(mm))
    }
    pub fn tip_direction(&mut self, dir: i64) -> &mut Self {
        self.field("tip_direction", expr::count(dir as f64))
    }
    pub fn nose_comp(&mut self, enabled: bool) -> &mut Self {
        self.field("nose_comp", expr::bool(enabled))
    }
    pub fn insert(&mut self, code: impl Into<String>) -> &mut Self {
        self.field("insert", expr::str(code))
    }
    pub fn spec(&mut self, spec: impl Into<String>) -> &mut Self {
        self.field("spec", expr::str(spec))
    }
    pub fn lead_threads(&mut self, n: f64) -> &mut Self {
        self.field("lead_threads", expr::count(n))
    }
    pub fn hand(&mut self, h: impl Into<String>) -> &mut Self {
        self.field("hand", expr::ident(h))
    }
}

pub struct ProfileBuilder {
    segments: Vec<ProfileSegment>,
}

impl ProfileBuilder {
    pub fn start(&mut self, dia_mm: f64, z_mm: f64) -> &mut Self {
        self.segments.push(ProfileSegment {
            kind: "start".into(),
            dia: expr::dia(dia_mm),
            z: expr::mm(z_mm),
            radius: None,
            chamfer: None,
            fillet: None,
            direction: None,
            points: None,
            tol: None,
            rx: None,
            rz: None,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn line(&mut self, dia_mm: f64, z_mm: f64) -> &mut Self {
        self.segments.push(ProfileSegment {
            kind: "line".into(),
            dia: expr::dia(dia_mm),
            z: expr::mm(z_mm),
            radius: None,
            chamfer: None,
            fillet: None,
            direction: None,
            points: None,
            tol: None,
            rx: None,
            rz: None,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn line_chamfer(&mut self, dia_mm: f64, z_mm: f64, chamfer_mm: f64) -> &mut Self {
        self.segments.push(ProfileSegment {
            kind: "line".into(),
            dia: expr::dia(dia_mm),
            z: expr::mm(z_mm),
            radius: None,
            chamfer: Some(expr::mm(chamfer_mm)),
            fillet: None,
            direction: None,
            points: None,
            tol: None,
            rx: None,
            rz: None,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn line_fillet(&mut self, dia_mm: f64, z_mm: f64, fillet_rad: f64) -> &mut Self {
        self.segments.push(ProfileSegment {
            kind: "line".into(),
            dia: expr::dia(dia_mm),
            z: expr::mm(z_mm),
            radius: None,
            chamfer: None,
            fillet: Some(expr::rad(fillet_rad)),
            direction: None,
            points: None,
            tol: None,
            rx: None,
            rz: None,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn arc(&mut self, dia_mm: f64, z_mm: f64, rad_mm: f64, direction: &str) -> &mut Self {
        self.segments.push(ProfileSegment {
            kind: "arc".into(),
            dia: expr::dia(dia_mm),
            z: expr::mm(z_mm),
            radius: Some(expr::rad(rad_mm)),
            chamfer: None,
            fillet: None,
            direction: Some(direction.to_string()),
            points: None,
            tol: None,
            rx: None,
            rz: None,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn spline(&mut self, waypoints_dia_z: &[(f64, f64)], tol_mm: Option<f64>) -> &mut Self {
        let pts: Vec<Expr> = waypoints_dia_z
            .iter()
            .map(|&(d, z)| Expr::Tuple(vec![expr::dia(d), expr::mm(z)], ZERO_SPAN))
            .collect();
        let (ed, ez) = waypoints_dia_z.last().copied().unwrap_or((0.0, 0.0));
        self.segments.push(ProfileSegment {
            kind: "spline".into(),
            dia: expr::dia(ed),
            z: expr::mm(ez),
            radius: None,
            chamfer: None,
            fillet: None,
            direction: None,
            points: Some(Expr::List(pts, ZERO_SPAN)),
            tol: tol_mm.map(expr::mm),
            rx: None,
            rz: None,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn curve(&mut self, samples_dia_z: &[(f64, f64)], tol_mm: Option<f64>) -> &mut Self {
        let pts: Vec<Expr> = samples_dia_z
            .iter()
            .map(|&(d, z)| Expr::Tuple(vec![expr::dia(d), expr::mm(z)], ZERO_SPAN))
            .collect();
        let (ed, ez) = samples_dia_z.last().copied().unwrap_or((0.0, 0.0));
        self.segments.push(ProfileSegment {
            kind: "curve".into(),
            dia: expr::dia(ed),
            z: expr::mm(ez),
            radius: None,
            chamfer: None,
            fillet: None,
            direction: None,
            points: Some(Expr::List(pts, ZERO_SPAN)),
            tol: tol_mm.map(expr::mm),
            rx: None,
            rz: None,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn ellipse(
        &mut self,
        dia_mm: f64,
        z_mm: f64,
        rx_mm: f64,
        rz_mm: f64,
        direction: &str,
        tol_mm: Option<f64>,
    ) -> &mut Self {
        self.segments.push(ProfileSegment {
            kind: "ellipse".into(),
            dia: expr::dia(dia_mm),
            z: expr::mm(z_mm),
            radius: None,
            chamfer: None,
            fillet: None,
            direction: Some(direction.to_string()),
            points: None,
            tol: tol_mm.map(expr::mm),
            rx: Some(expr::mm(rx_mm)),
            rz: Some(expr::mm(rz_mm)),
            span: ZERO_SPAN,
        });
        self
    }
}

pub struct SetupBuilder {
    workholding: Vec<(String, Expr)>,
    datum: Vec<(String, Expr)>,
    safety: Vec<(String, Expr)>,
    defaults: Vec<(String, Expr)>,
    steps: Vec<StepDecl>,
}

impl SetupBuilder {
    pub fn workholding_field(&mut self, k: impl Into<String>, v: Expr) -> &mut Self {
        self.workholding.push((k.into(), v));
        self
    }

    pub fn workholding_vise(&mut self, jaw_top_z: f64, parallels_top_z: Option<f64>) -> &mut Self {
        self.workholding.push(("type".into(), expr::ident("vise")));
        self.workholding.push(("jaw_top_z".into(), expr::mm(jaw_top_z)));
        if let Some(p) = parallels_top_z {
            self.workholding.push(("parallels_top_z".into(), expr::mm(p)));
        }
        self
    }

    pub fn workholding_strap_clamps(&mut self, clamps: Vec<Expr>) -> &mut Self {
        self.workholding.push(("type".into(), expr::ident("strap_clamps")));
        self.workholding.push(("keep_out".into(), expr::list(clamps)));
        self
    }

    pub fn workholding_soft_jaws(
        &mut self,
        pocket_shape: impl Into<String>,
        pocket_depth: f64,
        tool_name: Option<&str>,
    ) -> &mut Self {
        self.workholding.push(("type".into(), expr::ident("soft_jaws")));
        self.workholding.push(("pocket_shape".into(), expr::ident(pocket_shape)));
        self.workholding.push(("pocket_depth".into(), expr::mm(pocket_depth)));
        if let Some(t) = tool_name {
            self.workholding.push(("soft_jaw_tool".into(), expr::ident(t)));
        }
        self
    }

    pub fn workholding_chuck(
        &mut self,
        chuck: impl Into<String>,
        grip_len: f64,
        jaw_face_z: f64,
        tailstock_active: bool,
        tailstock_center_z: Option<f64>,
    ) -> &mut Self {
        self.workholding.push(("chuck".into(), expr::ident(chuck)));
        self.workholding.push(("grip_len".into(), expr::mm(grip_len)));
        self.workholding.push(("jaw_face_z".into(), expr::mm(jaw_face_z)));
        if tailstock_active {
            self.workholding.push(("tailstock_active".into(), expr::bool(true)));
        }
        if let Some(tz) = tailstock_center_z {
            self.workholding.push(("tailstock_center_z".into(), expr::mm(tz)));
        }
        self
    }

    pub fn datum_field(&mut self, k: impl Into<String>, v: Expr) -> &mut Self {
        self.datum.push((k.into(), v));
        self
    }

    pub fn datum_mill(&mut self, x_zero: &str, y_zero: &str, z_zero: &str) -> &mut Self {
        self.datum.push(("x_zero".into(), expr::ident(x_zero)));
        self.datum.push(("y_zero".into(), expr::ident(y_zero)));
        self.datum.push(("z_zero".into(), expr::ident(z_zero)));
        self
    }

    pub fn datum_lathe(&mut self, z_zero: &str) -> &mut Self {
        self.datum.push(("z_zero".into(), expr::ident(z_zero)));
        self
    }

    pub fn datum_work_offset(&mut self, offset: impl Into<String>) -> &mut Self {
        self.datum.push(("work_offset".into(), expr::str(offset)));
        self
    }

    pub fn datum_work_offsets(&mut self, offsets: &[&str]) -> &mut Self {
        let items = offsets.iter().map(|s| expr::str(*s)).collect();
        self.datum.push(("work_offsets".into(), expr::list(items)));
        self
    }

    pub fn datum_station_order(&mut self, order: &str) -> &mut Self {
        self.datum.push(("station_order".into(), expr::ident(order)));
        self
    }

    pub fn datum_g52_shift(&mut self, x: f64, y: f64, z: f64) -> &mut Self {
        self.datum.push(("g52_shift".into(), expr::xyz(x, y, z)));
        self
    }

    pub fn datum_instructions(&mut self, lines: &[&str]) -> &mut Self {
        let items = lines.iter().map(|s| expr::str(*s)).collect();
        self.datum.push(("instructions".into(), expr::list(items)));
        self
    }

    pub fn safety_field(&mut self, k: impl Into<String>, v: Expr) -> &mut Self {
        self.safety.push((k.into(), v));
        self
    }

    pub fn safety_mill(&mut self, retract_z: f64, clearance_z: f64, cut_direction: &str) -> &mut Self {
        self.safety.push(("retract_z".into(), expr::mm(retract_z)));
        self.safety.push(("clearance_z".into(), expr::mm(clearance_z)));
        self.safety.push(("cut_direction".into(), expr::ident(cut_direction)));
        self
    }

    pub fn safety_lathe(
        &mut self,
        safe_index_dia: f64,
        safe_index_z: f64,
        clearance_rad: f64,
        clearance_z: f64,
        max_spindle_rpm: f64,
    ) -> &mut Self {
        self.safety.push(("safe_index".into(), expr::dia_z(safe_index_dia, safe_index_z)));
        self.safety.push(("clearance_rad".into(), expr::mm(clearance_rad)));
        self.safety.push(("clearance_z".into(), expr::mm(clearance_z)));
        self.safety.push(("max_spindle".into(), expr::rpm(max_spindle_rpm)));
        self
    }

    pub fn step<F>(&mut self, title: impl Into<String>, order: Option<&str>, f: F) -> &mut Self
    where
        F: FnOnce(&mut StepBuilder),
    {
        let mut sb = StepBuilder { body: Vec::new() };
        f(&mut sb);
        self.steps.push(StepDecl {
            title: title.into(),
            order: order.map(str::to_string),
            stages: None,
            skip_stages: None,
            already_done: None,
            body: sb.body,
            span: ZERO_SPAN,
        });
        self
    }
}

pub struct StepBuilder {
    body: Vec<Stmt>,
}

impl StepBuilder {
    pub fn stmt(&mut self, stmt: Stmt) -> &mut Self {
        self.body.push(stmt);
        self
    }

    pub fn op<F>(&mut self, kind: impl Into<String>, f: F) -> &mut Self
    where
        F: FnOnce(&mut OpBuilder),
    {
        let mut ob = OpBuilder { fields: Vec::new() };
        f(&mut ob);
        self.body.push(Stmt::Op {
            kind: kind.into(),
            fields: ob.fields,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn sampled_surface<F>(&mut self, tool: impl Into<String>, moves: &[RawMove], f: F) -> &mut Self
    where
        F: FnOnce(&mut OpBuilder),
    {
        let mut ob = OpBuilder {
            fields: vec![("tool".into(), expr::ident(tool))],
        };
        f(&mut ob);
        let move_exprs = moves.iter().map(RawMove::to_expr).collect();
        ob.fields.push(("moves".into(), expr::list(move_exprs)));
        self.body.push(Stmt::Op {
            kind: "sampled_surface".into(),
            fields: ob.fields,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn apply<F>(&mut self, transforms: Vec<TransformSpec>, f: F) -> &mut Self
    where
        F: FnOnce(&mut StepBuilder),
    {
        let mut inner = StepBuilder { body: Vec::new() };
        f(&mut inner);
        self.body.push(Stmt::Apply {
            transforms,
            body: inner.body,
            span: ZERO_SPAN,
        });
        self
    }

    pub fn macro_call(
        &mut self,
        name: impl Into<String>,
        args: Vec<Expr>,
        kwargs: Vec<(String, Expr)>,
    ) -> &mut Self {
        self.body.push(Stmt::MacroCall {
            name: name.into(),
            args,
            kwargs,
            span: ZERO_SPAN,
        });
        self
    }
}

pub struct OpBuilder {
    fields: Vec<(String, Expr)>,
}

impl OpBuilder {
    pub fn field(&mut self, k: impl Into<String>, v: Expr) -> &mut Self {
        self.fields.push((k.into(), v));
        self
    }
    pub fn tool(&mut self, name: impl Into<String>) -> &mut Self {
        self.field("tool", expr::ident(name))
    }
    pub fn speed_rpm(&mut self, rpm: f64) -> &mut Self {
        self.field("speed", expr::rpm(rpm))
    }
    pub fn speed_css(&mut self, m_min: f64) -> &mut Self {
        self.field("speed", expr::m_min(m_min))
    }
    pub fn feed_mm_min(&mut self, f: f64) -> &mut Self {
        self.field("feed", expr::mm_min(f))
    }
    pub fn feed_mm_rev(&mut self, f: f64) -> &mut Self {
        self.field("feed", expr::mm_rev(f))
    }
    pub fn coolant(&mut self, mode: &str) -> &mut Self {
        self.field("coolant", expr::ident(mode))
    }
    pub fn z_top(&mut self, z: f64) -> &mut Self {
        self.field("z_top", expr::mm(z))
    }
    pub fn z_bottom(&mut self, z: f64) -> &mut Self {
        self.field("z_bottom", expr::mm(z))
    }
    pub fn step_down(&mut self, sd: f64) -> &mut Self {
        self.field("step_down", expr::mm(sd))
    }
    pub fn step_over_pct(&mut self, pct: f64) -> &mut Self {
        self.field("step_over", expr::pct(pct))
    }
    pub fn boundary(&mut self, contour: impl Into<String>) -> &mut Self {
        self.field("boundary", expr::ident(contour))
    }
    pub fn contour(&mut self, contour: impl Into<String>) -> &mut Self {
        self.field("contour", expr::ident(contour))
    }
    pub fn profile(&mut self, prof: impl Into<String>) -> &mut Self {
        self.field("profile", expr::ident(prof))
    }
    pub fn islands(&mut self, names: &[&str]) -> &mut Self {
        self.field("islands", expr::list(names.iter().map(|s| expr::ident(*s)).collect()))
    }
    pub fn at_points(&mut self, pts: &[(f64, f64)]) -> &mut Self {
        self.field("at", expr::list(pts.iter().map(|&(x, y)| expr::xy(x, y)).collect()))
    }
    pub fn depth(&mut self, d: f64) -> &mut Self {
        self.field("depth", expr::mm(d))
    }
    pub fn peck(&mut self, p: f64) -> &mut Self {
        self.field("peck", expr::mm(p))
    }
    pub fn retract_z(&mut self, z: f64) -> &mut Self {
        self.field("retract_z", expr::mm(z))
    }
}

/// Helper constructors for [`TransformSpec`] used with [`StepBuilder::apply`].
pub mod transform {
    use super::*;

    pub fn mirror_x() -> TransformSpec {
        TransformSpec {
            name: "mirror_x".into(),
            args: vec![],
            kwargs: vec![],
            span: ZERO_SPAN,
        }
    }
    pub fn mirror_y() -> TransformSpec {
        TransformSpec {
            name: "mirror_y".into(),
            args: vec![],
            kwargs: vec![],
            span: ZERO_SPAN,
        }
    }
    pub fn rotate(angle_deg: f64, around: (f64, f64)) -> TransformSpec {
        TransformSpec {
            name: "rotate".into(),
            args: vec![],
            kwargs: vec![
                ("angle".into(), expr::deg(angle_deg)),
                ("around".into(), expr::xy(around.0, around.1)),
            ],
            span: ZERO_SPAN,
        }
    }
    pub fn grid(origin: (f64, f64), nx: i64, ny: i64, dx: f64, dy: f64) -> TransformSpec {
        TransformSpec {
            name: "grid".into(),
            args: vec![],
            kwargs: vec![
                ("origin".into(), expr::xy(origin.0, origin.1)),
                ("nx".into(), expr::count(nx as f64)),
                ("ny".into(), expr::count(ny as f64)),
                ("dx".into(), expr::mm(dx)),
                ("dy".into(), expr::mm(dy)),
            ],
            span: ZERO_SPAN,
        }
    }
    pub fn bolt_circle(center: (f64, f64), dia: f64, count: i64, start_angle_deg: f64) -> TransformSpec {
        TransformSpec {
            name: "bolt_circle".into(),
            args: vec![],
            kwargs: vec![
                ("center".into(), expr::xy(center.0, center.1)),
                ("dia".into(), expr::mm(dia)),
                ("count".into(), expr::count(count as f64)),
                ("start_angle".into(), expr::deg(start_angle_deg)),
            ],
            span: ZERO_SPAN,
        }
    }
}

fn vertices_to_expr_list(vertices: &[PolyVertex]) -> Expr {
    let items = vertices
        .iter()
        .map(|v| {
            if v.bulge.abs() > 1e-6 {
                expr::tuple(vec![expr::mm(v.x), expr::mm(v.y), expr::count(v.bulge)])
            } else {
                expr::xy(v.x, v.y)
            }
        })
        .collect();
    expr::list(items)
}
