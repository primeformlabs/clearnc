//! AST definitions for ClearNC v1.

use crate::diagnostics::SourceSpan;
use crate::units::Quantity;

#[derive(Debug, Clone)]
pub enum Expr {
    Quantity(Quantity, SourceSpan),
    Str(String, SourceSpan),
    Bool(bool, SourceSpan),
    Ident(String, SourceSpan),
    Unary {
        op: char,
        operand: Box<Expr>,
        span: SourceSpan,
    },
    Binary {
        op: String,
        left: Box<Expr>,
        right: Box<Expr>,
        span: SourceSpan,
    },
    Range {
        start: Box<Expr>,
        end: Box<Expr>,
        span: SourceSpan,
    },
    Tuple(Vec<Expr>, SourceSpan),
    List(Vec<Expr>, SourceSpan),
    Call {
        name: String,
        args: Vec<Expr>,
        kwargs: Vec<(String, Expr)>,
        span: SourceSpan,
    },
    LinePath {
        start: Box<Expr>,
        end: Box<Expr>,
        span: SourceSpan,
    },
}

impl Expr {
    pub fn span(&self) -> SourceSpan {
        match self {
            Expr::Quantity(_, s)
            | Expr::Str(_, s)
            | Expr::Bool(_, s)
            | Expr::Ident(_, s)
            | Expr::Unary { span: s, .. }
            | Expr::Binary { span: s, .. }
            | Expr::Range { span: s, .. }
            | Expr::Tuple(_, s)
            | Expr::List(_, s)
            | Expr::Call { span: s, .. }
            | Expr::LinePath { span: s, .. } => *s,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ProfileSegment {
    pub kind: String,
    pub dia: Expr,
    pub z: Expr,
    pub radius: Option<Expr>,
    pub chamfer: Option<Expr>,
    pub fillet: Option<Expr>,
    pub direction: Option<String>,
    pub points: Option<Expr>,
    pub tol: Option<Expr>,
    pub rx: Option<Expr>,
    pub rz: Option<Expr>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ProfileDecl {
    pub name: String,
    pub side: String,
    pub segments: Vec<ProfileSegment>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ContourItem {
    pub kind: String,
    pub fields: Vec<(String, Expr)>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ContourDecl {
    pub name: String,
    pub mirror: Option<Expr>,
    pub coords: Option<String>,
    pub items: Vec<ContourItem>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct PointsDecl {
    pub name: String,
    pub mirror: Option<Expr>,
    pub coords: Option<String>,
    pub points: Vec<Expr>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ToolDecl {
    pub name: String,
    pub fields: Vec<(String, Expr)>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct AssertStmt {
    pub condition: Expr,
    pub message: String,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct TransformSpec {
    pub name: String,
    pub args: Vec<Expr>,
    pub kwargs: Vec<(String, Expr)>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub enum Stmt {
    Assert(AssertStmt),
    Op {
        kind: String,
        fields: Vec<(String, Expr)>,
        span: SourceSpan,
    },
    MacroCall {
        name: String,
        args: Vec<Expr>,
        kwargs: Vec<(String, Expr)>,
        span: SourceSpan,
    },
    Repeat {
        count: Expr,
        var_name: Option<String>,
        body: Vec<Stmt>,
        span: SourceSpan,
    },
    For {
        var_name: String,
        start: Expr,
        end: Expr,
        step: Option<Expr>,
        body: Vec<Stmt>,
        span: SourceSpan,
    },
    ForIn {
        var_name: String,
        iterable: Expr,
        body: Vec<Stmt>,
        span: SourceSpan,
    },
    Defaults {
        fields: Vec<(String, Expr)>,
        span: SourceSpan,
    },
    Apply {
        transforms: Vec<TransformSpec>,
        body: Vec<Stmt>,
        span: SourceSpan,
    },
    WorkPlane {
        name: String,
        fields: Vec<(String, Expr)>,
        body: Vec<Stmt>,
        span: SourceSpan,
    },
}

#[derive(Debug, Clone)]
pub struct MacroDecl {
    pub name: String,
    pub params: Vec<String>,
    pub body: Vec<Stmt>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct StepDecl {
    pub title: String,
    pub order: Option<String>,
    pub stages: Option<Expr>,
    pub skip_stages: Option<Expr>,
    pub already_done: Option<Expr>,
    pub body: Vec<Stmt>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct SetupDecl {
    pub title: String,
    pub orientation: Option<String>,
    pub workholding: Vec<(String, Expr)>,
    pub datum: Vec<(String, Expr)>,
    pub safety: Vec<(String, Expr)>,
    pub defaults: Vec<(String, Expr)>,
    pub steps: Vec<StepDecl>,
    pub span: SourceSpan,
}

#[derive(Debug, Clone)]
pub struct ProgramAst {
    pub spec_version: String,
    pub name: String,
    pub flavor: String,
    pub units: String,
    pub material: String,
    pub hardness_hb: Option<f64>,
    pub author: String,
    pub tool_order: Option<String>,
    pub params: Vec<(String, Expr)>,
    pub asserts: Vec<AssertStmt>,
    pub coords: Vec<(String, Expr)>,
    pub safety: Vec<(String, Expr)>,
    pub defaults: Vec<(String, Expr)>,
    pub machine: Vec<(String, Expr)>,
    pub stock: Vec<(String, Expr)>,
    pub tools: Vec<ToolDecl>,
    pub profiles: Vec<ProfileDecl>,
    pub contours: Vec<ContourDecl>,
    pub points: Vec<PointsDecl>,
    pub macros: Vec<MacroDecl>,
    pub setups: Vec<SetupDecl>,
    pub span: SourceSpan,
}
