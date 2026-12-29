//! Recursive-descent parser for ClearNC v1.

use crate::ast::*;
use crate::diagnostics::SourceSpan;
use crate::lexer::{tokenize, Token, TokenKind};
use crate::units::{Dimension, Quantity};

const RESERVED_5AXIS: &[&str] = &["swarf"];

#[derive(Debug, Clone)]
pub struct ParseError {
    pub message: String,
    pub span: SourceSpan,
}

pub fn parse(source: &str) -> Result<ProgramAst, ParseError> {
    parse_with_hint(source).map_err(|(e, _)| e)
}

pub fn parse_with_hint(source: &str) -> Result<ProgramAst, (ParseError, Option<String>)> {
    let tokens = tokenize(source).map_err(|e| {
        let hint = if e.message.contains("'.'") {
            Some("Write leading zeros on decimals (e.g. `0.5mm` instead of `.5mm`).".into())
        } else if e.message.contains("'°'") {
            Some("Write angles with the `deg` unit suffix (e.g. `90deg` instead of `90°`).".into())
        } else {
            None
        };
        (
            ParseError {
                message: e.message,
                span: e.span,
            },
            hint,
        )
    })?;
    let mut parser = Parser {
        tokens,
        pos: 0,
        hint: None,
    };
    match parser.parse_program() {
        Ok(ast) => Ok(ast),
        Err(e) => Err((e, parser.hint)),
    }
}

struct Parser {
    tokens: Vec<Token>,
    pos: usize,
    hint: Option<String>,
}

impl Parser {
    fn peek(&self, offset: usize) -> &Token {
        let idx = (self.pos + offset).min(self.tokens.len() - 1);
        &self.tokens[idx]
    }

    fn advance(&mut self) -> Token {
        let tok = self.tokens[self.pos].clone();
        if tok.kind != TokenKind::Eof {
            self.pos += 1;
        }
        tok
    }

    fn match_kind(&mut self, kind: TokenKind) -> Option<Token> {
        if self.peek(0).kind == kind {
            Some(self.advance())
        } else {
            None
        }
    }

    fn match_ident(&mut self, val: &str) -> Option<Token> {
        let t = self.peek(0);
        if t.kind == TokenKind::Ident && t.value == val {
            Some(self.advance())
        } else {
            None
        }
    }

    fn expect(&mut self, kind: TokenKind) -> Result<Token, ParseError> {
        let t = self.peek(0).clone();
        if t.kind == kind {
            Ok(self.advance())
        } else {
            Err(ParseError {
                message: format!("Expected {:?}, got '{}'", kind, t.value),
                span: t.span,
            })
        }
    }

    fn expect_ident(&mut self, val: &str) -> Result<Token, ParseError> {
        let t = self.peek(0).clone();
        if t.kind == TokenKind::Ident && t.value == val {
            Ok(self.advance())
        } else {
            Err(ParseError {
                message: format!("Expected '{val}', got '{}'", t.value),
                span: t.span,
            })
        }
    }

    fn expect_str_or_ident(&mut self) -> Result<String, ParseError> {
        let t = self.peek(0).clone();
        if matches!(t.kind, TokenKind::Str | TokenKind::Ident) {
            Ok(self.advance().value)
        } else {
            Err(ParseError {
                message: format!("Expected string or identifier, got '{}'", t.value),
                span: t.span,
            })
        }
    }

    fn parse_program(&mut self) -> Result<ProgramAst, ParseError> {
        let mut spec_version = "v1".to_string();
        if self.match_ident("clearnc").is_some() {
            spec_version = self.expect(TokenKind::Ident)?.value;
        }

        let prog_tok = match self.expect_ident("program") {
            Ok(t) => t,
            Err(e) => {
                self.hint = Some(
                    "Start every ClearNC file with `clearnc v1` followed by `program \"PartName\" { flavor: mill_3axis, units: metric, material: \"AL6061-T6\" }` before `params`, `stock`, or `tools`."
                        .into(),
                );
                return Err(e);
            }
        };
        let name = self.expect(TokenKind::Str)?.value;
        self.expect(TokenKind::LBrace)?;

        let mut flavor = String::new();
        let mut units = "metric".to_string();
        let mut material = String::new();
        let mut hardness_hb = None;
        let mut author = "auto_cam".to_string();
        let mut tool_order = None;

        while self.match_kind(TokenKind::RBrace).is_none() {
            let k = self.expect(TokenKind::Ident)?;
            self.expect(TokenKind::Colon)?;
            match k.value.as_str() {
                "flavor" => flavor = self.expect(TokenKind::Ident)?.value,
                "units" => units = self.expect(TokenKind::Ident)?.value,
                "material" => {
                    material = self.expect(TokenKind::Str)?.value;
                    if self.match_kind(TokenKind::LParen).is_some() {
                        let val = self.expect(TokenKind::Number)?.value;
                        let unit_tok = self.expect(TokenKind::Ident)?;
                        match unit_tok.value.to_ascii_uppercase().as_str() {
                            "HB" => {
                                hardness_hb = val.parse::<f64>().ok();
                            }
                            "HRC" | "HRB" | "HV" => {}
                            "SHORE" => {
                                if self.peek(0).kind == TokenKind::Ident
                                    && matches!(
                                        self.peek(0).value.to_ascii_uppercase().as_str(),
                                        "A" | "D" | "OO"
                                    )
                                {
                                    self.advance();
                                }
                            }
                            _ => {
                                return Err(ParseError {
                                    message: format!(
                                        "Unknown material hardness scale '{}', expected HB, HRC, HRB, HV, or Shore D/A",
                                        unit_tok.value
                                    ),
                                    span: unit_tok.span,
                                });
                            }
                        }
                        self.expect(TokenKind::RParen)?;
                    }
                }
                "author" => author = self.expect_str_or_ident()?,
                "tool_order" => tool_order = Some(self.expect(TokenKind::Ident)?.value),
                "part_number" | "revision" => {
                    let _ = self.expect_str_or_ident()?;
                }
                "notes" => {
                    let _ = self.expect(TokenKind::Str)?;
                }
                other => {
                    self.hint = Some(
                        "Allowed `program` header fields: `flavor`, `units`, `material`, `author`, `tool_order`, `part_number`, `revision`, `notes`.".into(),
                    );
                    return Err(ParseError {
                        message: format!("Unknown program header field '{other}'"),
                        span: k.span,
                    });
                }
            }
            self.match_kind(TokenKind::Comma);
        }

        let mut params = Vec::new();
        let mut asserts = Vec::new();
        let mut coords = Vec::new();
        let mut safety = Vec::new();
        let mut defaults = Vec::new();
        let mut machine = Vec::new();
        let mut stock = Vec::new();
        let mut tools = Vec::new();
        let mut profiles = Vec::new();
        let mut contours = Vec::new();
        let mut points = Vec::new();
        let mut macros = Vec::new();
        let mut setups = Vec::new();

        while self.peek(0).kind != TokenKind::Eof {
            let tok = self.peek(0).clone();
            if tok.kind != TokenKind::Ident {
                return Err(ParseError {
                    message: format!("Expected top-level declaration, got '{}'", tok.value),
                    span: tok.span,
                });
            }
            match tok.value.as_str() {
                "params" => self.parse_params(&mut params)?,
                "assert" => asserts.push(self.parse_assert()?),
                "coords" => {
                    self.advance();
                    coords.extend(self.parse_field_block()?);
                }
                "safety" => {
                    self.advance();
                    safety.extend(self.parse_field_block()?);
                }
                "defaults" => {
                    self.advance();
                    defaults.extend(self.parse_field_block()?);
                }
                "machine" => {
                    self.advance();
                    machine.extend(self.parse_field_block()?);
                }
                "stock" => {
                    self.advance();
                    stock.extend(self.parse_field_block()?);
                }
                "tools" => self.parse_tools(&mut tools)?,
                "profile" => profiles.push(self.parse_profile()?),
                "contour" => contours.push(self.parse_contour()?),
                "points" => points.push(self.parse_points()?),
                "macro" => macros.push(self.parse_macro()?),
                "setup" => setups.push(self.parse_setup()?),
                kw if RESERVED_5AXIS.contains(&kw) => {
                    return Err(ParseError {
                        message: format!(
                            "'{kw}' is reserved for ClearNC v2 (mill_5axis) and is not supported in v1"
                        ),
                        span: tok.span,
                    });
                }
                other => {
                    self.hint = Some(match other {
                        "tool" => "Wrap tool declarations inside `tools { tool my_tool { ... } }`.".into(),
                        "contours" => "Declare each contour directly at top level: `contour my_shape { ... }` (not wrapped in `contours { ... }`).".into(),
                        "profiles" => "Declare each profile directly at top level: `profile my_prof (side: od) { ... }`.".into(),
                        "setups" => "Declare each setup directly at top level: `setup \"Op 1\" { ... }`.".into(),
                        _ => "Valid top-level blocks: `params`, `assert`, `coords`, `safety`, `defaults`, `machine`, `stock`, `tools`, `profile`, `contour`, `points`, `macro`, `setup`.".into(),
                    });
                    return Err(ParseError {
                        message: format!("Unknown top-level block '{other}'"),
                        span: tok.span,
                    });
                }
            }
        }

        Ok(ProgramAst {
            spec_version,
            name,
            flavor,
            units,
            material,
            hardness_hb,
            author,
            tool_order,
            params,
            asserts,
            coords,
            safety,
            defaults,
            machine,
            stock,
            tools,
            profiles,
            contours,
            points,
            macros,
            setups,
            span: prog_tok.span,
        })
    }

    fn parse_params(&mut self, out: &mut Vec<(String, Expr)>) -> Result<(), ParseError> {
        self.expect_ident("params")?;
        self.expect(TokenKind::LBrace)?;
        while self.match_kind(TokenKind::RBrace).is_none() {
            let name = self.expect(TokenKind::Ident)?.value;
            if self.peek(0).kind == TokenKind::Colon {
                self.hint = Some(format!(
                    "Inside `params {{ ... }}`, assign parameters with `=`: `{name} = 10mm` (use `:` inside setup and operation blocks)."
                ));
            }
            self.expect(TokenKind::Eq)?;
            let expr = self.parse_expr()?;
            out.push((name, expr));
            self.match_kind(TokenKind::Comma);
            self.match_kind(TokenKind::Semi);
        }
        Ok(())
    }

    fn parse_assert(&mut self) -> Result<AssertStmt, ParseError> {
        let tok = self.expect_ident("assert")?;
        let condition = self.parse_expr()?;
        let message = if self.match_kind(TokenKind::Colon).is_some() {
            self.expect(TokenKind::Str)?.value
        } else {
            "Assertion failed".into()
        };
        self.match_kind(TokenKind::Semi);
        Ok(AssertStmt {
            condition,
            message,
            span: tok.span,
        })
    }

    fn parse_field_block(&mut self) -> Result<Vec<(String, Expr)>, ParseError> {
        self.expect(TokenKind::LBrace)?;
        let mut fields = Vec::new();
        while self.match_kind(TokenKind::RBrace).is_none() {
            let key = self.expect(TokenKind::Ident)?.value;
            if self.peek(0).kind == TokenKind::Eq {
                self.hint = Some(format!(
                    "Use `:` for block and operation fields: `{key}: ...` (`=` is only used inside `params {{ ... }}`)."
                ));
            }
            self.expect(TokenKind::Colon)?;
            let val = self.parse_expr()?;
            fields.push((key, val));
            self.match_kind(TokenKind::Comma);
            self.match_kind(TokenKind::Semi);
        }
        Ok(fields)
    }

    fn parse_tools(&mut self, out: &mut Vec<ToolDecl>) -> Result<(), ParseError> {
        self.expect_ident("tools")?;
        self.expect(TokenKind::LBrace)?;
        let start_idx = out.len();
        let mut default_referenced: Option<Expr> = None;
        while self.match_kind(TokenKind::RBrace).is_none() {
            if self.peek(0).kind == TokenKind::Ident
                && self.peek(0).value == "referenced"
                && self.peek(1).kind == TokenKind::Colon
            {
                let _ = self.advance();
                self.expect(TokenKind::Colon)?;
                default_referenced = Some(self.parse_expr()?);
                self.match_kind(TokenKind::Comma);
                self.match_kind(TokenKind::Semi);
                continue;
            }
            let t = self.expect_ident("tool")?;
            let name = self.expect(TokenKind::Ident)?.value;
            if out.iter().any(|existing| existing.name == name) {
                return Err(ParseError {
                    message: format!("Duplicate tool declaration '{name}'"),
                    span: t.span,
                });
            }
            let fields = self.parse_field_block()?;
            out.push(ToolDecl {
                name,
                fields,
                span: t.span,
            });
        }
        if let Some(def_ref) = default_referenced {
            for td in &mut out[start_idx..] {
                if !td.fields.iter().any(|(k, _)| k == "referenced") {
                    td.fields.push(("referenced".to_string(), def_ref.clone()));
                }
            }
        }
        Ok(())
    }

    fn parse_profile(&mut self) -> Result<ProfileDecl, ParseError> {
        let p = self.expect_ident("profile")?;
        let name = self.expect(TokenKind::Ident)?.value;
        let mut side = "od".to_string();
        if self.match_kind(TokenKind::LParen).is_some() {
            self.expect_ident("side")?;
            self.expect(TokenKind::Colon)?;
            side = self.expect(TokenKind::Ident)?.value;
            self.expect(TokenKind::RParen)?;
        }
        self.expect(TokenKind::LBrace)?;
        let mut segments = Vec::new();
        while self.match_kind(TokenKind::RBrace).is_none() {
            let seg_tok = self.expect(TokenKind::Ident)?;
            if !matches!(
                seg_tok.value.as_str(),
                "start" | "line" | "arc" | "spline" | "curve" | "ellipse"
            ) {
                return Err(ParseError {
                    message: format!(
                        "Expected 'start', 'line', 'arc', 'spline', 'curve', or 'ellipse' in profile, got '{}'",
                        seg_tok.value
                    ),
                    span: seg_tok.span,
                });
            }

            if matches!(seg_tok.value.as_str(), "spline" | "curve") {
                // `spline points: [(dia 20mm, z -5mm), ...], tol: 0.005mm`
                // or `spline [(dia 20mm, -5mm), ...] tol 0.005mm`
                if self.match_ident("points").is_some() {
                    self.match_kind(TokenKind::Colon);
                }
                let list_span = self.peek(0).span;
                self.expect(TokenKind::LBracket)?;
                let mut pts_exprs = Vec::new();
                while self.match_kind(TokenKind::RBracket).is_none() {
                    let t_span = self.peek(0).span;
                    self.expect(TokenKind::LParen)?;
                    let d_expr = self.parse_expr()?;
                    self.expect(TokenKind::Comma)?;
                    self.match_ident("z");
                    let z_expr = self.parse_expr()?;
                    self.expect(TokenKind::RParen)?;
                    pts_exprs.push(Expr::Tuple(vec![d_expr, z_expr], t_span));
                    if self.match_kind(TokenKind::Comma).is_none() {
                        self.expect(TokenKind::RBracket)?;
                        break;
                    }
                }
                let mut tol = None;
                loop {
                    if self.match_kind(TokenKind::Comma).is_some() {
                        continue;
                    }
                    if self.peek(0).kind == TokenKind::Ident
                        && matches!(self.peek(0).value.as_str(), "tol" | "tolerance")
                    {
                        self.advance();
                        self.match_kind(TokenKind::Colon);
                        tol = Some(self.parse_expr()?);
                    } else {
                        break;
                    }
                }
                self.match_kind(TokenKind::Semi);
                let (end_dia, end_z) = match pts_exprs.last() {
                    Some(Expr::Tuple(items, _)) if items.len() == 2 => {
                        (items[0].clone(), items[1].clone())
                    }
                    _ => (
                        Expr::Quantity(Quantity::new(0.0, Dimension::Diameter), seg_tok.span),
                        Expr::Quantity(Quantity::new(0.0, Dimension::Length), seg_tok.span),
                    ),
                };
                segments.push(ProfileSegment {
                    kind: seg_tok.value,
                    dia: end_dia,
                    z: end_z,
                    radius: None,
                    chamfer: None,
                    fillet: None,
                    direction: None,
                    points: Some(Expr::List(pts_exprs, list_span)),
                    tol,
                    rx: None,
                    rz: None,
                    span: seg_tok.span,
                });
                continue;
            }

            self.match_ident("to");
            let dia = self.parse_expr()?;
            self.expect(TokenKind::Comma)?;
            self.expect_ident("z")?;
            let z = self.parse_expr()?;
            let mut radius = None;
            let mut chamfer = None;
            let mut fillet = None;
            let mut direction = None;
            let mut tol = None;
            let mut rx = None;
            let mut rz = None;

            loop {
                if self.match_kind(TokenKind::Comma).is_some() {
                    continue;
                }
                if self.peek(0).kind != TokenKind::Ident {
                    break;
                }
                match self.peek(0).value.as_str() {
                    "chamfer" => {
                        self.advance();
                        self.match_kind(TokenKind::Colon);
                        chamfer = Some(self.parse_expr()?);
                    }
                    "fillet" => {
                        self.advance();
                        self.match_kind(TokenKind::Colon);
                        fillet = Some(self.parse_expr()?);
                    }
                    "rad" => {
                        if self.peek(1).kind == TokenKind::Colon {
                            self.advance();
                            self.advance();
                        }
                        radius = Some(self.parse_expr()?);
                    }
                    "rx" => {
                        self.advance();
                        self.match_kind(TokenKind::Colon);
                        rx = Some(self.parse_expr()?);
                    }
                    "rz" => {
                        self.advance();
                        self.match_kind(TokenKind::Colon);
                        rz = Some(self.parse_expr()?);
                    }
                    "tol" | "tolerance" => {
                        self.advance();
                        self.match_kind(TokenKind::Colon);
                        tol = Some(self.parse_expr()?);
                    }
                    "cw" | "ccw" => {
                        direction = Some(self.advance().value);
                    }
                    _ => break,
                }
            }
            self.match_kind(TokenKind::Semi);
            segments.push(ProfileSegment {
                kind: seg_tok.value,
                dia,
                z,
                radius,
                chamfer,
                fillet,
                direction,
                points: None,
                tol,
                rx,
                rz,
                span: seg_tok.span,
            });
        }
        Ok(ProfileDecl {
            name,
            side,
            segments,
            span: p.span,
        })
    }

    fn parse_contour(&mut self) -> Result<ContourDecl, ParseError> {
        let c = self.expect_ident("contour")?;
        let name = self.expect(TokenKind::Ident)?.value;
        let mut mirror: Option<Expr> = None;
        let mut coords: Option<String> = None;
        if self.match_kind(TokenKind::LParen).is_some() {
            while self.match_kind(TokenKind::RParen).is_none() {
                let mk = self.expect(TokenKind::Ident)?;
                self.expect(TokenKind::Colon)?;
                match mk.value.as_str() {
                    "mirror" => mirror = Some(self.parse_expr()?),
                    "coords" => coords = Some(self.expect_str_or_ident()?),
                    other => {
                        return Err(ParseError {
                            message: format!("Unknown contour modifier '{other}'"),
                            span: mk.span,
                        });
                    }
                }
                self.match_kind(TokenKind::Comma);
            }
        }
        self.expect(TokenKind::LBrace)?;
        let mut items = Vec::new();
        while self.match_kind(TokenKind::RBrace).is_none() {
            if self.peek(0).kind == TokenKind::Ident && self.peek(1).kind == TokenKind::Colon {
                let mk = self.advance();
                self.advance();
                match mk.value.as_str() {
                    "mirror" => mirror = Some(self.parse_expr()?),
                    "coords" => coords = Some(self.expect_str_or_ident()?),
                    other => {
                        return Err(ParseError {
                            message: format!("Unknown contour directive '{other}'"),
                            span: mk.span,
                        });
                    }
                }
                self.match_kind(TokenKind::Comma);
                self.match_kind(TokenKind::Semi);
                continue;
            }
            let k_tok = self.expect(TokenKind::Ident)?;
            let mut fields = Vec::new();
            match k_tok.value.as_str() {
                "rect" | "circle" | "slot" | "polygon" | "polyline" => {
                    if matches!(self.peek(0).kind, TokenKind::LBrace | TokenKind::LParen) {
                        let bad = self.peek(0).clone();
                        let example = match k_tok.value.as_str() {
                            "rect" => "rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 5mm",
                            "circle" => "circle center: (0mm, 0mm), dia: 20mm",
                            "slot" => "slot from: (-20mm, 0mm), to: (20mm, 0mm), width: 12mm",
                            "polygon" => "polygon points: [(-20mm, -10mm), (20mm, -10mm), (20mm, 10mm)]",
                            _ => "polyline points: [(0mm, 0mm), (20mm, 0mm)]",
                        };
                        self.hint = Some(format!(
                            "Contour `{}` takes inline `key: value` fields without `{}` — write `{example}`.",
                            k_tok.value, bad.value
                        ));
                        return Err(ParseError {
                            message: format!(
                                "Unexpected '{}' after contour '{}'; expected `key: value` fields",
                                bad.value, k_tok.value
                            ),
                            span: bad.span,
                        });
                    }
                    while self.peek(0).kind == TokenKind::Ident && self.peek(1).kind == TokenKind::Colon {
                        let fk = self.advance().value;
                        self.advance();
                        fields.push((fk, self.parse_expr()?));
                        self.match_kind(TokenKind::Comma);
                    }
                }
                "start" | "line" | "arc" => {
                    if self.match_ident("to").is_some() && self.peek(0).kind == TokenKind::Colon {
                        let col_tok = self.peek(0).clone();
                        self.hint = Some(format!(
                            "Write `{} to (x, y)` or `{} (x, y)` without a colon after `to`.",
                            k_tok.value, k_tok.value
                        ));
                        return Err(ParseError {
                            message: format!("Unexpected ':' after `{} to`", k_tok.value),
                            span: col_tok.span,
                        });
                    }
                    fields.push(("point".into(), self.parse_expr()?));
                    loop {
                        if self.match_kind(TokenKind::Comma).is_some() {
                            continue;
                        }
                        if self.peek(0).kind != TokenKind::Ident {
                            break;
                        }
                        match self.peek(0).value.as_str() {
                            "rad" => {
                                if self.peek(1).kind == TokenKind::Colon {
                                    self.advance();
                                    self.advance();
                                }
                                fields.push(("rad".into(), self.parse_expr()?));
                            }
                            "fillet" => {
                                self.advance();
                                self.match_kind(TokenKind::Colon);
                                fields.push(("fillet".into(), self.parse_expr()?));
                            }
                            "chamfer" => {
                                self.advance();
                                self.match_kind(TokenKind::Colon);
                                fields.push(("chamfer".into(), self.parse_expr()?));
                            }
                            "bulge" => {
                                self.advance();
                                self.match_kind(TokenKind::Colon);
                                fields.push(("bulge".into(), self.parse_expr()?));
                            }
                            "cw" | "ccw" => {
                                let dir = self.advance();
                                fields.push(("direction".into(), Expr::Ident(dir.value, dir.span)));
                            }
                            _ => break,
                        }
                    }
                }
                other => {
                    self.hint = Some(
                        "Valid `contour` items: `rect`, `circle`, `slot`, `polygon`, `polyline`, or path commands `start (x, y)`, `line (x, y)`, `arc (x, y), rad: R cw|ccw`.".into(),
                    );
                    return Err(ParseError {
                        message: format!("Unknown contour item '{other}'"),
                        span: k_tok.span,
                    });
                }
            }
            self.match_kind(TokenKind::Semi);
            items.push(ContourItem {
                kind: k_tok.value,
                fields,
                span: k_tok.span,
            });
        }
        Ok(ContourDecl {
            name,
            mirror,
            coords,
            items,
            span: c.span,
        })
    }

    fn parse_points(&mut self) -> Result<PointsDecl, ParseError> {
        let tok = self.expect_ident("points")?;
        let name = self.expect(TokenKind::Ident)?.value;
        let mut mirror: Option<Expr> = None;
        let mut coords: Option<String> = None;
        if self.match_kind(TokenKind::LParen).is_some() {
            while self.match_kind(TokenKind::RParen).is_none() {
                let mk = self.expect(TokenKind::Ident)?;
                self.expect(TokenKind::Colon)?;
                match mk.value.as_str() {
                    "mirror" => mirror = Some(self.parse_expr()?),
                    "coords" => coords = Some(self.expect_str_or_ident()?),
                    other => {
                        return Err(ParseError {
                            message: format!("Unknown points modifier '{other}'"),
                            span: mk.span,
                        });
                    }
                }
                self.match_kind(TokenKind::Comma);
            }
        }
        self.expect(TokenKind::LBrace)?;
        let mut pts = Vec::new();
        while self.match_kind(TokenKind::RBrace).is_none() {
            if self.peek(0).kind == TokenKind::Ident && self.peek(1).kind == TokenKind::Colon {
                let mk = self.advance();
                self.advance();
                match mk.value.as_str() {
                    "mirror" => mirror = Some(self.parse_expr()?),
                    "coords" => coords = Some(self.expect_str_or_ident()?),
                    other => {
                        return Err(ParseError {
                            message: format!("Unknown points directive '{other}'"),
                            span: mk.span,
                        });
                    }
                }
                self.match_kind(TokenKind::Comma);
                self.match_kind(TokenKind::Semi);
                continue;
            }
            pts.push(self.parse_expr()?);
            self.match_kind(TokenKind::Comma);
            self.match_kind(TokenKind::Semi);
        }
        Ok(PointsDecl {
            name,
            mirror,
            coords,
            points: pts,
            span: tok.span,
        })
    }

    fn parse_macro(&mut self) -> Result<MacroDecl, ParseError> {
        let tok = self.expect_ident("macro")?;
        let name = self.expect(TokenKind::Ident)?.value;
        self.expect(TokenKind::LParen)?;
        let mut params = Vec::new();
        while self.match_kind(TokenKind::RParen).is_none() {
            params.push(self.expect(TokenKind::Ident)?.value);
            self.match_kind(TokenKind::Comma);
        }
        let body = self.parse_stmt_block()?;
        Ok(MacroDecl {
            name,
            params,
            body,
            span: tok.span,
        })
    }

    fn parse_setup(&mut self) -> Result<SetupDecl, ParseError> {
        let tok = self.expect_ident("setup")?;
        let title = self.expect(TokenKind::Str)?.value;
        let mut orientation = None;
        if self.match_kind(TokenKind::LParen).is_some() {
            self.expect_ident("axis")?;
            self.expect(TokenKind::Colon)?;
            let sign = if matches!(self.peek(0).kind, TokenKind::Plus | TokenKind::Minus) {
                self.advance().value
            } else {
                String::new()
            };
            let axis = self.expect(TokenKind::Ident)?.value;
            orientation = Some(format!("{sign}{axis}"));
            self.expect(TokenKind::RParen)?;
        }
        self.expect(TokenKind::LBrace)?;
        let mut workholding = Vec::new();
        let mut datum = Vec::new();
        let mut safety = Vec::new();
        let mut defaults = Vec::new();
        let mut steps = Vec::new();

        while self.match_kind(TokenKind::RBrace).is_none() {
            let sec = self.expect(TokenKind::Ident)?;
            match sec.value.as_str() {
                "workholding" => workholding.extend(self.parse_field_block()?),
                "datum" => datum.extend(self.parse_field_block()?),
                "safety" => safety.extend(self.parse_field_block()?),
                "defaults" => defaults.extend(self.parse_field_block()?),
                "step" => {
                    let st_title = self.expect(TokenKind::Str)?.value;
                    let mut st_order = None;
                    let mut st_stages = None;
                    let mut st_skip_stages = None;
                    let mut st_already_done = None;
                    if self.match_kind(TokenKind::LParen).is_some() {
                        while self.match_kind(TokenKind::RParen).is_none() {
                            let opt_tok = self.expect(TokenKind::Ident)?;
                            self.expect(TokenKind::Colon)?;
                            match opt_tok.value.as_str() {
                                "order" => {
                                    st_order = Some(self.expect(TokenKind::Ident)?.value);
                                }
                                "stages" => {
                                    st_stages = Some(self.parse_expr()?);
                                }
                                "skip_stages" => {
                                    st_skip_stages = Some(self.parse_expr()?);
                                }
                                "already_done" | "skip" => {
                                    st_already_done = Some(self.parse_expr()?);
                                }
                                other => {
                                    return Err(ParseError {
                                        message: format!(
                                            "Unknown step option '{other}'; expected 'order', 'stages', 'skip_stages', 'already_done', or 'skip'"
                                        ),
                                        span: opt_tok.span,
                                    });
                                }
                            }
                            self.match_kind(TokenKind::Comma);
                        }
                    }
                    let body = self.parse_stmt_block()?;
                    steps.push(StepDecl {
                        title: st_title,
                        order: st_order,
                        stages: st_stages,
                        skip_stages: st_skip_stages,
                        already_done: st_already_done,
                        body,
                        span: sec.span,
                    });
                }
                "work_plane" => {
                    let wp_name = if self.peek(0).kind == TokenKind::Str {
                        self.advance().value
                    } else {
                        String::new()
                    };
                    let mut wp_fields = Vec::new();
                    if self.match_kind(TokenKind::LParen).is_some() {
                        while self.match_kind(TokenKind::RParen).is_none() {
                            let fk = self.expect(TokenKind::Ident)?.value;
                            self.expect(TokenKind::Colon)?;
                            wp_fields.push((fk, self.parse_expr()?));
                            self.match_kind(TokenKind::Comma);
                        }
                    }
                    if self.peek(0).kind == TokenKind::LBrace {
                        self.expect(TokenKind::LBrace)?;
                        let mut bare_stmts = Vec::new();
                        while self.match_kind(TokenKind::RBrace).is_none() {
                            if self.peek(0).kind == TokenKind::Ident && self.peek(0).value == "step" {
                                if !bare_stmts.is_empty() {
                                    let title = if wp_name.is_empty() { "Work Plane".into() } else { wp_name.clone() };
                                    steps.push(StepDecl {
                                        title: title.clone(),
                                        order: None,
                                        stages: None,
                                        skip_stages: None,
                                        already_done: None,
                                        body: vec![Stmt::WorkPlane {
                                            name: title,
                                            fields: wp_fields.clone(),
                                            body: std::mem::take(&mut bare_stmts),
                                            span: sec.span,
                                        }],
                                        span: sec.span,
                                    });
                                }
                                let st_tok = self.advance();
                                let st_title = self.expect(TokenKind::Str)?.value;
                                let mut st_order = None;
                                let mut st_stages = None;
                                let mut st_skip_stages = None;
                                let mut st_already_done = None;
                                if self.match_kind(TokenKind::LParen).is_some() {
                                    while self.match_kind(TokenKind::RParen).is_none() {
                                        let opt_tok = self.expect(TokenKind::Ident)?;
                                        self.expect(TokenKind::Colon)?;
                                        match opt_tok.value.as_str() {
                                            "order" => {
                                                st_order = Some(self.expect(TokenKind::Ident)?.value);
                                            }
                                            "stages" => {
                                                st_stages = Some(self.parse_expr()?);
                                            }
                                            "skip_stages" => {
                                                st_skip_stages = Some(self.parse_expr()?);
                                            }
                                            "already_done" | "skip" => {
                                                st_already_done = Some(self.parse_expr()?);
                                            }
                                            other => {
                                                return Err(ParseError {
                                                    message: format!(
                                                        "Unknown step option '{other}'; expected 'order', 'stages', 'skip_stages', 'already_done', or 'skip'"
                                                    ),
                                                    span: opt_tok.span,
                                                });
                                            }
                                        }
                                        self.match_kind(TokenKind::Comma);
                                    }
                                }
                                let st_body = self.parse_stmt_block()?;
                                steps.push(StepDecl {
                                    title: st_title,
                                    order: st_order,
                                    stages: st_stages,
                                    skip_stages: st_skip_stages,
                                    already_done: st_already_done,
                                    body: vec![Stmt::WorkPlane {
                                        name: wp_name.clone(),
                                        fields: wp_fields.clone(),
                                        body: st_body,
                                        span: sec.span,
                                    }],
                                    span: st_tok.span,
                                });
                            } else {
                                bare_stmts.push(self.parse_stmt()?);
                            }
                        }
                        if !bare_stmts.is_empty() {
                            let title = if wp_name.is_empty() { "Work Plane".into() } else { wp_name.clone() };
                            steps.push(StepDecl {
                                title: title.clone(),
                                order: None,
                                stages: None,
                                skip_stages: None,
                                already_done: None,
                                body: vec![Stmt::WorkPlane {
                                    name: title,
                                    fields: wp_fields,
                                    body: bare_stmts,
                                    span: sec.span,
                                }],
                                span: sec.span,
                            });
                        }
                    } else {
                        // Standalone `work_plane(...)` inside setup without body
                        self.match_kind(TokenKind::Semi);
                    }
                }
                kw if RESERVED_5AXIS.contains(&kw) => {
                    return Err(ParseError {
                        message: format!(
                            "'{kw}' is reserved for ClearNC v2 (mill_5axis) and is not supported in v1"
                        ),
                        span: sec.span,
                    });
                }
                other => {
                    let looks_like_op = matches!(
                        other,
                        "face_mill" | "pocket" | "rest_pocket" | "profile_outside" | "profile_inside"
                            | "slot" | "t_slot" | "engrave" | "spot_drill" | "center_drill" | "drill"
                            | "countersink" | "ream" | "bore" | "circle_mill" | "tap" | "thread_mill"
                            | "edge_break" | "level_rough" | "surface_finish" | "face" | "turn_rough"
                            | "turn_finish" | "bore_rough" | "bore_finish" | "groove" | "thread"
                            | "part_off" | "corner_break" | "knurl" | "sampled_5axis"
                    );
                    self.hint = Some(if looks_like_op {
                        format!(
                            "Wrap operations inside a `step`: `step \"Step 1\" {{ {other} {{ ... }} }}`."
                        )
                    } else {
                        "Allowed sections inside `setup`: `workholding`, `datum`, `safety`, `defaults`, `step`, `work_plane`.".into()
                    });
                    return Err(ParseError {
                        message: format!("Unknown setup section '{other}'"),
                        span: sec.span,
                    });
                }
            }
        }
        Ok(SetupDecl {
            title,
            orientation,
            workholding,
            datum,
            safety,
            defaults,
            steps,
            span: tok.span,
        })
    }

    fn parse_stmt_block(&mut self) -> Result<Vec<Stmt>, ParseError> {
        self.expect(TokenKind::LBrace)?;
        let mut stmts = Vec::new();
        while self.match_kind(TokenKind::RBrace).is_none() {
            stmts.push(self.parse_stmt()?);
        }
        Ok(stmts)
    }

    fn parse_stmt(&mut self) -> Result<Stmt, ParseError> {
        let tok = self.peek(0).clone();
        if tok.kind != TokenKind::Ident {
            return Err(ParseError {
                message: format!("Expected statement, got '{}'", tok.value),
                span: tok.span,
            });
        }
        let kw = tok.value.as_str();
        if RESERVED_5AXIS.contains(&kw) {
            return Err(ParseError {
                message: format!(
                    "'{kw}' is reserved for ClearNC v2 (mill_5axis) and is not supported in v1"
                ),
                span: tok.span,
            });
        }
        match kw {
            "assert" => Ok(Stmt::Assert(self.parse_assert()?)),
            "repeat" => {
                self.advance();
                let count = self.parse_expr()?;
                self.expect_ident("times")?;
                let var_name = if self.match_ident("as").is_some() {
                    Some(self.expect(TokenKind::Ident)?.value)
                } else {
                    None
                };
                let body = self.parse_stmt_block()?;
                Ok(Stmt::Repeat {
                    count,
                    var_name,
                    body,
                    span: tok.span,
                })
            }
            "defaults" => {
                self.advance();
                let fields = self.parse_field_block()?;
                Ok(Stmt::Defaults {
                    fields,
                    span: tok.span,
                })
            }
            "for" => {
                self.advance();
                let var_name = self.expect(TokenKind::Ident)?.value;
                self.expect_ident("in")?;
                let first = self.parse_expr()?;
                if let Expr::Range { start, end, .. } = first {
                    let step = if self.match_ident("step").is_some() {
                        Some(self.parse_expr()?)
                    } else {
                        None
                    };
                    let body = self.parse_stmt_block()?;
                    Ok(Stmt::For {
                        var_name,
                        start: *start,
                        end: *end,
                        step,
                        body,
                        span: tok.span,
                    })
                } else if self.match_kind(TokenKind::DotDot).is_some() || self.match_ident("to").is_some() {
                    let end = self.parse_expr()?;
                    let step = if self.match_ident("step").is_some() {
                        Some(self.parse_expr()?)
                    } else {
                        None
                    };
                    let body = self.parse_stmt_block()?;
                    Ok(Stmt::For {
                        var_name,
                        start: first,
                        end,
                        step,
                        body,
                        span: tok.span,
                    })
                } else if self.peek(0).kind == TokenKind::LBrace {
                    let body = self.parse_stmt_block()?;
                    Ok(Stmt::ForIn {
                        var_name,
                        iterable: first,
                        body,
                        span: tok.span,
                    })
                } else {
                    Err(ParseError {
                        message: "Expected '..', 'to', or '{' after 'for' iterable".into(),
                        span: self.peek(0).span,
                    })
                }
            }
            "apply" => {
                self.advance();
                let mut transforms = Vec::new();
                loop {
                    let t_tok = self.expect(TokenKind::Ident)?;
                    let mut args = Vec::new();
                    let mut kwargs = Vec::new();
                    if self.match_kind(TokenKind::LParen).is_some() {
                        while self.match_kind(TokenKind::RParen).is_none() {
                            if self.peek(0).kind == TokenKind::Ident && self.peek(1).kind == TokenKind::Colon {
                                let k = self.advance().value;
                                self.advance();
                                kwargs.push((k, self.parse_expr()?));
                            } else {
                                args.push(self.parse_expr()?);
                            }
                            self.match_kind(TokenKind::Comma);
                        }
                    }
                    transforms.push(TransformSpec {
                        name: t_tok.value,
                        args,
                        kwargs,
                        span: t_tok.span,
                    });
                    if self.match_kind(TokenKind::Comma).is_none() {
                        break;
                    }
                }
                let body = self.parse_stmt_block()?;
                Ok(Stmt::Apply {
                    transforms,
                    body,
                    span: tok.span,
                })
            }
            "work_plane" => {
                self.advance();
                let name = if self.peek(0).kind == TokenKind::Str {
                    self.advance().value
                } else {
                    String::new()
                };
                let mut fields = Vec::new();
                if self.match_kind(TokenKind::LParen).is_some() {
                    while self.match_kind(TokenKind::RParen).is_none() {
                        let fk = self.expect(TokenKind::Ident)?.value;
                        self.expect(TokenKind::Colon)?;
                        fields.push((fk, self.parse_expr()?));
                        self.match_kind(TokenKind::Comma);
                    }
                }
                let body = self.parse_stmt_block()?;
                Ok(Stmt::WorkPlane {
                    name,
                    fields,
                    body,
                    span: tok.span,
                })
            }
            _ => {
                if self.peek(1).kind == TokenKind::LBrace {
                    let op_tok = self.advance();
                    let fields = self.parse_field_block()?;
                    Ok(Stmt::Op {
                        kind: op_tok.value,
                        fields,
                        span: op_tok.span,
                    })
                } else if self.peek(1).kind == TokenKind::LParen {
                    let m_tok = self.advance();
                    self.advance();
                    let mut args = Vec::new();
                    let mut kwargs = Vec::new();
                    while self.match_kind(TokenKind::RParen).is_none() {
                        if self.peek(0).kind == TokenKind::Ident && self.peek(1).kind == TokenKind::Colon {
                            let k = self.advance().value;
                            self.advance();
                            kwargs.push((k, self.parse_expr()?));
                        } else {
                            args.push(self.parse_expr()?);
                        }
                        self.match_kind(TokenKind::Comma);
                    }
                    self.match_kind(TokenKind::Semi);
                    Ok(Stmt::MacroCall {
                        name: m_tok.value,
                        args,
                        kwargs,
                        span: m_tok.span,
                    })
                } else {
                    Err(ParseError {
                        message: format!("Unexpected statement starting with '{kw}'"),
                        span: tok.span,
                    })
                }
            }
        }
    }

    fn parse_expr(&mut self) -> Result<Expr, ParseError> {
        self.parse_comparison()
    }

    fn parse_comparison(&mut self) -> Result<Expr, ParseError> {
        let mut left = self.parse_range()?;
        while matches!(
            self.peek(0).kind,
            TokenKind::Gte | TokenKind::Lte | TokenKind::Gt | TokenKind::Lt | TokenKind::EqEq | TokenKind::Neq
        ) {
            let op = self.advance();
            let right = self.parse_range()?;
            left = Expr::Binary {
                op: op.value,
                left: Box::new(left),
                right: Box::new(right),
                span: op.span,
            };
        }
        Ok(left)
    }

    fn parse_range(&mut self) -> Result<Expr, ParseError> {
        let left = self.parse_additive()?;
        if self.match_kind(TokenKind::DotDot).is_some() {
            let sp = left.span();
            let right = self.parse_additive()?;
            return Ok(Expr::Range {
                start: Box::new(left),
                end: Box::new(right),
                span: sp,
            });
        }
        Ok(left)
    }

    fn parse_additive(&mut self) -> Result<Expr, ParseError> {
        let mut left = self.parse_multiplicative()?;
        while matches!(self.peek(0).kind, TokenKind::Plus | TokenKind::Minus) {
            let op = self.advance();
            let right = self.parse_multiplicative()?;
            left = Expr::Binary {
                op: op.value,
                left: Box::new(left),
                right: Box::new(right),
                span: op.span,
            };
        }
        Ok(left)
    }

    fn parse_multiplicative(&mut self) -> Result<Expr, ParseError> {
        let mut left = self.parse_unary()?;
        while matches!(self.peek(0).kind, TokenKind::Star | TokenKind::Slash) {
            let op = self.advance();
            let right = self.parse_unary()?;
            left = Expr::Binary {
                op: op.value,
                left: Box::new(left),
                right: Box::new(right),
                span: op.span,
            };
        }
        Ok(left)
    }

    fn parse_unary(&mut self) -> Result<Expr, ParseError> {
        if matches!(self.peek(0).kind, TokenKind::Minus | TokenKind::Plus) {
            let op = self.advance();
            let operand = self.parse_unary()?;
            return Ok(Expr::Unary {
                op: op.value.chars().next().unwrap(),
                operand: Box::new(operand),
                span: op.span,
            });
        }
        self.parse_primary()
    }

    fn parse_primary(&mut self) -> Result<Expr, ParseError> {
        let tok = self.peek(0).clone();

        // Prefix `dia <expr>` or `rad <expr>`
        if tok.kind == TokenKind::Ident
            && (tok.value == "dia" || tok.value == "rad")
            && matches!(
                self.peek(1).kind,
                TokenKind::Number | TokenKind::Ident | TokenKind::LParen | TokenKind::Minus
            )
        {
            let prefix = self.advance();
            let inner = self.parse_primary()?;
            let dim = if prefix.value == "dia" {
                Dimension::Diameter
            } else {
                Dimension::Radius
            };
            if let Expr::Quantity(q, _) = inner {
                if !matches!(q.dimension, Dimension::Length | Dimension::Count) {
                    return Err(ParseError {
                        message: format!("'{}' expects a mm value, got {}", prefix.value, q),
                        span: prefix.span,
                    });
                }
                return Ok(Expr::Quantity(Quantity::new(q.value, dim), prefix.span));
            }
            let fn_name = if dim == Dimension::Diameter { "__dia__" } else { "__rad__" };
            return Ok(Expr::Call {
                name: fn_name.into(),
                args: vec![inner],
                kwargs: vec![],
                span: prefix.span,
            });
        }

        // Inline `line from (...) to (...)`
        if tok.kind == TokenKind::Ident
            && tok.value == "line"
            && self.peek(1).kind == TokenKind::Ident
            && self.peek(1).value == "from"
        {
            let l_tok = self.advance();
            self.advance();
            let start = self.parse_expr()?;
            self.expect_ident("to")?;
            let end = self.parse_expr()?;
            return Ok(Expr::LinePath {
                start: Box::new(start),
                end: Box::new(end),
                span: l_tok.span,
            });
        }

        if tok.kind == TokenKind::Number {
            let nt = self.advance();
            let val = nt.value.parse::<f64>().map_err(|_| ParseError {
                message: format!("Invalid number '{}'", nt.value),
                span: nt.span,
            })?;
            let dim = self.parse_unit_suffix();
            return Ok(Expr::Quantity(Quantity::new(val, dim), nt.span));
        }

        if tok.kind == TokenKind::Str {
            let st = self.advance();
            return Ok(Expr::Str(st.value, st.span));
        }

        if tok.kind == TokenKind::LBrace {
            let lb = self.advance();
            let mut kwargs = Vec::new();
            while self.match_kind(TokenKind::RBrace).is_none() {
                let k = self.expect(TokenKind::Ident)?.value;
                self.expect(TokenKind::Colon)?;
                let v = self.parse_expr()?;
                kwargs.push((k, v));
                self.match_kind(TokenKind::Comma);
            }
            return Ok(Expr::Call {
                name: "__record__".into(),
                args: Vec::new(),
                kwargs,
                span: lb.span,
            });
        }

        if tok.kind == TokenKind::LBracket {
            let lb = self.advance();
            let mut items = Vec::new();
            while self.match_kind(TokenKind::RBracket).is_none() {
                items.push(self.parse_expr()?);
                self.match_kind(TokenKind::Comma);
            }
            return Ok(Expr::List(items, lb.span));
        }

        if tok.kind == TokenKind::LParen {
            let lp = self.advance();
            let first = self.parse_tuple_element()?;
            if self.match_kind(TokenKind::Comma).is_some() {
                let mut items = vec![first];
                while self.match_kind(TokenKind::RParen).is_none() {
                    items.push(self.parse_tuple_element()?);
                    self.match_kind(TokenKind::Comma);
                }
                return Ok(Expr::Tuple(items, lp.span));
            }
            self.expect(TokenKind::RParen)?;
            return Ok(first);
        }

        if tok.kind == TokenKind::Ident {
            let id = self.advance();
            if id.value == "true" {
                return Ok(Expr::Bool(true, id.span));
            }
            if id.value == "false" {
                return Ok(Expr::Bool(false, id.span));
            }
            if self.match_kind(TokenKind::LParen).is_some() {
                let mut args = Vec::new();
                let mut kwargs = Vec::new();
                while self.match_kind(TokenKind::RParen).is_none() {
                    if self.peek(0).kind == TokenKind::Ident && self.peek(1).kind == TokenKind::Colon {
                        let k = self.advance().value;
                        self.advance();
                        kwargs.push((k, self.parse_expr()?));
                    } else {
                        args.push(self.parse_expr()?);
                    }
                    self.match_kind(TokenKind::Comma);
                }
                return Ok(Expr::Call {
                    name: id.value,
                    args,
                    kwargs,
                    span: id.span,
                });
            }
            return Ok(Expr::Ident(id.value, id.span));
        }

        Err(ParseError {
            message: format!("Unexpected token '{}' in expression", tok.value),
            span: tok.span,
        })
    }

    fn parse_tuple_element(&mut self) -> Result<Expr, ParseError> {
        if self.peek(0).kind == TokenKind::Ident
            && self.peek(0).value == "z"
            && matches!(
                self.peek(1).kind,
                TokenKind::Number | TokenKind::Minus | TokenKind::Plus | TokenKind::Ident | TokenKind::LParen
            )
        {
            self.advance();
            return self.parse_expr();
        }
        self.parse_expr()
    }

    fn parse_unit_suffix(&mut self) -> Dimension {
        if self.match_kind(TokenKind::Percent).is_some() {
            return Dimension::Percent;
        }
        if self.peek(0).kind != TokenKind::Ident {
            return Dimension::Count;
        }
        match self.peek(0).value.as_str() {
            "mm" => {
                self.advance();
                if self.peek(0).kind == TokenKind::Slash && self.peek(1).kind == TokenKind::Ident {
                    match self.peek(1).value.as_str() {
                        "rev" => {
                            self.advance();
                            self.advance();
                            return Dimension::FeedPerRev;
                        }
                        "min" => {
                            self.advance();
                            self.advance();
                            return Dimension::FeedPerMin;
                        }
                        "tooth" => {
                            self.advance();
                            self.advance();
                            return Dimension::FeedPerTooth;
                        }
                        _ => {}
                    }
                }
                Dimension::Length
            }
            "m" if self.peek(1).kind == TokenKind::Slash
                && self.peek(2).kind == TokenKind::Ident
                && self.peek(2).value == "min" =>
            {
                self.advance();
                self.advance();
                self.advance();
                Dimension::SurfaceSpeed
            }
            "rpm" => {
                self.advance();
                Dimension::SpindleSpeed
            }
            "deg" => {
                self.advance();
                Dimension::Angle
            }
            _ => Dimension::Count,
        }
    }
}
