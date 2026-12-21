//! Deterministic Control-State & Macro-B / Subprogram / Transform Emulator.
//!
//! Pure-Rust (`#![forbid(unsafe_code)]`), bounded-fuel NC interpreter that resolves:
//! - Macro-B variables (`#1`–`#33` local, `#100`–`#199` common, `#500`–`#599` persistent,
//!   `#5001`–`#5003` work XYZ, `#5021`–`#5023` machine XYZ, `#3000` alarm, `#3006` pause)
//! - Expressions (`+ - * /`, `[...]`, `ABS`, `SQRT`, `SIN`, `COS`, `TAN`, `ATAN`, `ROUND`,
//!   `FIX`, `FUP`, `MOD`, `EQ/NE/GT/GE/LT/LE`, `AND/OR/XOR`)
//! - Control flow (`IF [...] GOTO <N>`, `IF [...] THEN <stmt>`, `GOTO <N>`,
//!   `WHILE [...] DO <k> ... END <k>`) with deterministic fuel cap (`max_steps`, default 50,000)
//! - Subprograms (`O<nnnn>`, `M98 P<nnnn> [L<count>]`, `M99`, call stack depth <= 16)
//! - Dynamic work offsets & transforms (`G10 L2 P<n>`, `G10 L20 P<n>`, `G54`–`G59`/`G54.1 P<n>`,
//!   `G52` local shift, `G68 X<cx> Y<cy> R<deg>` / `G69` XY + arc `I/J` rotation)
//! - Renishaw probe macro state (`G65 P9832/P9810/P9811/P9812/P9814/P9823/P9843/P9833`)

use std::collections::{HashMap, HashSet};

use crate::diagnostics::Severity;
use crate::machines::ControllerDialect;

use super::lexer::{parse_gcode_line_with_syntax, DialectSyntax, ParsedLine};
use super::{fmt_modal, GcodeVerifyIssue};

pub const DEFAULT_MAX_EMU_STEPS: usize = 50_000;
pub const MAX_SUBPROGRAM_DEPTH: usize = 16;

#[derive(Debug, Clone)]
pub struct ControlEmuOptions {
    pub program_key: String,
    pub setup_index: Option<usize>,
    pub dialect: ControllerDialect,
    pub is_lathe: bool,
    pub max_steps: usize,
    pub max_call_depth: usize,
    pub retract_z_mm: f64,
    pub initial_vars: HashMap<u32, f64>,
    pub initial_work_offsets: HashMap<String, [f64; 3]>,
    pub external_subprograms: HashMap<u32, String>,
    /// When true (ClearNC compile-verify mode), skip `#3000` programmable alarms triggered by
    /// unseeded hardware/probe feedback variables (`#5021`–`#5023`, `#135`, `#136`, `#138`) and
    /// preserve ClearNC's setup-local coordinates without re-shifting `G52`/`G68`.
    pub clearnc_compile_verify_mode: bool,
}

impl Default for ControlEmuOptions {
    fn default() -> Self {
        Self {
            program_key: "main".into(),
            setup_index: Some(1),
            dialect: ControllerDialect::FanucIso,
            is_lathe: false,
            max_steps: DEFAULT_MAX_EMU_STEPS,
            max_call_depth: MAX_SUBPROGRAM_DEPTH,
            retract_z_mm: 25.0,
            initial_vars: HashMap::new(),
            initial_work_offsets: HashMap::new(),
            external_subprograms: HashMap::new(),
            clearnc_compile_verify_mode: false,
        }
    }
}

#[derive(Debug, Clone)]
pub struct G68Transform {
    pub center_x: f64,
    pub center_y: f64,
    pub angle_deg: f64,
}

impl G68Transform {
    pub fn rotate_xy(&self, x: f64, y: f64) -> (f64, f64) {
        let (s, c) = self.angle_deg.to_radians().sin_cos();
        let dx = x - self.center_x;
        let dy = y - self.center_y;
        (self.center_x + dx * c - dy * s, self.center_y + dx * s + dy * c)
    }

    pub fn rotate_vec(&self, vx: f64, vy: f64) -> (f64, f64) {
        let (s, c) = self.angle_deg.to_radians().sin_cos();
        (vx * c - vy * s, vx * s + vy * c)
    }
}

#[derive(Debug, Clone)]
pub struct ProbeEmuEvent {
    pub gcode_line: usize,
    pub p_code: i32,
    pub kind: String,
    pub target_xyz: Option<[f64; 3]>,
}

#[derive(Debug, Clone)]
pub struct EmulatedBlock {
    pub source_gcode_line: usize,
    pub rendered_line: String,
    pub parsed: ParsedLine,
    pub comments: Vec<String>,
    pub is_machine_coords: bool,
    pub probe_active: bool,
    pub active_work_offset: String,
    pub g52_shift: [f64; 3],
    pub g68_angle_deg: Option<f64>,
    pub call_depth: usize,
}

#[derive(Debug, Clone)]
pub struct ControlEmuResult {
    pub ok: bool,
    pub blocks: Vec<EmulatedBlock>,
    pub resolved_gcode: String,
    pub issues: Vec<GcodeVerifyIssue>,
    pub steps_executed: usize,
    pub final_vars: HashMap<u32, f64>,
    pub r_vars: HashMap<u32, f64>,
    pub v_vars: HashMap<u32, f64>,
    pub work_offsets: HashMap<String, [f64; 3]>,
    pub probe_events: Vec<ProbeEmuEvent>,
    pub operator_pauses: Vec<(usize, f64, String)>,
}

#[derive(Debug, Clone)]
struct RawLineRec {
    orig_line_no: usize,
    label_n: Option<u32>,
    str_label: Option<String>,
    code: String,
    comments: Vec<String>,
    raw: String,
    has_paren_comment: bool,
    is_percent: bool,
    is_siemens_header: bool,
    is_okuma_header: bool,
}

#[derive(Debug, Clone)]
struct Section {
    #[allow(dead_code)]
    o_num: Option<u32>,
    #[allow(dead_code)]
    o_name: Option<String>,
    lines: Vec<RawLineRec>,
    n_labels: HashMap<u32, usize>,
    str_labels: HashMap<String, usize>,
    while_to_end: HashMap<usize, usize>,
    end_to_while: HashMap<usize, usize>,
    if_to_else: HashMap<usize, usize>,
    if_to_endif: HashMap<usize, usize>,
    else_to_endif: HashMap<usize, usize>,
    s_while_to_endwhile: HashMap<usize, usize>,
    endwhile_to_s_while: HashMap<usize, usize>,
    until_to_repeat: HashMap<usize, usize>,
}

#[derive(Debug, Clone)]
enum ExprTok {
    Num(f64),
    Hash,
    RVar(u32),
    VVar(u32),
    LBracket,
    RBracket,
    LParen,
    RParen,
    Plus,
    Minus,
    Star,
    Slash,
    EqEq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
    Ident(String),
}

struct ExprParser<'a> {
    toks: &'a [ExprTok],
    pos: usize,
}

impl<'a> ExprParser<'a> {
    fn peek(&self) -> Option<&ExprTok> {
        self.toks.get(self.pos)
    }

    fn next(&mut self) -> Option<&ExprTok> {
        let t = self.toks.get(self.pos);
        if t.is_some() {
            self.pos += 1;
        }
        t
    }
}

fn tokenize_expr(s: &str) -> Result<Vec<ExprTok>, String> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        match b {
            b'#' => {
                out.push(ExprTok::Hash);
                i += 1;
            }
            b'[' => {
                out.push(ExprTok::LBracket);
                i += 1;
            }
            b']' => {
                out.push(ExprTok::RBracket);
                i += 1;
            }
            b'(' => {
                out.push(ExprTok::LParen);
                i += 1;
            }
            b')' => {
                out.push(ExprTok::RParen);
                i += 1;
            }
            b'+' => {
                out.push(ExprTok::Plus);
                i += 1;
            }
            b'-' => {
                out.push(ExprTok::Minus);
                i += 1;
            }
            b'*' => {
                out.push(ExprTok::Star);
                i += 1;
            }
            b'/' => {
                out.push(ExprTok::Slash);
                i += 1;
            }
            b'=' => {
                if i + 1 < bytes.len() && bytes[i + 1] == b'=' {
                    i += 2;
                } else {
                    i += 1;
                }
                out.push(ExprTok::EqEq);
            }
            b'<' => {
                if i + 1 < bytes.len() && bytes[i + 1] == b'>' {
                    out.push(ExprTok::Ne);
                    i += 2;
                } else if i + 1 < bytes.len() && bytes[i + 1] == b'=' {
                    out.push(ExprTok::Le);
                    i += 2;
                } else {
                    out.push(ExprTok::Lt);
                    i += 1;
                }
            }
            b'>' => {
                if i + 1 < bytes.len() && bytes[i + 1] == b'=' {
                    out.push(ExprTok::Ge);
                    i += 2;
                } else {
                    out.push(ExprTok::Gt);
                    i += 1;
                }
            }
            b'!' if i + 1 < bytes.len() && bytes[i + 1] == b'=' => {
                out.push(ExprTok::Ne);
                i += 2;
            }
            b'0'..=b'9' | b'.' => {
                let start = i;
                while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                    i += 1;
                }
                let val: f64 = s[start..i]
                    .parse()
                    .map_err(|_| format!("Invalid numeric literal '{}'", &s[start..i]))?;
                out.push(ExprTok::Num(val));
            }
            b'A'..=b'Z' | b'a'..=b'z' | b'_' => {
                let start = i;
                while i < bytes.len() && (bytes[i].is_ascii_alphabetic() || bytes[i] == b'_') {
                    i += 1;
                }
                let ident = s[start..i].to_ascii_uppercase();
                // Recognize Siemens R<n> and Okuma V<n>/VC<n> when immediately followed by digits.
                if (ident == "R" || ident == "V" || ident == "VC")
                    && i < bytes.len()
                    && bytes[i].is_ascii_digit()
                {
                    let dstart = i;
                    while i < bytes.len() && bytes[i].is_ascii_digit() {
                        i += 1;
                    }
                    if i == bytes.len() || !bytes[i].is_ascii_alphabetic() {
                        let idx: u32 = s[dstart..i]
                            .parse()
                            .map_err(|_| format!("Invalid variable index in '{}'", &s[start..i]))?;
                        if ident == "R" {
                            out.push(ExprTok::RVar(idx));
                        } else {
                            out.push(ExprTok::VVar(idx));
                        }
                        continue;
                    } else {
                        i = dstart;
                    }
                }
                out.push(ExprTok::Ident(ident));
            }
            other => {
                return Err(format!("Unexpected character '{}' in macro expression", other as char));
            }
        }
    }
    Ok(out)
}

#[derive(Debug, Clone)]
struct EvalContext {
    locals: Vec<HashMap<u32, f64>>,
    okuma_locals: Vec<HashMap<String, f64>>,
    common_vars: HashMap<u32, f64>,
    r_vars: HashMap<u32, f64>,
    v_vars: HashMap<u32, f64>,
    assigned_vars: HashSet<u32>,
    prog_xyz: [f64; 3],
    phys_xyz: [f64; 3],
    seeded_machine_xyz: Option<[f64; 3]>,
    abs_g90: bool,
    active_wcs: String,
    work_offsets: HashMap<String, [f64; 3]>,
    g52: [f64; 3],
    g68: Option<G68Transform>,
    unit_scale: f64,
    motion_mode: Option<i32>,
    spindle_on: bool,
    probe_active: bool,
    in_canned_cycle: bool,
    z_at_home: bool,
    any_non_home_z: bool,
    active_tool_t: Option<usize>,
    last_feed: Option<f64>,
    last_spindle_s: Option<f64>,
    operator_pauses: Vec<(usize, f64, String)>,
    probe_events: Vec<ProbeEmuEvent>,
}

impl EvalContext {
    fn new(opts: &ControlEmuOptions) -> Self {
        let mut common_vars = HashMap::new();
        let mut assigned_vars = HashSet::new();
        let mut seeded_machine = None;
        for (&k, &v) in &opts.initial_vars {
            common_vars.insert(k, v);
            assigned_vars.insert(k);
        }
        if opts.initial_vars.contains_key(&5021)
            || opts.initial_vars.contains_key(&5022)
            || opts.initial_vars.contains_key(&5023)
        {
            seeded_machine = Some([
                opts.initial_vars.get(&5021).copied().unwrap_or(0.0),
                opts.initial_vars.get(&5022).copied().unwrap_or(0.0),
                opts.initial_vars.get(&5023).copied().unwrap_or(opts.retract_z_mm),
            ]);
        }

        let mut work_offsets = HashMap::new();
        for p in 1..=6 {
            work_offsets.insert(format!("G{}", 53 + p), [0.0, 0.0, 0.0]);
        }
        for (k, v) in &opts.initial_work_offsets {
            work_offsets.insert(k.to_ascii_uppercase(), *v);
        }

        Self {
            locals: vec![HashMap::new()],
            okuma_locals: Vec::new(),
            common_vars,
            r_vars: HashMap::new(),
            v_vars: HashMap::new(),
            assigned_vars,
            prog_xyz: [0.0, 0.0, opts.retract_z_mm],
            phys_xyz: [0.0, 0.0, opts.retract_z_mm],
            seeded_machine_xyz: seeded_machine,
            abs_g90: true,
            active_wcs: "G54".into(),
            work_offsets,
            g52: [0.0, 0.0, 0.0],
            g68: None,
            unit_scale: 1.0,
            motion_mode: Some(0),
            spindle_on: false,
            probe_active: false,
            in_canned_cycle: false,
            z_at_home: false,
            any_non_home_z: false,
            active_tool_t: None,
            last_feed: None,
            last_spindle_s: None,
            operator_pauses: Vec::new(),
            probe_events: Vec::new(),
        }
    }

    fn read_var(&self, num: u32) -> f64 {
        match num {
            0 => 0.0,
            1..=33 => self
                .locals
                .last()
                .and_then(|m| m.get(&num).copied())
                .unwrap_or(0.0),
            5001 => self.prog_xyz[0],
            5002 => self.prog_xyz[1],
            5003 => self.prog_xyz[2],
            5021 => self
                .seeded_machine_xyz
                .map(|m| m[0])
                .unwrap_or(self.phys_xyz[0]),
            5022 => self
                .seeded_machine_xyz
                .map(|m| m[1])
                .unwrap_or(self.phys_xyz[1]),
            5023 => self
                .seeded_machine_xyz
                .map(|m| m[2])
                .unwrap_or(self.phys_xyz[2]),
            5041 => self.prog_xyz[0],
            5042 => self.prog_xyz[1],
            5043 => self.prog_xyz[2],
            4003 => {
                if self.abs_g90 {
                    90.0
                } else {
                    91.0
                }
            }
            4014 => self
                .active_wcs
                .strip_prefix('G')
                .and_then(|s| s.parse::<f64>().ok())
                .unwrap_or(54.0),
            _ => self.common_vars.get(&num).copied().unwrap_or(0.0),
        }
    }

    fn write_var(&mut self, num: u32, val: f64) {
        self.assigned_vars.insert(num);
        if (1..=33).contains(&num) {
            if let Some(top) = self.locals.last_mut() {
                top.insert(num, val);
            }
        } else {
            self.common_vars.insert(num, val);
        }
    }

    fn read_r(&self, idx: u32) -> f64 {
        self.r_vars.get(&idx).copied().unwrap_or(0.0)
    }

    fn write_r(&mut self, idx: u32, val: f64) {
        self.r_vars.insert(idx, val);
    }

    fn read_v(&self, idx: u32) -> f64 {
        self.v_vars.get(&idx).copied().unwrap_or(0.0)
    }

    fn write_v(&mut self, idx: u32, val: f64) {
        self.v_vars.insert(idx, val);
    }

    fn read_okuma_local(&self, name: &str) -> Option<f64> {
        let up = name.to_ascii_uppercase();
        self.okuma_locals.last().and_then(|m| m.get(&up).copied())
    }

    fn active_wo_offset(&self) -> [f64; 3] {
        self.work_offsets
            .get(&self.active_wcs)
            .copied()
            .unwrap_or([0.0, 0.0, 0.0])
    }
}

fn eval_bool_expr(s: &str, ctx: &EvalContext) -> Result<bool, String> {
    let v = eval_expr_str(s, ctx)?;
    Ok(v.abs() >= 1e-9)
}

fn eval_expr_str(s: &str, ctx: &EvalContext) -> Result<f64, String> {
    let toks = tokenize_expr(s)?;
    if toks.is_empty() {
        return Err("Empty Macro-B expression".into());
    }
    let mut p = ExprParser { toks: &toks, pos: 0 };
    let val = parse_logic(&mut p, ctx)?;
    if p.pos < p.toks.len() {
        return Err(format!("Unexpected trailing token in expression '{s}'"));
    }
    Ok(val)
}

fn parse_logic(p: &mut ExprParser<'_>, ctx: &EvalContext) -> Result<f64, String> {
    let mut lhs = parse_cmp(p, ctx)?;
    while let Some(ExprTok::Ident(kw)) = p.peek() {
        match kw.as_str() {
            "AND" => {
                p.next();
                let rhs = parse_cmp(p, ctx)?;
                lhs = if lhs.abs() >= 1e-9 && rhs.abs() >= 1e-9 {
                    1.0
                } else {
                    0.0
                };
            }
            "OR" => {
                p.next();
                let rhs = parse_cmp(p, ctx)?;
                lhs = if lhs.abs() >= 1e-9 || rhs.abs() >= 1e-9 {
                    1.0
                } else {
                    0.0
                };
            }
            "XOR" => {
                p.next();
                let rhs = parse_cmp(p, ctx)?;
                let lb = lhs.abs() >= 1e-9;
                let rb = rhs.abs() >= 1e-9;
                lhs = if lb ^ rb { 1.0 } else { 0.0 };
            }
            _ => break,
        }
    }
    Ok(lhs)
}

fn parse_cmp(p: &mut ExprParser<'_>, ctx: &EvalContext) -> Result<f64, String> {
    let mut lhs = parse_add(p, ctx)?;
    loop {
        let op = match p.peek() {
            Some(ExprTok::EqEq) => "EQ",
            Some(ExprTok::Ne) => "NE",
            Some(ExprTok::Gt) => "GT",
            Some(ExprTok::Ge) => "GE",
            Some(ExprTok::Lt) => "LT",
            Some(ExprTok::Le) => "LE",
            Some(ExprTok::Ident(kw)) => match kw.as_str() {
                "EQ" => "EQ",
                "NE" => "NE",
                "GT" => "GT",
                "GE" => "GE",
                "LT" => "LT",
                "LE" => "LE",
                _ => break,
            },
            _ => break,
        };
        p.next();
        let rhs = parse_add(p, ctx)?;
        let res = match op {
            "EQ" => (lhs - rhs).abs() < 1e-9,
            "NE" => (lhs - rhs).abs() >= 1e-9,
            "GT" => lhs > rhs + 1e-9,
            "GE" => lhs >= rhs - 1e-9,
            "LT" => lhs < rhs - 1e-9,
            "LE" => lhs <= rhs + 1e-9,
            _ => false,
        };
        lhs = if res { 1.0 } else { 0.0 };
    }
    Ok(lhs)
}

fn parse_add(p: &mut ExprParser<'_>, ctx: &EvalContext) -> Result<f64, String> {
    let mut lhs = parse_mul(p, ctx)?;
    loop {
        match p.peek() {
            Some(ExprTok::Plus) => {
                p.next();
                lhs += parse_mul(p, ctx)?;
            }
            Some(ExprTok::Minus) => {
                p.next();
                lhs -= parse_mul(p, ctx)?;
            }
            _ => break,
        }
    }
    Ok(lhs)
}

fn parse_mul(p: &mut ExprParser<'_>, ctx: &EvalContext) -> Result<f64, String> {
    let mut lhs = parse_unary(p, ctx)?;
    loop {
        match p.peek() {
            Some(ExprTok::Star) => {
                p.next();
                lhs *= parse_unary(p, ctx)?;
            }
            Some(ExprTok::Slash) => {
                p.next();
                let rhs = parse_unary(p, ctx)?;
                if rhs.abs() < 1e-12 {
                    return Err("Macro-B division by zero".into());
                }
                lhs /= rhs;
            }
            Some(ExprTok::Ident(kw)) if kw == "MOD" => {
                p.next();
                let rhs = parse_unary(p, ctx)?;
                if rhs.abs() < 1e-12 {
                    return Err("Macro-B MOD by zero".into());
                }
                lhs %= rhs;
            }
            _ => break,
        }
    }
    Ok(lhs)
}

fn parse_unary(p: &mut ExprParser<'_>, ctx: &EvalContext) -> Result<f64, String> {
    match p.peek() {
        Some(ExprTok::Plus) => {
            p.next();
            parse_unary(p, ctx)
        }
        Some(ExprTok::Minus) => {
            p.next();
            Ok(-parse_unary(p, ctx)?)
        }
        Some(ExprTok::Ident(kw)) if kw == "NOT" => {
            p.next();
            let v = parse_unary(p, ctx)?;
            Ok(if v.abs() < 1e-9 { 1.0 } else { 0.0 })
        }
        _ => parse_primary(p, ctx),
    }
}

fn parse_grouped(p: &mut ExprParser<'_>, ctx: &EvalContext) -> Result<f64, String> {
    match p.peek() {
        Some(ExprTok::LBracket) => parse_bracketed(p, ctx),
        Some(ExprTok::LParen) => {
            p.next();
            let v = parse_logic(p, ctx)?;
            match p.next() {
                Some(ExprTok::RParen) => Ok(v),
                _ => Err("Unclosed '(' in macro expression".into()),
            }
        }
        _ => Err("Expected '[' or '(' in macro expression".into()),
    }
}

fn parse_bracketed(p: &mut ExprParser<'_>, ctx: &EvalContext) -> Result<f64, String> {
    match p.next() {
        Some(ExprTok::LBracket) => {}
        _ => return Err("Expected '[' in Macro-B expression".into()),
    }
    let v = parse_logic(p, ctx)?;
    match p.next() {
        Some(ExprTok::RBracket) => Ok(v),
        _ => Err("Unclosed '[' in Macro-B expression".into()),
    }
}

fn parse_primary(p: &mut ExprParser<'_>, ctx: &EvalContext) -> Result<f64, String> {
    match p.peek().cloned() {
        Some(ExprTok::Num(v)) => {
            p.next();
            Ok(v)
        }
        Some(ExprTok::RVar(idx)) => {
            p.next();
            Ok(ctx.read_r(idx))
        }
        Some(ExprTok::VVar(idx)) => {
            p.next();
            Ok(ctx.read_v(idx))
        }
        Some(ExprTok::LBracket) => parse_bracketed(p, ctx),
        Some(ExprTok::LParen) => parse_grouped(p, ctx),
        Some(ExprTok::Hash) => {
            p.next();
            let var_num = match p.peek().cloned() {
                Some(ExprTok::Num(n)) => {
                    p.next();
                    n.round().max(0.0) as u32
                }
                Some(ExprTok::LBracket) => parse_bracketed(p, ctx)?.round().max(0.0) as u32,
                Some(ExprTok::Hash) => parse_primary(p, ctx)?.round().max(0.0) as u32,
                _ => return Err("Expected variable number after '#'".into()),
            };
            Ok(ctx.read_var(var_num))
        }
        Some(ExprTok::Ident(fn_name)) => {
            p.next();
            if fn_name == "R" && matches!(p.peek(), Some(ExprTok::LBracket)) {
                let idx = parse_bracketed(p, ctx)?.round().max(0.0) as u32;
                return Ok(ctx.read_r(idx));
            }
            if (fn_name == "V" || fn_name == "VC") && matches!(p.peek(), Some(ExprTok::LBracket)) {
                let idx = parse_bracketed(p, ctx)?.round().max(0.0) as u32;
                return Ok(ctx.read_v(idx));
            }
            if !matches!(p.peek(), Some(ExprTok::LBracket | ExprTok::LParen)) {
                if let Some(lv) = ctx.read_okuma_local(&fn_name) {
                    return Ok(lv);
                }
            }
            let arg = parse_grouped(p, ctx)?;
            match fn_name.as_str() {
                "ABS" => Ok(arg.abs()),
                "SQRT" => {
                    if arg < -1e-12 {
                        Err(format!("SQRT of negative value {arg:.4}"))
                    } else {
                        Ok(arg.max(0.0).sqrt())
                    }
                }
                "SIN" => Ok(arg.to_radians().sin()),
                "COS" => Ok(arg.to_radians().cos()),
                "TAN" => Ok(arg.to_radians().tan()),
                "ATAN" => {
                    if matches!(p.peek(), Some(ExprTok::Slash)) {
                        p.next();
                        let dx = parse_unary(p, ctx)?;
                        if arg.abs() < 1e-12 && dx.abs() < 1e-12 {
                            Ok(0.0)
                        } else {
                            Ok(arg.atan2(dx).to_degrees())
                        }
                    } else {
                        Ok(arg.atan().to_degrees())
                    }
                }
                "ROUND" => Ok(arg.round()),
                "FIX" | "TRUNC" => Ok(arg.trunc()),
                "FUP" => Ok(if arg >= 0.0 { arg.ceil() } else { arg.floor() }),
                other => Err(format!("Unsupported macro function '{other}'")),
            }
        }
        other => Err(format!("Unexpected token '{other:?}' in macro expression")),
    }
}

/// Check if an expression string references an unseeded hardware/probe feedback variable
/// (`#5021..#5023`, `#135`, `#136`, `#138`) directly or transitively via assigned vars.
fn expr_uses_unseeded_runtime_var(s: &str, ctx: &EvalContext) -> bool {
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'#' {
            i += 1;
            let start = i;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            if let Ok(v) = s[start..i].parse::<u32>() {
                if matches!(v, 5021 | 5022 | 5023 | 135 | 136 | 138) && !ctx.assigned_vars.contains(&v) {
                    return true;
                }
                // Also recognize derived variables used by ClearNC guided/inprocess probe guards
                if matches!(v, 101..=103 | 111..=115 | 131..=137 | 188 | 189)
                    && !ctx.assigned_vars.contains(&5021)
                    && !ctx.assigned_vars.contains(&135)
                    && !ctx.assigned_vars.contains(&138)
                {
                    return true;
                }
            }
        } else {
            i += 1;
        }
    }
    false
}

fn strip_comments_and_extract_label(raw: &str) -> RawLineRec {
    let trimmed = raw.trim();
    let mut rec = RawLineRec {
        orig_line_no: 0,
        label_n: None,
        str_label: None,
        code: String::new(),
        comments: Vec::new(),
        raw: raw.to_string(),
        has_paren_comment: false,
        is_percent: trimmed == "%",
        is_siemens_header: trimmed.len() >= 4 && trimmed[..4].eq_ignore_ascii_case("%_N_"),
        is_okuma_header: trimmed.starts_with('$') && trimmed.to_ascii_uppercase().ends_with(".MIN%"),
    };
    if trimmed.is_empty() || rec.is_percent || rec.is_siemens_header || rec.is_okuma_header {
        return rec;
    }

    // Separate (...) and ;... comments while preserving Siemens CYCLExxx(...) / TRAORI(...)
    let mut code = String::with_capacity(trimmed.len());
    let mut chars = trimmed.chars().peekable();
    while let Some(ch) = chars.next() {
        if ch == '(' {
            let trimmed_code = code.trim_end();
            let bytes = trimmed_code.as_bytes();
            let mut start = bytes.len();
            while start > 0 && (bytes[start - 1].is_ascii_alphanumeric() || bytes[start - 1] == b'_') {
                start -= 1;
            }
            let ident = trimmed_code[start..].to_ascii_uppercase();
            let is_siemens_call = (ident.starts_with("CYCLE")
                && ident.len() > 5
                && ident[5..].bytes().all(|b| b.is_ascii_digit()))
                || ident == "TRAORI";
            if is_siemens_call {
                code.push('(');
                let mut depth = 1i32;
                for c2 in chars.by_ref() {
                    code.push(c2);
                    if c2 == '(' {
                        depth += 1;
                    } else if c2 == ')' {
                        depth -= 1;
                        if depth == 0 {
                            break;
                        }
                    }
                }
            } else {
                rec.has_paren_comment = true;
                let mut cmt = String::new();
                for c2 in chars.by_ref() {
                    if c2 == ')' {
                        break;
                    }
                    cmt.push(c2);
                }
                rec.comments.push(cmt.trim().to_string());
                code.push(' ');
            }
        } else if ch == ';' {
            let rest: String = chars.collect();
            if !rest.trim().is_empty() {
                rec.comments.push(rest.trim().to_string());
            }
            break;
        } else {
            code.push(ch);
        }
    }

    let mut clean = code.trim().to_string();
    // Extract leading N<num>[:] sequence number if present
    let cbytes = clean.as_bytes();
    if !cbytes.is_empty() && (cbytes[0] == b'N' || cbytes[0] == b'n') {
        let mut idx = 1usize;
        while idx < cbytes.len() && cbytes[idx].is_ascii_digit() {
            idx += 1;
        }
        if idx > 1 && (idx == cbytes.len() || !cbytes[idx].is_ascii_alphabetic()) {
            if let Ok(nval) = clean[1..idx].parse::<u32>() {
                rec.label_n = Some(nval);
                let mut rest = &clean[idx..];
                if let Some(after_colon) = rest.strip_prefix(':') {
                    rest = after_colon;
                }
                clean = rest.trim_start().to_string();
            }
        }
    }

    // Extract Siemens <LABEL>: target if present (e.g. `LOOP_START:` or `SKIP1: G01 X10.`)
    if rec.str_label.is_none() {
        let cb = clean.as_bytes();
        if !cb.is_empty() && (cb[0].is_ascii_alphabetic() || cb[0] == b'_') {
            let mut idx = 1usize;
            while idx < cb.len() && (cb[idx].is_ascii_alphanumeric() || cb[idx] == b'_') {
                idx += 1;
            }
            if idx < cb.len() && cb[idx] == b':' {
                let lbl = clean[..idx].to_ascii_uppercase();
                rec.str_label = Some(lbl);
                clean = clean[idx + 1..].trim_start().to_string();
            }
        }
    }

    rec.code = clean;
    rec
}

fn parse_o_header(code: &str, allow_alnum: bool) -> Option<(Option<u32>, String)> {
    let up = code.trim().to_ascii_uppercase();
    let rest = up.strip_prefix('O')?;
    if rest.is_empty() {
        return None;
    }
    if rest.bytes().all(|b| b.is_ascii_digit()) {
        let n = rest.parse::<u32>().ok()?;
        return Some((Some(n), up));
    }
    if allow_alnum
        && rest.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
        && rest.len() <= 16
        && !matches!(
            up.as_str(),
            "OR" | "OFF" | "ON" | "ORIGIN" | "OK"
        )
    {
        return Some((None, up));
    }
    None
}

fn parse_sections(
    nc_text: &str,
    external_subs: &HashMap<u32, String>,
    dialect: ControllerDialect,
    program_key: &str,
    setup_idx: Option<usize>,
    issues: &mut Vec<GcodeVerifyIssue>,
) -> (Vec<Section>, HashMap<u32, usize>, HashMap<String, usize>) {
    let allow_alnum_o = dialect == ControllerDialect::OkumaOsp;
    let mut raw_records = Vec::new();
    for (idx0, raw) in nc_text.lines().enumerate() {
        let mut r = strip_comments_and_extract_label(raw);
        r.orig_line_no = idx0 + 1;
        raw_records.push(r);
    }

    let mut sections: Vec<Section> = Vec::new();
    let mut sub_map: HashMap<u32, usize> = HashMap::new();
    let mut str_sub_map: HashMap<String, usize> = HashMap::new();

    let mut cur_o: Option<u32> = None;
    let mut cur_o_name: Option<String> = None;
    let mut cur_lines: Vec<RawLineRec> = Vec::new();

    for r in raw_records {
        if let Some((o_num, o_name)) = parse_o_header(&r.code, allow_alnum_o) {
            if !cur_lines.is_empty() || cur_o.is_some() || cur_o_name.is_some() {
                let s_idx = sections.len();
                if let Some(prev_o) = cur_o {
                    sub_map.entry(prev_o).or_insert(s_idx);
                }
                if let Some(ref prev_name) = cur_o_name {
                    str_sub_map.entry(prev_name.clone()).or_insert(s_idx);
                }
                sections.push(build_section(
                    cur_o,
                    cur_o_name.take(),
                    cur_lines,
                    program_key,
                    setup_idx,
                    issues,
                ));
                cur_lines = Vec::new();
            }
            cur_o = o_num;
            cur_o_name = Some(o_name);
            cur_lines.push(r);
            continue;
        }
        cur_lines.push(r);
    }
    if !cur_lines.is_empty() || cur_o.is_some() || cur_o_name.is_some() {
        let s_idx = sections.len();
        if let Some(prev_o) = cur_o {
            sub_map.entry(prev_o).or_insert(s_idx);
        }
        if let Some(ref prev_name) = cur_o_name {
            str_sub_map.entry(prev_name.clone()).or_insert(s_idx);
        }
        sections.push(build_section(
            cur_o,
            cur_o_name,
            cur_lines,
            program_key,
            setup_idx,
            issues,
        ));
    }

    // Add external subprograms not already defined inline
    let mut ext_keys: Vec<u32> = external_subs.keys().copied().collect();
    ext_keys.sort_unstable();
    for o_num in ext_keys {
        if sub_map.contains_key(&o_num) {
            continue;
        }
        if let Some(sub_nc) = external_subs.get(&o_num) {
            let mut sub_lines = Vec::new();
            for (idx0, raw) in sub_nc.lines().enumerate() {
                let mut r = strip_comments_and_extract_label(raw);
                r.orig_line_no = idx0 + 1;
                sub_lines.push(r);
            }
            let s_idx = sections.len();
            sub_map.insert(o_num, s_idx);
            str_sub_map.entry(format!("O{o_num}")).or_insert(s_idx);
            sections.push(build_section(
                Some(o_num),
                Some(format!("O{o_num}")),
                sub_lines,
                program_key,
                setup_idx,
                issues,
            ));
        }
    }

    (sections, sub_map, str_sub_map)
}

fn parse_while_header(code: &str) -> Option<(&str, u32)> {
    let up = code.trim().to_ascii_uppercase();
    if !up.starts_with("WHILE") {
        return None;
    }
    let after_while = code.trim()[5..].trim_start();
    if !after_while.starts_with('[') {
        return None;
    }
    let bytes = after_while.as_bytes();
    let mut depth = 0i32;
    let mut close_idx = None;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'[' {
            depth += 1;
        } else if b == b']' {
            depth -= 1;
            if depth == 0 {
                close_idx = Some(i);
                break;
            }
        }
    }
    let close = close_idx?;
    let cond = &after_while[1..close];
    let rest = after_while[close + 1..].trim();
    let rest_up = rest.to_ascii_uppercase();
    let do_rest = rest_up.strip_prefix("DO")?.trim();
    let do_k = do_rest.parse::<u32>().ok()?;
    Some((cond, do_k))
}

fn parse_end_stmt(code: &str) -> Option<u32> {
    let up = code.trim().to_ascii_uppercase();
    let rest = up.strip_prefix("END")?.trim();
    if rest.is_empty() || !rest.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    rest.parse::<u32>().ok()
}

fn parse_siemens_while_header(code: &str) -> Option<&str> {
    let trimmed = code.trim();
    if parse_while_header(trimmed).is_some() {
        return None;
    }
    let up = trimmed.to_ascii_uppercase();
    if up.starts_with("WHILE") {
        let rest = &trimmed[5..];
        if rest.starts_with(|c: char| c.is_ascii_whitespace() || c == '(' || c == '[') {
            let cond = rest.trim();
            if !cond.is_empty() {
                return Some(cond);
            }
        }
    }
    None
}

fn parse_siemens_endwhile(code: &str) -> bool {
    code.trim().eq_ignore_ascii_case("ENDWHILE")
}

fn parse_siemens_repeat(code: &str) -> bool {
    code.trim().eq_ignore_ascii_case("REPEAT")
}

fn parse_siemens_until(code: &str) -> Option<&str> {
    let trimmed = code.trim();
    let up = trimmed.to_ascii_uppercase();
    if up.starts_with("UNTIL") {
        let rest = &trimmed[5..];
        if rest.starts_with(|c: char| c.is_ascii_whitespace() || c == '(' || c == '[') {
            let cond = rest.trim();
            if !cond.is_empty() {
                return Some(cond);
            }
        }
    }
    None
}

enum SiemensIf<'a> {
    Block { cond: &'a str },
    Goto { cond: &'a str, forward: Option<bool>, label: String },
}

fn parse_siemens_goto_stmt(code: &str) -> Option<(Option<bool>, String)> {
    let trimmed = code.trim();
    let up = trimmed.to_ascii_uppercase();
    let (forward, rest) = if let Some(r) = up.strip_prefix("GOTOF") {
        if r.starts_with(|c: char| c.is_ascii_whitespace()) {
            (Some(true), r.trim())
        } else {
            return None;
        }
    } else if let Some(r) = up.strip_prefix("GOTOB") {
        if r.starts_with(|c: char| c.is_ascii_whitespace()) {
            (Some(false), r.trim())
        } else {
            return None;
        }
    } else {
        return None;
    };
    let lbl = rest.trim();
    if lbl.is_empty() || !lbl.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_') {
        return None;
    }
    Some((forward, lbl.to_string()))
}

fn parse_siemens_if(code: &str) -> Option<SiemensIf<'_>> {
    let trimmed = code.trim();
    if parse_if_stmt(trimmed).is_some() {
        return None;
    }
    let up = trimmed.to_ascii_uppercase();
    if !up.starts_with("IF") {
        return None;
    }
    let after = trimmed[2..].trim_start();
    let rest_after_if = if after.is_empty()
        || !trimmed[2..].starts_with(|c: char| c.is_ascii_whitespace() || c == '(' || c == '[')
    {
        return None;
    } else {
        after
    };
    // Skip Siemens system variable conditions (`$`, `_OVR`) handled elsewhere
    let up_after = rest_after_if.to_ascii_uppercase();
    if let Some(pos_goto) = up_after.find(" GOTOF ").or_else(|| up_after.find(" GOTOB ")) {
        let cond = rest_after_if[..pos_goto].trim();
        let goto_part = rest_after_if[pos_goto..].trim();
        if let Some((forward, label)) = parse_siemens_goto_stmt(goto_part) {
            return Some(SiemensIf::Goto {
                cond,
                forward,
                label,
            });
        }
    }
    Some(SiemensIf::Block {
        cond: rest_after_if.trim(),
    })
}

fn parse_okuma_call(code: &str) -> Option<(String, Vec<(String, String)>)> {
    let trimmed = code.trim();
    let up = trimmed.to_ascii_uppercase();
    let rest = up.strip_prefix("CALL")?;
    if !rest.starts_with(|c: char| c.is_ascii_whitespace()) {
        return None;
    }
    let orig_rest = trimmed[4..].trim();
    let mut parts = orig_rest.split_whitespace();
    let target = parts.next()?.to_ascii_uppercase();
    if !target.starts_with('O') || target.len() < 2 {
        return None;
    }
    let mut args = Vec::new();
    for tok in parts {
        if let Some((k, v)) = tok.split_once('=') {
            let key = k.trim().to_ascii_uppercase();
            let val = v.trim().to_string();
            if !key.is_empty() && !val.is_empty() {
                args.push((key, val));
            }
        }
    }
    Some((target, args))
}

fn build_section(
    o_num: Option<u32>,
    o_name: Option<String>,
    lines: Vec<RawLineRec>,
    program_key: &str,
    setup_idx: Option<usize>,
    issues: &mut Vec<GcodeVerifyIssue>,
) -> Section {
    let mut n_labels = HashMap::new();
    let mut str_labels = HashMap::new();
    let mut while_to_end = HashMap::new();
    let mut end_to_while = HashMap::new();
    let mut if_to_else = HashMap::new();
    let mut if_to_endif = HashMap::new();
    let mut else_to_endif = HashMap::new();
    let mut s_while_to_endwhile = HashMap::new();
    let mut endwhile_to_s_while = HashMap::new();
    let mut until_to_repeat = HashMap::new();

    let mut loop_stack: Vec<(usize, u32, usize)> = Vec::new();
    let mut s_if_stack: Vec<(usize, Option<usize>, usize)> = Vec::new();
    let mut s_while_stack: Vec<(usize, usize)> = Vec::new();
    let mut s_repeat_stack: Vec<(usize, usize)> = Vec::new();

    for (pc, r) in lines.iter().enumerate() {
        if let Some(n) = r.label_n {
            n_labels.entry(n).or_insert(pc);
        }
        if let Some(ref lbl) = r.str_label {
            str_labels.entry(lbl.clone()).or_insert(pc);
        }
        let code_t = r.code.trim();
        let code_up = code_t.to_ascii_uppercase();
        if let Some((_, do_k)) = parse_while_header(code_t) {
            loop_stack.push((pc, do_k, r.orig_line_no));
        } else if let Some(end_k) = parse_end_stmt(code_t) {
            if let Some((w_pc, w_k, _w_line)) = loop_stack.pop() {
                if w_k != end_k {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "macro_loop_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: r.orig_line_no,
                        message: format!("Mismatched Macro-B loop END {end_k} for WHILE ... DO {w_k}."),
                        hint: Some(format!("Use END {w_k} to close DO {w_k}.")),
                        setup_index: setup_idx,
                        source_line: None,
                    });
                }
                while_to_end.insert(w_pc, pc);
                end_to_while.insert(pc, w_pc);
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "macro_loop_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: r.orig_line_no,
                    message: format!("Unmatched Macro-B loop END {end_k} with no preceding WHILE ... DO {end_k}."),
                    hint: None,
                    setup_index: setup_idx,
                    source_line: None,
                });
            }
        } else if parse_siemens_while_header(code_t).is_some() {
            s_while_stack.push((pc, r.orig_line_no));
        } else if parse_siemens_endwhile(code_t) {
            if let Some((w_pc, _)) = s_while_stack.pop() {
                s_while_to_endwhile.insert(w_pc, pc);
                endwhile_to_s_while.insert(pc, w_pc);
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "macro_loop_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: r.orig_line_no,
                    message: "Unmatched Siemens ENDWHILE with no preceding WHILE.".into(),
                    hint: None,
                    setup_index: setup_idx,
                    source_line: None,
                });
            }
        } else if parse_siemens_repeat(code_t) {
            s_repeat_stack.push((pc, r.orig_line_no));
        } else if parse_siemens_until(code_t).is_some() {
            if let Some((rep_pc, _)) = s_repeat_stack.pop() {
                until_to_repeat.insert(pc, rep_pc);
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "macro_loop_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: r.orig_line_no,
                    message: "Unmatched Siemens UNTIL with no preceding REPEAT.".into(),
                    hint: None,
                    setup_index: setup_idx,
                    source_line: None,
                });
            }
        } else if code_up == "ELSE" {
            if let Some(top) = s_if_stack.last_mut() {
                top.1 = Some(pc);
                if_to_else.insert(top.0, pc);
            }
        } else if code_up == "ENDIF" {
            if let Some((if_pc, else_pc_opt, _)) = s_if_stack.pop() {
                if_to_endif.insert(if_pc, pc);
                if let Some(epc) = else_pc_opt {
                    else_to_endif.insert(epc, pc);
                }
            }
        } else if !code_up.contains('$') && !code_up.contains("_OVR") {
            if let Some(SiemensIf::Block { .. }) = parse_siemens_if(code_t) {
                // Only treat as structured IF block when a matching ENDIF exists later in this section
                if lines[pc + 1..]
                    .iter()
                    .any(|lr| lr.code.trim().eq_ignore_ascii_case("ENDIF"))
                {
                    s_if_stack.push((pc, None, r.orig_line_no));
                }
            }
        }
    }

    for (_w_pc, w_k, w_line) in loop_stack {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC02".into(),
            severity: Severity::Error,
            rule: "macro_loop_mismatch".into(),
            program_key: program_key.into(),
            gcode_line: w_line,
            message: format!("Unclosed Macro-B WHILE ... DO {w_k} loop (missing END {w_k})."),
            hint: Some(format!("Close the loop with END {w_k}.")),
            setup_index: setup_idx,
            source_line: None,
        });
    }
    for (_w_pc, w_line) in s_while_stack {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC02".into(),
            severity: Severity::Error,
            rule: "macro_loop_mismatch".into(),
            program_key: program_key.into(),
            gcode_line: w_line,
            message: "Unclosed Siemens WHILE loop (missing ENDWHILE).".into(),
            hint: Some("Close the loop with ENDWHILE.".into()),
            setup_index: setup_idx,
            source_line: None,
        });
    }
    for (_r_pc, r_line) in s_repeat_stack {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC02".into(),
            severity: Severity::Error,
            rule: "macro_loop_mismatch".into(),
            program_key: program_key.into(),
            gcode_line: r_line,
            message: "Unclosed Siemens REPEAT loop (missing UNTIL).".into(),
            hint: Some("Close the loop with UNTIL <cond>.".into()),
            setup_index: setup_idx,
            source_line: None,
        });
    }

    Section {
        o_num,
        o_name,
        lines,
        n_labels,
        str_labels,
        while_to_end,
        end_to_while,
        if_to_else,
        if_to_endif,
        else_to_endif,
        s_while_to_endwhile,
        endwhile_to_s_while,
        until_to_repeat,
    }
}

/// Split an `IF [<cond>] GOTO <N>` or `IF [<cond>] THEN <stmt>` statement.
enum IfBranch<'a> {
    Goto { cond: &'a str, target_n: u32 },
    Then { cond: &'a str, stmt: &'a str },
}

fn parse_if_stmt(code: &str) -> Option<IfBranch<'_>> {
    let trimmed = code.trim();
    let up = trimmed.to_ascii_uppercase();
    if !up.starts_with("IF") {
        return None;
    }
    let after_if = trimmed[2..].trim_start();
    if !after_if.starts_with('[') {
        return None;
    }
    let bytes = after_if.as_bytes();
    let mut depth = 0i32;
    let mut close_idx = None;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'[' {
            depth += 1;
        } else if b == b']' {
            depth -= 1;
            if depth == 0 {
                close_idx = Some(i);
                break;
            }
        }
    }
    let close = close_idx?;
    let cond = &after_if[1..close];
    let rest = after_if[close + 1..].trim();
    let rest_up = rest.to_ascii_uppercase();
    if let Some(g_rest) = rest_up.strip_prefix("GOTO") {
        let target_s = g_rest.trim().trim_start_matches('N');
        let n = target_s.parse::<u32>().ok()?;
        return Some(IfBranch::Goto { cond, target_n: n });
    }
    if let Some(t_rest) = rest_up.strip_prefix("THEN") {
        let offset = rest.len() - t_rest.len();
        return Some(IfBranch::Then {
            cond,
            stmt: rest[offset..].trim(),
        });
    }
    // Okuma OSP shorthand: `IF [cond] N<seq>` without explicit GOTO
    if let Some(n_rest) = rest_up.strip_prefix('N') {
        if !n_rest.is_empty() && n_rest.bytes().all(|b| b.is_ascii_digit()) {
            let n = n_rest.parse::<u32>().ok()?;
            return Some(IfBranch::Goto { cond, target_n: n });
        }
    }
    None
}

enum AssignTarget<'a> {
    MacroB(&'a str),
    SiemensR(&'a str),
    OkumaV(&'a str),
}

fn parse_named_assignment(code: &str) -> Option<(AssignTarget<'_>, &str)> {
    let trimmed = code.trim();
    if trimmed.starts_with('#') {
        let (lhs, rhs) = parse_assignment(trimmed)?;
        return Some((AssignTarget::MacroB(lhs), rhs));
    }
    // Check `R<n> = ...`, `R[<expr>] = ...`, `V<n> = ...`, `VC<n> = ...`, `V[<expr>] = ...`, `VC[<expr>] = ...`
    let mut depth = 0i32;
    let mut eq_pos = None;
    for (i, ch) in trimmed.char_indices() {
        match ch {
            '[' | '(' => depth += 1,
            ']' | ')' => depth -= 1,
            '=' if depth == 0 => {
                // Reject `==` comparisons
                if trimmed[i + 1..].starts_with('=') {
                    return None;
                }
                eq_pos = Some(i);
                break;
            }
            _ => {}
        }
    }
    let eq = eq_pos?;
    let lhs = trimmed[..eq].trim();
    let rhs = trimmed[eq + 1..].trim();
    if lhs.is_empty() || rhs.is_empty() {
        return None;
    }
    let lhs_up = lhs.to_ascii_uppercase();
    if let Some(rest) = lhs_up.strip_prefix('R') {
        if (!rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()))
            || rest.starts_with('[')
        {
            return Some((AssignTarget::SiemensR(&lhs[1..]), rhs));
        }
    }
    if let Some(rest) = lhs_up.strip_prefix("VC") {
        if (!rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()))
            || rest.starts_with('[')
        {
            return Some((AssignTarget::OkumaV(&lhs[2..]), rhs));
        }
    }
    if let Some(rest) = lhs_up.strip_prefix('V') {
        if (!rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()))
            || rest.starts_with('[')
        {
            return Some((AssignTarget::OkumaV(&lhs[1..]), rhs));
        }
    }
    None
}

fn eval_indexed_var(suffix: &str, ctx: &EvalContext) -> Result<u32, String> {
    let t = suffix.trim();
    if t.starts_with('[') {
        let v = eval_expr_str(t, ctx)?;
        Ok(v.round().max(0.0) as u32)
    } else {
        t.parse::<u32>()
            .map_err(|_| format!("Invalid variable index '{suffix}'"))
    }
}

fn parse_goto_stmt(code: &str) -> Option<u32> {
    let up = code.trim().to_ascii_uppercase();
    let rest = up.strip_prefix("GOTO")?.trim();
    let num_s = rest.trim_start_matches('N');
    if num_s.is_empty() || !num_s.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    num_s.parse::<u32>().ok()
}

fn parse_assignment(code: &str) -> Option<(&str, &str)> {
    let trimmed = code.trim();
    if !trimmed.starts_with('#') {
        return None;
    }
    let mut depth = 0i32;
    for (i, ch) in trimmed.char_indices() {
        match ch {
            '[' => depth += 1,
            ']' => depth -= 1,
            '=' if depth == 0 => {
                let lhs = trimmed[..i].trim();
                let rhs = trimmed[i + 1..].trim();
                return Some((lhs, rhs));
            }
            _ => {}
        }
    }
    None
}

fn eval_lhs_var_num(lhs: &str, ctx: &EvalContext) -> Result<u32, String> {
    let t = lhs.trim();
    let rest = t.strip_prefix('#').ok_or_else(|| format!("Invalid variable target '{lhs}'"))?;
    if rest.starts_with('[') {
        let v = eval_expr_str(rest, ctx)?;
        Ok(v.round().max(0.0) as u32)
    } else {
        rest.parse::<u32>()
            .map_err(|_| format!("Invalid variable number '#{rest}'"))
    }
}

fn block_needs_expr_eval(code: &str, allow_named_eq: bool) -> bool {
    if code.contains('#') || code.contains('[') {
        return true;
    }
    if !allow_named_eq || !code.contains('=') {
        return false;
    }
    let trimmed = code.trim_start();
    let up = trimmed.to_ascii_uppercase();
    if up.starts_with("CYCLE") || up.starts_with("TRAORI") || up.starts_with('$') {
        return false;
    }
    // Trigger on `AXIS=<anything>` for axis/feed/spindle words (including plain `Z=25.`),
    // while leaving Siemens literal parameters (`CR=5.`, `LIMS=3000`, etc.) to the lexer.
    for tok in trimmed.split_whitespace() {
        if let Some((lhs, rhs)) = tok.split_once('=') {
            let l_up = lhs.trim().to_ascii_uppercase();
            let r = rhs.trim();
            if r.is_empty() {
                continue;
            }
            if matches!(
                l_up.as_str(),
                "X" | "Y" | "Z" | "U" | "W" | "A" | "B" | "C" | "I" | "J" | "K" | "F" | "S" | "P" | "Q"
            ) || r.parse::<f64>().is_err()
            {
                return true;
            }
        }
    }
    false
}

/// Evaluate all NC address words on a block (resolving `#var`, `[expr]`, and Siemens/Okuma `=expr` values)
/// into a concrete `ParsedLine` and resolved numeric word list.
fn eval_nc_words(
    code: &str,
    line_no: usize,
    program_key: &str,
    setup_idx: Option<usize>,
    syntax: DialectSyntax,
    ctx: &EvalContext,
    issues: &mut Vec<GcodeVerifyIssue>,
) -> (ParsedLine, Vec<(bool, char, f64, String)>) {
    let allow_named_eq = matches!(
        syntax,
        DialectSyntax::SiemensSinumerik | DialectSyntax::OkumaOsp
    );
    // Fast path: if no macro/expression tokens exist, use `lexer::parse_gcode_line_with_syntax` directly.
    if !block_needs_expr_eval(code, allow_named_eq) {
        let pl = parse_gcode_line_with_syntax(line_no, code, program_key, setup_idx, syntax, issues);
        return (pl, Vec::new());
    }

    // Resolve `#...`, `[...]`, and `=<expr>` expressions on each address word into plain numbers
    let mut resolved = String::with_capacity(code.len() + 16);
    let mut words_out: Vec<(bool, char, f64, String)> = Vec::new();
    let bytes = code.as_bytes();
    let mut i = 0usize;

    while i < bytes.len() {
        if bytes[i].is_ascii_whitespace() {
            resolved.push(' ');
            i += 1;
            continue;
        }
        let is_comma = bytes[i] == b',';
        if is_comma {
            resolved.push(',');
            i += 1;
        }
        if i >= bytes.len() || !bytes[i].is_ascii_alphabetic() {
            let bad = if i < bytes.len() { bytes[i] as char } else { ' ' };
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_syntax_error".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: format!("Unexpected token '{bad}' in NC block '{code}'."),
                hint: None,
                setup_index: setup_idx,
                source_line: None,
            });
            break;
        }
        let letter = (bytes[i] as char).to_ascii_uppercase();
        i += 1;
        // Handle Siemens/Okuma `AXIS=<expr>` (e.g. `X=R1`, `Z=-R2*2`, `X=V1+2.5`, `F=R3`)
        let eq_prefix = allow_named_eq && i < bytes.len() && bytes[i] == b'=';
        if eq_prefix {
            i += 1;
        }
        let val_start = i;
        // Consume expression / number / #var for this word
        let mut bracket_depth = 0i32;
        let mut paren_depth = 0i32;
        while i < bytes.len() {
            let b = bytes[i];
            if b == b'[' {
                bracket_depth += 1;
                i += 1;
            } else if b == b']' {
                bracket_depth -= 1;
                i += 1;
            } else if b == b'(' {
                paren_depth += 1;
                i += 1;
            } else if b == b')' {
                paren_depth -= 1;
                i += 1;
            } else if bracket_depth > 0 || paren_depth > 0 {
                i += 1;
            } else if eq_prefix {
                if b.is_ascii_whitespace() || b == b',' {
                    break;
                }
                i += 1;
            } else if b.is_ascii_whitespace() || b == b',' || b.is_ascii_alphabetic() {
                break;
            } else {
                i += 1;
            }
        }
        let raw_val = code[val_start..i].trim();
        let val = if eq_prefix || raw_val.contains('#') || raw_val.contains('[') {
            match eval_expr_str(raw_val, ctx) {
                Ok(v) => v,
                Err(err) => {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "macro_eval_error".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Macro expression error on '{letter}{raw_val}': {err}"),
                        hint: None,
                        setup_index: setup_idx,
                        source_line: None,
                    });
                    0.0
                }
            }
        } else {
            raw_val.parse::<f64>().unwrap_or(0.0)
        };
        let formatted = if matches!(letter, 'G' | 'M' | 'T' | 'H' | 'D' | 'O' | 'N' | 'L')
            && (val - val.round()).abs() < 1e-6
        {
            format!("{}", val.round() as i64)
        } else {
            fmt_modal(val)
        };
        if is_comma {
            resolved.push(letter);
            resolved.push_str(&formatted);
        } else {
            if !resolved.is_empty() && !resolved.ends_with(' ') {
                resolved.push(' ');
            }
            resolved.push(letter);
            resolved.push_str(&formatted);
        }
        words_out.push((is_comma, letter, val, formatted));
    }

    let pl = parse_gcode_line_with_syntax(line_no, &resolved, program_key, setup_idx, syntax, issues);
    (pl, words_out)
}

fn format_resolved_block(
    orig_code: &str,
    pl: &ParsedLine,
    comments: &[String],
    phys_x: Option<f64>,
    phys_y: Option<f64>,
    phys_z: Option<f64>,
    rot_i: Option<f64>,
    rot_j: Option<f64>,
    resolved_r: Option<f64>,
    force_g90: bool,
) -> String {
    // If no coordinate transformation or G91 resolution was needed and no macro vars were used,
    // keep clean resolved string.
    let has_named_eval = orig_code.contains('=')
        && !orig_code.trim_start().to_ascii_uppercase().starts_with("CYCLE")
        && !orig_code.trim_start().to_ascii_uppercase().starts_with("TRAORI")
        && !orig_code.trim_start().starts_with('$');
    if !orig_code.contains('#')
        && !orig_code.contains('[')
        && !has_named_eval
        && phys_x.is_none()
        && phys_y.is_none()
        && phys_z.is_none()
        && rot_i.is_none()
        && rot_j.is_none()
        && resolved_r.is_none()
        && !force_g90
    {
        return orig_code.trim().to_string();
    }

    let mut parts: Vec<String> = Vec::new();
    for &g in &pl.g_codes {
        let g_out = if force_g90 && g == 91 { 90 } else { g };
        parts.push(format!("G{g_out:02}"));
    }
    for &(maj, min) in &pl.g_sub_codes {
        parts.push(format!("G{maj}.{min}"));
    }
    if let Some(t) = pl.t {
        parts.push(format!("T{t:02}"));
    }
    for &m in &pl.m_codes {
        parts.push(format!("M{m:02}"));
    }
    if let Some(h) = pl.h {
        parts.push(format!("H{h:02}"));
    }
    if let Some(d) = pl.d {
        if (d - d.round()).abs() < 1e-6 {
            parts.push(format!("D{:02}", d.round() as i64));
        } else {
            parts.push(format!("D{}", fmt_modal(d)));
        }
    }
    if let Some(p) = pl.p {
        if (p - p.round()).abs() < 1e-6 {
            parts.push(format!("P{}", p.round() as i64));
        } else {
            parts.push(format!("P{}", fmt_modal(p)));
        }
    }
    if let Some(l) = pl.l {
        parts.push(format!("L{l}"));
    }
    if let Some(q) = pl.q {
        parts.push(format!("Q{}", fmt_modal(q)));
    }
    if let Some(x) = phys_x.or(pl.x) {
        parts.push(format!("X{}", fmt_modal(x)));
    }
    if let Some(y) = phys_y.or(pl.y) {
        parts.push(format!("Y{}", fmt_modal(y)));
    }
    if let Some(z) = phys_z.or(pl.z) {
        parts.push(format!("Z{}", fmt_modal(z)));
    }
    if let Some(u) = pl.u {
        parts.push(format!("U{}", fmt_modal(u)));
    }
    if let Some(w) = pl.w {
        parts.push(format!("W{}", fmt_modal(w)));
    }
    if let Some(a) = pl.a {
        parts.push(format!("A{}", fmt_modal(a)));
    }
    if let Some(b) = pl.b {
        parts.push(format!("B{}", fmt_modal(b)));
    }
    if let Some(c) = pl.c {
        parts.push(format!("C{}", fmt_modal(c)));
    }
    if let Some(iv) = rot_i.or(pl.i) {
        parts.push(format!("I{}", fmt_modal(iv)));
    }
    if let Some(jv) = rot_j.or(pl.j) {
        parts.push(format!("J{}", fmt_modal(jv)));
    }
    if let Some(kv) = pl.k {
        parts.push(format!("K{}", fmt_modal(kv)));
    }
    if let Some(rv) = resolved_r.or(pl.r) {
        parts.push(format!("R{}", fmt_modal(rv)));
    }
    if let Some(cr) = pl.cr {
        parts.push(format!("CR={}", fmt_modal(cr)));
    }
    if let Some(s) = pl.s {
        parts.push(format!("S{}", s.round() as i64));
    }
    if let Some(f) = pl.f {
        parts.push(format!("F{}", fmt_modal(f)));
    }
    for (ch, v) in &pl.comma_words {
        parts.push(format!(",{ch}{}", fmt_modal(*v)));
    }
    if let Some(cmt) = comments.first() {
        if !cmt.is_empty() {
            parts.push(format!("({cmt})"));
        }
    }
    parts.join(" ")
}

#[derive(Debug, Clone)]
struct CallFrame {
    return_sec: usize,
    return_pc: usize,
    target_sec: usize,
    remaining_loops: u32,
    pushed_local_scope: bool,
    pushed_okuma_scope: bool,
}

pub fn emulate_program(nc_text: &str, opts: &ControlEmuOptions) -> ControlEmuResult {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let syntax = DialectSyntax::from_dialect(opts.dialect);
    let is_siemens = opts.dialect == ControllerDialect::Siemens840d;
    let is_okuma = opts.dialect == ControllerDialect::OkumaOsp;
    let is_brother = opts.dialect == ControllerDialect::BrotherSpeedio;

    let (sections, sub_map, str_sub_map) = parse_sections(
        nc_text,
        &opts.external_subprograms,
        opts.dialect,
        &opts.program_key,
        opts.setup_index,
        &mut issues,
    );

    if sections.is_empty() {
        return ControlEmuResult {
            ok: issues.iter().all(|i| i.severity != Severity::Error),
            blocks: Vec::new(),
            resolved_gcode: String::new(),
            issues,
            steps_executed: 0,
            final_vars: HashMap::new(),
            r_vars: HashMap::new(),
            v_vars: HashMap::new(),
            work_offsets: opts.initial_work_offsets.clone(),
            probe_events: Vec::new(),
            operator_pauses: Vec::new(),
        };
    }

    let mut ctx = EvalContext::new(opts);
    let mut blocks: Vec<EmulatedBlock> = Vec::new();
    let mut call_stack: Vec<CallFrame> = Vec::new();

    let mut cur_sec: usize = 0;
    let mut pc: usize = 0;
    let mut steps: usize = 0;
    let mut halted = false;

    while !halted {
        if cur_sec >= sections.len() {
            break;
        }
        let sec = &sections[cur_sec];
        if pc >= sec.lines.len() {
            if let Some(top) = call_stack.last_mut() {
                if top.remaining_loops > 1 {
                    top.remaining_loops -= 1;
                    pc = 0;
                    continue;
                } else {
                    let frame = call_stack.pop().expect("call stack non-empty");
                    if frame.pushed_local_scope && ctx.locals.len() > 1 {
                        ctx.locals.pop();
                    }
                    if frame.pushed_okuma_scope && !ctx.okuma_locals.is_empty() {
                        ctx.okuma_locals.pop();
                    }
                    cur_sec = frame.return_sec;
                    pc = frame.return_pc;
                    continue;
                }
            } else {
                break;
            }
        }

        steps += 1;
        if steps > opts.max_steps {
            let line_no = sec.lines[pc].orig_line_no;
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC02".into(),
                severity: Severity::Error,
                rule: "macro_runaway_loop".into(),
                program_key: opts.program_key.clone(),
                gcode_line: line_no,
                message: format!(
                    "Macro-B emulator fuel limit exceeded ({} steps): probable infinite WHILE/GOTO loop or unbounded recursion.",
                    opts.max_steps
                ),
                hint: Some("Check WHILE loop termination conditions and GOTO/M98 flow.".into()),
                setup_index: opts.setup_index,
                source_line: None,
            });
            break;
        }

        let rec = &sec.lines[pc];
        let line_no = rec.orig_line_no;

        // Pass through structural headers & comments cleanly
        if rec.is_percent || rec.is_siemens_header || rec.is_okuma_header {
            let pl = parse_gcode_line_with_syntax(
                line_no,
                &rec.raw,
                &opts.program_key,
                opts.setup_index,
                syntax,
                &mut issues,
            );
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: rec.raw.trim().to_string(),
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: false,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                call_depth: call_stack.len(),
            });
            pc += 1;
            continue;
        }

        if rec.code.is_empty() {
            if !rec.comments.is_empty() || rec.label_n.is_some() {
                let mut pl = ParsedLine::default();
                pl.comments = rec.comments.clone();
                pl.has_paren_comment = rec.has_paren_comment;
                blocks.push(EmulatedBlock {
                    source_gcode_line: line_no,
                    rendered_line: rec.raw.trim().to_string(),
                    parsed: pl,
                    comments: rec.comments.clone(),
                    is_machine_coords: false,
                    probe_active: ctx.probe_active,
                    active_work_offset: ctx.active_wcs.clone(),
                    g52_shift: ctx.g52,
                    g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                    call_depth: call_stack.len(),
                });
            }
            pc += 1;
            continue;
        }

        let code_up = rec.code.trim().to_ascii_uppercase();

        // Program section header O<nnnn> (or Okuma O<alnum>)
        if parse_o_header(&rec.code, is_okuma).is_some() {
            let pl = parse_gcode_line_with_syntax(
                line_no,
                &rec.raw,
                &opts.program_key,
                opts.setup_index,
                syntax,
                &mut issues,
            );
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: rec.raw.trim().to_string(),
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: false,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                call_depth: call_stack.len(),
            });
            pc += 1;
            continue;
        }

        // Siemens native `$TC_DP12` / system-var `IF ABS(_OVR[16])...` lines
        if is_siemens
            && (rec.code.trim_start().starts_with('$')
                || ((code_up.starts_with("IF ") || code_up.starts_with("IF("))
                    && (code_up.contains('$') || code_up.contains("_OVR"))))
        {
            pc += 1;
            continue;
        }

        // Siemens structured control flow: WHILE/ENDWHILE, REPEAT/UNTIL, IF/ELSE/ENDIF, GOTOF/GOTOB
        if is_siemens {
            if let Some(cond_str) = parse_siemens_while_header(&rec.code) {
                match eval_bool_expr(cond_str, &ctx) {
                    Ok(true) => pc += 1,
                    Ok(false) => {
                        if let Some(&end_pc) = sec.s_while_to_endwhile.get(&pc) {
                            pc = end_pc + 1;
                        } else {
                            halted = true;
                        }
                    }
                    Err(err) => {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "macro_eval_error".into(),
                            program_key: opts.program_key.clone(),
                            gcode_line: line_no,
                            message: format!("Siemens WHILE condition error: {err}"),
                            hint: None,
                            setup_index: opts.setup_index,
                            source_line: None,
                        });
                        halted = true;
                    }
                }
                continue;
            }
            if parse_siemens_endwhile(&rec.code) {
                if let Some(&w_pc) = sec.endwhile_to_s_while.get(&pc) {
                    pc = w_pc;
                } else {
                    halted = true;
                }
                continue;
            }
            if parse_siemens_repeat(&rec.code) {
                pc += 1;
                continue;
            }
            if let Some(cond_str) = parse_siemens_until(&rec.code) {
                match eval_bool_expr(cond_str, &ctx) {
                    Ok(true) => pc += 1,
                    Ok(false) => {
                        if let Some(&rep_pc) = sec.until_to_repeat.get(&pc) {
                            pc = rep_pc + 1;
                        } else {
                            halted = true;
                        }
                    }
                    Err(err) => {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "macro_eval_error".into(),
                            program_key: opts.program_key.clone(),
                            gcode_line: line_no,
                            message: format!("Siemens UNTIL condition error: {err}"),
                            hint: None,
                            setup_index: opts.setup_index,
                            source_line: None,
                        });
                        halted = true;
                    }
                }
                continue;
            }
            if code_up == "ELSE" {
                if let Some(&end_pc) = sec.else_to_endif.get(&pc) {
                    pc = end_pc + 1;
                } else {
                    pc += 1;
                }
                continue;
            }
            if code_up == "ENDIF" {
                pc += 1;
                continue;
            }
            if let Some((forward, lbl)) = parse_siemens_goto_stmt(&rec.code) {
                let target_pc = resolve_siemens_label(sec, pc, forward, &lbl);
                if let Some(tpc) = target_pc {
                    pc = tpc;
                } else {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "macro_goto_missing_label".into(),
                        program_key: opts.program_key.clone(),
                        gcode_line: line_no,
                        message: format!("Siemens GOTO target label '{lbl}' was not found."),
                        hint: None,
                        setup_index: opts.setup_index,
                        source_line: None,
                    });
                    halted = true;
                }
                continue;
            }
            if let Some(sif) = parse_siemens_if(&rec.code) {
                match sif {
                    SiemensIf::Goto {
                        cond,
                        forward,
                        label,
                    } => {
                        match eval_bool_expr(cond, &ctx) {
                            Ok(true) => {
                                if let Some(tpc) = resolve_siemens_label(sec, pc, forward, &label) {
                                    pc = tpc;
                                } else {
                                    issues.push(GcodeVerifyIssue {
                                        code: "CNC-GC02".into(),
                                        severity: Severity::Error,
                                        rule: "macro_goto_missing_label".into(),
                                        program_key: opts.program_key.clone(),
                                        gcode_line: line_no,
                                        message: format!(
                                            "Siemens IF ... GOTO target label '{label}' was not found."
                                        ),
                                        hint: None,
                                        setup_index: opts.setup_index,
                                        source_line: None,
                                    });
                                    halted = true;
                                }
                            }
                            Ok(false) => pc += 1,
                            Err(err) => {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "macro_eval_error".into(),
                                    program_key: opts.program_key.clone(),
                                    gcode_line: line_no,
                                    message: format!("Siemens IF condition error: {err}"),
                                    hint: None,
                                    setup_index: opts.setup_index,
                                    source_line: None,
                                });
                                halted = true;
                            }
                        }
                        continue;
                    }
                    SiemensIf::Block { cond } => {
                        if let Some(&endif_pc) = sec.if_to_endif.get(&pc) {
                            match eval_bool_expr(cond, &ctx) {
                                Ok(true) => pc += 1,
                                Ok(false) => {
                                    if let Some(&else_pc) = sec.if_to_else.get(&pc) {
                                        pc = else_pc + 1;
                                    } else {
                                        pc = endif_pc + 1;
                                    }
                                }
                                Err(err) => {
                                    issues.push(GcodeVerifyIssue {
                                        code: "CNC-GC02".into(),
                                        severity: Severity::Error,
                                        rule: "macro_eval_error".into(),
                                        program_key: opts.program_key.clone(),
                                        gcode_line: line_no,
                                        message: format!("Siemens IF condition error: {err}"),
                                        hint: None,
                                        setup_index: opts.setup_index,
                                        source_line: None,
                                    });
                                    halted = true;
                                }
                            }
                            continue;
                        }
                    }
                }
            }
        }

        // Okuma OSP subprogram CALL O<subname> [args...] and RTS return
        if is_okuma {
            if let Some((target_name, args)) = parse_okuma_call(&rec.code) {
                if let Some(&target_sec) = str_sub_map.get(&target_name) {
                    if call_stack.len() >= opts.max_call_depth {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "subprogram_stack_overflow".into(),
                            program_key: opts.program_key.clone(),
                            gcode_line: line_no,
                            message: format!(
                                "Okuma CALL stack depth exceeded maximum ({}) calling {target_name}.",
                                opts.max_call_depth
                            ),
                            hint: Some("Check for recursive CALL without RTS return.".into()),
                            setup_index: opts.setup_index,
                            source_line: None,
                        });
                        halted = true;
                        continue;
                    }
                    let mut scope = HashMap::new();
                    for (k, expr) in args {
                        if let Ok(v) = eval_expr_str(&expr, &ctx) {
                            scope.insert(k, v);
                        }
                    }
                    ctx.okuma_locals.push(scope);
                    call_stack.push(CallFrame {
                        return_sec: cur_sec,
                        return_pc: pc + 1,
                        target_sec,
                        remaining_loops: 1,
                        pushed_local_scope: false,
                        pushed_okuma_scope: true,
                    });
                    cur_sec = target_sec;
                    pc = 0;
                    continue;
                } else {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "subprogram_not_found".into(),
                        program_key: opts.program_key.clone(),
                        gcode_line: line_no,
                        message: format!("Okuma subprogram {target_name} called by CALL was not found."),
                        hint: Some(format!("Include {target_name} ... RTS in the NC file.")),
                        setup_index: opts.setup_index,
                        source_line: None,
                    });
                    pc += 1;
                    continue;
                }
            }
            if code_up == "RTS" {
                if let Some(frame) = call_stack.pop() {
                    if frame.pushed_local_scope && ctx.locals.len() > 1 {
                        ctx.locals.pop();
                    }
                    if frame.pushed_okuma_scope && !ctx.okuma_locals.is_empty() {
                        ctx.okuma_locals.pop();
                    }
                    cur_sec = frame.return_sec;
                    pc = frame.return_pc;
                    continue;
                } else {
                    break;
                }
            }
        }

        // 1. WHILE [...] DO <k>
        if let Some((cond_str, _do_k)) = parse_while_header(&rec.code) {
            match eval_bool_expr(cond_str, &ctx) {
                Ok(true) => {
                    pc += 1;
                }
                Ok(false) => {
                    if let Some(&end_pc) = sec.while_to_end.get(&pc) {
                        pc = end_pc + 1;
                    } else {
                        halted = true;
                    }
                }
                Err(err) => {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "macro_eval_error".into(),
                        program_key: opts.program_key.clone(),
                        gcode_line: line_no,
                        message: format!("WHILE condition error: {err}"),
                        hint: None,
                        setup_index: opts.setup_index,
                        source_line: None,
                    });
                    halted = true;
                }
            }
            continue;
        }

        // 2. END <k>
        if parse_end_stmt(&rec.code).is_some() {
            if let Some(&w_pc) = sec.end_to_while.get(&pc) {
                pc = w_pc;
            } else {
                halted = true;
            }
            continue;
        }

        // 3. Unconditional GOTO <N>
        if let Some(target_n) = parse_goto_stmt(&rec.code) {
            if let Some(&target_pc) = sec.n_labels.get(&target_n) {
                pc = target_pc;
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "macro_goto_missing_label".into(),
                    program_key: opts.program_key.clone(),
                    gcode_line: line_no,
                    message: format!("GOTO target sequence label N{target_n} was not found."),
                    hint: None,
                    setup_index: opts.setup_index,
                    source_line: None,
                });
                halted = true;
            }
            continue;
        }

        // 4. IF [...] GOTO <N> / IF [...] THEN <stmt>
        let mut inline_stmt_override: Option<String> = None;
        if let Some(branch) = parse_if_stmt(&rec.code) {
            match branch {
                IfBranch::Goto { cond, target_n } => {
                    if opts.clearnc_compile_verify_mode && expr_uses_unseeded_runtime_var(cond, &ctx) {
                        pc += 1;
                        continue;
                    }
                    match eval_bool_expr(cond, &ctx) {
                        Ok(true) => {
                            if let Some(&target_pc) = sec.n_labels.get(&target_n) {
                                pc = target_pc;
                            } else {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "macro_goto_missing_label".into(),
                                    program_key: opts.program_key.clone(),
                                    gcode_line: line_no,
                                    message: format!("IF ... GOTO N{target_n} target label was not found."),
                                    hint: None,
                                    setup_index: opts.setup_index,
                                    source_line: None,
                                });
                                halted = true;
                            }
                        }
                        Ok(false) => {
                            pc += 1;
                        }
                        Err(err) => {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "macro_eval_error".into(),
                                program_key: opts.program_key.clone(),
                                gcode_line: line_no,
                                message: format!("IF condition error: {err}"),
                                hint: None,
                                setup_index: opts.setup_index,
                                source_line: None,
                            });
                            halted = true;
                        }
                    }
                    continue;
                }
                IfBranch::Then { cond, stmt } => {
                    if opts.clearnc_compile_verify_mode && expr_uses_unseeded_runtime_var(cond, &ctx) {
                        pc += 1;
                        continue;
                    }
                    match eval_bool_expr(cond, &ctx) {
                        Ok(true) => {
                            if let Some(target_n) = parse_goto_stmt(stmt) {
                                if let Some(&target_pc) = sec.n_labels.get(&target_n) {
                                    pc = target_pc;
                                } else {
                                    issues.push(GcodeVerifyIssue {
                                        code: "CNC-GC02".into(),
                                        severity: Severity::Error,
                                        rule: "macro_goto_missing_label".into(),
                                        program_key: opts.program_key.clone(),
                                        gcode_line: line_no,
                                        message: format!("IF ... THEN GOTO N{target_n} label not found."),
                                        hint: None,
                                        setup_index: opts.setup_index,
                                        source_line: None,
                                    });
                                    halted = true;
                                }
                                continue;
                            }
                            inline_stmt_override = Some(stmt.to_string());
                        }
                        Ok(false) => {
                            pc += 1;
                            continue;
                        }
                        Err(err) => {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "macro_eval_error".into(),
                                program_key: opts.program_key.clone(),
                                gcode_line: line_no,
                                message: format!("IF condition error: {err}"),
                                hint: None,
                                setup_index: opts.setup_index,
                                source_line: None,
                            });
                            halted = true;
                            continue;
                        }
                    }
                }
            }
        }

        let exec_code = inline_stmt_override.as_deref().unwrap_or(&rec.code);

        // 5. Variable assignment (`#100 = ...`, `#3000 = ...`, `R1 = ...`, `V1 = ...`, `VC1 = ...`)
        if let Some((target, rhs)) = parse_named_assignment(exec_code) {
            match target {
                AssignTarget::MacroB(lhs) => {
                    let lhs_num = match eval_lhs_var_num(lhs, &ctx) {
                        Ok(n) => n,
                        Err(err) => {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "macro_eval_error".into(),
                                program_key: opts.program_key.clone(),
                                gcode_line: line_no,
                                message: err,
                                hint: None,
                                setup_index: opts.setup_index,
                                source_line: None,
                            });
                            halted = true;
                            continue;
                        }
                    };
                    let val = match eval_expr_str(rhs, &ctx) {
                        Ok(v) => v,
                        Err(err) => {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "macro_eval_error".into(),
                                program_key: opts.program_key.clone(),
                                gcode_line: line_no,
                                message: format!("Assignment '#{lhs_num}={rhs}' failed: {err}"),
                                hint: None,
                                setup_index: opts.setup_index,
                                source_line: None,
                            });
                            halted = true;
                            continue;
                        }
                    };
                    if lhs_num == 3000 {
                        if !opts.clearnc_compile_verify_mode {
                            let msg = rec.comments.first().cloned().unwrap_or_default();
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "macro_programmable_alarm".into(),
                                program_key: opts.program_key.clone(),
                                gcode_line: line_no,
                                message: if msg.is_empty() {
                                    format!(
                                        "Programmable Macro-B alarm #3000={} triggered.",
                                        val.round() as i64
                                    )
                                } else {
                                    format!(
                                        "Programmable Macro-B alarm #3000={} ({msg}) triggered.",
                                        val.round() as i64
                                    )
                                },
                                hint: Some(
                                    "Resolve the condition that triggered #3000 alarm.".into(),
                                ),
                                setup_index: opts.setup_index,
                                source_line: None,
                            });
                            halted = true;
                            continue;
                        }
                    } else if lhs_num == 3006 {
                        let msg = rec.comments.first().cloned().unwrap_or_default();
                        ctx.operator_pauses.push((line_no, val, msg));
                    } else {
                        ctx.write_var(lhs_num, val);
                    }
                    pc += 1;
                    continue;
                }
                AssignTarget::SiemensR(suffix) => {
                    if is_siemens {
                        let idx = match eval_indexed_var(suffix, &ctx) {
                            Ok(n) => n,
                            Err(err) => {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "macro_eval_error".into(),
                                    program_key: opts.program_key.clone(),
                                    gcode_line: line_no,
                                    message: err,
                                    hint: None,
                                    setup_index: opts.setup_index,
                                    source_line: None,
                                });
                                halted = true;
                                continue;
                            }
                        };
                        match eval_expr_str(rhs, &ctx) {
                            Ok(v) => ctx.write_r(idx, v),
                            Err(err) => {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "macro_eval_error".into(),
                                    program_key: opts.program_key.clone(),
                                    gcode_line: line_no,
                                    message: format!("Siemens assignment 'R{idx}={rhs}' failed: {err}"),
                                    hint: None,
                                    setup_index: opts.setup_index,
                                    source_line: None,
                                });
                                halted = true;
                                continue;
                            }
                        }
                        pc += 1;
                        continue;
                    }
                }
                AssignTarget::OkumaV(suffix) => {
                    if is_okuma {
                        let idx = match eval_indexed_var(suffix, &ctx) {
                            Ok(n) => n,
                            Err(err) => {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "macro_eval_error".into(),
                                    program_key: opts.program_key.clone(),
                                    gcode_line: line_no,
                                    message: err,
                                    hint: None,
                                    setup_index: opts.setup_index,
                                    source_line: None,
                                });
                                halted = true;
                                continue;
                            }
                        };
                        match eval_expr_str(rhs, &ctx) {
                            Ok(v) => ctx.write_v(idx, v),
                            Err(err) => {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "macro_eval_error".into(),
                                    program_key: opts.program_key.clone(),
                                    gcode_line: line_no,
                                    message: format!("Okuma assignment 'V{idx}={rhs}' failed: {err}"),
                                    hint: None,
                                    setup_index: opts.setup_index,
                                    source_line: None,
                                });
                                halted = true;
                                continue;
                            }
                        }
                        pc += 1;
                        continue;
                    }
                }
            }
        }

        // 6. Standard / Macro-substituted NC Block
        let (mut pl, _) = eval_nc_words(
            exec_code,
            line_no,
            &opts.program_key,
            opts.setup_index,
            syntax,
            &ctx,
            &mut issues,
        );
        if pl.comments.is_empty() && !rec.comments.is_empty() {
            pl.comments = rec.comments.clone();
        }
        pl.has_paren_comment |= rec.has_paren_comment;

        // Subprogram Call: M98 P<nnnn> [L<count>]
        if pl.has_m(98) {
            let p_num = pl.p.map(|v| v.round().max(0.0) as u32).unwrap_or(0);
            let loops = pl.l.unwrap_or(1).max(0) as u32;
            if p_num == 0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "subprogram_missing_p".into(),
                    program_key: opts.program_key.clone(),
                    gcode_line: line_no,
                    message: "Subprogram call M98 is missing a valid P<program> number.".into(),
                    hint: Some("Specify M98 P<nnnn> [L<count>].".into()),
                    setup_index: opts.setup_index,
                    source_line: None,
                });
                pc += 1;
                continue;
            }
            if loops == 0 {
                pc += 1;
                continue;
            }
            if let Some(&target_sec) = sub_map.get(&p_num) {
                if call_stack.len() >= opts.max_call_depth {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "subprogram_stack_overflow".into(),
                        program_key: opts.program_key.clone(),
                        gcode_line: line_no,
                        message: format!(
                            "Subprogram call stack depth exceeded maximum ({}) calling O{p_num:04}.",
                            opts.max_call_depth
                        ),
                        hint: Some("Check for recursive M98/G65 calls without M99 return.".into()),
                        setup_index: opts.setup_index,
                        source_line: None,
                    });
                    halted = true;
                    continue;
                }
                call_stack.push(CallFrame {
                    return_sec: cur_sec,
                    return_pc: pc + 1,
                    target_sec,
                    remaining_loops: loops,
                    pushed_local_scope: false,
                    pushed_okuma_scope: false,
                });
                cur_sec = target_sec;
                pc = 0;
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "subprogram_not_found".into(),
                    program_key: opts.program_key.clone(),
                    gcode_line: line_no,
                    message: format!("Subprogram O{p_num:04} called by M98 P{p_num} was not found."),
                    hint: Some(format!("Include O{p_num:04} ... M99 in the NC file.")),
                    setup_index: opts.setup_index,
                    source_line: None,
                });
                pc += 1;
            }
            continue;
        }

        // Subprogram Return: M99
        if pl.has_m(99) {
            if let Some(top) = call_stack.last_mut() {
                if top.remaining_loops > 1 {
                    top.remaining_loops -= 1;
                    cur_sec = top.target_sec;
                    pc = 0;
                    continue;
                } else {
                    let frame = call_stack.pop().expect("frame present");
                    if frame.pushed_local_scope && ctx.locals.len() > 1 {
                        ctx.locals.pop();
                    }
                    cur_sec = frame.return_sec;
                    if let Some(ret_n) = pl.p.map(|v| v.round().max(0.0) as u32) {
                        if let Some(&ret_pc) = sections[cur_sec].n_labels.get(&ret_n) {
                            pc = ret_pc;
                        } else {
                            pc = frame.return_pc;
                        }
                    } else {
                        pc = frame.return_pc;
                    }
                    continue;
                }
            } else {
                // Top-level M99 ends execution unless looping is explicit
                break;
            }
        }

        // Program End: M30 (or M02 on Okuma / generic ISO)
        let is_prog_end = pl.has_m(30) || (is_okuma && pl.has_m(2));
        if is_prog_end {
            if ctx.probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: opts.program_key.clone(),
                    gcode_line: line_no,
                    message: "Program ended while touch probe remained active (missing G65 P9833).".into(),
                    hint: Some("Switch off probe with G65 P9833 before program end.".into()),
                    setup_index: opts.setup_index,
                    source_line: None,
                });
            }
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: exec_code.trim().to_string(),
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: false,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                call_depth: call_stack.len(),
            });
            break;
        }

        // Track spindle & feed
        if let Some(s) = pl.s {
            ctx.last_spindle_s = Some(s);
        }
        if let Some(f) = pl.f {
            ctx.last_feed = Some(f);
        }
        if pl.has_m(3) || pl.has_m(4) {
            if ctx.probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: opts.program_key.clone(),
                    gcode_line: line_no,
                    message: "Spindle start (M03/M04) issued while touch probe is active!".into(),
                    hint: Some("Turn off and unload the touch probe (G65 P9833 + M06) before starting spindle.".into()),
                    setup_index: opts.setup_index,
                    source_line: None,
                });
            }
            ctx.spindle_on = true;
        }
        if pl.has_m(5) {
            ctx.spindle_on = false;
        }

        // Track tool change (M06 / Brother G100): check probe_active & g68
        if pl.has_m(6) || (is_brother && pl.has_g(100)) {
            if ctx.probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: opts.program_key.clone(),
                    gcode_line: line_no,
                    message: "Tool change commanded while touch probe remained active (missing G65 P9833).".into(),
                    hint: Some("Emit G65 P9833 before M06 tool change.".into()),
                    setup_index: opts.setup_index,
                    source_line: None,
                });
            }
            if let Some(t) = pl.t.filter(|&v| v > 0) {
                ctx.active_tool_t = Some(t as usize);
            }
        }

        // Update G90/G91, G20/G21, WCS, canned cycle, motion mode
        let mut line_has_g10 = false;
        let mut line_has_g52 = false;
        let mut line_has_g53 = false;
        let mut line_has_g28 = false;
        let mut line_has_g30 = false;
        let mut line_has_g68 = false;
        let mut line_has_g69 = false;
        let mut line_has_g04 = false;

        for &g in &pl.g_codes {
            match g {
                4 => line_has_g04 = true,
                10 => line_has_g10 = true,
                20 if !is_siemens => ctx.unit_scale = 25.4,
                21 if !is_siemens => ctx.unit_scale = 1.0,
                70 if is_siemens => ctx.unit_scale = 25.4,
                71 if is_siemens => ctx.unit_scale = 1.0,
                28 => line_has_g28 = true,
                30 => line_has_g30 = true,
                52 => line_has_g52 = true,
                53 => line_has_g53 = true,
                54..=59 => {
                    if !(is_okuma && g == 56 && pl.h.is_some()) {
                        ctx.active_wcs = format!("G{g}");
                    }
                }
                68 => line_has_g68 = true,
                69 => line_has_g69 = true,
                80 => {
                    ctx.in_canned_cycle = false;
                    ctx.motion_mode = Some(80);
                }
                73 | 81 | 82 | 83 | 84 | 77 | 78 | 274 | 284 => {
                    ctx.in_canned_cycle = true;
                    ctx.motion_mode = Some(g);
                }
                90 => ctx.abs_g90 = true,
                91 => ctx.abs_g90 = false,
                0 | 1 | 2 | 3 => ctx.motion_mode = Some(g),
                _ => {}
            }
        }
        if !is_okuma && pl.has_g_sub(54, 1) {
            if let Some(p_num) = pl.p.map(|v| v.round() as i64).filter(|&v| (1..=300).contains(&v)) {
                ctx.active_wcs = format!("G54.1 P{p_num}");
            }
        }
        if is_okuma && pl.has_g(15) {
            if let Some(h_num) = pl.h.filter(|&v| (1..=200).contains(&v)) {
                ctx.active_wcs = crate::datum_frame::iso_wcs_from_okuma_h(h_num);
            }
        }

        // G10 L2 / L20 dynamic work offset table update
        if line_has_g10 {
            let l_code = pl.l.unwrap_or(2);
            let p_num = pl.p.map(|v| v.round() as i64).unwrap_or(1);
            if matches!(l_code, 2 | 20) && !opts.clearnc_compile_verify_mode {
                let target_wcs = if l_code == 20 {
                    format!("G54.1 P{}", p_num.max(1))
                } else if (1..=6).contains(&p_num) {
                    format!("G{}", 53 + p_num)
                } else {
                    "G54".to_string()
                };
                let mut cur = ctx.work_offsets.get(&target_wcs).copied().unwrap_or([0.0, 0.0, 0.0]);
                if ctx.abs_g90 {
                    if let Some(x) = pl.x { cur[0] = x * ctx.unit_scale; }
                    if let Some(y) = pl.y { cur[1] = y * ctx.unit_scale; }
                    if let Some(z) = pl.z { cur[2] = z * ctx.unit_scale; }
                } else {
                    if let Some(x) = pl.x { cur[0] += x * ctx.unit_scale; }
                    if let Some(y) = pl.y { cur[1] += y * ctx.unit_scale; }
                    if let Some(z) = pl.z { cur[2] += z * ctx.unit_scale; }
                }
                ctx.work_offsets.insert(target_wcs, cur);
            }
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: exec_code.trim().to_string(),
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: false,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                call_depth: call_stack.len(),
            });
            pc += 1;
            continue;
        }

        // G52 local coordinate shift
        if line_has_g52 {
            if !opts.clearnc_compile_verify_mode {
                if let Some(x) = pl.x { ctx.g52[0] = x * ctx.unit_scale; }
                if let Some(y) = pl.y { ctx.g52[1] = y * ctx.unit_scale; }
                if let Some(z) = pl.z { ctx.g52[2] = z * ctx.unit_scale; }
            }
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: exec_code.trim().to_string(),
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: false,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                call_depth: call_stack.len(),
            });
            pc += 1;
            continue;
        }

        // G68 / G69 coordinate rotation
        if line_has_g68 {
            let cx = pl.x.map(|v| v * ctx.unit_scale).unwrap_or(ctx.prog_xyz[0]);
            let cy = pl.y.map(|v| v * ctx.unit_scale).unwrap_or(ctx.prog_xyz[1]);
            let r_deg = pl.r.unwrap_or(0.0);
            let angle_deg = if ctx.abs_g90 {
                r_deg
            } else {
                ctx.g68.as_ref().map_or(0.0, |g| g.angle_deg) + r_deg
            };
            ctx.g68 = Some(G68Transform {
                center_x: cx,
                center_y: cy,
                angle_deg,
            });
            let rendered = format_resolved_block(
                exec_code,
                &pl,
                &rec.comments,
                Some(cx),
                Some(cy),
                None,
                None,
                None,
                Some(angle_deg),
                false,
            );
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: rendered,
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: false,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: Some(angle_deg),
                call_depth: call_stack.len(),
            });
            pc += 1;
            continue;
        }
        if line_has_g69 {
            ctx.g68 = None;
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: exec_code.trim().to_string(),
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: false,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: None,
                call_depth: call_stack.len(),
            });
            pc += 1;
            continue;
        }

        // G65 Renishaw Probe Macros & Custom Macro Calls
        if pl.has_g(65) {
            let p_code = pl.p.map(|v| v.round() as i32).unwrap_or(0);
            let is_renishaw = matches!(
                p_code,
                9810 | 9811 | 9812 | 9814 | 9815 | 9816 | 9823 | 9832 | 9833 | 9843 | 9858
            );
            if is_renishaw {
                if ctx.spindle_on {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: opts.program_key.clone(),
                        gcode_line: line_no,
                        message: format!("Touch-probe macro G65 P{p_code} executed while spindle is spinning!"),
                        hint: Some("Stop spindle (M05) before activating or running any touch-probe macro.".into()),
                        setup_index: opts.setup_index,
                        source_line: None,
                    });
                }
                match p_code {
                    9832 => {
                        ctx.probe_active = true;
                        ctx.probe_events.push(ProbeEmuEvent {
                            gcode_line: line_no,
                            p_code,
                            kind: "probe_on".into(),
                            target_xyz: None,
                        });
                    }
                    9833 => {
                        ctx.probe_active = false;
                        ctx.probe_events.push(ProbeEmuEvent {
                            gcode_line: line_no,
                            p_code,
                            kind: "probe_off".into(),
                            target_xyz: None,
                        });
                    }
                    9810 => {
                        if !ctx.probe_active {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_unsafe_modal_state".into(),
                                program_key: opts.program_key.clone(),
                                gcode_line: line_no,
                                message: "Protected probe move G65 P9810 executed before probe-on (G65 P9832).".into(),
                                hint: None,
                                setup_index: opts.setup_index,
                                source_line: None,
                            });
                        }
                        let nx = if ctx.abs_g90 {
                            pl.x.map(|v| v * ctx.unit_scale).unwrap_or(ctx.prog_xyz[0])
                        } else {
                            ctx.prog_xyz[0] + pl.x.map(|v| v * ctx.unit_scale).unwrap_or(0.0)
                        };
                        let ny = if ctx.abs_g90 {
                            pl.y.map(|v| v * ctx.unit_scale).unwrap_or(ctx.prog_xyz[1])
                        } else {
                            ctx.prog_xyz[1] + pl.y.map(|v| v * ctx.unit_scale).unwrap_or(0.0)
                        };
                        let nz = if ctx.abs_g90 {
                            pl.z.map(|v| v * ctx.unit_scale).unwrap_or(ctx.prog_xyz[2])
                        } else {
                            ctx.prog_xyz[2] + pl.z.map(|v| v * ctx.unit_scale).unwrap_or(0.0)
                        };
                        ctx.prog_xyz = [nx, ny, nz];
                        let (px, py, pz) = if opts.clearnc_compile_verify_mode {
                            (nx, ny, nz)
                        } else {
                            let (rx, ry) = ctx.g68.as_ref().map_or((nx, ny), |g| g.rotate_xy(nx, ny));
                            let wo = ctx.active_wo_offset();
                            (wo[0] + ctx.g52[0] + rx, wo[1] + ctx.g52[1] + ry, wo[2] + ctx.g52[2] + nz)
                        };
                        ctx.phys_xyz = [px, py, pz];
                        if pl.z.is_some() {
                            ctx.z_at_home = false;
                            ctx.any_non_home_z = true;
                        }
                        pl.x = pl.x.map(|_| px);
                        pl.y = pl.y.map(|_| py);
                        pl.z = pl.z.map(|_| pz);
                        ctx.probe_events.push(ProbeEmuEvent {
                            gcode_line: line_no,
                            p_code,
                            kind: "protected_move".into(),
                            target_xyz: Some([px, py, pz]),
                        });
                    }
                    9811 | 9812 | 9814 | 9815 | 9816 | 9823 | 9843 => {
                        if !ctx.probe_active {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_unsafe_modal_state".into(),
                                program_key: opts.program_key.clone(),
                                gcode_line: line_no,
                                message: format!("Probe measurement G65 P{p_code} executed before probe-on (G65 P9832)."),
                                hint: None,
                                setup_index: opts.setup_index,
                                source_line: None,
                            });
                        }
                        ctx.probe_events.push(ProbeEmuEvent {
                            gcode_line: line_no,
                            p_code,
                            kind: "probe_measure".into(),
                            target_xyz: None,
                        });
                    }
                    _ => {}
                }
                blocks.push(EmulatedBlock {
                    source_gcode_line: line_no,
                    rendered_line: exec_code.trim().to_string(),
                    parsed: pl,
                    comments: rec.comments.clone(),
                    is_machine_coords: false,
                    probe_active: ctx.probe_active,
                    active_work_offset: ctx.active_wcs.clone(),
                    g52_shift: ctx.g52,
                    g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                    call_depth: call_stack.len(),
                });
                pc += 1;
                continue;
            } else if let Some(&target_sec) = sub_map.get(&(p_code.max(0) as u32)) {
                // Custom Macro G65 P<nnnn> call with local variables #1..#33
                if call_stack.len() >= opts.max_call_depth {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "subprogram_stack_overflow".into(),
                        program_key: opts.program_key.clone(),
                        gcode_line: line_no,
                        message: format!(
                            "Macro call stack depth exceeded maximum ({}) calling O{p_code:04}.",
                            opts.max_call_depth
                        ),
                        hint: None,
                        setup_index: opts.setup_index,
                        source_line: None,
                    });
                    halted = true;
                    continue;
                }
                let mut new_locals = HashMap::new();
                if let Some(v) = pl.a { new_locals.insert(1, v); }
                if let Some(v) = pl.b { new_locals.insert(2, v); }
                if let Some(v) = pl.c { new_locals.insert(3, v); }
                if let Some(v) = pl.i { new_locals.insert(4, v); }
                if let Some(v) = pl.j { new_locals.insert(5, v); }
                if let Some(v) = pl.k { new_locals.insert(6, v); }
                if let Some(v) = pl.d { new_locals.insert(7, v); }
                if let Some(v) = pl.e { new_locals.insert(8, v); }
                if let Some(v) = pl.f { new_locals.insert(9, v); }
                if let Some(v) = pl.h { new_locals.insert(11, v as f64); }
                if let Some(v) = pl.q { new_locals.insert(17, v); }
                if let Some(v) = pl.r { new_locals.insert(18, v); }
                if let Some(v) = pl.s { new_locals.insert(19, v); }
                if let Some(v) = pl.t { new_locals.insert(20, v as f64); }
                if let Some(v) = pl.u { new_locals.insert(21, v); }
                if let Some(v) = pl.w { new_locals.insert(23, v); }
                if let Some(v) = pl.x { new_locals.insert(24, v); }
                if let Some(v) = pl.y { new_locals.insert(25, v); }
                if let Some(v) = pl.z { new_locals.insert(26, v); }
                ctx.locals.push(new_locals);
                let loops = pl.l.unwrap_or(1).max(1) as u32;
                call_stack.push(CallFrame {
                    return_sec: cur_sec,
                    return_pc: pc + 1,
                    target_sec,
                    remaining_loops: loops,
                    pushed_local_scope: true,
                    pushed_okuma_scope: false,
                });
                cur_sec = target_sec;
                pc = 0;
                continue;
            }
        }

        // Machine-coordinate safe retracts: G28, G30, G53, SUPA
        let is_machine_coords = line_has_g28
            || line_has_g30
            || (line_has_g53 && !is_okuma)
            || (is_siemens && pl.has_siemens_keyword("SUPA"));
        if is_machine_coords {
            if pl.z.is_some() || line_has_g30 {
                ctx.z_at_home = true;
                ctx.prog_xyz[2] = opts.retract_z_mm;
                ctx.phys_xyz[2] = opts.retract_z_mm;
            }
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: exec_code.trim().to_string(),
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: true,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                call_depth: call_stack.len(),
            });
            pc += 1;
            continue;
        }

        // Motion & canned cycle blocks
        let has_axis = pl.has_axis_word()
            || (pl.g_codes.iter().any(|g| matches!(g, 2 | 3))
                && (pl.i.is_some() || pl.j.is_some() || pl.r.is_some() || pl.cr.is_some()));
        let is_canned_start = pl
            .g_codes
            .iter()
            .any(|g| matches!(g, 73 | 81 | 82 | 83 | 84 | 77 | 78 | 274 | 284));
        let is_motion = !line_has_g04
            && has_axis
            && (pl.g_codes.iter().any(|g| matches!(g, 0 | 1 | 2 | 3))
                || is_canned_start
                || matches!(ctx.motion_mode, Some(0 | 1 | 2 | 3 | 73 | 81 | 82 | 83 | 84)));

        if is_motion {
            let eff_mode = pl
                .g_codes
                .iter()
                .rev()
                .find(|g| matches!(g, 0 | 1 | 2 | 3))
                .copied()
                .or(ctx.motion_mode)
                .unwrap_or(0);

            let prev_phys_z = ctx.phys_xyz[2];
            let next_prog_x = if opts.is_lathe && pl.u.is_some() {
                ctx.prog_xyz[0] + pl.u.unwrap_or(0.0) * ctx.unit_scale
            } else if ctx.abs_g90 {
                pl.x.map(|v| v * ctx.unit_scale).unwrap_or(ctx.prog_xyz[0])
            } else {
                ctx.prog_xyz[0] + pl.x.map(|v| v * ctx.unit_scale).unwrap_or(0.0)
            };
            let next_prog_y = if ctx.abs_g90 {
                pl.y.map(|v| v * ctx.unit_scale).unwrap_or(ctx.prog_xyz[1])
            } else {
                ctx.prog_xyz[1] + pl.y.map(|v| v * ctx.unit_scale).unwrap_or(0.0)
            };
            let next_prog_z = if opts.is_lathe && pl.w.is_some() {
                ctx.prog_xyz[2] + pl.w.unwrap_or(0.0) * ctx.unit_scale
            } else if ctx.abs_g90 {
                pl.z.map(|v| v * ctx.unit_scale).unwrap_or(ctx.prog_xyz[2])
            } else {
                ctx.prog_xyz[2] + pl.z.map(|v| v * ctx.unit_scale).unwrap_or(0.0)
            };

            let (phys_x_val, phys_y_val, phys_z_val, rot_i_val, rot_j_val, shifted_r) =
                if opts.clearnc_compile_verify_mode {
                    (
                        next_prog_x,
                        next_prog_y,
                        next_prog_z,
                        pl.i.map(|v| v * ctx.unit_scale),
                        pl.j.map(|v| v * ctx.unit_scale),
                        pl.r.map(|v| v * ctx.unit_scale),
                    )
                } else {
                    let wo = ctx.active_wo_offset();
                    let (rx, ry) = if !opts.is_lathe {
                        ctx.g68
                            .as_ref()
                            .map_or((next_prog_x, next_prog_y), |g| g.rotate_xy(next_prog_x, next_prog_y))
                    } else {
                        (next_prog_x, next_prog_y)
                    };
                    let px = wo[0] + ctx.g52[0] + rx;
                    let py = wo[1] + ctx.g52[1] + ry;
                    let pz = wo[2] + ctx.g52[2] + next_prog_z;

                    let (ri, rj) = if !opts.is_lathe
                        && matches!(eff_mode, 2 | 3)
                        && (pl.i.is_some() || pl.j.is_some())
                    {
                        let iv = pl.i.unwrap_or(0.0) * ctx.unit_scale;
                        let jv = pl.j.unwrap_or(0.0) * ctx.unit_scale;
                        let (rix, rjy) = ctx.g68.as_ref().map_or((iv, jv), |g| g.rotate_vec(iv, jv));
                        (Some(rix), Some(rjy))
                    } else {
                        (
                            pl.i.map(|v| v * ctx.unit_scale),
                            pl.j.map(|v| v * ctx.unit_scale),
                        )
                    };

                    let sr = if is_canned_start || ctx.in_canned_cycle {
                        pl.r.map(|v| wo[2] + ctx.g52[2] + v * ctx.unit_scale)
                    } else {
                        pl.r.map(|v| v * ctx.unit_scale)
                    };
                    (px, py, pz, ri, rj, sr)
                };

            // Check unprotected G00 plunge while touch probe is active
            if ctx.probe_active
                && eff_mode == 0
                && !is_canned_start
                && !ctx.in_canned_cycle
                && pl.z.is_some()
                && phys_z_val < prev_phys_z - 1e-4
            {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "probe_unprotected_rapid_plunge".into(),
                    program_key: opts.program_key.clone(),
                    gcode_line: line_no,
                    message: format!(
                        "Unprotected G00 rapid Z plunge ({prev_phys_z:.3} -> {phys_z_val:.3}mm) while touch probe is active! Use G65 P9810 protected positioning."
                    ),
                    hint: Some("Replace G00 Z.. with G65 P9810 Z.. F.. while probe is on, or switch probe off with G65 P9833 first.".into()),
                    setup_index: opts.setup_index,
                    source_line: None,
                });
            }

            if pl.z.is_some() || (opts.is_lathe && pl.w.is_some()) {
                ctx.z_at_home = false;
                ctx.any_non_home_z = true;
            }

            ctx.prog_xyz = [next_prog_x, next_prog_y, next_prog_z];
            ctx.phys_xyz = [phys_x_val, phys_y_val, phys_z_val];

            let transform_active = !opts.clearnc_compile_verify_mode
                && (ctx.g68.is_some()
                    || !ctx.abs_g90
                    || ctx.active_wo_offset().iter().any(|v| v.abs() > 1e-9)
                    || ctx.g52.iter().any(|v| v.abs() > 1e-9)
                    || (ctx.unit_scale - 1.0).abs() > 1e-6);

            let has_xy = pl.x.is_some() || pl.y.is_some() || (opts.is_lathe && pl.u.is_some());
            let emit_x = if (ctx.g68.is_some() && !opts.is_lathe && has_xy) || pl.x.is_some() || (opts.is_lathe && pl.u.is_some()) {
                Some(phys_x_val)
            } else {
                None
            };
            let emit_y = if (ctx.g68.is_some() && !opts.is_lathe && has_xy) || pl.y.is_some() {
                Some(phys_y_val)
            } else {
                None
            };
            let emit_z = if pl.z.is_some() || (opts.is_lathe && pl.w.is_some()) {
                Some(phys_z_val)
            } else {
                None
            };

            if transform_active {
                pl.x = emit_x;
                pl.y = emit_y;
                pl.z = emit_z;
                if opts.is_lathe {
                    pl.u = None;
                    pl.w = None;
                }
                if let Some(iv) = rot_i_val {
                    pl.i = Some(iv);
                }
                if let Some(jv) = rot_j_val {
                    pl.j = Some(jv);
                }
                if let Some(rv) = shifted_r {
                    pl.r = Some(rv);
                }
                if !ctx.abs_g90 {
                    for g in &mut pl.g_codes {
                        if *g == 91 {
                            *g = 90;
                        }
                    }
                }
            }

            let rendered = format_resolved_block(
                exec_code,
                &pl,
                &rec.comments,
                emit_x,
                emit_y,
                emit_z,
                rot_i_val,
                rot_j_val,
                shifted_r,
                !ctx.abs_g90 && transform_active,
            );
            blocks.push(EmulatedBlock {
                source_gcode_line: line_no,
                rendered_line: rendered,
                parsed: pl,
                comments: rec.comments.clone(),
                is_machine_coords: false,
                probe_active: ctx.probe_active,
                active_work_offset: ctx.active_wcs.clone(),
                g52_shift: ctx.g52,
                g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
                call_depth: call_stack.len(),
            });
            pc += 1;
            continue;
        }

        // Non-motion block (G90/G91, G43, G17, etc.)
        let rendered = if block_needs_expr_eval(exec_code, is_siemens || is_okuma) {
            format_resolved_block(exec_code, &pl, &rec.comments, None, None, None, None, None, None, false)
        } else {
            exec_code.trim().to_string()
        };
        blocks.push(EmulatedBlock {
            source_gcode_line: line_no,
            rendered_line: rendered,
            parsed: pl,
            comments: rec.comments.clone(),
            is_machine_coords: false,
            probe_active: ctx.probe_active,
            active_work_offset: ctx.active_wcs.clone(),
            g52_shift: ctx.g52,
            g68_angle_deg: ctx.g68.as_ref().map(|g| g.angle_deg),
            call_depth: call_stack.len(),
        });
        pc += 1;
    }

    let resolved_gcode = blocks
        .iter()
        .map(|b| b.rendered_line.as_str())
        .collect::<Vec<_>>()
        .join("\n");

    let mut final_vars = ctx.common_vars;
    if let Some(top) = ctx.locals.first() {
        for (&k, &v) in top {
            final_vars.insert(k, v);
        }
    }
    final_vars.insert(5001, ctx.prog_xyz[0]);
    final_vars.insert(5002, ctx.prog_xyz[1]);
    final_vars.insert(5003, ctx.prog_xyz[2]);
    final_vars.insert(5021, ctx.phys_xyz[0]);
    final_vars.insert(5022, ctx.phys_xyz[1]);
    final_vars.insert(5023, ctx.phys_xyz[2]);

    ControlEmuResult {
        ok: issues.iter().all(|i| i.severity != Severity::Error),
        blocks,
        resolved_gcode,
        issues,
        steps_executed: steps,
        final_vars,
        r_vars: ctx.r_vars,
        v_vars: ctx.v_vars,
        work_offsets: ctx.work_offsets,
        probe_events: ctx.probe_events,
        operator_pauses: ctx.operator_pauses,
    }
}

fn resolve_siemens_label(
    sec: &Section,
    cur_pc: usize,
    forward: Option<bool>,
    label: &str,
) -> Option<usize> {
    let lbl_up = label.to_ascii_uppercase();
    let n_opt = lbl_up
        .strip_prefix('N')
        .and_then(|s| if !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()) { s.parse::<u32>().ok() } else { None });
    match forward {
        Some(true) => {
            for idx in (cur_pc + 1)..sec.lines.len() {
                if sec.lines[idx]
                    .str_label
                    .as_deref()
                    .is_some_and(|s| s == lbl_up)
                    || (n_opt.is_some() && sec.lines[idx].label_n == n_opt)
                {
                    return Some(idx);
                }
            }
            None
        }
        Some(false) => {
            for idx in (0..cur_pc).rev() {
                if sec.lines[idx]
                    .str_label
                    .as_deref()
                    .is_some_and(|s| s == lbl_up)
                    || (n_opt.is_some() && sec.lines[idx].label_n == n_opt)
                {
                    return Some(idx);
                }
            }
            None
        }
        None => sec
            .str_labels
            .get(&lbl_up)
            .copied()
            .or_else(|| n_opt.and_then(|n| sec.n_labels.get(&n).copied())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn macro_b_math_while_if_and_fuel_guard() {
        let nc = "\
O1001
#100 = 1.
#101 = 0.
WHILE [#100 LE 5.] DO 1
  #101 = #101 + #100
  #100 = #100 + 1.
END 1
#102 = SQRT[9. + 16.]
#103 = ROUND[SIN[30.] * 10.]
#104 = FIX[-3.9]
#105 = FUP[-3.1]
#106 = ATAN[1.]/[1.]
IF [#101 EQ 15.] GOTO 200
#3000 = 99 (SHOULD NOT FIRE)
N200
M30";
        let res = emulate_program(nc, &ControlEmuOptions::default());
        assert!(res.ok, "unexpected issues: {:?}", res.issues);
        assert!((res.final_vars[&101] - 15.0).abs() < 1e-6);
        assert!((res.final_vars[&102] - 5.0).abs() < 1e-6);
        assert!((res.final_vars[&103] - 5.0).abs() < 1e-6);
        assert!((res.final_vars[&104] - (-3.0)).abs() < 1e-6);
        assert!((res.final_vars[&105] - (-4.0)).abs() < 1e-6);
        assert!((res.final_vars[&106] - 45.0).abs() < 1e-6);

        let runaway = "\
O1002
#100 = 1.
WHILE [#100 GT 0.] DO 1
  #100 = #100 + 1.
END 1
M30";
        let res_run = emulate_program(runaway, &ControlEmuOptions {
            max_steps: 200,
            ..Default::default()
        });
        assert!(!res_run.ok);
        assert!(res_run.issues.iter().any(|i| i.rule == "macro_runaway_loop"));
    }

    #[test]
    fn g68_rotates_xy_and_ij_into_physical_space() {
        let nc = "\
O1003
G90 G21 G17
G00 X0. Y0. Z10.
G68 X0. Y0. R90.
G01 X10. Y0. F500.
G03 X0. Y10. I-10. J0.
G69
M30";
        let res = emulate_program(nc, &ControlEmuOptions::default());
        assert!(res.ok, "{:?}", res.issues);
        let lin = res
            .blocks
            .iter()
            .find(|b| b.parsed.has_g(1))
            .expect("G01 block");
        assert!((lin.parsed.x.unwrap() - 0.0).abs() < 1e-3);
        assert!((lin.parsed.y.unwrap() - 10.0).abs() < 1e-3);

        let arc = res
            .blocks
            .iter()
            .find(|b| b.parsed.has_g(3))
            .expect("G03 block");
        assert!((arc.parsed.x.unwrap() - (-10.0)).abs() < 1e-3);
        assert!((arc.parsed.y.unwrap() - 0.0).abs() < 1e-3);
        assert!((arc.parsed.i.unwrap() - 0.0).abs() < 1e-3);
        assert!((arc.parsed.j.unwrap() - (-10.0)).abs() < 1e-3);
    }

    #[test]
    fn m98_subprogram_stack_limit_and_g10_l2() {
        let nc = "\
O1004
G10 L2 P1 X20. Y-10. Z0.
G54 G90
M98 P2000 L2
M30

O2000
G91 G01 Z-2. F200.
G90 G01 X5. Y5.
M99";
        let res = emulate_program(nc, &ControlEmuOptions::default());
        assert!(res.ok, "{:?}", res.issues);
        let x_moves: Vec<(f64, f64)> = res
            .blocks
            .iter()
            .filter(|b| b.parsed.has_g(1) && b.parsed.x.is_some())
            .map(|b| (b.parsed.x.unwrap(), b.parsed.y.unwrap()))
            .collect();
        assert_eq!(x_moves.len(), 2);
        assert!((x_moves[0].0 - 25.0).abs() < 1e-3);
        assert!((x_moves[0].1 - (-5.0)).abs() < 1e-3);
    }
}
