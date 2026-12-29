//! Canonical, deterministic, human-readable pretty-printer for ClearNC ASTs.
//!
//! Any `ProgramAst` constructed programmatically via [`crate::builder::ProgramBuilder`]
//! or parsed via [`crate::parse`] formats to clean, idiomatic `.cnc` source text that
//! round-trips losslessly through [`crate::parse`].

use crate::ast::*;
use crate::units::{Dimension, Quantity};

/// Format a [`ProgramAst`] into canonical ClearNC `.cnc` source text.
pub fn format_program(ast: &ProgramAst) -> String {
    let mut out = String::new();
    let ver = if ast.spec_version.is_empty() {
        "v1"
    } else {
        ast.spec_version.as_str()
    };
    out.push_str(&format!("clearnc {ver}\n\n"));

    out.push_str(&format!("program {} {{\n", fmt_str(&ast.name)));
    out.push_str(&format!("  flavor:   {}\n", ast.flavor));
    out.push_str(&format!("  units:    {}\n", ast.units));
    if let Some(hb) = ast.hardness_hb {
        out.push_str(&format!(
            "  material: {} ({} HB)\n",
            fmt_str(&ast.material),
            fmt_f64(hb)
        ));
    } else {
        out.push_str(&format!("  material: {}\n", fmt_str(&ast.material)));
    }
    out.push_str(&format!("  author:   {}\n", ast.author));
    if let Some(ref to) = ast.tool_order {
        out.push_str(&format!("  tool_order: {to}\n"));
    }
    out.push_str("}\n");

    if !ast.params.is_empty() {
        out.push_str("\nparams {\n");
        for (k, v) in &ast.params {
            out.push_str(&format!("  {k} = {}\n", fmt_expr(v)));
        }
        out.push_str("}\n");
    }

    if !ast.asserts.is_empty() {
        out.push('\n');
        for a in &ast.asserts {
            out.push_str(&format!(
                "assert {} : {}\n",
                fmt_expr(&a.condition),
                fmt_str(&a.message)
            ));
        }
    }

    if !ast.coords.is_empty() {
        out.push_str("\ncoords {\n");
        for (k, v) in &ast.coords {
            out.push_str(&format!("  {k}: {}\n", fmt_expr(v)));
        }
        out.push_str("}\n");
    }

    if !ast.safety.is_empty() {
        out.push_str("\nsafety {\n");
        for (k, v) in &ast.safety {
            out.push_str(&format!("  {k}: {}\n", fmt_expr(v)));
        }
        out.push_str("}\n");
    }

    if !ast.defaults.is_empty() {
        out.push_str("\ndefaults {\n");
        for (k, v) in &ast.defaults {
            out.push_str(&format!("  {k}: {}\n", fmt_expr(v)));
        }
        out.push_str("}\n");
    }

    if !ast.machine.is_empty() {
        out.push_str("\nmachine {\n");
        for (k, v) in &ast.machine {
            out.push_str(&format!("  {k}: {}\n", fmt_expr(v)));
        }
        out.push_str("}\n");
    }

    if !ast.stock.is_empty() {
        out.push_str("\nstock {\n");
        for (k, v) in &ast.stock {
            out.push_str(&format!("  {k}: {}\n", fmt_expr(v)));
        }
        out.push_str("}\n");
    }

    if !ast.tools.is_empty() {
        out.push_str("\ntools {\n");
        for t in &ast.tools {
            out.push_str(&format!("  tool {} {{ ", t.name));
            let parts: Vec<String> = t
                .fields
                .iter()
                .map(|(k, v)| format!("{k}: {}", fmt_expr(v)))
                .collect();
            out.push_str(&parts.join(", "));
            out.push_str(" }\n");
        }
        out.push_str("}\n");
    }

    for p in &ast.profiles {
        out.push_str(&format!("\nprofile {} (side: {}) {{\n", p.name, p.side));
        for seg in &p.segments {
            if matches!(seg.kind.as_str(), "spline" | "curve") {
                if let Some(ref pts) = seg.points {
                    out.push_str(&format!("  {} points: {}", seg.kind, fmt_expr(pts)));
                    if let Some(ref tol) = seg.tol {
                        out.push_str(&format!(", tol: {}", fmt_expr(tol)));
                    }
                    out.push('\n');
                    continue;
                }
            }
            out.push_str(&format!(
                "  {} {}, z {}",
                seg.kind,
                fmt_expr(&seg.dia),
                fmt_expr(&seg.z)
            ));
            if let Some(ref r) = seg.radius {
                out.push_str(&format!(", {}", fmt_expr(r)));
            }
            if let Some(ref rx) = seg.rx {
                out.push_str(&format!(", rx {}", fmt_expr(rx)));
            }
            if let Some(ref rz) = seg.rz {
                out.push_str(&format!(", rz {}", fmt_expr(rz)));
            }
            if let Some(ref d) = seg.direction {
                out.push_str(&format!(" {d}"));
            }
            if let Some(ref tol) = seg.tol {
                out.push_str(&format!(", tol {}", fmt_expr(tol)));
            }
            if let Some(ref ch) = seg.chamfer {
                out.push_str(&format!(" chamfer {}", fmt_expr(ch)));
            }
            if let Some(ref fl) = seg.fillet {
                out.push_str(&format!(" fillet {}", fmt_expr(fl)));
            }
            out.push('\n');
        }
        out.push_str("}\n");
    }

    for c in &ast.contours {
        let mut mods = Vec::new();
        if let Some(ref cm) = c.coords {
            mods.push(format!("coords: {cm}"));
        }
        if let Some(ref m) = c.mirror {
            mods.push(format!("mirror: {}", fmt_expr(m)));
        }
        if mods.is_empty() {
            out.push_str(&format!("\ncontour {} {{\n", c.name));
        } else {
            out.push_str(&format!("\ncontour {} ({}) {{\n", c.name, mods.join(", ")));
        }
        for it in &c.items {
            match it.kind.as_str() {
                "start" | "line" | "arc" => {
                    out.push_str(&format!("  {}", it.kind));
                    if let Some((_, pt)) = it.fields.iter().find(|(k, _)| k == "point") {
                        out.push_str(&format!(" {}", fmt_expr(pt)));
                    }
                    for (k, v) in &it.fields {
                        match k.as_str() {
                            "point" => {}
                            "rad" => out.push_str(&format!(", rad {}", fmt_expr(v))),
                            "bulge" => out.push_str(&format!(", bulge {}", fmt_expr(v))),
                            "fillet" => out.push_str(&format!(", fillet: {}", fmt_expr(v))),
                            "chamfer" => out.push_str(&format!(", chamfer: {}", fmt_expr(v))),
                            "direction" => out.push_str(&format!(" {}", fmt_expr(v))),
                            _ => {}
                        }
                    }
                    out.push('\n');
                }
                _ => {
                    let parts: Vec<String> = it
                        .fields
                        .iter()
                        .map(|(k, v)| format!("{k}: {}", fmt_expr(v)))
                        .collect();
                    out.push_str(&format!("  {} {}\n", it.kind, parts.join(", ")));
                }
            }
        }
        out.push_str("}\n");
    }

    for pt in &ast.points {
        let mut mods = Vec::new();
        if let Some(ref cm) = pt.coords {
            mods.push(format!("coords: {cm}"));
        }
        if let Some(ref m) = pt.mirror {
            mods.push(format!("mirror: {}", fmt_expr(m)));
        }
        if mods.is_empty() {
            out.push_str(&format!("\npoints {} {{\n", pt.name));
        } else {
            out.push_str(&format!("\npoints {} ({}) {{\n", pt.name, mods.join(", ")));
        }
        for p in &pt.points {
            out.push_str(&format!("  {}\n", fmt_expr(p)));
        }
        out.push_str("}\n");
    }

    for m in &ast.macros {
        out.push_str(&format!("\nmacro {}({}) {{\n", m.name, m.params.join(", ")));
        for s in &m.body {
            fmt_stmt(s, 1, &mut out);
        }
        out.push_str("}\n");
    }

    for su in &ast.setups {
        out.push('\n');
        if let Some(ref ori) = su.orientation {
            out.push_str(&format!("setup {} (axis: {ori}) {{\n", fmt_str(&su.title)));
        } else {
            out.push_str(&format!("setup {} {{\n", fmt_str(&su.title)));
        }
        if !su.workholding.is_empty() {
            out.push_str("  workholding {\n");
            for (k, v) in &su.workholding {
                out.push_str(&format!("    {k}: {}\n", fmt_expr(v)));
            }
            out.push_str("  }\n");
        }
        if !su.datum.is_empty() {
            out.push_str("  datum {\n");
            for (k, v) in &su.datum {
                out.push_str(&format!("    {k}: {}\n", fmt_expr(v)));
            }
            out.push_str("  }\n");
        }
        if !su.safety.is_empty() {
            out.push_str("  safety {\n");
            for (k, v) in &su.safety {
                out.push_str(&format!("    {k}: {}\n", fmt_expr(v)));
            }
            out.push_str("  }\n");
        }
        if !su.defaults.is_empty() {
            out.push_str("  defaults {\n");
            for (k, v) in &su.defaults {
                out.push_str(&format!("    {k}: {}\n", fmt_expr(v)));
            }
            out.push_str("  }\n");
        }
        for st in &su.steps {
            out.push('\n');
            let mut opts = Vec::new();
            if let Some(ref ord) = st.order {
                opts.push(format!("order: {ord}"));
            }
            if let Some(ref stg) = st.stages {
                opts.push(format!("stages: {}", fmt_expr(stg)));
            }
            if let Some(ref skp) = st.skip_stages {
                opts.push(format!("skip_stages: {}", fmt_expr(skp)));
            }
            if let Some(ref done) = st.already_done {
                opts.push(format!("already_done: {}", fmt_expr(done)));
            }
            if !opts.is_empty() {
                out.push_str(&format!("  step {} ({}) {{\n", fmt_str(&st.title), opts.join(", ")));
            } else {
                out.push_str(&format!("  step {} {{\n", fmt_str(&st.title)));
            }
            for stmt in &st.body {
                fmt_stmt(stmt, 2, &mut out);
            }
            out.push_str("  }\n");
        }
        out.push_str("}\n");
    }

    out
}

fn fmt_stmt(stmt: &Stmt, indent: usize, out: &mut String) {
    let pad = "  ".repeat(indent);
    match stmt {
        Stmt::Assert(a) => {
            out.push_str(&format!(
                "{pad}assert {} : {}\n",
                fmt_expr(&a.condition),
                fmt_str(&a.message)
            ));
        }
        Stmt::Op { kind, fields, .. } => {
            out.push_str(&format!("{pad}{kind} {{\n"));
            let inner = "  ".repeat(indent + 1);
            for (k, v) in fields {
                if k == "moves" {
                    if let Expr::List(items, _) = v {
                        out.push_str(&format!("{inner}moves: [\n"));
                        let mpad = "  ".repeat(indent + 2);
                        for (idx, it) in items.iter().enumerate() {
                            let comma = if idx + 1 < items.len() { "," } else { "" };
                            out.push_str(&format!("{mpad}{}{comma}\n", fmt_expr(it)));
                        }
                        out.push_str(&format!("{inner}]\n"));
                        continue;
                    }
                }
                out.push_str(&format!("{inner}{k}: {}\n", fmt_expr(v)));
            }
            out.push_str(&format!("{pad}}}\n"));
        }
        Stmt::MacroCall {
            name,
            args,
            kwargs,
            ..
        } => {
            let mut parts: Vec<String> = args.iter().map(fmt_expr).collect();
            for (k, v) in kwargs {
                parts.push(format!("{k}: {}", fmt_expr(v)));
            }
            out.push_str(&format!("{pad}{name}({})\n", parts.join(", ")));
        }
        Stmt::Repeat {
            count,
            var_name,
            body,
            ..
        } => {
            if let Some(ref vn) = var_name {
                out.push_str(&format!("{pad}repeat {} times as {vn} {{\n", fmt_expr(count)));
            } else {
                out.push_str(&format!("{pad}repeat {} times {{\n", fmt_expr(count)));
            }
            for s in body {
                fmt_stmt(s, indent + 1, out);
            }
            out.push_str(&format!("{pad}}}\n"));
        }
        Stmt::For {
            var_name,
            start,
            end,
            step,
            body,
            ..
        } => {
            if let Some(ref st) = step {
                out.push_str(&format!(
                    "{pad}for {var_name} in {}..{} step {} {{\n",
                    fmt_expr(start),
                    fmt_expr(end),
                    fmt_expr(st)
                ));
            } else {
                out.push_str(&format!(
                    "{pad}for {var_name} in {}..{} {{\n",
                    fmt_expr(start),
                    fmt_expr(end)
                ));
            }
            for s in body {
                fmt_stmt(s, indent + 1, out);
            }
            out.push_str(&format!("{pad}}}\n"));
        }
        Stmt::ForIn {
            var_name,
            iterable,
            body,
            ..
        } => {
            out.push_str(&format!("{pad}for {var_name} in {} {{\n", fmt_expr(iterable)));
            for s in body {
                fmt_stmt(s, indent + 1, out);
            }
            out.push_str(&format!("{pad}}}\n"));
        }
        Stmt::Defaults { fields, .. } => {
            out.push_str(&format!("{pad}defaults {{\n"));
            let inner = "  ".repeat(indent + 1);
            for (k, v) in fields {
                out.push_str(&format!("{inner}{k}: {}\n", fmt_expr(v)));
            }
            out.push_str(&format!("{pad}}}\n"));
        }
        Stmt::Apply {
            transforms, body, ..
        } => {
            let tparts: Vec<String> = transforms
                .iter()
                .map(|t| {
                    if t.args.is_empty() && t.kwargs.is_empty() {
                        t.name.clone()
                    } else {
                        let mut ps: Vec<String> = t.args.iter().map(fmt_expr).collect();
                        for (k, v) in &t.kwargs {
                            ps.push(format!("{k}: {}", fmt_expr(v)));
                        }
                        format!("{}({})", t.name, ps.join(", "))
                    }
                })
                .collect();
            out.push_str(&format!("{pad}apply {} {{\n", tparts.join(", ")));
            for s in body {
                fmt_stmt(s, indent + 1, out);
            }
            out.push_str(&format!("{pad}}}\n"));
        }
        Stmt::WorkPlane {
            name,
            fields,
            body,
            ..
        } => {
            let fparts: Vec<String> = fields
                .iter()
                .map(|(k, v)| format!("{k}: {}", fmt_expr(v)))
                .collect();
            out.push_str(&format!(
                "{pad}work_plane {} ({}) {{\n",
                fmt_str(name),
                fparts.join(", ")
            ));
            for s in body {
                fmt_stmt(s, indent + 1, out);
            }
            out.push_str(&format!("{pad}}}\n"));
        }
    }
}

pub fn fmt_expr(expr: &Expr) -> String {
    match expr {
        Expr::Quantity(q, _) => fmt_qty(*q),
        Expr::Str(s, _) => fmt_str(s),
        Expr::Bool(b, _) => if *b { "true".into() } else { "false".into() },
        Expr::Ident(id, _) => id.clone(),
        Expr::Unary { op, operand, .. } => format!("{op}{}", fmt_expr(operand)),
        Expr::Binary {
            op, left, right, ..
        } => format!("({} {op} {})", fmt_expr(left), fmt_expr(right)),
        Expr::Range { start, end, .. } => format!("{}..{}", fmt_expr(start), fmt_expr(end)),
        Expr::Tuple(items, _) => {
            let inner: Vec<String> = items.iter().map(fmt_expr).collect();
            format!("({})", inner.join(", "))
        }
        Expr::List(items, _) => {
            let inner: Vec<String> = items.iter().map(fmt_expr).collect();
            format!("[{}]", inner.join(", "))
        }
        Expr::LinePath { start, end, .. } => {
            format!("line from {} to {}", fmt_expr(start), fmt_expr(end))
        }
        Expr::Call {
            name,
            args,
            kwargs,
            ..
        } => {
            if name == "__dia__" && args.len() == 1 {
                return format!("dia {}", fmt_expr(&args[0]));
            }
            if name == "__rad__" && args.len() == 1 {
                return format!("rad {}", fmt_expr(&args[0]));
            }
            if name == "__record__" && args.is_empty() {
                let parts: Vec<String> = kwargs
                    .iter()
                    .map(|(k, v)| format!("{k}: {}", fmt_expr(v)))
                    .collect();
                return format!("{{ {} }}", parts.join(", "));
            }
            let mut parts: Vec<String> = args.iter().map(fmt_expr).collect();
            for (k, v) in kwargs {
                parts.push(format!("{k}: {}", fmt_expr(v)));
            }
            format!("{name}({})", parts.join(", "))
        }
    }
}

fn fmt_qty(q: Quantity) -> String {
    let v = fmt_f64(q.value);
    match q.dimension {
        Dimension::Length => format!("{v}mm"),
        Dimension::Diameter => format!("dia {v}mm"),
        Dimension::Radius => format!("rad {v}mm"),
        Dimension::Angle => format!("{v}deg"),
        Dimension::SurfaceSpeed => format!("{v} m/min"),
        Dimension::SpindleSpeed => format!("{v} rpm"),
        Dimension::FeedPerRev => format!("{v} mm/rev"),
        Dimension::FeedPerMin => format!("{v} mm/min"),
        Dimension::FeedPerTooth => format!("{v} mm/tooth"),
        Dimension::Percent => format!("{v}%"),
        Dimension::Count => v,
    }
}

fn fmt_f64(v: f64) -> String {
    if !v.is_finite() {
        return "0".into();
    }
    let clean = if v.abs() < 1e-9 { 0.0 } else { v };
    if (clean - clean.round()).abs() < 1e-6 {
        format!("{}", clean.round() as i64)
    } else {
        let s = format!("{clean:.4}");
        let trimmed = s.trim_end_matches('0').trim_end_matches('.');
        if trimmed == "-0" || trimmed.is_empty() {
            "0".into()
        } else {
            trimmed.to_string()
        }
    }
}

fn fmt_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => {}
            other => out.push(other),
        }
    }
    out.push('"');
    out
}
