//! Zero-dependency single-stroke Hershey-style CNC vector font for `engrave` operations.
//!
//! Each glyph is defined in a normalized unit-height box:
//! - Y in `[0.0, 1.0]` (`0.0` = baseline, `1.0` = cap height)
//! - X in `[0.0, advance]` (proportional clean monospace-friendly CNC widths)
//!
//! Strokes are crafted as crisp geometric polylines specifically optimized for
//! 3-axis VMC `G01` engraving with minimal pen-lifts and nearest-endpoint stroke
//! direction optimization to minimize rapid air-travel between strokes.

/// A single continuous engraved polyline (no pen-lift within a stroke).
#[derive(Debug, Clone, PartialEq)]
pub struct StrokePolyline {
    pub points: Vec<(f64, f64)>,
}

/// Complete laid-out engraving toolpath in XY part coordinates (mm).
#[derive(Debug, Clone)]
pub struct EngravedTextLayout {
    pub strokes: Vec<StrokePolyline>,
    pub width_mm: f64,
    pub height_mm: f64,
    /// `(min_x, max_x, min_y, max_y)` in mm across all stroke points.
    pub bounds: (f64, f64, f64, f64),
    /// Characters in the input string that were not found in the vector font.
    pub unsupported_chars: Vec<char>,
}

struct GlyphDef {
    advance: f64,
    strokes: &'static [&'static [(f64, f64)]],
}

/// Returns true if `ch` is natively supported by the ClearNC single-stroke CNC vector font.
pub fn is_supported_char(ch: char) -> bool {
    let c = ch.to_ascii_uppercase();
    matches!(
        c,
        'A'..='Z'
            | '0'..='9'
            | '-'
            | '.'
            | '/'
            | '_'
            | ':'
            | '+'
            | '#'
            | '('
            | ')'
            | ' '
            | ','
            | '='
            | '*'
    )
}

fn glyph_for(ch: char) -> Option<GlyphDef> {
    let c = ch.to_ascii_uppercase();
    Some(match c {
        ' ' => GlyphDef {
            advance: 0.50,
            strokes: &[],
        },
        // ---- UPPERCASE LETTERS A–Z ----
        'A' => GlyphDef {
            advance: 0.64,
            strokes: &[
                &[(0.00, 0.00), (0.32, 1.00), (0.64, 0.00)],
                &[(0.11, 0.34), (0.53, 0.34)],
            ],
        },
        'B' => GlyphDef {
            advance: 0.62,
            strokes: &[
                &[
                    (0.00, 0.00),
                    (0.00, 1.00),
                    (0.42, 1.00),
                    (0.54, 0.94),
                    (0.58, 0.84),
                    (0.58, 0.70),
                    (0.52, 0.59),
                    (0.42, 0.53),
                    (0.00, 0.53),
                ],
                &[
                    (0.42, 0.53),
                    (0.55, 0.47),
                    (0.62, 0.35),
                    (0.62, 0.18),
                    (0.55, 0.06),
                    (0.42, 0.00),
                    (0.00, 0.00),
                ],
            ],
        },
        'C' => GlyphDef {
            advance: 0.62,
            strokes: &[&[
                (0.62, 0.82),
                (0.52, 0.95),
                (0.36, 1.00),
                (0.20, 0.95),
                (0.08, 0.82),
                (0.00, 0.62),
                (0.00, 0.38),
                (0.08, 0.18),
                (0.20, 0.05),
                (0.36, 0.00),
                (0.52, 0.05),
                (0.62, 0.18),
            ]],
        },
        'D' => GlyphDef {
            advance: 0.62,
            strokes: &[&[
                (0.00, 0.00),
                (0.00, 1.00),
                (0.34, 1.00),
                (0.50, 0.93),
                (0.59, 0.78),
                (0.62, 0.58),
                (0.62, 0.42),
                (0.59, 0.22),
                (0.50, 0.07),
                (0.34, 0.00),
                (0.00, 0.00),
            ]],
        },
        'E' => GlyphDef {
            advance: 0.58,
            strokes: &[
                &[(0.58, 1.00), (0.00, 1.00), (0.00, 0.00), (0.58, 0.00)],
                &[(0.00, 0.52), (0.46, 0.52)],
            ],
        },
        'F' => GlyphDef {
            advance: 0.56,
            strokes: &[
                &[(0.56, 1.00), (0.00, 1.00), (0.00, 0.00)],
                &[(0.00, 0.52), (0.44, 0.52)],
            ],
        },
        'G' => GlyphDef {
            advance: 0.64,
            strokes: &[&[
                (0.62, 0.82),
                (0.52, 0.95),
                (0.36, 1.00),
                (0.20, 0.95),
                (0.08, 0.82),
                (0.00, 0.62),
                (0.00, 0.38),
                (0.08, 0.18),
                (0.20, 0.05),
                (0.36, 0.00),
                (0.54, 0.06),
                (0.64, 0.20),
                (0.64, 0.46),
                (0.36, 0.46),
            ]],
        },
        'H' => GlyphDef {
            advance: 0.62,
            strokes: &[
                &[(0.00, 1.00), (0.00, 0.00)],
                &[(0.62, 1.00), (0.62, 0.00)],
                &[(0.00, 0.52), (0.62, 0.52)],
            ],
        },
        'I' => GlyphDef {
            advance: 0.36,
            strokes: &[
                &[(0.02, 1.00), (0.34, 1.00)],
                &[(0.18, 1.00), (0.18, 0.00)],
                &[(0.02, 0.00), (0.34, 0.00)],
            ],
        },
        'J' => GlyphDef {
            advance: 0.54,
            strokes: &[&[
                (0.50, 1.00),
                (0.50, 0.26),
                (0.44, 0.10),
                (0.32, 0.01),
                (0.18, 0.00),
                (0.06, 0.08),
                (0.00, 0.22),
            ]],
        },
        'K' => GlyphDef {
            advance: 0.62,
            strokes: &[
                &[(0.00, 1.00), (0.00, 0.00)],
                &[(0.60, 1.00), (0.00, 0.42)],
                &[(0.18, 0.59), (0.62, 0.00)],
            ],
        },
        'L' => GlyphDef {
            advance: 0.56,
            strokes: &[&[(0.00, 1.00), (0.00, 0.00), (0.56, 0.00)]],
        },
        'M' => GlyphDef {
            advance: 0.76,
            strokes: &[&[
                (0.00, 0.00),
                (0.00, 1.00),
                (0.38, 0.34),
                (0.76, 1.00),
                (0.76, 0.00),
            ]],
        },
        'N' => GlyphDef {
            advance: 0.64,
            strokes: &[&[(0.00, 0.00), (0.00, 1.00), (0.64, 0.00), (0.64, 1.00)]],
        },
        'O' => GlyphDef {
            advance: 0.66,
            strokes: &[&[
                (0.33, 1.00),
                (0.17, 0.95),
                (0.06, 0.82),
                (0.00, 0.62),
                (0.00, 0.38),
                (0.06, 0.18),
                (0.17, 0.05),
                (0.33, 0.00),
                (0.49, 0.05),
                (0.60, 0.18),
                (0.66, 0.38),
                (0.66, 0.62),
                (0.60, 0.82),
                (0.49, 0.95),
                (0.33, 1.00),
            ]],
        },
        'P' => GlyphDef {
            advance: 0.60,
            strokes: &[&[
                (0.00, 0.00),
                (0.00, 1.00),
                (0.40, 1.00),
                (0.54, 0.94),
                (0.60, 0.82),
                (0.60, 0.66),
                (0.54, 0.54),
                (0.40, 0.48),
                (0.00, 0.48),
            ]],
        },
        'Q' => GlyphDef {
            advance: 0.66,
            strokes: &[
                &[
                    (0.33, 1.00),
                    (0.17, 0.95),
                    (0.06, 0.82),
                    (0.00, 0.62),
                    (0.00, 0.38),
                    (0.06, 0.18),
                    (0.17, 0.05),
                    (0.33, 0.00),
                    (0.49, 0.05),
                    (0.60, 0.18),
                    (0.66, 0.38),
                    (0.66, 0.62),
                    (0.60, 0.82),
                    (0.49, 0.95),
                    (0.33, 1.00),
                ],
                &[(0.40, 0.24), (0.66, -0.04)],
            ],
        },
        'R' => GlyphDef {
            advance: 0.62,
            strokes: &[
                &[
                    (0.00, 0.00),
                    (0.00, 1.00),
                    (0.40, 1.00),
                    (0.54, 0.94),
                    (0.60, 0.82),
                    (0.60, 0.66),
                    (0.54, 0.54),
                    (0.40, 0.48),
                    (0.00, 0.48),
                ],
                &[(0.34, 0.48), (0.62, 0.00)],
            ],
        },
        'S' => GlyphDef {
            advance: 0.60,
            strokes: &[&[
                (0.58, 0.84),
                (0.48, 0.96),
                (0.32, 1.00),
                (0.16, 0.96),
                (0.04, 0.86),
                (0.02, 0.72),
                (0.08, 0.60),
                (0.22, 0.54),
                (0.42, 0.48),
                (0.55, 0.40),
                (0.60, 0.26),
                (0.56, 0.12),
                (0.44, 0.03),
                (0.28, 0.00),
                (0.12, 0.04),
                (0.00, 0.16),
            ]],
        },
        'T' => GlyphDef {
            advance: 0.62,
            strokes: &[
                &[(0.00, 1.00), (0.62, 1.00)],
                &[(0.31, 1.00), (0.31, 0.00)],
            ],
        },
        'U' => GlyphDef {
            advance: 0.64,
            strokes: &[&[
                (0.00, 1.00),
                (0.00, 0.28),
                (0.06, 0.12),
                (0.18, 0.03),
                (0.32, 0.00),
                (0.46, 0.03),
                (0.58, 0.12),
                (0.64, 0.28),
                (0.64, 1.00),
            ]],
        },
        'V' => GlyphDef {
            advance: 0.64,
            strokes: &[&[(0.00, 1.00), (0.32, 0.00), (0.64, 1.00)]],
        },
        'W' => GlyphDef {
            advance: 0.80,
            strokes: &[&[
                (0.00, 1.00),
                (0.18, 0.00),
                (0.40, 0.66),
                (0.62, 0.00),
                (0.80, 1.00),
            ]],
        },
        'X' => GlyphDef {
            advance: 0.62,
            strokes: &[
                &[(0.00, 1.00), (0.62, 0.00)],
                &[(0.62, 1.00), (0.00, 0.00)],
            ],
        },
        'Y' => GlyphDef {
            advance: 0.62,
            strokes: &[
                &[(0.00, 1.00), (0.31, 0.50), (0.62, 1.00)],
                &[(0.31, 0.50), (0.31, 0.00)],
            ],
        },
        'Z' => GlyphDef {
            advance: 0.60,
            strokes: &[&[(0.00, 1.00), (0.60, 1.00), (0.00, 0.00), (0.60, 0.00)]],
        },
        // ---- DIGITS 0–9 ----
        '0' => GlyphDef {
            advance: 0.60,
            strokes: &[
                &[
                    (0.30, 1.00),
                    (0.15, 0.94),
                    (0.05, 0.80),
                    (0.00, 0.60),
                    (0.00, 0.40),
                    (0.05, 0.20),
                    (0.15, 0.06),
                    (0.30, 0.00),
                    (0.45, 0.06),
                    (0.55, 0.20),
                    (0.60, 0.40),
                    (0.60, 0.60),
                    (0.55, 0.80),
                    (0.45, 0.94),
                    (0.30, 1.00),
                ],
                &[(0.12, 0.22), (0.48, 0.78)],
            ],
        },
        '1' => GlyphDef {
            advance: 0.44,
            strokes: &[
                &[(0.08, 0.80), (0.24, 1.00), (0.24, 0.00)],
                &[(0.04, 0.00), (0.44, 0.00)],
            ],
        },
        '2' => GlyphDef {
            advance: 0.60,
            strokes: &[&[
                (0.04, 0.78),
                (0.12, 0.93),
                (0.28, 1.00),
                (0.45, 0.96),
                (0.56, 0.86),
                (0.58, 0.72),
                (0.52, 0.56),
                (0.34, 0.36),
                (0.00, 0.00),
                (0.60, 0.00),
            ]],
        },
        '3' => GlyphDef {
            advance: 0.60,
            strokes: &[&[
                (0.06, 0.86),
                (0.18, 0.97),
                (0.34, 1.00),
                (0.50, 0.93),
                (0.58, 0.80),
                (0.56, 0.66),
                (0.44, 0.56),
                (0.26, 0.53),
                (0.46, 0.49),
                (0.58, 0.38),
                (0.60, 0.22),
                (0.52, 0.08),
                (0.36, 0.00),
                (0.16, 0.03),
                (0.02, 0.14),
            ]],
        },
        '4' => GlyphDef {
            advance: 0.62,
            strokes: &[
                &[(0.46, 0.00), (0.46, 1.00), (0.00, 0.32), (0.62, 0.32)],
            ],
        },
        '5' => GlyphDef {
            advance: 0.60,
            strokes: &[&[
                (0.56, 1.00),
                (0.08, 1.00),
                (0.04, 0.56),
                (0.18, 0.64),
                (0.36, 0.65),
                (0.52, 0.56),
                (0.60, 0.40),
                (0.58, 0.20),
                (0.48, 0.06),
                (0.30, 0.00),
                (0.12, 0.04),
                (0.00, 0.16),
            ]],
        },
        '6' => GlyphDef {
            advance: 0.60,
            strokes: &[&[
                (0.54, 0.86),
                (0.42, 0.98),
                (0.26, 1.00),
                (0.12, 0.90),
                (0.03, 0.72),
                (0.00, 0.46),
                (0.03, 0.20),
                (0.14, 0.05),
                (0.30, 0.00),
                (0.46, 0.06),
                (0.57, 0.19),
                (0.60, 0.34),
                (0.55, 0.49),
                (0.42, 0.58),
                (0.26, 0.58),
                (0.10, 0.50),
                (0.01, 0.36),
            ]],
        },
        '7' => GlyphDef {
            advance: 0.58,
            strokes: &[&[(0.00, 1.00), (0.58, 1.00), (0.20, 0.00)]],
        },
        '8' => GlyphDef {
            advance: 0.60,
            strokes: &[&[
                (0.30, 0.54),
                (0.14, 0.60),
                (0.05, 0.72),
                (0.06, 0.86),
                (0.16, 0.96),
                (0.30, 1.00),
                (0.44, 0.96),
                (0.54, 0.86),
                (0.55, 0.72),
                (0.46, 0.60),
                (0.30, 0.54),
                (0.12, 0.47),
                (0.02, 0.34),
                (0.00, 0.20),
                (0.10, 0.06),
                (0.30, 0.00),
                (0.50, 0.06),
                (0.60, 0.20),
                (0.58, 0.34),
                (0.48, 0.47),
                (0.30, 0.54),
            ]],
        },
        '9' => GlyphDef {
            advance: 0.60,
            strokes: &[&[
                (0.58, 0.64),
                (0.49, 0.50),
                (0.34, 0.42),
                (0.18, 0.42),
                (0.06, 0.51),
                (0.00, 0.66),
                (0.04, 0.82),
                (0.15, 0.95),
                (0.30, 1.00),
                (0.46, 0.94),
                (0.56, 0.80),
                (0.60, 0.54),
                (0.57, 0.28),
                (0.48, 0.10),
                (0.34, 0.00),
                (0.18, 0.02),
                (0.06, 0.14),
            ]],
        },
        // ---- PUNCTUATION & SYMBOLS ----
        '-' => GlyphDef {
            advance: 0.48,
            strokes: &[&[(0.04, 0.50), (0.44, 0.50)]],
        },
        '.' => GlyphDef {
            advance: 0.22,
            strokes: &[&[
                (0.07, 0.08),
                (0.15, 0.08),
                (0.15, 0.00),
                (0.07, 0.00),
                (0.07, 0.08),
            ]],
        },
        ',' => GlyphDef {
            advance: 0.24,
            strokes: &[&[(0.14, 0.10), (0.14, 0.00), (0.04, -0.14)]],
        },
        '/' => GlyphDef {
            advance: 0.52,
            strokes: &[&[(0.02, 0.00), (0.50, 1.00)]],
        },
        '_' => GlyphDef {
            advance: 0.56,
            strokes: &[&[(0.00, -0.06), (0.56, -0.06)]],
        },
        ':' => GlyphDef {
            advance: 0.24,
            strokes: &[
                &[
                    (0.08, 0.72),
                    (0.16, 0.72),
                    (0.16, 0.64),
                    (0.08, 0.64),
                    (0.08, 0.72),
                ],
                &[
                    (0.08, 0.16),
                    (0.16, 0.16),
                    (0.16, 0.08),
                    (0.08, 0.08),
                    (0.08, 0.16),
                ],
            ],
        },
        '+' => GlyphDef {
            advance: 0.56,
            strokes: &[
                &[(0.04, 0.50), (0.52, 0.50)],
                &[(0.28, 0.76), (0.28, 0.24)],
            ],
        },
        '=' => GlyphDef {
            advance: 0.56,
            strokes: &[
                &[(0.04, 0.64), (0.52, 0.64)],
                &[(0.04, 0.36), (0.52, 0.36)],
            ],
        },
        '*' => GlyphDef {
            advance: 0.52,
            strokes: &[
                &[(0.26, 0.86), (0.26, 0.34)],
                &[(0.04, 0.74), (0.48, 0.46)],
                &[(0.48, 0.74), (0.04, 0.46)],
            ],
        },
        '#' => GlyphDef {
            advance: 0.64,
            strokes: &[
                &[(0.16, 0.04), (0.28, 0.96)],
                &[(0.38, 0.04), (0.50, 0.96)],
                &[(0.04, 0.68), (0.60, 0.68)],
                &[(0.00, 0.32), (0.56, 0.32)],
            ],
        },
        '(' => GlyphDef {
            advance: 0.34,
            strokes: &[&[
                (0.30, 1.00),
                (0.16, 0.84),
                (0.08, 0.62),
                (0.08, 0.38),
                (0.16, 0.16),
                (0.30, 0.00),
            ]],
        },
        ')' => GlyphDef {
            advance: 0.34,
            strokes: &[&[
                (0.04, 1.00),
                (0.18, 0.84),
                (0.26, 0.62),
                (0.26, 0.38),
                (0.18, 0.16),
                (0.04, 0.00),
            ]],
        },
        _ => return None,
    })
}

/// Lay out `text` into single-stroke CNC polylines in part XY coordinates (mm).
///
/// - `height_mm`: cap height (mm)
/// - `spacing`: character spacing multiplier (`1.0` default)
/// - `align`: `"left"` (default), `"center"`, or `"right"`
/// - `at`: anchor position `(x, y)` in mm (vertically centered at `at.1`)
/// - `angle_deg`: counter-clockwise rotation angle (degrees) about `at`
pub fn layout_text(
    text: &str,
    height_mm: f64,
    spacing: f64,
    align: &str,
    at: (f64, f64),
    angle_deg: f64,
) -> EngravedTextLayout {
    let h = height_mm.max(0.1);
    let sp = spacing.clamp(0.2, 5.0);
    let gap = 0.22 * sp;

    // 1. Collect glyphs and compute total unscaled width
    let mut glyph_entries: Vec<(f64, Option<GlyphDef>)> = Vec::new();
    let mut unsupported_chars: Vec<char> = Vec::new();
    let mut cursor_u = 0.0;
    let chars: Vec<char> = text.chars().collect();
    for (idx, &ch) in chars.iter().enumerate() {
        let g = glyph_for(ch);
        let adv = if let Some(ref gd) = g {
            gd.advance
        } else {
            if !unsupported_chars.contains(&ch) {
                unsupported_chars.push(ch);
            }
            0.50
        };
        glyph_entries.push((cursor_u, g));
        cursor_u += adv;
        if idx + 1 < chars.len() {
            cursor_u += gap;
        }
    }

    let total_w_mm = cursor_u * h;
    let x_off_mm = match align.to_ascii_lowercase().as_str() {
        "center" | "centre" | "middle" => -0.5 * total_w_mm,
        "right" => -total_w_mm,
        _ => 0.0,
    };
    let y_off_mm = -0.5 * h;

    let rad = angle_deg.to_radians();
    let cos_a = rad.cos();
    let sin_a = rad.sin();

    let transform_pt = |lx: f64, ly: f64| -> (f64, f64) {
        let rx = lx * cos_a - ly * sin_a;
        let ry = lx * sin_a + ly * cos_a;
        (at.0 + rx, at.1 + ry)
    };

    // 2. Build stroke polylines with nearest-endpoint direction flipping to reduce air-travel
    let mut strokes: Vec<StrokePolyline> = Vec::new();
    let mut last_end: Option<(f64, f64)> = None;
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    for (x_u, glyph_opt) in glyph_entries {
        let Some(gd) = glyph_opt else {
            continue;
        };
        for raw_stroke in gd.strokes {
            if raw_stroke.len() < 2 {
                continue;
            }
            let mut pts: Vec<(f64, f64)> = raw_stroke
                .iter()
                .map(|&(gx, gy)| {
                    let lx = (x_u + gx) * h + x_off_mm;
                    let ly = gy * h + y_off_mm;
                    transform_pt(lx, ly)
                })
                .collect();

            if let Some(prev) = last_end {
                let first = pts[0];
                let last = *pts.last().unwrap();
                let d_first = (first.0 - prev.0).hypot(first.1 - prev.1);
                let d_last = (last.0 - prev.0).hypot(last.1 - prev.1);
                if d_last + 1e-6 < d_first {
                    pts.reverse();
                }
            }

            for &(px, py) in &pts {
                min_x = min_x.min(px);
                max_x = max_x.max(px);
                min_y = min_y.min(py);
                max_y = max_y.max(py);
            }
            last_end = pts.last().copied();
            strokes.push(StrokePolyline { points: pts });
        }
    }

    let bounds = if min_x.is_finite() {
        (min_x, max_x, min_y, max_y)
    } else {
        (at.0, at.0, at.1, at.1)
    };

    EngravedTextLayout {
        strokes,
        width_mm: total_w_mm,
        height_mm: h,
        bounds,
        unsupported_chars,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_required_characters_generate_strokes() {
        let required = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-./_:+ #()";
        for ch in required.chars() {
            assert!(is_supported_char(ch), "expected '{ch}' to be supported");
            let lay = layout_text(&ch.to_string(), 6.0, 1.0, "left", (0.0, 0.0), 0.0);
            assert!(lay.unsupported_chars.is_empty());
            if ch != ' ' {
                assert!(!lay.strokes.is_empty(), "expected non-empty strokes for '{ch}'");
            }
        }
    }

    #[test]
    fn center_align_and_rotation_bounds_are_accurate() {
        let lay = layout_text("MOCHA-01 REV C", 6.0, 1.0, "center", (0.0, 0.0), 0.0);
        assert!(lay.unsupported_chars.is_empty());
        assert!(lay.width_mm > 50.0 && lay.width_mm < 90.0);
        let cx = 0.5 * (lay.bounds.0 + lay.bounds.1);
        let cy = 0.5 * (lay.bounds.2 + lay.bounds.3);
        assert!(cx.abs() < 1.0, "expected X centered near 0, got {cx}");
        assert!(cy.abs() < 0.5, "expected Y centered near 0, got {cy}");

        let rot = layout_text("MOCHA-01 REV C", 6.0, 1.0, "center", (10.0, -5.0), 90.0);
        let rcx = 0.5 * (rot.bounds.0 + rot.bounds.1);
        let rcy = 0.5 * (rot.bounds.2 + rot.bounds.3);
        assert!((rcx - 10.0).abs() < 0.5, "expected rotated X centered near 10, got {rcx}");
        assert!((rcy - (-5.0)).abs() < 1.0, "expected rotated Y centered near -5, got {rcy}");
        let span_y = rot.bounds.3 - rot.bounds.2;
        assert!(span_y > 50.0, "expected 90deg rotated text to span along Y, got {span_y}");
    }
}
