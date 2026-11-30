//! Lathe finishing paths, computed in the compiler (no `G41`/`G42`):
//!
//! 1. A profile's corner `chamfer` and `fillet` modifiers become explicit segments.
//! 2. The finishing path is offset so the insert's nose circle, not its imaginary tip, runs along
//!    the profile. Faces and cylinders come out unchanged; chamfers, tapers and arcs no longer leave
//!    stock (a 0.4 mm nose on a 45° chamfer leaves 0.234 mm of radius without this).
//! 3. Rough boring stops each pass where the finished bore gets narrower than it, and takes a pass
//!    at each of the bore's diameters, so a stepped bore is neither cut away nor left heavy.
//!
//! Geometry is in the (z, r) half-plane with z to the right and r (radius) up, the view in which
//! `G02` is clockwise on a lathe. An OD profile runs from the front face toward the chuck with the
//! material on its left, so the nose centre runs at `nose_r` to its right. A right-hand OD tool's
//! imaginary tip (tip direction 3) sits `nose_r` below and behind the nose centre: the tip path is
//! the centre path shifted by (-nose_r, -nose_r).

use crate::expander::EvaluatedProfile;

const EPS: f64 = 1e-9;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct P {
    pub z: f64,
    pub r: f64,
}

impl P {
    fn add(self, o: P) -> P { P { z: self.z + o.z, r: self.r + o.r } }
    fn sub(self, o: P) -> P { P { z: self.z - o.z, r: self.r - o.r } }
    fn mul(self, k: f64) -> P { P { z: self.z * k, r: self.r * k } }
    fn len(self) -> f64 { self.z.hypot(self.r) }
    fn unit(self) -> P { let l = self.len().max(EPS); self.mul(1.0 / l) }
    fn cross(self, o: P) -> f64 { self.z * o.r - self.r * o.z }
    fn dot(self, o: P) -> f64 { self.z * o.z + self.r * o.r }
    /// The normal to the right of a travel direction.
    fn right(self) -> P { P { z: self.r, r: -self.z } }
}

/// One element of a path: a line, or an arc about `c` (clockwise if `cw`), from `a` to `b`.
#[derive(Clone, Copy, Debug)]
pub struct Seg {
    pub a: P,
    pub b: P,
    pub arc: Option<(P, f64, bool)>,
}

impl Seg {
    fn line(a: P, b: P) -> Seg { Seg { a, b, arc: None } }

    /// The travel direction at `p` on this element.
    fn tangent_at(&self, p: P) -> P {
        match self.arc {
            None => self.b.sub(self.a).unit(),
            Some((c, _, cw)) => {
                let radial = p.sub(c).unit();
                if cw { radial.right() } else { radial.right().mul(-1.0) }
            }
        }
    }
}

/// A finishing move: where it ends, and its arc radius and direction if it is an arc.
#[derive(Clone, Copy, Debug)]
pub struct Move2 {
    pub to: P,
    pub arc: Option<(f64, bool)>,
}

/// The centre of the minor arc from `a` to `b` of radius `rad`, clockwise if `cw`.
fn arc_centre(a: P, b: P, rad: f64, cw: bool) -> Option<P> {
    let chord = b.sub(a);
    let l = chord.len();
    if l < EPS || rad < l / 2.0 - 1e-7 {
        return None;
    }
    let h = (rad * rad - l * l / 4.0).max(0.0).sqrt();
    let mid = a.add(chord.mul(0.5));
    let side = if cw { chord.unit().right() } else { chord.unit().right().mul(-1.0) };
    Some(mid.add(side.mul(h)))
}

/// The profile as explicit elements, its corner chamfers and fillets cut in. A modifier on a
/// segment applies at its end, between two lines; elsewhere it is left out.
pub fn explicit(prof: &EvaluatedProfile) -> Vec<Seg> {
    let segs = &prof.segments;
    if segs.len() < 2 {
        return Vec::new();
    }
    let pt = |i: usize| P { z: segs[i].z_mm, r: segs[i].dia_mm / 2.0 };
    // Each element with the index of the profile vertex it ends at.
    let mut out: Vec<(Seg, usize)> = Vec::new();
    for i in 1..segs.len() {
        let (a, b) = (pt(i - 1), pt(i));
        if b.sub(a).len() < EPS {
            continue;
        }
        let arc = if segs[i].kind == "arc" {
            segs[i].radius_mm.and_then(|rad| {
                let cw = segs[i].direction.as_deref() != Some("ccw");
                arc_centre(a, b, rad, cw).map(|c| (c, rad, cw))
            })
        } else {
            None
        };
        out.push((Seg { a, b, arc }, i));
    }
    let mut result: Vec<Seg> = Vec::new();
    let mut next_start: Option<P> = None;
    for k in 0..out.len() {
        let (mut cur, vi) = out[k];
        if let Some(a) = next_start.take() {
            cur.a = a;
        }
        result.push(cur);
        let Some(&(next, _)) = out.get(k + 1) else { continue };
        let (chamfer, fillet) = (segs[vi].chamfer_mm, segs[vi].fillet_mm);
        if cur.arc.is_some() || next.arc.is_some() || (chamfer.is_none() && fillet.is_none()) {
            continue;
        }
        let v = cur.b;
        let d_in = cur.b.sub(cur.a).unit();
        let d_out = next.b.sub(next.a).unit();
        let turn = d_in.cross(d_out);
        if turn.abs() < 1e-9 {
            continue;
        }
        let (trim, insert) = if let Some(c) = chamfer.filter(|c| *c > EPS) {
            (c, None)
        } else if let Some(rad) = fillet.filter(|f| *f > EPS) {
            let alpha = d_in.dot(d_out).clamp(-1.0, 1.0).acos();
            (rad * (alpha / 2.0).tan(), Some(rad))
        } else {
            continue;
        };
        if trim >= cur.b.sub(cur.a).len() - EPS || trim >= next.b.sub(next.a).len() - EPS {
            continue;
        }
        let p_in = v.sub(d_in.mul(trim));
        let p_out = v.add(d_out.mul(trim));
        result.last_mut().unwrap().b = p_in;
        match insert {
            None => result.push(Seg::line(p_in, p_out)),
            Some(rad) => {
                let left = turn > 0.0;
                let n = if left { d_in.right().mul(-1.0) } else { d_in.right() };
                result.push(Seg { a: p_in, b: p_out, arc: Some((p_in.add(n.mul(rad)), rad, !left)) });
            }
        }
        next_start = Some(p_out);
    }
    result
}

/// The intersection of two elements, as full lines and circles, nearest `near`.
fn intersect(x: &Seg, y: &Seg, near: P) -> Option<P> {
    let pick = |cands: Vec<P>| cands.into_iter().min_by(|p, q| p.sub(near).len().total_cmp(&q.sub(near).len()));
    match (x.arc, y.arc) {
        (None, None) => {
            let (d1, d2) = (x.b.sub(x.a), y.b.sub(y.a));
            let den = d1.cross(d2);
            if den.abs() < EPS {
                return None;
            }
            let t = y.a.sub(x.a).cross(d2) / den;
            Some(x.a.add(d1.mul(t)))
        }
        (None, Some((c, rad, _))) | (Some((c, rad, _)), None) => {
            let l = if x.arc.is_none() { x } else { y };
            let d = l.b.sub(l.a).unit();
            let f = l.a.sub(c);
            let b = f.dot(d);
            let disc = b * b - (f.dot(f) - rad * rad);
            if disc < -1e-9 {
                return None;
            }
            let s = disc.max(0.0).sqrt();
            pick(vec![l.a.add(d.mul(-b - s)), l.a.add(d.mul(-b + s))])
        }
        (Some((c1, r1, _)), Some((c2, r2, _))) => {
            let d = c2.sub(c1);
            let dist = d.len();
            if dist < EPS || dist > r1 + r2 + 1e-9 || dist < (r1 - r2).abs() - 1e-9 {
                return None;
            }
            let a = (r1 * r1 - r2 * r2 + dist * dist) / (2.0 * dist);
            let h = (r1 * r1 - a * a).max(0.0).sqrt();
            let m = c1.add(d.mul(a / dist));
            let off = d.unit().right().mul(h);
            pick(vec![m.add(off), m.sub(off)])
        }
    }
}

/// The imaginary-tip path that puts a `nose_r` nose on the profile, as a start point and moves.
/// `None` where the nose cannot follow it (a concave corner tighter than the nose, in a way the
/// offset cannot resolve): the caller then finishes along the profile itself.
pub fn nose_compensated(segs: &[Seg], nose_r: f64) -> Option<(P, Vec<Move2>)> {
    if segs.is_empty() {
        return None;
    }
    if nose_r <= EPS {
        let moves = segs.iter().map(|s| Move2 { to: s.b, arc: s.arc.map(|(_, r, cw)| (r, cw)) }).collect();
        return Some((segs[0].a, moves));
    }
    // Each element offset to the right by the nose radius. An arc whose offset radius vanishes is
    // dropped: its neighbours meet across it.
    let mut off: Vec<(Seg, P)> = Vec::new(); // the offset element, and the original vertex it starts at
    for s in segs {
        let o = match s.arc {
            None => {
                let n = s.b.sub(s.a).unit().right().mul(nose_r);
                Seg::line(s.a.add(n), s.b.add(n))
            }
            Some((c, rad, cw)) => {
                let rr = if cw { rad - nose_r } else { rad + nose_r };
                if rr <= 1e-6 {
                    continue;
                }
                let k = rr / rad;
                Seg { a: c.add(s.a.sub(c).mul(k)), b: c.add(s.b.sub(c).mul(k)), arc: Some((c, rr, cw)) }
            }
        };
        off.push((o, s.a));
    }
    let mut path: Vec<Seg> = Vec::new();
    for (i, (o, _)) in off.iter().enumerate() {
        let mut cur = *o;
        if let Some(&prev) = path.last() {
            let v = off[i].1; // the original corner between the previous element and this one
            let turn = prev.tangent_at(prev.b).cross(cur.tangent_at(cur.a));
            if prev.b.sub(cur.a).len() < 1e-7 {
                cur.a = prev.b;
            } else if turn > 0.0 {
                // Convex: the nose rolls round the corner.
                path.push(Seg { a: prev.b, b: cur.a, arc: Some((v, nose_r, false)) });
            } else {
                // Concave: the two offsets cross; both end there.
                let x = intersect(&prev, &cur, prev.b.add(cur.a).mul(0.5))?;
                path.last_mut().unwrap().b = x;
                cur.a = x;
            }
        }
        path.push(cur);
    }
    if path.is_empty() {
        return None;
    }
    let shift = P { z: -nose_r, r: -nose_r };
    let start = path[0].a.add(shift);
    let moves = path
        .iter()
        .filter(|s| s.b.sub(s.a).len() > 1e-7)
        .map(|s| Move2 { to: s.b.add(shift), arc: s.arc.map(|(_, r, cw)| (r, cw)) })
        .collect();
    Some((start, moves))
}

/// The elements as points along them, each arc in steps of at most 5°.
pub fn polyline(segs: &[Seg]) -> Vec<P> {
    let mut pts: Vec<P> = segs.first().map(|s| vec![s.a]).unwrap_or_default();
    for s in segs {
        if let Some((c, rad, cw)) = s.arc {
            let a0 = (s.a.r - c.r).atan2(s.a.z - c.z);
            let a1 = (s.b.r - c.r).atan2(s.b.z - c.z);
            let tau = std::f64::consts::TAU;
            let sweep = if cw {
                -(a0 - a1).rem_euclid(tau)
            } else {
                (a1 - a0).rem_euclid(tau)
            };
            let n = (sweep.abs() / 5f64.to_radians()).ceil().max(1.0) as usize;
            for k in 1..n {
                let t = a0 + sweep * k as f64 / n as f64;
                pts.push(P {
                    z: c.z + rad * t.cos(),
                    r: c.r + rad * t.sin(),
                });
            }
        }
        pts.push(s.b);
    }
    pts
}

/// The diameters rough boring takes its passes at, from the drilled `start_dia` out to `max_dia`:
/// steps of `2 * doc`, and a pass at each cylinder of the bore less `leave_dia`, so that a coarse
/// step never skips one. `path` is the bore, as `polyline` gives it.
pub fn bore_pass_diameters(
    path: &[P],
    start_dia: f64,
    max_dia: f64,
    doc: f64,
    leave_dia: f64,
) -> Vec<f64> {
    let mut levels: Vec<f64> = path
        .windows(2)
        .filter(|w| (w[0].z - w[1].z).abs() > 1e-4 && (w[0].r - w[1].r).abs() < 1e-6)
        .map(|w| 2.0 * w[0].r - leave_dia)
        .filter(|&d| d > start_dia + 0.05 && d < max_dia - 0.05)
        .collect();
    levels.sort_by(f64::total_cmp);
    let mut out = Vec::new();
    let mut cur = start_dia;
    while cur < max_dia - 1e-6 && out.len() < 200 {
        let nominal = (cur + 2.0 * doc).min(max_dia);
        let next = levels
            .iter()
            .copied()
            .find(|&d| d > cur + 0.05 && d <= nominal)
            .unwrap_or(nominal);
        out.push(next);
        cur = next;
    }
    out
}

/// Where a boring pass of radius `r` has to stop, running in from the mouth at `path[0]`: the
/// first z at which the finished bore is narrower than `r`, or the far end of the bore. Past it the
/// pass would cut the smaller bore away. None if the pass cannot get in at all.
pub fn bore_reach(path: &[P], r: f64) -> Option<f64> {
    let mouth = path.first()?;
    // Skip any leading radial face lead-in segments at `z == mouth.z` moving outward from a pilot
    // diameter up to the actual bore mouth (e.g. `start dia 14mm, z 0mm; line dia 22mm, z 0mm`).
    let mut start_idx = 0usize;
    while start_idx + 1 < path.len()
        && (path[start_idx + 1].z - mouth.z).abs() < 1e-4
        && path[start_idx + 1].r >= path[start_idx].r - 1e-6
    {
        start_idx += 1;
    }
    let slice = &path[start_idx..];
    let eff_mouth = slice.first()?;
    let mut reach = slice.last()?.z;
    for w in slice.windows(2) {
        let (a, b) = (w[0], w[1]);
        if a.r < r - 1e-6 {
            reach = a.z;
            break;
        }
        if b.r < r - 1e-6 {
            let t = if (a.r - b.r).abs() > EPS {
                (a.r - r) / (a.r - b.r)
            } else {
                0.0
            };
            reach = a.z + t.clamp(0.0, 1.0) * (b.z - a.z);
            break;
        }
    }
    ((reach - eff_mouth.z).abs() > 0.05).then_some(reach)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::SourceSpan;
    use crate::expander::{EvaluatedProfile, EvaluatedProfileSeg};

    fn seg(kind: &str, dia: f64, z: f64) -> EvaluatedProfileSeg {
        EvaluatedProfileSeg { kind: kind.into(), dia_mm: dia, z_mm: z, radius_mm: None, chamfer_mm: None, fillet_mm: None, direction: None }
    }

    fn prof(segments: Vec<EvaluatedProfileSeg>) -> EvaluatedProfile {
        EvaluatedProfile { name: "p".into(), side: "od".into(), segments, span: SourceSpan::default() }
    }

    #[test]
    fn faces_and_cylinders_are_unchanged_by_the_nose() {
        let p = prof(vec![seg("start", 0.0, 0.0), seg("line", 20.0, 0.0), seg("line", 20.0, -30.0)]);
        let (start, moves) = nose_compensated(&explicit(&p), 0.4).unwrap();
        assert!((start.z).abs() < 1e-9 && (start.r + 0.4).abs() < 1e-9);
        // Face along z = 0, a 90° roll round the corner, then the cylinder at r = 10. The tip ends
        // nose_r past z = -30, where the nose itself reaches the profile's end.
        let last = moves.last().unwrap().to;
        assert!((last.r - 10.0).abs() < 1e-9 && (last.z + 30.4).abs() < 1e-9);
        let face_end = moves[0].to;
        assert!((face_end.z).abs() < 1e-9 && (face_end.r - 9.6).abs() < 1e-9);
    }

    #[test]
    fn a_chamfer_modifier_is_cut_and_the_tip_path_is_offset_off_it() {
        let mut corner = seg("line", 20.0, 0.0);
        corner.chamfer_mm = Some(1.0);
        let p = prof(vec![seg("start", 0.0, 0.0), corner, seg("line", 20.0, -30.0)]);
        let e = explicit(&p);
        assert_eq!(e.len(), 3);
        assert!((e[1].a.r - 9.0).abs() < 1e-9 && (e[1].b.z + 1.0).abs() < 1e-9);
        let nr = 0.4;
        let (_, moves) = nose_compensated(&e, nr).unwrap();
        // The nose centre runs nose_r off the chamfer line; the tip is (-nr, -nr) from it, so the
        // tip runs (sqrt2 - 1) * nr inside the chamfer line, measured square to it.
        let chamfer_tip = moves.iter().map(|m| m.to).find(|t| t.z < -0.01 && t.z > -1.0).unwrap();
        let dist = (chamfer_tip.z + chamfer_tip.r - 9.0) / 2f64.sqrt();
        assert!((dist + (2f64.sqrt() - 1.0) * nr).abs() < 1e-6, "{dist}");
    }

    #[test]
    fn a_fillet_modifier_becomes_a_tangent_arc() {
        let mut corner = seg("line", 12.0, -20.0);
        corner.fillet_mm = Some(0.5);
        let p = prof(vec![seg("start", 12.0, 0.0), corner, seg("line", 16.0, -20.0)]);
        let e = explicit(&p);
        let (c, rad, cw) = e[1].arc.unwrap();
        assert!((rad - 0.5).abs() < 1e-9 && cw);
        assert!((c.z + 19.5).abs() < 1e-9 && (c.r - 6.5).abs() < 1e-9);
    }

    /// A Ø22 counterbore 10 deep, an R1 fillet in its floor corner, then Ø18 to z -32.
    fn counterbore() -> Vec<P> {
        let mut floor_corner = seg("line", 22.0, -10.0);
        floor_corner.fillet_mm = Some(1.0);
        let p = prof(vec![
            seg("start", 22.0, 0.0),
            floor_corner,
            seg("line", 18.0, -10.0),
            seg("line", 18.0, -32.0),
            seg("line", 14.0, -32.0),
        ]);
        polyline(&explicit(&p))
    }

    #[test]
    fn a_boring_pass_stops_where_the_bore_steps_down() {
        let path = counterbore();
        // The Ø18 bore takes passes to its full depth; anything wider stops at the counterbore's
        // floor, and the widest, which runs its allowance off the wall, where the fillet begins.
        assert!((bore_reach(&path, 17.7 / 2.0 + 0.15).unwrap() + 32.0).abs() < 1e-9);
        assert!((bore_reach(&path, 19.7 / 2.0 + 0.15).unwrap() + 10.0).abs() < 1e-9);
        assert!((bore_reach(&path, 21.7 / 2.0 + 0.15).unwrap() + 9.0).abs() < 1e-9);
        // A pass wider than the mouth cannot go in at all.
        assert_eq!(bore_reach(&path, 11.5), None);

        // Leading front-face lead-in segment from pilot diameter up to mouth diameter must not block passes.
        let mut with_lead = vec![P { z: 0.0, r: 7.0 }];
        with_lead.extend_from_slice(&path);
        assert!((bore_reach(&with_lead, 19.7 / 2.0 + 0.15).unwrap() + 10.0).abs() < 1e-9);
    }

    #[test]
    fn rough_boring_takes_a_pass_at_each_diameter_of_the_bore() {
        let passes = bore_pass_diameters(&counterbore(), 14.0, 21.7, 1.0, 0.3);
        assert_eq!(passes, vec![16.0, 17.7, 19.7, 21.7]);
        // A bore without steps keeps its passes at 2 * doc.
        let plain = prof(vec![
            seg("start", 18.0, 0.0),
            seg("line", 18.0, -32.0),
            seg("line", 14.0, -32.0),
        ]);
        assert_eq!(
            bore_pass_diameters(&polyline(&explicit(&plain)), 14.0, 17.7, 1.0, 0.3),
            vec![16.0, 17.7]
        );
    }
}
