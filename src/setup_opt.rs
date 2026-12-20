//! Setup-Level Engagement-Aware Feed Modulation powered by `LiveIpw25D`.
//!
//! Queries local radial engagement `ae` against the live 2.5D in-process workpiece heightfield
//! along each lateral cutting move, updating a local heightfield clone sequentially as moves
//! progress:
//! - **Overload deceleration**: When entering full-width slots or tight internal corners where
//!   `ae > 1.25 * nominal_ae`, smoothly scales feed down proportionally to a safe floor (`0.55x`).
//! - **Bounded Radial Chip Thinning (RCT) boost**: When `allow_rct_boost` is enabled and light
//!   radial engagement is detected (`0.02 * D < ae < 0.35 * D`), applies bounded chip-thinning
//!   boost `1 / sqrt(1 - (1 - 2*ae/D)^2)` capped at both `1.5x` nominal feed and `max_feed`.

use std::f64::consts::TAU;

use crate::ipw25d::LiveIpw25D;
use crate::motion::Move;

/// Safe minimum feed multiplier under full-slot or corner engagement spikes.
const MIN_ENGAGEMENT_FEED_SCALE: f64 = 0.55;
/// Maximum allowed radial chip-thinning (RCT) feed multiplier.
const MAX_RCT_BOOST_SCALE: f64 = 1.50;
/// Engagement ratio above `nominal_ae` that triggers corner/slot deceleration.
const OVERLOAD_AE_RATIO: f64 = 1.25;
/// Maximum `ae / tool_dia` ratio eligible for radial chip-thinning boost.
const RCT_MAX_AE_FRAC: f64 = 0.35;
/// Minimum `ae / tool_dia` ratio required to treat a move as engaged (not open air).
const MIN_ENGAGED_AE_FRAC: f64 = 0.02;

use serde::{Deserialize, Serialize};

/// Telemetry returned by [`modulate_engagement_feeds`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EngagementModulationStats {
    pub cutting_moves_evaluated: usize,
    pub moves_decelerated: usize,
    pub moves_boosted_rct: usize,
    pub min_feed_scale: f64,
    pub max_feed_scale: f64,
    pub peak_engagement_mm: f64,
}

impl Default for EngagementModulationStats {
    fn default() -> Self {
        Self {
            cutting_moves_evaluated: 0,
            moves_decelerated: 0,
            moves_boosted_rct: 0,
            min_feed_scale: 1.0,
            max_feed_scale: 1.0,
            peak_engagement_mm: 0.0,
        }
    }
}

impl EngagementModulationStats {
    /// Merge per-op or per-setup modulation statistics into `self`.
    pub fn accumulate(&mut self, other: &EngagementModulationStats) {
        if other.cutting_moves_evaluated == 0 {
            return;
        }
        self.cutting_moves_evaluated += other.cutting_moves_evaluated;
        self.moves_decelerated += other.moves_decelerated;
        self.moves_boosted_rct += other.moves_boosted_rct;
        self.min_feed_scale = self.min_feed_scale.min(other.min_feed_scale);
        self.max_feed_scale = self.max_feed_scale.max(other.max_feed_scale);
        self.peak_engagement_mm = self.peak_engagement_mm.max(other.peak_engagement_mm);
    }
}

/// Estimate peak radial engagement along a circular arc by sampling chord stations against `ipw`.
fn estimate_arc_radial_engagement(
    ipw: &LiveIpw25D,
    from: (f64, f64),
    to: (f64, f64),
    center: (f64, f64),
    cw: bool,
    z: f64,
    tool_rad: f64,
) -> f64 {
    let r = (from.0 - center.0).hypot(from.1 - center.1);
    if r <= 1e-4 {
        return ipw.estimate_radial_engagement(from.0, from.1, to.0, to.1, z, tool_rad);
    }
    let a0 = (from.1 - center.1).atan2(from.0 - center.0);
    let a1 = (to.1 - center.1).atan2(to.0 - center.0);
    let mut sweep = if cw {
        -((a0 - a1).rem_euclid(TAU))
    } else {
        (a1 - a0).rem_euclid(TAU)
    };
    if sweep.abs() < 1e-6 && (from.0 - to.0).hypot(from.1 - to.1) < 1e-3 {
        sweep = if cw { -TAU } else { TAU };
    }
    let n = ((r * sweep.abs() / (tool_rad * 0.75).max(1.5)).ceil() as usize).clamp(2, 12);
    let mut peak = 0.0f64;
    let mut prev = from;
    for k in 1..=n {
        let next = if k == n {
            to
        } else {
            let ang = a0 + sweep * (k as f64 / n as f64);
            (center.0 + r * ang.cos(), center.1 + r * ang.sin())
        };
        let ae = ipw.estimate_radial_engagement(prev.0, prev.1, next.0, next.1, z, tool_rad);
        if ae > peak {
            peak = ae;
        }
        prev = next;
    }
    peak
}

/// Modulate cutting feeds in `moves` according to local radial engagement queried from `ipw`.
///
/// Uses a fast heightfield-only clone of `ipw` so earlier moves in `moves` update remaining
/// material seen by subsequent passes without mutating the caller's `ipw`.
pub fn modulate_engagement_feeds(
    moves: &mut [Move],
    ipw: &LiveIpw25D,
    tool_dia: f64,
    nominal_ae: f64,
    max_feed: f64,
    allow_rct_boost: bool,
) -> EngagementModulationStats {
    let mut stats = EngagementModulationStats::default();
    if moves.is_empty() || tool_dia <= 1e-4 || nominal_ae <= 1e-4 || max_feed <= 1e-4 {
        return stats;
    }

    let tool_rad = tool_dia * 0.5;
    let mut local_ipw = ipw.clone_heightfield();
    let mut cur_x = moves.iter().find_map(|m| m.x).unwrap_or(0.0);
    let mut cur_y = moves.iter().find_map(|m| m.y).unwrap_or(0.0);
    let mut cur_z = ipw.initial_z() + 25.0;

    for mv in moves.iter_mut() {
        match mv.kind.as_str() {
            "rapid" => {
                cur_x = mv.x.unwrap_or(cur_x);
                cur_y = mv.y.unwrap_or(cur_y);
                cur_z = mv.z.unwrap_or(cur_z);
            }
            "linear" | "arc_cw" | "arc_ccw" => {
                let nx = mv.x.unwrap_or(cur_x);
                let ny = mv.y.unwrap_or(cur_y);
                let nz = mv.z.unwrap_or(cur_z);
                let is_arc = matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw");
                let xy_len = (nx - cur_x).hypot(ny - cur_y);
                let is_plunge_or_ramp = nz < cur_z - 1e-4;
                let z_cut = cur_z.min(nz);

                if (xy_len >= 1e-3 || is_arc) && !is_plunge_or_ramp {
                    if let Some(base_feed) = mv.feed.filter(|f| f.is_finite() && *f > 1.0) {
                        let ae = if is_arc {
                            let center = (cur_x + mv.i.unwrap_or(0.0), cur_y + mv.j.unwrap_or(0.0));
                            estimate_arc_radial_engagement(
                                &local_ipw,
                                (cur_x, cur_y),
                                (nx, ny),
                                center,
                                mv.kind == "arc_cw",
                                z_cut,
                                tool_rad,
                            )
                        } else {
                            local_ipw.estimate_radial_engagement(cur_x, cur_y, nx, ny, z_cut, tool_rad)
                        };

                        stats.cutting_moves_evaluated += 1;
                        if ae > stats.peak_engagement_mm {
                            stats.peak_engagement_mm = ae;
                        }

                        let overload_thresh = OVERLOAD_AE_RATIO * nominal_ae;
                        if ae > overload_thresh {
                            // Smooth proportional slowdown down to safe floor (0.55x)
                            let raw_scale = (overload_thresh / ae).clamp(MIN_ENGAGEMENT_FEED_SCALE, 0.96);
                            let new_feed = ((base_feed * raw_scale).min(max_feed) * 10.0).round() / 10.0;
                            if new_feed < base_feed - 0.5 {
                                let actual_scale = new_feed / base_feed;
                                mv.feed = Some(new_feed);
                                stats.moves_decelerated += 1;
                                if actual_scale < stats.min_feed_scale {
                                    stats.min_feed_scale = actual_scale;
                                }
                            }
                        } else if allow_rct_boost
                            && ae > MIN_ENGAGED_AE_FRAC * tool_dia
                            && ae < RCT_MAX_AE_FRAC * tool_dia
                        {
                            let rct = crate::adaptive_mill::compute_rct_factor(ae, tool_dia)
                                .min(MAX_RCT_BOOST_SCALE);
                            let new_feed = ((base_feed * rct).min(max_feed) * 10.0).round() / 10.0;
                            if new_feed > base_feed + 0.5 {
                                let actual_scale = new_feed / base_feed;
                                mv.feed = Some(new_feed);
                                stats.moves_boosted_rct += 1;
                                if actual_scale > stats.max_feed_scale {
                                    stats.max_feed_scale = actual_scale;
                                }
                            }
                        }
                    }
                }

                // Carve this move into the local IPW heightfield so subsequent passes see it
                if z_cut <= local_ipw.initial_z() + 0.05 {
                    if is_arc {
                        let center = (cur_x + mv.i.unwrap_or(0.0), cur_y + mv.j.unwrap_or(0.0));
                        local_ipw.carve_arc(
                            (cur_x, cur_y),
                            (nx, ny),
                            center,
                            mv.kind == "arc_cw",
                            tool_rad,
                            z_cut,
                        );
                    } else if xy_len >= 1e-4 {
                        local_ipw.carve_segment(cur_x, cur_y, nx, ny, tool_rad, z_cut);
                    } else {
                        local_ipw.carve_circle(nx, ny, tool_rad, z_cut);
                    }
                }

                cur_x = nx;
                cur_y = ny;
                cur_z = nz;
            }
            "cycle_drill" | "cycle_peck" | "cycle_bore" | "cycle_ream" | "cycle_tap" => {
                let nx = mv.x.unwrap_or(cur_x);
                let ny = mv.y.unwrap_or(cur_y);
                if let Some(zb) = mv.z {
                    local_ipw.carve_circle(nx, ny, tool_rad, zb);
                }
                cur_x = nx;
                cur_y = ny;
            }
            _ => {}
        }
    }

    stats
}
