/-
  ClearNC Formal Verification — Trochoidal / HEM Engagement, Radial Chip-Thinning,
  Concave-Arc Peripheral Feed Scaling & Helical / Ramp Entry Geometry Safety
  ================================================================================

  Pure Lean 4 (no Mathlib, complete proofs over exact rational arithmetic `Rat`,
  relying solely on standard Lean kernel foundations).

  Formal models and machine-checked proofs covering High-Efficiency Milling (HEM)
  and safe pocket/bore entry geometry:

  1. Trochoidal / HEM Engagement & Internal-Corner Wrap Overload:
     - Exact rational radial engagement fraction `ae / D` and engagement versine
       `1 - cos(theta) = 2 * ae / D` (0 = 0 deg, 1 = 90 deg, 2 = 180 deg full slot).
     - `trochoidal_stepAhead_bounds_engagement`: step-ahead bound `ae <= stepAhead <= maxStepFrac * D`
       caps radial engagement fraction and engagement angle.
     - `trochoidal_peel_force_le_scaled_slot`: trochoidal peel force stays bounded by
       `maxStepFrac` times full-slot cutting force.
     - Exact Law-of-Cosines internal-corner engagement versine:
       `1 - cos(theta_c) = ae * (2 * R_c - ae) / (2 * R_t * (R_c - R_t))` (zero trig/sqrt).
     - `corner_engagement_strictly_exceeds_straight`: every finite concave corner strictly
       amplifies cutter wrap over a straight pass.
     - `corner_radius_approaching_tool_spikes_to_full_slot`: whenever `R_t < R_c <= R_t + ae / 2`,
       wrap spikes to full 180 deg slotting (`versine >= 2`) regardless of how small `ae` is;
       strictly avoiding full slot requires `R_c > R_t + ae / 2`.
     - `larger_corner_radius_reduces_engagement` & `trochoidal_corner_relief_caps_engagement`:
       increasing corner radius or applying trochoidal corner relief caps engagement below any
       target ceiling `vMax`.

  2. Radial Chip-Thinning Window (No Rubbing, No Flute Snapping):
     - Exact squared chip-thinning identity for `0 < ae <= D / 2`:
       `hEffSq = fz^2 * 4 * (ae / D) * (1 - ae / D) = fz^2 * (1 - cos(theta)^2)`.
     - `hem_chip_thinning_window_sound`: programmed chip-thinning boosted feed inside the
       compensated band keeps effective chip thickness simultaneously strictly above the
       work-hardening rubbing floor (`hMin^2 < hEffSq`) and at or below the flute-overload
       ceiling (`hEffSq <= hMax^2`).
     - `boost_required_when_unboosted_rubs`: escaping a rubbing floor strictly requires a
       higher programmed feed per tooth.
     - `unboosted_light_ae_rubs_counterexample`: concrete SUS304 Ø4 mm witness proving 10%
       stepover without chip-thinning compensation drops strictly below the 0.015 mm rubbing
       floor, while chip-thinning compensation restores clean shearing inside `(0.015, 0.030]`.

  3. Concave-Arc Peripheral Feed Scaling:
     - Internal concave arc centerline feed scaling `centerFeed = wallFeed * (R_arc - R_tool) / R_arc`.
     - `concave_arc_feed_scaling_exact`: proves scaled peripheral edge feed equals `wallFeed`
       exactly (never exceeds intended wall feed), whereas unscaled `centerFeed = wallFeed`
       strictly overloads the cutting edge by `R_arc / (R_arc - R_tool) > 1`.
     - `concave_arc_overload_monotone_tighter_arc` & `concave_arc_overload_exceeds_factor_iff`.

  4. Helical & Ramp Entry Geometry Safety:
     - `helix_diameter_bounds_no_pin_no_plunge`: for `D < D_bore < 2 * D` (`0 < r_h < D / 2`),
       proves both nonzero circular clearing motion (no vertical plunge) and complete center
       coverage across `[0, D_bore / 2]` (zero uncut central slug/pin).
     - `helix_oversized_bore_leaves_uncut_center_pin`: for `D_bore > 2 * D`, proves the bore
       center is never touched by the cutter disk at any angle on the helix.
     - `helix_and_ramp_slope_bound`: exact conservative rational slope bound `dz / L_xy <= maxSlope`
       (using `2 * piLower * r_h` per revolution) and full cutter-disk containment inside
       `pilotRad` (`r_h + D / 2 <= pilotRad`).
     - `non_center_cutting_forbids_vertical_plunge`: non-center-cutting tools strictly reject
       vertical plunges and require `r_h > 0` or nonzero horizontal ramp length `xyLen > 0`.

  5. Concrete Kernel-Verified SUS304 Ø4 mm Witnesses:
     - `witness_sus304_4mm_trochoidal_20pct_safe_window`: 20% trochoidal HEM peel in SUS304
       (`ap = 3 mm`, `ae = 0.8 mm`, `fz = 0.025 mm`) stays strictly within the safe chip-thinning
       window AND under the `25 um` cantilever deflection limit.
     - `witness_sus304_4mm_bore_6p6mm_concave_feed_and_helix`: Ø6.6 mm bore with Ø4 mm endmill
       proves unscaled peripheral feed exceeds `2.5x`, scaled feed restores exact target edge
       feed, and helical entry (`r_h = 1.3 mm`) leaves zero center pin with slope `<= 3.5%`.
     - `witness_sus304_4mm_corner_wrap_and_relief`: tight `2.2 mm` internal corner spikes 20%
       stepover to full 180 deg slot, while `3.3 mm` corner radius or `0.1 mm` trochoidal relief
       restores `< 90 deg` engagement.
-/

import ClearNCProofs.MillingGeometry
import ClearNCProofs.PocketEngagement

namespace ClearNCProofs.TrochoidalHem

open ClearNCProofs.MillingGeometry
open ClearNCProofs.PocketEngagement

-- ============================================================================
-- EXACT RATIONAL ALGEBRA HELPERS (ZERO MATHLIB)
-- ============================================================================

section RatHelpers

private theorem rat_div_pos {a b : Rat} (ha : 0 < a) (hb : 0 < b) : 0 < a / b := by
  by_cases h : a / b ≤ 0
  · have hprod : (a / b) * b ≤ 0 := by
      have := Rat.mul_nonneg (show 0 ≤ -(a / b) by grind) (show 0 ≤ b by grind)
      grind
    have heq : (a / b) * b = a := by grind
    grind
  · grind

private theorem rat_div_nonneg {a b : Rat} (ha : 0 ≤ a) (hb : 0 < b) : 0 ≤ a / b := by
  by_cases h : a / b < 0
  · have hprod : (a / b) * b < 0 := by
      have := Rat.mul_pos (show 0 < -(a / b) by grind) hb
      grind
    have heq : (a / b) * b = a := by grind
    grind
  · grind

private theorem rat_div_le_div_of_le {a b c : Rat} (hab : a ≤ b) (hc : 0 < c) :
    a / c ≤ b / c := by
  have hdiff : 0 ≤ (b - a) / c := rat_div_nonneg (by grind) hc
  have heq : (b - a) / c = b / c - a / c := by grind
  grind

private theorem rat_div_lt_div_of_lt {a b c : Rat} (hab : a < b) (hc : 0 < c) :
    a / c < b / c := by
  have hdiff : 0 < (b - a) / c := rat_div_pos (by grind) hc
  have heq : (b - a) / c = b / c - a / c := by grind
  grind

private theorem rat_div_le_of_le_mul {a b c : Rat} (hc : 0 < c) (h : a ≤ b * c) :
    a / c ≤ b := by
  have hdiv := rat_div_le_div_of_le h hc
  have hcancel : (b * c) / c = b := by grind
  rw [hcancel] at hdiv
  exact hdiv

private theorem rat_div_lt_of_lt_mul {a b c : Rat} (hc : 0 < c) (h : a < b * c) :
    a / c < b := by
  have hdiv := rat_div_lt_div_of_lt h hc
  have hcancel : (b * c) / c = b := by grind
  rw [hcancel] at hdiv
  exact hdiv

private theorem rat_le_div_of_mul_le {a b c : Rat} (hc : 0 < c) (h : a * c ≤ b) :
    a ≤ b / c := by
  have hdiv := rat_div_le_div_of_le h hc
  have hcancel : (a * c) / c = a := by grind
  rw [hcancel] at hdiv
  exact hdiv

private theorem rat_lt_div_of_mul_lt {a b c : Rat} (hc : 0 < c) (h : a * c < b) :
    a < b / c := by
  have hdiv := rat_div_lt_div_of_lt h hc
  have hcancel : (a * c) / c = a := by grind
  rw [hcancel] at hdiv
  exact hdiv

private theorem rat_mul_lt_mul_of_pos_right {a b c : Rat} (hab : a < b) (hc : 0 < c) :
    a * c < b * c := by
  have hpos : 0 < (b - a) * c := Rat.mul_pos (by grind) hc
  grind

private theorem rat_mul_le_mul_of_nonneg_right {a b c : Rat} (hab : a ≤ b) (hc : 0 ≤ c) :
    a * c ≤ b * c := by
  have hnn : 0 ≤ (b - a) * c := Rat.mul_nonneg (by grind) hc
  grind

private theorem rat_div_eq_of_mul_eq {a b c : Rat} (hb : b ≠ 0) (h : a = c * b) :
    a / b = c := by
  have h1 : (c * b) / b = c := by grind
  rw [h, h1]

private theorem rat_div_sub_div {a b c d : Rat} (hb : b ≠ 0) (hd : d ≠ 0) :
    a / b - c / d = (a * d - c * b) / (b * d) := by
  have hbd : b * d ≠ 0 := by
    intro h0
    have hinv : b = (b * d) / d := by grind
    rw [h0] at hinv
    grind
  symm
  apply rat_div_eq_of_mul_eq hbd
  have h1 : (a / b) * (b * d) = a * d := by grind
  have h2 : (c / d) * (b * d) = c * b := by grind
  grind

end RatHelpers

-- ============================================================================
-- SECTION 1: TROCHOIDAL / HEM ENGAGEMENT & INTERNAL-CORNER WRAP OVERLOAD
-- ============================================================================

section TrochoidalEngagementAndCornerWrap

/-- Radial engagement fraction `ae / D`. -/
def radialEngagementFrac (ae toolDia : Rat) : Rat :=
  ae / toolDia

/-- Exact radial engagement versine `1 - cos(theta) = 2 * ae / D` on a straight cut:
    - `0` corresponds to `0 deg` engagement (`ae = 0`),
    - `1/2` corresponds to `60 deg` engagement (`ae = 25% D`),
    - `1` corresponds to `90 deg` engagement (`ae = 50% D = R_tool`),
    - `2` corresponds to `180 deg` full-slot engagement (`ae = 100% D`). -/
def straightEngagementVersine (ae toolDia : Rat) : Rat :=
  2 * ae / toolDia

/-- Exact cosine of the radial engagement arc `cos(theta) = 1 - 2 * ae / D` on a straight cut. -/
def straightEngagementCos (ae toolDia : Rat) : Rat :=
  1 - straightEngagementVersine ae toolDia

/-- Trochoidal / HEM peel pass specification over exact rationals. -/
structure TrochoidalPeelSpec where
  toolDia     : Rat  -- Cutter diameter D (mm)
  stepAhead   : Rat  -- Forward loop pitch / step-ahead s (mm)
  maxStepFrac : Rat  -- Maximum permitted radial step-ahead fraction (e.g., 1/5 = 20% D)
  deriving DecidableEq, Repr

/-- **Theorem 1.1 (Trochoidal Step-Ahead Bounds Radial Engagement & Wrap Angle)**:
    Whenever actual radial cut width `ae` obeys `0 <= ae <= stepAhead <= maxStepFrac * D`
    with `D > 0`, the radial engagement fraction is bounded by `maxStepFrac` and the
    straight-cut engagement versine `1 - cos(theta)` is bounded by `2 * maxStepFrac`. -/
theorem trochoidal_stepAhead_bounds_engagement (spec : TrochoidalPeelSpec) (ae : Rat)
    (hD : 0 < spec.toolDia)
    (hae_nn : 0 ≤ ae)
    (hae_step : ae ≤ spec.stepAhead)
    (hstep_cap : spec.stepAhead ≤ spec.maxStepFrac * spec.toolDia) :
    0 ≤ radialEngagementFrac ae spec.toolDia ∧
    radialEngagementFrac ae spec.toolDia ≤ spec.maxStepFrac ∧
    straightEngagementVersine ae spec.toolDia ≤ 2 * spec.maxStepFrac := by
  have hae_cap : ae ≤ spec.maxStepFrac * spec.toolDia := by grind
  have hfrac_nn : 0 ≤ radialEngagementFrac ae spec.toolDia :=
    rat_div_nonneg hae_nn hD
  have hfrac_le : radialEngagementFrac ae spec.toolDia ≤ spec.maxStepFrac :=
    rat_div_le_of_le_mul hD hae_cap
  have hvers_eq : straightEngagementVersine ae spec.toolDia =
      2 * radialEngagementFrac ae spec.toolDia := by
    unfold straightEngagementVersine radialEngagementFrac
    grind
  refine ⟨hfrac_nn, hfrac_le, ?_⟩
  rw [hvers_eq]
  grind

/-- **Theorem 1.2 (Trochoidal Peel Cutting Force Bounded by `maxStepFrac` of Full Slot)**:
    Under the `PocketEngagement.avgTangentialForce` model, keeping trochoidal radial width
    `ae <= maxStepFrac * D` bounds tangential cutting force to at most `maxStepFrac` times
    the 100% full-slot force at the same axial depth `ap` and chip load `fz`. -/
theorem trochoidal_peel_force_le_scaled_slot
    (kc ap ae fz flutes toolDia maxStepFrac piCoeff : Rat)
    (hD : 0 < toolDia) (hpi : 0 < piCoeff)
    (hkc : 0 ≤ kc) (hap : 0 ≤ ap) (hfz : 0 ≤ fz) (hz : 0 ≤ flutes)
    (hae_cap : ae ≤ maxStepFrac * toolDia) :
    avgTangentialForce kc ap ae fz flutes toolDia piCoeff ≤
      maxStepFrac * avgTangentialForce kc ap toolDia fz flutes toolDia piCoeff := by
  unfold avgTangentialForce
  have hden : 0 < piCoeff * toolDia := Rat.mul_pos hpi hD
  have hfac_nn : 0 ≤ kc * ap * fz * flutes :=
    Rat.mul_nonneg (Rat.mul_nonneg (Rat.mul_nonneg hkc hap) hfz) hz
  have hnum_le :
      kc * ap * ae * fz * flutes ≤ maxStepFrac * (kc * ap * toolDia * fz * flutes) := by
    have hdiff : 0 ≤ (maxStepFrac * toolDia - ae) * (kc * ap * fz * flutes) :=
      Rat.mul_nonneg (by grind) hfac_nn
    grind
  have hdiv := rat_div_le_div_of_le hnum_le hden
  have hrhs :
      maxStepFrac * (kc * ap * toolDia * fz * flutes) / (piCoeff * toolDia) =
        maxStepFrac * ((kc * ap * toolDia * fz * flutes) / (piCoeff * toolDia)) := by
    grind
  rw [hrhs] at hdiv
  exact hdiv

/-- Exact Law-of-Cosines radial engagement versine `1 - cos(theta_c)` when a cutter of
    radius `rTool` takes radial depth `ae` along an internal concave corner arc of radius
    `rCorner > rTool`:
      - Tool centerline path radius is `R_p = rCorner - rTool`.
      - Previous stock boundary radius is `R_s = rCorner - ae`.
      - By the Law of Cosines on triangle `(cornerCenter, toolCenter, entryPoint)`:
          `R_s^2 = R_p^2 + rTool^2 + 2 * R_p * rTool * cos(theta_c)`
        which simplifies algebraically to the exact rational identity:
          `1 - cos(theta_c) = ae * (2 * rCorner - ae) / (2 * rTool * (rCorner - rTool))`.
    Values `>= 2` indicate `cos(theta_c) <= -1`, i.e., full 180 deg semicircular slot wrap. -/
def cornerEngagementVersine (rCorner rTool ae : Rat) : Rat :=
  (ae * (2 * rCorner - ae)) / (2 * rTool * (rCorner - rTool))

/-- Exact corner engagement amplification ratio `cornerVersine / straightVersine`:
    `(2 * rCorner - ae) / (2 * (rCorner - rTool))`. -/
def cornerWrapAmplification (rCorner rTool ae : Rat) : Rat :=
  (2 * rCorner - ae) / (2 * (rCorner - rTool))

/-- **Theorem 1.3 (Exact Internal-Corner Engagement Excess Identity & Strict Amplification)**:
    For any internal concave corner with `rCorner > rTool > 0` and radial cut `0 < ae < 2 * rTool`:
    1. Exact excess over a straight pass:
         `cornerEngagementVersine - straightEngagementVersine = ae * (2 * rTool - ae) / (2 * rTool * (rCorner - rTool))`
    2. Exact amplification factor:
         `cornerEngagementVersine = cornerWrapAmplification * straightEngagementVersine`
    3. Strict amplification:
         `straightEngagementVersine < cornerEngagementVersine` and `1 < cornerWrapAmplification`! -/
theorem corner_engagement_strictly_exceeds_straight (rCorner rTool ae : Rat)
    (hRt : 0 < rTool) (hRc : rTool < rCorner)
    (hae_pos : 0 < ae) (hae_lt : ae < 2 * rTool) :
    (cornerEngagementVersine rCorner rTool ae - straightEngagementVersine ae (2 * rTool) =
      (ae * (2 * rTool - ae)) / (2 * rTool * (rCorner - rTool))) ∧
    (cornerEngagementVersine rCorner rTool ae =
      cornerWrapAmplification rCorner rTool ae * straightEngagementVersine ae (2 * rTool)) ∧
    (straightEngagementVersine ae (2 * rTool) < cornerEngagementVersine rCorner rTool ae) ∧
    (1 < cornerWrapAmplification rCorner rTool ae) := by
  have hden_pos : 0 < 2 * rTool * (rCorner - rTool) :=
    Rat.mul_pos (by grind) (by grind)
  have hdiff_id :
      cornerEngagementVersine rCorner rTool ae - straightEngagementVersine ae (2 * rTool) =
        (ae * (2 * rTool - ae)) / (2 * rTool * (rCorner - rTool)) := by
    unfold cornerEngagementVersine straightEngagementVersine
    have hRt_ne : rTool ≠ 0 := by grind
    have hgap_ne : rCorner - rTool ≠ 0 := by grind
    grind
  have hamp_id :
      cornerEngagementVersine rCorner rTool ae =
        cornerWrapAmplification rCorner rTool ae * straightEngagementVersine ae (2 * rTool) := by
    unfold cornerEngagementVersine cornerWrapAmplification straightEngagementVersine
    have hden_ne : 2 * rTool * (rCorner - rTool) ≠ 0 := by grind
    have h2Rt_ne : 2 * rTool ≠ 0 := by grind
    have h2gap_ne : 2 * (rCorner - rTool) ≠ 0 := by grind
    apply rat_div_eq_of_mul_eq hden_ne
    have h1 : ((2 * rCorner - ae) / (2 * (rCorner - rTool))) * (2 * (rCorner - rTool)) =
        2 * rCorner - ae := by grind
    have h2 : (2 * ae / (2 * rTool)) * (2 * rTool) = 2 * ae := by grind
    have h3 :
        ((2 * rCorner - ae) / (2 * (rCorner - rTool))) * (2 * ae / (2 * rTool)) *
          (2 * rTool * (rCorner - rTool)) =
        (((2 * rCorner - ae) / (2 * (rCorner - rTool))) * (2 * (rCorner - rTool))) *
          ((2 * ae / (2 * rTool)) * (2 * rTool)) / 2 := by
      grind
    rw [h3, h1, h2]
    grind
  have hexcess_pos : 0 < (ae * (2 * rTool - ae)) / (2 * rTool * (rCorner - rTool)) :=
    rat_div_pos (Rat.mul_pos hae_pos (by grind)) hden_pos
  have hamp_gt : 1 < cornerWrapAmplification rCorner rTool ae := by
    unfold cornerWrapAmplification
    have hden2 : 0 < 2 * (rCorner - rTool) := by grind
    exact rat_lt_div_of_mul_lt hden2 (by grind)
  refine ⟨hdiff_id, hamp_id, ?_, hamp_gt⟩
  grind

/-- **Theorem 1.4 (Tight Corner Radius Spikes Engagement to Full 180 deg Slot)**:
    For ANY radial depth `0 < ae < 2 * rTool` (even light 10%-20% HEM stepover!):
    - Whenever internal corner radius approaches the cutter radius (`rTool < rCorner <= rTool + ae / 2`),
      the engagement versine spikes to `>= 2` (full 180 deg semicircular slot wrap!).
    - Conversely, strictly keeping engagement below 180 deg full slot (`versine < 2`) is
      EXACTLY equivalent to `rTool + ae / 2 < rCorner`. -/
theorem corner_radius_approaching_tool_spikes_to_full_slot (rCorner rTool ae : Rat)
    (hRt : 0 < rTool) (hRc : rTool < rCorner)
    (_hae_pos : 0 < ae) (hae_lt : ae < 2 * rTool) :
    (rCorner ≤ rTool + ae / 2 → 2 ≤ cornerEngagementVersine rCorner rTool ae) ∧
    (rTool + ae / 2 < rCorner → cornerEngagementVersine rCorner rTool ae < 2) := by
  have hden_pos : 0 < 2 * rTool * (rCorner - rTool) :=
    Rat.mul_pos (Rat.mul_pos (by grind) hRt) (by grind)
  have hrem_pos : 0 < 2 * rTool - ae := by grind
  have hfactor :
      ae * (2 * rCorner - ae) - 2 * (2 * rTool * (rCorner - rTool)) =
        2 * (2 * rTool - ae) * (rTool + ae / 2 - rCorner) := by
    grind
  constructor
  · intro htight
    unfold cornerEngagementVersine
    have hnn : 0 ≤ 2 * (2 * rTool - ae) * (rTool + ae / 2 - rCorner) :=
      Rat.mul_nonneg (by grind) (by grind)
    exact rat_le_div_of_mul_le hden_pos (by grind)
  · intro hwide
    unfold cornerEngagementVersine
    have hneg : 0 < 2 * (2 * rTool - ae) * (rCorner - (rTool + ae / 2)) :=
      Rat.mul_pos (by grind) (by grind)
    exact rat_div_lt_of_lt_mul hden_pos (by grind)

/-- **Theorem 1.5 (Monotonicity in Corner Radius)**:
    Increasing the internal corner radius (`rTool < rCorner1 < rCorner2`) strictly reduces
    the cutter engagement wrap versine. -/
theorem larger_corner_radius_reduces_engagement (rCorner1 rCorner2 rTool ae : Rat)
    (hRt : 0 < rTool) (hRc1 : rTool < rCorner1) (hRc12 : rCorner1 < rCorner2)
    (hae_pos : 0 < ae) (hae_lt : ae < 2 * rTool) :
    cornerEngagementVersine rCorner2 rTool ae < cornerEngagementVersine rCorner1 rTool ae := by
  have h1 := (corner_engagement_strictly_exceeds_straight rCorner1 rTool ae hRt hRc1 hae_pos hae_lt).1
  have h2 := (corner_engagement_strictly_exceeds_straight rCorner2 rTool ae hRt (by grind) hae_pos hae_lt).1
  have hnum_pos : 0 < ae * (2 * rTool - ae) := Rat.mul_pos hae_pos (by grind)
  have hd1_pos : 0 < 2 * rTool * (rCorner1 - rTool) := Rat.mul_pos (by grind) (by grind)
  have hd2_pos : 0 < 2 * rTool * (rCorner2 - rTool) := Rat.mul_pos (by grind) (by grind)
  have hprod_pos : 0 < (2 * rTool * (rCorner1 - rTool)) * (2 * rTool * (rCorner2 - rTool)) :=
    Rat.mul_pos hd1_pos hd2_pos
  have hdiff_den : 0 < 2 * rTool * (rCorner2 - rTool) - 2 * rTool * (rCorner1 - rTool) := by
    have : 0 < (2 * rTool) * (rCorner2 - rCorner1) := Rat.mul_pos (by grind) (by grind)
    grind
  have hfrac_diff :
      (ae * (2 * rTool - ae)) / (2 * rTool * (rCorner1 - rTool)) -
        (ae * (2 * rTool - ae)) / (2 * rTool * (rCorner2 - rTool)) =
      (ae * (2 * rTool - ae) * (2 * rTool * (rCorner2 - rTool) - 2 * rTool * (rCorner1 - rTool))) /
        ((2 * rTool * (rCorner1 - rTool)) * (2 * rTool * (rCorner2 - rTool))) := by
    have hd1_ne : 2 * rTool * (rCorner1 - rTool) ≠ 0 := by grind
    have hd2_ne : 2 * rTool * (rCorner2 - rTool) ≠ 0 := by grind
    rw [rat_div_sub_div hd1_ne hd2_ne]
    congr 1
    grind
  have hfrac_pos :
      0 < (ae * (2 * rTool - ae)) / (2 * rTool * (rCorner1 - rTool)) -
            (ae * (2 * rTool - ae)) / (2 * rTool * (rCorner2 - rTool)) := by
    rw [hfrac_diff]
    exact rat_div_pos (Rat.mul_pos hnum_pos hdiff_den) hprod_pos
  grind

/-- **Theorem 1.6 (Trochoidal Corner Relief Caps Corner Wrap Below Any Target Ceiling `vMax`)**:
    Even in a tight internal corner (`rCorner > rTool > 0`), reducing the local trochoidal
    corner-relief step-ahead to `0 < aeRelief <= vMax * rTool * (rCorner - rTool) / rCorner`
    strictly guarantees `cornerEngagementVersine rCorner rTool aeRelief < vMax`! -/
theorem trochoidal_corner_relief_caps_engagement (rCorner rTool aeRelief vMax : Rat)
    (hRt : 0 < rTool) (hRc : rTool < rCorner)
    (hae_pos : 0 < aeRelief)
    (hrelief : aeRelief ≤ vMax * rTool * (rCorner - rTool) / rCorner) :
    cornerEngagementVersine rCorner rTool aeRelief < vMax := by
  unfold cornerEngagementVersine
  have hRc_pos : 0 < rCorner := by grind
  have hden_pos : 0 < 2 * rTool * (rCorner - rTool) := Rat.mul_pos (by grind) (by grind)
  have hmul : aeRelief * rCorner ≤ vMax * rTool * (rCorner - rTool) := by
    have h1 := rat_mul_le_mul_of_nonneg_right hrelief (show 0 ≤ rCorner by grind)
    have hcancel : (vMax * rTool * (rCorner - rTool) / rCorner) * rCorner =
        vMax * rTool * (rCorner - rTool) := by grind
    rw [hcancel] at h1
    exact h1
  have hae_sq_pos : 0 < aeRelief * aeRelief := Rat.mul_pos hae_pos hae_pos
  have hstrict : aeRelief * (2 * rCorner - aeRelief) < vMax * (2 * rTool * (rCorner - rTool)) := by
    grind
  exact rat_div_lt_of_lt_mul hden_pos hstrict

end TrochoidalEngagementAndCornerWrap

-- ============================================================================
-- SECTION 2: RADIAL CHIP-THINNING WINDOW (NO RUBBING, NO FLUTE SNAPPING)
-- ============================================================================

section RadialChipThinning

/-- Exact squared radial chip-thinning factor for `0 < ae <= D / 2`:
      `sin^2(theta) = 1 - cos^2(theta) = 1 - (1 - 2 * ae / D)^2 = 4 * (ae / D) * (1 - ae / D)`.
    Zero trigonometry and zero square roots! -/
def chipThinningFactorSq (ae toolDia : Rat) : Rat :=
  let u := radialEngagementFrac ae toolDia
  4 * u * (1 - u)

/-- Exact squared maximum effective uncut chip thickness:
      `hEffSq = fz^2 * 4 * (ae / D) * (1 - ae / D)`. -/
def effectiveChipThicknessSq (fz ae toolDia : Rat) : Rat :=
  (fz * fz) * chipThinningFactorSq ae toolDia

/-- **Theorem 2.1 (Exact Pythagorean Identity for Radial Chip-Thinning)**:
    `chipThinningFactorSq ae D = 1 - straightEngagementCos(ae, D)^2` holds identically
    over exact rationals. -/
theorem chipThinningFactorSq_eq_one_sub_cosSq (ae toolDia : Rat) :
    chipThinningFactorSq ae toolDia =
      1 - straightEngagementCos ae toolDia * straightEngagementCos ae toolDia := by
  unfold chipThinningFactorSq radialEngagementFrac straightEngagementCos straightEngagementVersine
  grind

/-- **Theorem 2.2 (Radial Chip-Thinning Factor Bounds on `(0, D/2]`)**:
    For `0 < D`:
    - When `0 < ae <= D / 2`: `0 < chipThinningFactorSq ae D <= 1`.
    - When `0 < ae < D / 2`: strictly `< 1` (`chipThinningFactorSq ae D < 1`), proving light
      radial engagement always thins the chip below programmed `fz`.
    - At `ae = D / 2` (50% radial engagement): `chipThinningFactorSq (D / 2) D = 1`. -/
theorem chipThinningFactorSq_bounds (ae toolDia : Rat) (hD : 0 < toolDia) :
    (0 < ae → ae ≤ toolDia / 2 →
      0 < chipThinningFactorSq ae toolDia ∧ chipThinningFactorSq ae toolDia ≤ 1) ∧
    (0 < ae → ae < toolDia / 2 →
      chipThinningFactorSq ae toolDia < 1) ∧
    chipThinningFactorSq (toolDia / 2) toolDia = 1 := by
  refine ⟨?_, ?_, ?_⟩
  · intro hae_pos hae_le
    unfold chipThinningFactorSq radialEngagementFrac
    have hu_pos : 0 < ae / toolDia := rat_div_pos hae_pos hD
    have hu_le : ae / toolDia ≤ 1 / 2 := rat_div_le_of_le_mul hD (by grind)
    have hpos : 0 < 4 * (ae / toolDia) * (1 - ae / toolDia) :=
      Rat.mul_pos (by grind) (by grind)
    have hsq : 0 ≤ (1 - 2 * (ae / toolDia)) * (1 - 2 * (ae / toolDia)) :=
      rat_sq_nonneg (1 - 2 * (ae / toolDia))
    have hid : 1 - 4 * (ae / toolDia) * (1 - ae / toolDia) =
        (1 - 2 * (ae / toolDia)) * (1 - 2 * (ae / toolDia)) := by grind
    exact ⟨hpos, by grind⟩
  · intro _hae_pos hae_lt
    unfold chipThinningFactorSq radialEngagementFrac
    have hu_lt : ae / toolDia < 1 / 2 := rat_div_lt_of_lt_mul hD (by grind)
    have hsq : 0 < (1 - 2 * (ae / toolDia)) * (1 - 2 * (ae / toolDia)) :=
      Rat.mul_pos (by grind) (by grind)
    have hid : 1 - 4 * (ae / toolDia) * (1 - ae / toolDia) =
        (1 - 2 * (ae / toolDia)) * (1 - 2 * (ae / toolDia)) := by grind
    grind
  · unfold chipThinningFactorSq radialEngagementFrac
    have hD_ne : toolDia ≠ 0 := by grind
    grind

/-- **Theorem 2.3 (Uncompensated Light Radial Stepover Strictly Thins Chip Thickness)**:
    For any positive programmed `fz > 0` and light stepover `0 < ae < D / 2`, the true
    effective chip thickness squared is strictly less than `fz^2`. -/
theorem uncompensated_light_ae_strictly_thins_chip (fz ae toolDia : Rat)
    (hfz : 0 < fz) (hD : 0 < toolDia) (hae_pos : 0 < ae) (hae_lt : ae < toolDia / 2) :
    effectiveChipThicknessSq fz ae toolDia < fz * fz := by
  unfold effectiveChipThicknessSq
  have hlt := (chipThinningFactorSq_bounds ae toolDia hD).2.1 hae_pos hae_lt
  have hfz2 : 0 < fz * fz := Rat.mul_pos hfz hfz
  have hdiff : 0 < (fz * fz) * (1 - chipThinningFactorSq ae toolDia) :=
    Rat.mul_pos hfz2 (by grind)
  grind

/-- **Master Theorem 2.4 (`hem_chip_thinning_window_sound`)**:
    For ANY cutter diameter `D > 0`, light radial engagement `0 < ae <= D / 2`, work-hardening
    rubbing floor `hMin >= 0`, and flute-overload ceiling `hMax > hMin`:
    Whenever the programmed chip-thinning boosted feed per tooth `fzBoost` lies inside the
    compensated safe squared-feed band:
        `hMin^2 / chipThinningFactorSq(ae, D) < fzBoost^2 <= hMax^2 / chipThinningFactorSq(ae, D)`
    the resulting effective chip thickness stays SIMULTANEOUSLY:
      1. STRICTLY ABOVE the work-hardening rubbing floor (`hMin^2 < hEffSq`), AND
      2. AT OR BELOW the flute-overload ceiling (`hEffSq <= hMax^2`)! -/
theorem hem_chip_thinning_window_sound (fzBoost ae toolDia hMin hMax : Rat)
    (hD : 0 < toolDia) (hae_pos : 0 < ae) (hae_le : ae ≤ toolDia / 2)
    (hlo : (hMin * hMin) / chipThinningFactorSq ae toolDia < fzBoost * fzBoost)
    (hhi : fzBoost * fzBoost ≤ (hMax * hMax) / chipThinningFactorSq ae toolDia) :
    hMin * hMin < effectiveChipThicknessSq fzBoost ae toolDia ∧
    effectiveChipThicknessSq fzBoost ae toolDia ≤ hMax * hMax := by
  unfold effectiveChipThicknessSq
  have hc_pos : 0 < chipThinningFactorSq ae toolDia :=
    (chipThinningFactorSq_bounds ae toolDia hD).1 hae_pos hae_le |>.1
  have hc_ne : chipThinningFactorSq ae toolDia ≠ 0 := by grind
  have h1 := rat_mul_lt_mul_of_pos_right hlo hc_pos
  have h2 := rat_mul_le_mul_of_nonneg_right hhi (show 0 ≤ chipThinningFactorSq ae toolDia by grind)
  have hcancel_lo :
      ((hMin * hMin) / chipThinningFactorSq ae toolDia) * chipThinningFactorSq ae toolDia =
        hMin * hMin := by grind
  have hcancel_hi :
      ((hMax * hMax) / chipThinningFactorSq ae toolDia) * chipThinningFactorSq ae toolDia =
        hMax * hMax := by grind
  rw [hcancel_lo] at h1
  rw [hcancel_hi] at h2
  exact ⟨h1, h2⟩

/-- **Theorem 2.5 (Feed Boost Is Strictly Necessary Whenever Unboosted Cut Rubs)**:
    If an unboosted feed `fzUnboosted > 0` falls at or below the rubbing floor `hMin` while
    a compensated feed `fzBoost > 0` clears `hMin`, then strictly `fzUnboosted < fzBoost`. -/
theorem boost_required_when_unboosted_rubs (fzUnboosted fzBoost ae toolDia hMin : Rat)
    (hD : 0 < toolDia) (hae_pos : 0 < ae) (hae_le : ae ≤ toolDia / 2)
    (hfzb : 0 ≤ fzBoost)
    (hrubs : effectiveChipThicknessSq fzUnboosted ae toolDia ≤ hMin * hMin)
    (hclears : hMin * hMin < effectiveChipThicknessSq fzBoost ae toolDia) :
    fzUnboosted < fzBoost := by
  unfold effectiveChipThicknessSq at hrubs hclears
  have hc_pos : 0 < chipThinningFactorSq ae toolDia :=
    (chipThinningFactorSq_bounds ae toolDia hD).1 hae_pos hae_le |>.1
  have hsq_lt : fzUnboosted * fzUnboosted < fzBoost * fzBoost := by
    by_cases hge : fzBoost * fzBoost ≤ fzUnboosted * fzUnboosted
    · have hmul := rat_mul_le_mul_of_nonneg_right hge (show 0 ≤ chipThinningFactorSq ae toolDia by grind)
      grind
    · grind
  exact rat_lt_of_sq_lt_nonneg hfzb hsq_lt

/-- **Theorem 2.6 (`unboosted_light_ae_rubs_counterexample`)**:
    Concrete SUS304 Ø4 mm endmill witness at 10% radial stepover (`ae = 0.4 mm`, `D = 4 mm`,
    where `chipThinningFactorSq = 9 / 25 = (3/5)^2` exactly):
    - SUS304 rubbing floor `hMin = 0.015 mm` (`15 / 1000`), flute ceiling `hMax = 0.030 mm`.
    - Unboosted nominal feed `fz = 0.022 mm` drops to effective chip thickness `0.0132 mm < 0.015 mm`
      (`effectiveChipThicknessSq < hMin^2`), causing work-hardening burnishing/rubbing!
    - Chip-thinning boosted feed `fzBoost = 0.036 mm` (`1.636x`) restores effective chip thickness
      `0.0216 mm` strictly inside the safe `(0.015 mm, 0.030 mm]` window (verified via
      `hem_chip_thinning_window_sound`)! -/
theorem unboosted_light_ae_rubs_counterexample :
    let toolDia : Rat := 4
    let ae      : Rat := 4 / 10      -- 10% radial stepover (0.4 mm)
    let hMin    : Rat := 15 / 1000   -- 0.015 mm SUS304 rubbing floor
    let hMax    : Rat := 30 / 1000   -- 0.030 mm flute-overload ceiling
    let fzRaw   : Rat := 22 / 1000   -- 0.022 mm unboosted chip load
    let fzBoost : Rat := 36 / 1000   -- 0.036 mm chip-thinning boosted chip load
    chipThinningFactorSq ae toolDia = 9 / 25 ∧
    effectiveChipThicknessSq fzRaw ae toolDia < hMin * hMin ∧
    hMin * hMin < effectiveChipThicknessSq fzBoost ae toolDia ∧
    effectiveChipThicknessSq fzBoost ae toolDia ≤ hMax * hMax := by
  have hfac : chipThinningFactorSq (4 / 10) 4 = 9 / 25 := by
    unfold chipThinningFactorSq radialEngagementFrac; grind
  have hrub : effectiveChipThicknessSq (22 / 1000) (4 / 10) 4 < (15 / 1000) * (15 / 1000) := by
    unfold effectiveChipThicknessSq
    rw [hfac]
    grind
  have hwin := hem_chip_thinning_window_sound (36 / 1000) (4 / 10) 4 (15 / 1000) (30 / 1000)
    (by grind) (by grind) (by grind)
    (by rw [hfac]; grind)
    (by rw [hfac]; grind)
  exact ⟨hfac, hrub, hwin.1, hwin.2⟩

end RadialChipThinning

-- ============================================================================
-- SECTION 3: CONCAVE-ARC PERIPHERAL FEED SCALING
-- ============================================================================

section ConcaveArcFeedScaling

/-- Scaled tool-centerline feedrate for an internal concave arc of wall radius `rArc`
    milled by a cutter of radius `rTool`:
      `centerFeed = wallFeed * (rArc - rTool) / rArc`. -/
def concaveCenterFeed (wallFeed rArc rTool : Rat) : Rat :=
  wallFeed * (rArc - rTool) / rArc

/-- Actual peripheral cutting-edge feedrate along the concave wall resulting from a
    programmed centerline feedrate `centerFeed`:
      `edgeFeed = centerFeed * rArc / (rArc - rTool)`. -/
def concavePeripheralFeed (centerFeed rArc rTool : Rat) : Rat :=
  centerFeed * rArc / (rArc - rTool)

/-- Exact unscaled peripheral edge overload multiplier on an internal concave arc:
      `overload = rArc / (rArc - rTool) > 1`. -/
def concaveOverloadFactor (rArc rTool : Rat) : Rat :=
  rArc / (rArc - rTool)

/-- **Master Theorem 3.1 (`concave_arc_feed_scaling_exact`)**:
    For any internal concave arc with `0 < rTool < rArc` and positive target wall feed `wallFeed > 0`:
    1. Scaled centerline feed restores EXACT peripheral edge feed `wallFeed` (never exceeds
       intended wall feed!):
         `concavePeripheralFeed (concaveCenterFeed wallFeed rArc rTool) rArc rTool = wallFeed`.
    2. Scaled centerline feed is strictly positive and strictly below `wallFeed`.
    3. Unscaled centerline feed (`centerFeed = wallFeed`) strictly overloads the cutting edge
       by the exact factor `concaveOverloadFactor rArc rTool = rArc / (rArc - rTool) > 1`:
         `concavePeripheralFeed wallFeed rArc rTool = wallFeed * concaveOverloadFactor rArc rTool`
         and `wallFeed < concavePeripheralFeed wallFeed rArc rTool`! -/
theorem concave_arc_feed_scaling_exact (wallFeed rArc rTool : Rat)
    (hRt : 0 < rTool) (hArc : rTool < rArc) (hF : 0 < wallFeed) :
    concavePeripheralFeed (concaveCenterFeed wallFeed rArc rTool) rArc rTool = wallFeed ∧
    (0 < concaveCenterFeed wallFeed rArc rTool ∧ concaveCenterFeed wallFeed rArc rTool < wallFeed) ∧
    concavePeripheralFeed wallFeed rArc rTool = wallFeed * concaveOverloadFactor rArc rTool ∧
    1 < concaveOverloadFactor rArc rTool ∧
    wallFeed < concavePeripheralFeed wallFeed rArc rTool := by
  have hArc_pos : 0 < rArc := by grind
  have hGap_pos : 0 < rArc - rTool := by grind
  have hArc_ne : rArc ≠ 0 := by grind
  have hGap_ne : rArc - rTool ≠ 0 := by grind
  have hexact :
      concavePeripheralFeed (concaveCenterFeed wallFeed rArc rTool) rArc rTool = wallFeed := by
    unfold concavePeripheralFeed concaveCenterFeed
    grind
  have hcenter_pos : 0 < concaveCenterFeed wallFeed rArc rTool := by
    unfold concaveCenterFeed
    exact rat_div_pos (Rat.mul_pos hF hGap_pos) hArc_pos
  have hcenter_lt : concaveCenterFeed wallFeed rArc rTool < wallFeed := by
    unfold concaveCenterFeed
    have hnum_lt : wallFeed * (rArc - rTool) < wallFeed * rArc := by
      have hpos : 0 < wallFeed * rTool := Rat.mul_pos hF hRt
      grind
    exact rat_div_lt_of_lt_mul hArc_pos hnum_lt
  have hunscaled_eq :
      concavePeripheralFeed wallFeed rArc rTool = wallFeed * concaveOverloadFactor rArc rTool := by
    unfold concavePeripheralFeed concaveOverloadFactor
    grind
  have hov_gt : 1 < concaveOverloadFactor rArc rTool := by
    unfold concaveOverloadFactor
    exact rat_lt_div_of_mul_lt hGap_pos (by grind)
  have hunscaled_gt : wallFeed < concavePeripheralFeed wallFeed rArc rTool := by
    rw [hunscaled_eq]
    have hdiff : 0 < wallFeed * (concaveOverloadFactor rArc rTool - 1) :=
      Rat.mul_pos hF (by grind)
    grind
  exact ⟨hexact, ⟨hcenter_pos, hcenter_lt⟩, hunscaled_eq, hov_gt, hunscaled_gt⟩

/-- **Theorem 3.2 (Tighter Concave Arc Strictly Amplifies Unscaled Edge Overload)**:
    For `0 < rTool < rArc1 < rArc2`, the tighter bore `rArc1` suffers strictly higher
    unscaled peripheral edge overload than `rArc2`. -/
theorem concave_arc_overload_monotone_tighter_arc (rArc1 rArc2 rTool : Rat)
    (hRt : 0 < rTool) (h1 : rTool < rArc1) (h12 : rArc1 < rArc2) :
    concaveOverloadFactor rArc2 rTool < concaveOverloadFactor rArc1 rTool := by
  unfold concaveOverloadFactor
  have hg1 : 0 < rArc1 - rTool := by grind
  have hg2 : 0 < rArc2 - rTool := by grind
  have hprod : 0 < (rArc1 - rTool) * (rArc2 - rTool) := Rat.mul_pos hg1 hg2
  have hdiff :
      rArc1 / (rArc1 - rTool) - rArc2 / (rArc2 - rTool) =
        (rTool * (rArc2 - rArc1)) / ((rArc1 - rTool) * (rArc2 - rTool)) := by
    have hg1_ne : rArc1 - rTool ≠ 0 := by grind
    have hg2_ne : rArc2 - rTool ≠ 0 := by grind
    grind
  have hpos : 0 < rArc1 / (rArc1 - rTool) - rArc2 / (rArc2 - rTool) := by
    rw [hdiff]
    exact rat_div_pos (Rat.mul_pos hRt (by grind)) hprod
  grind

/-- **Theorem 3.3 (Exact Threshold Characterization for Concave Overload Multiplier `k`)**:
    For any `rArc > rTool > 0`, the unscaled overload factor strictly exceeds `k` if and only if
    `rArc * (k - 1) < k * rTool`. -/
theorem concave_arc_overload_exceeds_factor_iff (rArc rTool k : Rat)
    (hArc : rTool < rArc) :
    k < concaveOverloadFactor rArc rTool ↔ rArc * (k - 1) < k * rTool := by
  unfold concaveOverloadFactor
  have hGap : 0 < rArc - rTool := by grind
  constructor
  · intro hlt
    have hmul := rat_mul_lt_mul_of_pos_right hlt hGap
    have hcancel : (rArc / (rArc - rTool)) * (rArc - rTool) = rArc := by grind
    rw [hcancel] at hmul
    grind
  · intro hlt
    exact rat_lt_div_of_mul_lt hGap (by grind)

end ConcaveArcFeedScaling

-- ============================================================================
-- SECTION 4: HELICAL & RAMP ENTRY GEOMETRY SAFETY
-- ============================================================================

section HelicalAndRampEntrySafety

/-- Tool centerline helix radius `r_h = (D_bore - D) / 2` for helical boring/entry
    of a circular bore of diameter `D_bore` with a cutter of diameter `D`. -/
def helixCenterlineRadius (dBore toolDia : Rat) : Rat :=
  (dBore - toolDia) / 2

/-- Tool center on the helix circle of radius `r_h` around `center` at unit-circle angle `(c, s)`. -/
def helixToolCenter (center : Pt2) (rHelix c s : Rat) : Pt2 :=
  ⟨center.x + rHelix * c, center.y + rHelix * s⟩

/-- Conservative lower bound on one helical revolution's XY path length `2 * piLower * r_h`.
    Because `piLower = 3.14159 < pi`, dividing `dzPerTurn` by `helixCircLB` yields a
    rigorously conservative UPPER bound on the true helical ramp slope `tan(alpha)`! -/
def helixCircLB (rHelix : Rat) : Rat :=
  2 * piLower * rHelix

/-- Conservative upper bound on helical ramp slope `dzPerTurn / (2 * piLower * r_h)`. -/
def helixSlopeUB (dzPerTurn rHelix : Rat) : Rat :=
  dzPerTurn / helixCircLB rHelix

/-- Exact linear ramp slope `dz / rampLenXY`. -/
def linearRampSlope (dz rampLenXY : Rat) : Rat :=
  dz / rampLenXY

/-- **Master Theorem 4.1 (`helix_diameter_bounds_no_pin_no_plunge`)**:
    For any tool diameter `D > 0` and helical bore diameter `D_bore` satisfying the classic
    shop-floor rule `D < D_bore < 2 * D` (equivalently `0 < r_h < D / 2` where
    `r_h = (D_bore - D) / 2`):
    1. Nonzero circular clearing motion (`0 < r_h`, strictly eliminating vertical center plunge!).
    2. Strict center-crossing radius (`r_h < D / 2`), so at EVERY angle `(c, s)` (`c^2 + s^2 = 1`)
       the cutter disk strictly covers the bore center (`distSq (tc c s) center < (D/2)^2` and
       `inDisk (tc c s) (D / 2) center`).
    3. Complete bore coverage: EVERY point `q` anywhere inside the bore (`0 <= rho <= D_bore / 2`
       along any unit ray `(c, s)`) is covered by the cutter disk at angle `(c, s)` — proving
       ZERO uncut central slug/pin remains! -/
theorem helix_diameter_bounds_no_pin_no_plunge (center : Pt2) (toolDia dBore : Rat)
    (hD : 0 < toolDia) (hlo : toolDia < dBore) (hhi : dBore < 2 * toolDia) :
    let r_h := helixCenterlineRadius dBore toolDia
    let R := toolDia / 2
    (0 < r_h ∧ r_h < R) ∧
    (∀ c s : Rat, c * c + s * s = 1 →
      distSq (helixToolCenter center r_h c s) center < R * R ∧
      inDisk (helixToolCenter center r_h c s) R center) ∧
    (∀ c s rho : Rat, c * c + s * s = 1 → 0 ≤ rho → rho ≤ dBore / 2 →
      inDisk (helixToolCenter center r_h c s) R ⟨center.x + rho * c, center.y + rho * s⟩) := by
  intro r_h R
  have hr_pos : 0 < r_h := by unfold r_h helixCenterlineRadius; grind
  have hr_lt : r_h < R := by unfold r_h R helixCenterlineRadius; grind
  have hR_pos : 0 < R := by unfold R; grind
  refine ⟨⟨hr_pos, hr_lt⟩, ?_, ?_⟩
  · intro c s hunit
    have hd : distSq (helixToolCenter center r_h c s) center = r_h * r_h := by
      unfold distSq helixToolCenter
      have hexp :
          (center.x + r_h * c - center.x) * (center.x + r_h * c - center.x) +
          (center.y + r_h * s - center.y) * (center.y + r_h * s - center.y) =
          r_h * r_h * (c * c + s * s) := by grind
      rw [hexp, hunit]
      grind
    have hsq_lt : r_h * r_h < R * R := by
      have hpos : 0 < (R - r_h) * (R + r_h) := Rat.mul_pos (by grind) (by grind)
      grind
    refine ⟨by rw [hd]; exact hsq_lt, ?_⟩
    unfold inDisk
    rw [hd]
    grind
  · intro c s rho hunit hrho0 hrho_le
    unfold inDisk distSq helixToolCenter
    have hexp :
        ((center.x + r_h * c) - (center.x + rho * c)) *
          ((center.x + r_h * c) - (center.x + rho * c)) +
        ((center.y + r_h * s) - (center.y + rho * s)) *
          ((center.y + r_h * s) - (center.y + rho * s)) =
        (r_h - rho) * (r_h - rho) * (c * c + s * s) := by grind
    rw [hexp, hunit]
    have hsum : r_h + R = dBore / 2 := by unfold r_h R helixCenterlineRadius; grind
    have habs : -R ≤ r_h - rho ∧ r_h - rho ≤ R := by grind
    have hsq := rat_sq_le_of_abs_le habs.1 habs.2
    grind

/-- **Theorem 4.2 (Oversized Helical Bore `D_bore > 2 * D` Leaves an Uncut Central Pin)**:
    Conversely, if `D_bore > 2 * D`, then `r_h > D / 2` and at EVERY angle `(c, s)` along the
    helix circle, the bore center lies strictly outside the cutter disk (`¬ inDisk`), leaving an
    uncut central slug/pin of radius `r_h - D / 2 > 0`! -/
theorem helix_oversized_bore_leaves_uncut_center_pin (center : Pt2) (toolDia dBore : Rat)
    (hD : 0 < toolDia) (hover : 2 * toolDia < dBore) :
    let r_h := helixCenterlineRadius dBore toolDia
    let R := toolDia / 2
    0 < r_h - R ∧
    (∀ c s : Rat, c * c + s * s = 1 →
      ¬ inDisk (helixToolCenter center r_h c s) R center) := by
  intro r_h R
  have hpin_pos : 0 < r_h - R := by unfold r_h R helixCenterlineRadius; grind
  refine ⟨hpin_pos, ?_⟩
  intro c s hunit hin
  unfold inDisk distSq helixToolCenter at hin
  have hexp :
      (center.x + r_h * c - center.x) * (center.x + r_h * c - center.x) +
      (center.y + r_h * s - center.y) * (center.y + r_h * s - center.y) =
      r_h * r_h * (c * c + s * s) := by grind
  rw [hexp, hunit] at hin
  have hsq_gt : R * R < r_h * r_h := by
    have hpos : 0 < (r_h - R) * (r_h + R) := Rat.mul_pos hpin_pos (by unfold R; grind)
    grind
  grind

/-- **Master Theorem 4.3 (`helix_and_ramp_slope_bound`)**:
    Simultaneously verifies exact rational ramp-slope safety and pocket/pilot containment:
    1. Helical entry: if `r_h > 0`, `D > 0`, `0 <= dzPerTurn <= maxSlope * (2 * piLower * r_h)`,
       and `r_h + D / 2 <= pilotRad`, then:
       - `0 <= helixSlopeUB dzPerTurn r_h <= maxSlope` (never exceeds safe ramp angle!), AND
       - At EVERY angle `(c, s)` (`c^2 + s^2 = 1`), EVERY point `p` inside the cutter disk
         satisfies `distSq center p <= pilotRad^2` (zero overcut outside pocket/pilot!).
    2. Linear ramp entry: if `rampLenXY > 0` and `0 <= dzRamp <= maxSlope * rampLenXY`, then
       `0 <= linearRampSlope dzRamp rampLenXY <= maxSlope`. -/
theorem helix_and_ramp_slope_bound
    (center : Pt2) (rHelix toolDia dzPerTurn rampLenXY dzRamp maxSlope pilotRad : Rat)
    (hr : 0 < rHelix) (hD : 0 < toolDia)
    (hdzH_nn : 0 ≤ dzPerTurn)
    (hdzH_cap : dzPerTurn ≤ maxSlope * helixCircLB rHelix)
    (hcontain : rHelix + toolDia / 2 ≤ pilotRad)
    (hlen_pos : 0 < rampLenXY)
    (hdzR_nn : 0 ≤ dzRamp)
    (hdzR_cap : dzRamp ≤ maxSlope * rampLenXY) :
    (0 ≤ helixSlopeUB dzPerTurn rHelix ∧ helixSlopeUB dzPerTurn rHelix ≤ maxSlope) ∧
    (∀ c s : Rat, c * c + s * s = 1 →
      ∀ p : Pt2, inDisk (helixToolCenter center rHelix c s) (toolDia / 2) p →
        distSq center p ≤ pilotRad * pilotRad) ∧
    (0 ≤ linearRampSlope dzRamp rampLenXY ∧ linearRampSlope dzRamp rampLenXY ≤ maxSlope) := by
  have hcirc_pos : 0 < helixCircLB rHelix := by
    unfold helixCircLB
    exact Rat.mul_pos (Rat.mul_pos (by grind) piLower_pos) hr
  have hhelix_slope_nn : 0 ≤ helixSlopeUB dzPerTurn rHelix :=
    rat_div_nonneg hdzH_nn hcirc_pos
  have hhelix_slope_le : helixSlopeUB dzPerTurn rHelix ≤ maxSlope :=
    rat_div_le_of_le_mul hcirc_pos hdzH_cap
  have hlin_slope_nn : 0 ≤ linearRampSlope dzRamp rampLenXY :=
    rat_div_nonneg hdzR_nn hlen_pos
  have hlin_slope_le : linearRampSlope dzRamp rampLenXY ≤ maxSlope :=
    rat_div_le_of_le_mul hlen_pos hdzR_cap
  refine ⟨⟨hhelix_slope_nn, hhelix_slope_le⟩, ?_, ⟨hlin_slope_nn, hlin_slope_le⟩⟩
  intro c s hunit p hdisk
  let hSpec : HelixEntrySpec :=
    { center := center
      helixRadius := rHelix
      toolRadius := toolDia / 2
      wallAllowance := 0
      zTop := 0
      plungeMargin := 0
      zTarget := 0
      turns := 1
      maxPitchPerTurn := dzPerTurn }
  have hres := helix_entry_circular_pocket_non_gouging hSpec pilotRad
    (by unfold hSpec; grind) (by unfold hSpec; grind)
    (by unfold hSpec; grind) c s hunit p
    (by
      unfold hSpec HelixEntrySpec.toolCenterAt
      exact hdisk)
  simp only [hSpec] at hres
  grind

/-- Axial entry motion primitive into solid stock. -/
inductive EntryMotion where
  | verticalPlunge (dz : Rat)
  | helicalRamp (helixRadius dzPerTurn : Rat)
  | linearRamp (xyLen dz : Rat)
  deriving DecidableEq, Repr

/-- Safety specification for entering solid stock given whether the tool is center-cutting:
    - Vertical plunge is permitted ONLY when `centerCutting = true`.
    - Helical entry requires nonzero centerline helix radius `helixRadius > 0`.
    - Linear ramp entry requires nonzero horizontal ramp length `xyLen > 0`. -/
def entryMotionSafe (centerCutting : Bool) : EntryMotion → Prop
  | .verticalPlunge _          => centerCutting = true
  | .helicalRamp helixRadius _ => 0 < helixRadius
  | .linearRamp xyLen _        => 0 < xyLen

/-- Total computable Boolean gate enforcing `entryMotionSafe`. -/
def entryMotionAllowedB (centerCutting : Bool) : EntryMotion → Bool
  | .verticalPlunge _          => centerCutting
  | .helicalRamp helixRadius _ => decide (0 < helixRadius)
  | .linearRamp xyLen _        => decide (0 < xyLen)

/-- **Theorem 4.4 (Computable Entry Gate Soundness & Completeness)**:
    `entryMotionAllowedB centerCutting m = true ↔ entryMotionSafe centerCutting m`. -/
theorem entryMotionAllowedB_iff_safe (centerCutting : Bool) (m : EntryMotion) :
    entryMotionAllowedB centerCutting m = true ↔ entryMotionSafe centerCutting m := by
  cases m with
  | verticalPlunge dz =>
    simp [entryMotionAllowedB, entryMotionSafe]
  | helicalRamp r dz =>
    simp [entryMotionAllowedB, entryMotionSafe]
  | linearRamp l dz =>
    simp [entryMotionAllowedB, entryMotionSafe]

/-- **Master Theorem 4.5 (`non_center_cutting_forbids_vertical_plunge`)**:
    For any non-center-cutting tool (`centerCutting = false`):
    1. Every vertical plunge is strictly rejected (`¬ entryMotionSafe false (.verticalPlunge dz)`
       and `entryMotionAllowedB false (.verticalPlunge dz) = false`).
    2. Any safe entry motion MUST have strictly nonzero horizontal clearing motion: either a
       helical ramp with `helixRadius > 0` or a linear ramp with `xyLen > 0`! -/
theorem non_center_cutting_forbids_vertical_plunge :
    (∀ dz : Rat, ¬ entryMotionSafe false (.verticalPlunge dz) ∧
      entryMotionAllowedB false (.verticalPlunge dz) = false) ∧
    (∀ m : EntryMotion, entryMotionSafe false m →
      (∃ r dz, m = .helicalRamp r dz ∧ 0 < r) ∨
      (∃ l dz, m = .linearRamp l dz ∧ 0 < l)) := by
  constructor
  · intro dz
    simp [entryMotionSafe, entryMotionAllowedB]
  · intro m hsafe
    cases m with
    | verticalPlunge dz =>
      simp [entryMotionSafe] at hsafe
    | helicalRamp r dz =>
      left
      exact ⟨r, dz, rfl, hsafe⟩
    | linearRamp l dz =>
      right
      exact ⟨l, dz, rfl, hsafe⟩

end HelicalAndRampEntrySafety

-- ============================================================================
-- SECTION 5: CONCRETE KERNEL-VERIFIED SUS304 Ø4 MM WITNESSES
-- ============================================================================

section Sus304HemWitnesses

/-- Trochoidal 20% HEM peel cut parameters for Ø4 mm solid-carbide 4-flute endmill in SUS304:
    `D = 4 mm`, `ap = 3.0 mm` (0.75xD axial HEM), `ae = 0.8 mm` (20% D),
    chip-thinning boosted `fz = 0.025 mm/tooth` (exact 1.25x boost of `0.020 mm` target chip),
    `kc = 2400 N/mm^2`. -/
def sus304Trochoidal20Pct4mm : PocketCutParams :=
  { toolDia      := 4
    stepoverFrac := 1 / 5
    stepDown     := 3
    chipLoad     := 25 / 1000
    flutes       := 4
    kc           := 2400 }

/-- **Witness 5.1 (SUS304 Ø4 mm Trochoidal 20% Peel Stays in Safe Chip-Thinning & Deflection Window)**:
    For the Ø4 mm solid-carbide endmill (`sus304Endmill4mm`, `L = 18 mm`) running a 20%
    trochoidal peel (`ap = 3 mm`, `ae = 0.8 mm`, boosted `fz = 0.025 mm`):
    1. Radial engagement fraction is `1/5` (`<= 20%`) and straight engagement versine `2/5 < 1/2`
       (strictly `< 60 deg` arc of contact!).
    2. Exact `chipThinningFactorSq = 16 / 25 = (4/5)^2`, yielding exact effective chip thickness
       `0.020 mm` strictly inside the SUS304 safe window `(0.015 mm, 0.030 mm]` (via
       `hem_chip_thinning_window_sound`).
    3. Cantilever tip deflection on `sus304Endmill4mm` stays strictly inside the `<= 25 um`
       green safety ceiling (even at `ap = 3 mm`, 50% deeper than traditional 35% pocketing!). -/
theorem witness_sus304_4mm_trochoidal_20pct_safe_window :
    let spec : TrochoidalPeelSpec := ⟨4, 4 / 5, 1 / 5⟩
    let ae : Rat := 4 / 5
    let hMin : Rat := 15 / 1000
    let hMax : Rat := 30 / 1000
    let fTroch := sus304Trochoidal20Pct4mm.nominalForce piLower
    radialEngagementFrac ae spec.toolDia ≤ spec.maxStepFrac ∧
    straightEngagementVersine ae spec.toolDia < 1 / 2 ∧
    hMin * hMin < effectiveChipThicknessSq (25 / 1000) ae spec.toolDia ∧
    effectiveChipThicknessSq (25 / 1000) ae spec.toolDia ≤ hMax * hMax ∧
    sus304Endmill4mm.deflectionUm (radialForceFromTangential fTroch) ≤ 25 := by
  have heng := trochoidal_stepAhead_bounds_engagement ⟨4, 4 / 5, 1 / 5⟩ (4 / 5)
    (by grind) (by grind) (by grind) (by grind)
  have hvers : straightEngagementVersine (4 / 5) 4 < 1 / 2 := by
    have hle := heng.2.2
    grind
  have hfac : chipThinningFactorSq (4 / 5) 4 = 16 / 25 := by
    unfold chipThinningFactorSq radialEngagementFrac; grind
  have hchip := hem_chip_thinning_window_sound (25 / 1000) (4 / 5) 4 (15 / 1000) (30 / 1000)
    (by grind) (by grind) (by grind)
    (by rw [hfac]; grind)
    (by rw [hfac]; grind)
  have hdefl :
      sus304Endmill4mm.deflectionUm
        (radialForceFromTangential (sus304Trochoidal20Pct4mm.nominalForce piLower)) ≤ 25 := by
    unfold sus304Endmill4mm sus304Trochoidal20Pct4mm
    unfold PocketCutParams.nominalForce PocketCutParams.nominalAe avgTangentialForce
    unfold EndmillBeam.deflectionUm EndmillBeam.deflectionMm EndmillBeam.inertiaLB EndmillBeam.dEff
    unfold radialForceFromTangential piLower
    grind
  exact ⟨heng.2.1, hvers, hchip.1, hchip.2, hdefl⟩

/-- **Witness 5.2 (Ø6.6 mm Bore with Ø4 mm Cutter — Concave Feed Scaling & Helical Entry)**:
    For a Ø6.6 mm internal bore (`rArc = 3.3 mm = 33/10`, `D_bore = 6.6 mm = 33/5`) machined
    with a Ø4 mm endmill (`rTool = 2 mm`, `D = 4 mm`) at target peripheral feed `320 mm/min`:
    1. Unscaled peripheral feed overload factor is `33 / 13 > 5 / 2` (`> 2.5x`!), driving the
       true cutting-edge feed strictly above `800 mm/min = 2.5 * 320`.
    2. Applying `concaveCenterFeed` restores EXACT peripheral edge feed `= 320 mm/min`
       (instantiating `concave_arc_feed_scaling_exact`).
    3. Helical entry (`r_h = 1.3 mm = 13/10`, `dzPerTurn = 0.25 mm/rev`) satisfies `D < D_bore < 2*D`
       (nonzero clearing motion + zero uncut central pin) AND obeys the `3.5%` (~2 deg SUS304)
       ramp-slope ceiling with full bore containment! -/
theorem witness_sus304_4mm_bore_6p6mm_concave_feed_and_helix :
    let wallFeed : Rat := 320
    let rArc     : Rat := 33 / 10
    let rTool    : Rat := 2
    let dBore    : Rat := 33 / 5
    let toolDia  : Rat := 4
    let rHelix   : Rat := helixCenterlineRadius dBore toolDia
    -- 1. Unscaled concave feed exceeds 2.5x overload
    (5 / 2 < concaveOverloadFactor rArc rTool ∧
     (5 / 2) * wallFeed < concavePeripheralFeed wallFeed rArc rTool) ∧
    -- 2. Scaled concave feed restores exact target peripheral edge feed
    (concavePeripheralFeed (concaveCenterFeed wallFeed rArc rTool) rArc rTool = wallFeed) ∧
    -- 3. Helical entry leaves zero uncut center pin and obeys <= 3.5% SUS304 ramp slope
    (rHelix = 13 / 10 ∧
     (∀ c s : Rat, c * c + s * s = 1 →
       inDisk (helixToolCenter ⟨0, 0⟩ rHelix c s) (toolDia / 2) ⟨0, 0⟩) ∧
     helixSlopeUB (1 / 4) rHelix ≤ 35 / 1000) := by
  have hscale := concave_arc_feed_scaling_exact 320 (33 / 10) 2 (by grind) (by grind) (by grind)
  have hov_gt : (5 / 2 : Rat) < concaveOverloadFactor (33 / 10) 2 :=
    (concave_arc_overload_exceeds_factor_iff (33 / 10) 2 (5 / 2) (by grind)).mpr (by grind)
  have hedge_gt : (5 / 2 : Rat) * 320 < concavePeripheralFeed 320 (33 / 10) 2 := by
    rw [hscale.2.2.1]
    have hpos : 0 < (320 : Rat) * (concaveOverloadFactor (33 / 10) 2 - 5 / 2) :=
      Rat.mul_pos (by grind) (by grind)
    grind
  have hr_eq : helixCenterlineRadius (33 / 5) 4 = 13 / 10 := by
    unfold helixCenterlineRadius; grind
  have hhelix := helix_diameter_bounds_no_pin_no_plunge ⟨0, 0⟩ 4 (33 / 5)
    (by grind) (by grind) (by grind)
  have hslope := helix_and_ramp_slope_bound ⟨0, 0⟩ (13 / 10) 4 (1 / 4) 10 (3 / 10)
    (35 / 1000) (33 / 10)
    (by grind) (by grind) (by grind)
    (by unfold helixCircLB piLower; grind)
    (by grind) (by grind) (by grind) (by grind)
  refine ⟨⟨hov_gt, hedge_gt⟩, hscale.1, hr_eq, ?_, ?_⟩
  · intro c s hunit
    exact (hhelix.2.1 c s hunit).2
  · rw [hr_eq]
    exact hslope.1.2

/-- **Witness 5.3 (Internal-Corner Wrap Spike vs. Larger Corner Radius & Trochoidal Relief)**:
    With a Ø4 mm cutter (`rTool = 2 mm`) and 20% nominal stepover (`ae = 0.8 mm`):
    - Tight `2.2 mm` internal corner spikes wrap to full 180 deg slotting (`versine >= 2`),
      instantiating `corner_radius_approaching_tool_spikes_to_full_slot`.
    - Opening the corner to `3.3 mm` (`> 2.4 mm`) drops engagement strictly below `90 deg` (`versine < 1`).
    - Keeping the tight `2.2 mm` corner with `0.1 mm` trochoidal corner relief also keeps
      engagement strictly below `90 deg` (`versine < 1`, instantiating `trochoidal_corner_relief_caps_engagement`). -/
theorem witness_sus304_4mm_corner_wrap_and_relief :
    2 ≤ cornerEngagementVersine (22 / 10) 2 (4 / 5) ∧
    cornerEngagementVersine (33 / 10) 2 (4 / 5) < 1 ∧
    cornerEngagementVersine (22 / 10) 2 (1 / 10) < 1 := by
  have hspike := (corner_radius_approaching_tool_spikes_to_full_slot (22 / 10) 2 (4 / 5)
    (by grind) (by grind) (by grind) (by grind)).1 (by grind)
  have hwide : cornerEngagementVersine (33 / 10) 2 (4 / 5) < 1 := by
    unfold cornerEngagementVersine; grind
  have hrelief := trochoidal_corner_relief_caps_engagement (22 / 10) 2 (1 / 10) 1
    (by grind) (by grind) (by grind) (by grind)
  exact ⟨hspike, hwide, hrelief⟩

end Sus304HemWitnesses

end ClearNCProofs.TrochoidalHem
