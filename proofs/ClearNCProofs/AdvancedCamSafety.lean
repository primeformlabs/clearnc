/-
  ClearNC Formal Verification — Advanced CAM Safety Proofs
  ========================================================

  Pure Lean 4 (no Mathlib, exact integer & rational arithmetic `Rat`,
  total functions, standard Lean kernel foundations only).

  Machine-checked proofs covering five advanced ClearNC milling engines:

  1. Closed-Loop In-Process Probing & Adaptive Tool-Wear Compensation
     (`src/inprocess_probe.rs`):
     - `FeatureSide` (`internal` / `external`), `ProbeAdjustAction`
       (`alarmHalt`, `skipInTol`, `updateOnly`, `updateAndRecut`).
     - `wear_comp_sign_and_convergence`: exact half-diameter wear update
       (`+err/2` internal, `-err/2` external) drives post-update feature size
       identically to nominal and moves the cutter in the exact safe direction.
     - `max_adjust_exceeded_always_halts_before_offset_write`: `|err| > maxAdj`
       always returns `.alarmHalt` and never writes a wear offset register.
     - `scrap_guard_never_recuts_past_tolerance`: internal oversize (`err > tol`)
       and external undersize (`err < -tol`) strictly suppress `.updateAndRecut`.
     - Concrete ±0.015 mm bore probe witnesses.

  2. Native Helical Thread Milling — Exhaustive 8-Case Kinematics & Handedness
     (`src/thread_mill.rs`):
     - `ThreadSide`, `ThreadHand`, `ThreadCutDir`, `ArcDir`, `AxialDir`,
       `CompSide`, and `resolveThreadKinematics`.
     - `thread_kinematics_8cases_exact_handedness_and_cut_dir`: exhaustive
       8-case proof over all `(side, hand, dir)` triples that CW (`M03`) spindle
       + `(arcDir, axialDir, compSide)` yields exact screw handedness, true climb
       vs. conventional engagement, and matching `G41`/`G42` side.
     - `thread_mill_pilot_clearance`: `D_tool + 2 * leadClear < D_minor` guarantees
       positive orbital radius and zero pilot-wall crash on plunge/retract.
     - `thread_mill_helical_feed_scaling_exact`: exact internal concave and
       external convex centerline-to-major-diameter feed scaling.
     - Concrete SUS304 M10x1.5 Ø7.5 mm thread-mill witness.

  3. Intent-Only Auto-Parameters & Live Top-Z Soundness
     (`src/auto_params.rs`):
     - `OptField`, `AutoParamResolve`, RPM/power/deflection/rubbing envelope,
       and sequential live top-Z plane tracking.
     - `auto_params_never_overrides_explicit`: explicit user parameters are
       preserved identically (zero drift).
     - `auto_params_respects_rpm_power_deflection_and_rubbing_envelope`: derived
       `(rpm, fz, ap, ae)` simultaneously satisfies machine/setup RPM ceilings,
       spindle power cap, Euler-Bernoulli cantilever deflection cap, and
       work-hardening rubbing chip-load floor.
     - `live_top_z_never_overclaims_removed_stock`: inductive soundness invariant
       `actualStockTop <= liveTopZ` across arbitrary operation sequences.

  4. 2D Adaptive Clearing, Open-Pocket Entry & Floor Micro-Lift
     (`src/adaptive_mill.rs`):
     - `micro_lift_clears_machined_floor`: positive floor micro-lift (`microLift > 0`)
       strictly clears `zCut` across the entire return chord `t ∈ [0, 1]`.
     - `rct_feed_multiplier_bounded_and_light_ae_only`: radial chip-thinning (RCT)
       multiplier is bounded in `[1, 16/10]`, activates exclusively for light
       engagement `0 < ae < D/2`, and equals `1` on heavy/full-slot engagement
       `ae >= D/2`.
     - `open_pocket_outside_entry_clears_stock_face`: starting outside any open
       stock face by `R_tool + margin` (`margin > 0`) keeps every point on the
       cutter disk strictly outside the raw stock box.

  5. 2D Stock-Aware Rest Machining — Conservative Cleared-Stock Soundness
     (`src/rest_stock2d.rs`):
     - `ClearedFootprint`, `RestPass`, and multi-pass corner cusp peeling.
     - `conservative_rest_stock_never_treats_uncut_as_air`: a point `(x, y, z)`
       is classified as cleared only if `z ∈ [zBotPrev, zTopPrev]`, its squared
       distance from the prior tool centerline is `<= rPrev^2`, and it lies
       outside the unremoved `leaveWall` skin.
     - `corner_cusp_peeling_bounds_engagement`: inward corner cusp peeling from
       `rPrev` to `rRest` in steps `<= stepOver` bounds every pass's radial
       engagement by `stepOver` and reaches `rRest`.
-/

import ClearNCProofs.MillingGeometry
import ClearNCProofs.PocketEngagement
import ClearNCProofs.TrochoidalHem

namespace ClearNCProofs.AdvancedCamSafety

open ClearNCProofs.MillingGeometry
open ClearNCProofs.PocketEngagement
open ClearNCProofs.TrochoidalHem

-- ============================================================================
-- EXACT RATIONAL ALGEBRA HELPERS (ZERO MATHLIB)
-- ============================================================================

section RatHelpers

/-- Exact rational absolute value. -/
def ratAbs (x : Rat) : Rat :=
  if 0 ≤ x then x else -x

theorem ratAbs_nonneg (x : Rat) : 0 ≤ ratAbs x := by
  unfold ratAbs
  split <;> grind

theorem ratAbs_zero : ratAbs 0 = 0 := by
  unfold ratAbs; grind

theorem ratAbs_pos_of_ne_zero {x : Rat} (hx : x ≠ 0) : 0 < ratAbs x := by
  unfold ratAbs
  split <;> grind

theorem ratAbs_le_iff {x b : Rat} : ratAbs x ≤ b ↔ -b ≤ x ∧ x ≤ b := by
  unfold ratAbs
  split <;> constructor <;> intro h <;> grind

theorem ratAbs_gt_iff {x b : Rat} : b < ratAbs x ↔ x < -b ∨ b < x := by
  unfold ratAbs
  split <;> constructor <;> intro h <;> grind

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

private theorem rat_div_lt_of_lt_mul {a b c : Rat} (hc : 0 < c) (h : a < b * c) :
    a / c < b := by
  have hdiv := rat_div_lt_div_of_lt h hc
  have hcancel : (b * c) / c = b := by grind
  rw [hcancel] at hdiv
  exact hdiv

private theorem rat_lt_div_of_mul_lt {a b c : Rat} (hc : 0 < c) (h : a * c < b) :
    a < b / c := by
  have hdiv := rat_div_lt_div_of_lt h hc
  have hcancel : (a * c) / c = a := by grind
  rw [hcancel] at hdiv
  exact hdiv

private theorem rat_le_div_of_mul_le {a b c : Rat} (hc : 0 < c) (h : a * c ≤ b) :
    a ≤ b / c := by
  have hdiv := rat_div_le_div_of_le h hc
  have hcancel : (a * c) / c = a := by grind
  rw [hcancel] at hdiv
  exact hdiv

private theorem rat_min_le_left (a b : Rat) : min a b ≤ a := by
  simp only [min]; split <;> grind

private theorem rat_min_le_right (a b : Rat) : min a b ≤ b := by
  simp only [min]; split <;> grind

private theorem rat_le_max_left (a b : Rat) : a ≤ max a b := by
  simp only [max]; split <;> grind

private theorem rat_le_max_right (a b : Rat) : b ≤ max a b := by
  simp only [max]; split <;> grind

private theorem rat_min_pos {a b : Rat} (ha : 0 < a) (hb : 0 < b) : 0 < min a b := by
  simp only [min]; split <;> grind

private theorem rat_max_le {a b c : Rat} (ha : a ≤ c) (hb : b ≤ c) : max a b ≤ c := by
  simp only [max]; split <;> grind

private theorem rat_le_min {a b c : Rat} (ha : c ≤ a) (hb : c ≤ b) : c ≤ min a b := by
  simp only [min]; split <;> grind

end RatHelpers

-- ============================================================================
-- SECTION 1: CLOSED-LOOP IN-PROCESS PROBING & ADAPTIVE TOOL-WEAR COMPENSATION
-- ============================================================================

section InProcessProbing

/-- Probed feature geometry side (`src/inprocess_probe.rs::ProbeFeatureKind::is_internal`):
    - `internal`: bore, pocket, or slot (decreasing radius wear cuts larger).
    - `external`: boss or web (decreasing radius wear cuts smaller). -/
inductive FeatureSide where
  | internal
  | external
  deriving DecidableEq, Repr

/-- Closed-loop controller action after measuring a feature with a spindle touch probe
    (`src/inprocess_probe.rs::emit_inprocess_probe_gcode`). -/
inductive ProbeAdjustAction where
  | alarmHalt
  | skipInTol
  | updateOnly (deltaR : Rat)
  | updateAndRecut (deltaR : Rat)
  deriving DecidableEq, Repr

/-- Measured signed size error `err = measured - nominal` (matching `#188 = #138 - nom`
    on Fanuc/Haas/Mitsubishi, `_OVR[16]` on Siemens, `VSZOD - nom` on Okuma). -/
def sizeError (measured nominal : Rat) : Rat :=
  measured - nominal

/-- Half-diameter tool-radius wear delta written to the `D` wear offset register:
    - Internal feature: `deltaR = +err / 2` (undersize `err < 0` -> negative wear -> cuts larger).
    - External feature: `deltaR = -err / 2` (oversize `err > 0` -> negative wear -> cuts smaller). -/
def wearDeltaR (side : FeatureSide) (err : Rat) : Rat :=
  match side with
  | .internal => err / 2
  | .external => -(err / 2)

/-- Linear wear-compensation feature-size response model:
    Adding `deltaR` to the controller cutter-radius wear register shifts the cutter away from
    the material wall by `deltaR` on both sides of the diameter/width:
    - Internal cavity diameter changes by `-2 * deltaR`.
    - External boss/web width changes by `+2 * deltaR`. -/
def postUpdateFeatureSize (side : FeatureSide) (measured deltaR : Rat) : Rat :=
  match side with
  | .internal => measured - 2 * deltaR
  | .external => measured + 2 * deltaR

/-- Predicate reporting whether a `ProbeAdjustAction` writes to the controller wear offset register. -/
def writesWearOffset : ProbeAdjustAction → Bool
  | .alarmHalt        => false
  | .skipInTol        => false
  | .updateOnly _     => true
  | .updateAndRecut _ => true

/-- Predicate reporting whether a `ProbeAdjustAction` authorizes a conditional finish spring recut. -/
def authorizesRecut : ProbeAdjustAction → Bool
  | .updateAndRecut _ => true
  | _                 => false

/-- Executable closed-loop probing & adaptive wear-compensation decision logic
    matching `src/inprocess_probe.rs` across Fanuc, Siemens, and Okuma dialects:
    1. If `|err| > maxAdj`: immediate `.alarmHalt` before any wear write.
    2. Else if `|err| <= tol`: `.skipInTol` (no wear write, no recut).
    3. Else compute `deltaR = wearDeltaR side err`, write wear offset, and authorize
       `.updateAndRecut deltaR` ONLY if `recutEnabled` AND the feature still has removable
       stock (NOT internal oversize `err > tol`, NOT external undersize `err < -tol`). -/
def decideProbeAdjust (side : FeatureSide) (measured nominal tol maxAdj : Rat)
    (recutEnabled : Bool) : ProbeAdjustAction :=
  let err := sizeError measured nominal
  if maxAdj < ratAbs err then
    .alarmHalt
  else if ratAbs err ≤ tol then
    .skipInTol
  else
    let deltaR := wearDeltaR side err
    let overCutRisk : Bool :=
      match side with
      | .internal => decide (tol < err)
      | .external => decide (err < -tol)
    if recutEnabled && !overCutRisk then
      .updateAndRecut deltaR
    else
      .updateOnly deltaR

/-- **Theorem 1.1 (`wear_comp_sign_and_convergence`)**:
    For ANY feature side (`internal` or `external`) and ANY measured/nominal dimensions:
    1. Applying the half-diameter wear update `deltaR = wearDeltaR side err` drives the
       post-update feature size IDENTICALLY to `nominal` (`|err_after| = 0`), strictly
       reducing `|err|` whenever `err ≠ 0`.
    2. Exact safe wear-offset sign & cutting direction:
       - Internal undersize (`err < 0`) -> `deltaR < 0` -> cuts larger (`measured < afterSize`).
       - Internal oversize (`0 < err`) -> `0 < deltaR` -> cuts smaller (`afterSize < measured`).
       - External oversize (`0 < err`) -> `deltaR < 0` -> cuts smaller (`afterSize < measured`).
       - External undersize (`err < 0`) -> `0 < deltaR` -> cuts larger (`measured < afterSize`). -/
theorem wear_comp_sign_and_convergence (side : FeatureSide) (measured nominal : Rat) :
    let err := sizeError measured nominal
    let dR := wearDeltaR side err
    let afterSize := postUpdateFeatureSize side measured dR
    afterSize = nominal ∧
    ratAbs (sizeError afterSize nominal) = 0 ∧
    (err ≠ 0 → ratAbs (sizeError afterSize nominal) < ratAbs err) ∧
    (side = .internal → err < 0 → dR < 0 ∧ measured < afterSize) ∧
    (side = .internal → 0 < err → 0 < dR ∧ afterSize < measured) ∧
    (side = .external → 0 < err → dR < 0 ∧ afterSize < measured) ∧
    (side = .external → err < 0 → 0 < dR ∧ measured < afterSize) := by
  intro err dR afterSize
  have hconv : afterSize = nominal := by
    cases side <;> unfold afterSize dR err postUpdateFeatureSize wearDeltaR sizeError <;> grind
  have herr0 : ratAbs (sizeError afterSize nominal) = 0 := by
    rw [hconv]
    unfold sizeError
    have hz : nominal - nominal = 0 := by grind
    rw [hz]
    exact ratAbs_zero
  refine ⟨hconv, herr0, ?_, ?_, ?_, ?_, ?_⟩
  · intro hne
    rw [herr0]
    exact ratAbs_pos_of_ne_zero hne
  · intro hside hlt
    subst hside
    rw [hconv]
    unfold dR wearDeltaR
    unfold err sizeError at hlt ⊢
    grind
  · intro hside hgt
    subst hside
    rw [hconv]
    unfold dR wearDeltaR
    unfold err sizeError at hgt ⊢
    grind
  · intro hside hgt
    subst hside
    rw [hconv]
    unfold dR wearDeltaR
    unfold err sizeError at hgt ⊢
    grind
  · intro hside hlt
    subst hside
    rw [hconv]
    unfold dR wearDeltaR
    unfold err sizeError at hlt ⊢
    grind

/-- **Theorem 1.2 (`max_adjust_exceeded_always_halts_before_offset_write`)**:
    Whenever the measured size error magnitude strictly exceeds `maxAdj`
    (`maxAdj < |measured - nominal|`), the controller ALWAYS returns `.alarmHalt`,
    NEVER writes to a tool-wear offset register, and NEVER authorizes a spring recut. -/
theorem max_adjust_exceeded_always_halts_before_offset_write
    (side : FeatureSide) (measured nominal tol maxAdj : Rat) (recutEnabled : Bool)
    (hexceed : maxAdj < ratAbs (sizeError measured nominal)) :
    let act := decideProbeAdjust side measured nominal tol maxAdj recutEnabled
    act = .alarmHalt ∧
    writesWearOffset act = false ∧
    authorizesRecut act = false := by
  intro act
  have hact : act = .alarmHalt := by
    unfold act decideProbeAdjust
    simp only [hexceed, ↓reduceIte]
  rw [hact]
  exact ⟨rfl, rfl, rfl⟩

/-- **Theorem 1.3 (`scrap_guard_never_recuts_past_tolerance`)**:
    For any valid tolerance `0 < tol < maxAdj` and any `recutEnabled : Bool`:
    1. Internal oversize (`tol < measured - nominal`, bore already too large) NEVER
       authorizes `.updateAndRecut` (spring pass is strictly suppressed so the cutter
       cannot enlarge an already-oversize cavity further).
    2. External undersize (`measured - nominal < -tol`, boss/web already too small) NEVER
       authorizes `.updateAndRecut` (spring pass is strictly suppressed). -/
theorem scrap_guard_never_recuts_past_tolerance
    (measured nominal tol maxAdj : Rat) (recutEnabled : Bool)
    (_htol : 0 < tol) (_hmax : tol < maxAdj) :
    (tol < sizeError measured nominal →
      authorizesRecut (decideProbeAdjust .internal measured nominal tol maxAdj recutEnabled) = false) ∧
    (sizeError measured nominal < -tol →
      authorizesRecut (decideProbeAdjust .external measured nominal tol maxAdj recutEnabled) = false) := by
  constructor
  · intro hover
    unfold decideProbeAdjust
    by_cases h1 : maxAdj < ratAbs (sizeError measured nominal)
    · simp [h1, authorizesRecut]
    · simp only [h1, ↓reduceIte]
      by_cases h2 : ratAbs (sizeError measured nominal) ≤ tol
      · simp [h2, authorizesRecut]
      · simp only [h2, ↓reduceIte]
        have hdec : decide (tol < sizeError measured nominal) = true := decide_eq_true hover
        simp [hdec, authorizesRecut]
  · intro hunder
    unfold decideProbeAdjust
    by_cases h1 : maxAdj < ratAbs (sizeError measured nominal)
    · simp [h1, authorizesRecut]
    · simp only [h1, ↓reduceIte]
      by_cases h2 : ratAbs (sizeError measured nominal) ≤ tol
      · simp [h2, authorizesRecut]
      · simp only [h2, ↓reduceIte]
        have hdec : decide (sizeError measured nominal < -tol) = true := decide_eq_true hunder
        simp [hdec, authorizesRecut]

/-- **Concrete Witness 1.4 (±0.015 mm Bore Probe: Undersize Recut, In-Tol Skip,
    Oversize Scrap-Guard Suppression, and `max_adjust` Alarm Halt)**:
    Ø20.000 mm precision bore with `tol = ±0.015 mm`, `maxAdj = 0.050 mm`, `recut = true`:
    1. Undersize `19.970 mm` (`err = -0.030 mm`): updates wear by `-0.015 mm`, authorizes
       spring recut, and converges post-update bore diameter identically to `20.000 mm`.
    2. In-tolerance `20.010 mm` (`err = +0.010 mm`): `.skipInTol` (no wear write, no recut).
    3. Oversize `20.030 mm` (`err = +0.030 mm`): `.updateOnly (+0.015 mm)` (updates wear for
       the next part, strictly suppresses spring recut on the current part).
    4. Runaway error `19.920 mm` (`err = -0.080 mm`, `|err| > 0.050 mm`): `.alarmHalt` with
       zero wear-offset write. -/
theorem witness_bore_probe_0p015_closed_loop :
    let nom : Rat := 20
    let tol : Rat := 15 / 1000
    let maxAdj : Rat := 50 / 1000
    let actUnder := decideProbeAdjust .internal (19970 / 1000) nom tol maxAdj true
    let actInTol := decideProbeAdjust .internal (20010 / 1000) nom tol maxAdj true
    let actOver  := decideProbeAdjust .internal (20030 / 1000) nom tol maxAdj true
    let actAlarm := decideProbeAdjust .internal (19920 / 1000) nom tol maxAdj true
    actUnder = .updateAndRecut (-15 / 1000) ∧
    postUpdateFeatureSize .internal (19970 / 1000) (-15 / 1000) = nom ∧
    actInTol = .skipInTol ∧
    actOver = .updateOnly (15 / 1000) ∧
    authorizesRecut actOver = false ∧
    actAlarm = .alarmHalt ∧
    writesWearOffset actAlarm = false := by
  refine ⟨?_, ?_, ?_, ?_, ?_, ?_, ?_⟩
  · unfold decideProbeAdjust sizeError ratAbs wearDeltaR; grind
  · unfold postUpdateFeatureSize; grind
  · unfold decideProbeAdjust sizeError ratAbs; grind
  · unfold decideProbeAdjust sizeError ratAbs wearDeltaR; grind
  · unfold decideProbeAdjust sizeError ratAbs wearDeltaR authorizesRecut; grind
  · unfold decideProbeAdjust sizeError ratAbs; grind
  · unfold decideProbeAdjust sizeError ratAbs writesWearOffset; grind

end InProcessProbing

-- ============================================================================
-- SECTION 2: NATIVE HELICAL THREAD MILLING (8-CASE KINEMATICS & HANDEDNESS)
-- ============================================================================

section ThreadMilling

/-- Thread placement side relative to the feature axis (`src/thread_mill.rs::ThreadSide`). -/
inductive ThreadSide where
  | inside
  | outside
  deriving DecidableEq, Repr

/-- Thread helix handedness (`src/thread_mill.rs::ThreadHand`). -/
inductive ThreadHand where
  | right
  | left
  deriving DecidableEq, Repr

/-- Milling engagement direction (`src/thread_mill.rs::ThreadCutDirection`). -/
inductive ThreadCutDir where
  | climb
  | conventional
  deriving DecidableEq, Repr

/-- Helical circular interpolation direction in the XY plane. -/
inductive ArcDir where
  | cwG02
  | ccwG03
  deriving DecidableEq, Repr

/-- Helical axial progression along Z (`+Z` bottom-up vs `-Z` top-down). -/
inductive AxialDir where
  | bottomUp
  | topDown
  deriving DecidableEq, Repr

/-- Cutter radius compensation side (`G41` tool left of path vs `G42` tool right of path). -/
inductive CompSide where
  | g41Left
  | g42Right
  deriving DecidableEq, Repr

/-- Resolved helical thread-milling kinematics under a CW (`M03`) spindle. -/
structure ThreadKinematics where
  arcDir   : ArcDir
  axialDir : AxialDir
  compSide : CompSide
  deriving DecidableEq, Repr

/-- Exact helical kinematics resolver matching `src/thread_mill.rs::thread_kinematics`
    under a CW (`M03`) spindle. -/
def resolveThreadKinematics (side : ThreadSide) (hand : ThreadHand) (dir : ThreadCutDir) :
    ThreadKinematics :=
  let isCcw : Bool := (side == .inside) == (dir == .climb)
  let isBottomUp : Bool := isCcw != (hand == .left)
  { arcDir   := if isCcw then .ccwG03 else .cwG02
    axialDir := if isBottomUp then .bottomUp else .topDown
    compSide := match dir with
                | .climb        => .g41Left
                | .conventional => .g42Right }

/-- Physical right-hand screw law:
    - CCW (`G03`) + upward (`+Z`, bottom-up) OR CW (`G02`) + downward (`-Z`, top-down)
      cuts a right-hand (`RH`) helix.
    - CW (`G02`) + upward (`+Z`, bottom-up) OR CCW (`G03`) + downward (`-Z`, top-down)
      cuts a left-hand (`LH`) helix. -/
def physicalScrewHand (arc : ArcDir) (axial : AxialDir) : ThreadHand :=
  match arc, axial with
  | .ccwG03, .bottomUp => .right
  | .cwG02,  .topDown  => .right
  | .cwG02,  .bottomUp => .left
  | .ccwG03, .topDown  => .left

/-- Geometric tool-side relative to programmed feed direction on internal bores vs external bosses:
    - Inside + CCW (`G03`): bore wall is on the right of feed, tool is on the LEFT (`G41`).
    - Inside + CW (`G02`): bore wall is on the left of feed, tool is on the RIGHT (`G42`).
    - Outside + CW (`G02`): boss wall is on the right of feed, tool is on the LEFT (`G41`).
    - Outside + CCW (`G03`): boss wall is on the left of feed, tool is on the RIGHT (`G42`). -/
def physicalToolSide (side : ThreadSide) (arc : ArcDir) : CompSide :=
  match side, arc with
  | .inside,  .ccwG03 => .g41Left
  | .inside,  .cwG02  => .g42Right
  | .outside, .cwG02  => .g41Left
  | .outside, .ccwG03 => .g42Right

/-- Physical climb vs conventional milling engagement under a CW (`M03`) spindle:
    When viewed from `+Z`, a CW-rotating tooth at the workpiece wall moves opposite to feed
    (climb / down milling) if and only if the cutter lies to the LEFT of the feed vector (`G41`),
    and moves with feed (conventional / up milling) if and only if the cutter lies to the RIGHT (`G42`). -/
def physicalCutDirM03 (side : ThreadSide) (arc : ArcDir) : ThreadCutDir :=
  match physicalToolSide side arc with
  | .g41Left  => .climb
  | .g42Right => .conventional

/-- **Theorem 2.1 (`thread_kinematics_8cases_exact_handedness_and_cut_dir`)**:
    Exhaustive proof over ALL 8 `(side, hand, dir)` combinations confirming that
    `resolveThreadKinematics` under a CW (`M03`) spindle produces:
    1. The EXACT intended thread helix handedness (`physicalScrewHand = hand`),
    2. The EXACT intended milling engagement (`physicalCutDirM03 = dir`), AND
    3. The EXACT matching cutter radius compensation side (`physicalToolSide = compSide`). -/
theorem thread_kinematics_8cases_exact_handedness_and_cut_dir
    (side : ThreadSide) (hand : ThreadHand) (dir : ThreadCutDir) :
    let k := resolveThreadKinematics side hand dir
    physicalScrewHand k.arcDir k.axialDir = hand ∧
    physicalCutDirM03 side k.arcDir = dir ∧
    physicalToolSide side k.arcDir = k.compSide := by
  cases side <;> cases hand <;> cases dir <;> decide

/-- **Theorem 2.2 (`thread_mill_pilot_clearance`)**:
    For an internal thread mill of diameter `dTool > 0` entering a pilot hole of minor diameter
    `dMinor` with radial lead clearance `leadClear > 0`:
    whenever `dTool + 2 * leadClear < dMinor`:
    1. The radial clearance `(dMinor - dTool) / 2` is strictly positive and strictly exceeds
       `leadClear` (guaranteeing positive orbital radius for tangential entry).
    2. When the cutter plunges or retracts along the hole centerline `center`, EVERY point `p`
       on the cutter disk `inDisk center (dTool / 2) p` lies strictly inside the pilot bore
       with radial wall margin `> leadClear` (`distSq center p < (dMinor / 2 - leadClear)^2 < (dMinor / 2)^2`),
       proving ZERO pilot-wall crash on plunge/retract! -/
theorem thread_mill_pilot_clearance
    (center : Pt2) (dTool dMinor leadClear : Rat)
    (hDtool : 0 < dTool) (hClear : 0 < leadClear)
    (hFit : dTool + 2 * leadClear < dMinor) :
    let rTool := dTool / 2
    let rPilot := dMinor / 2
    let rOrbitMin := (dMinor - dTool) / 2
    0 < rOrbitMin ∧
    leadClear < rOrbitMin ∧
    (∀ p : Pt2, inDisk center rTool p →
      distSq center p < (rPilot - leadClear) * (rPilot - leadClear) ∧
      distSq center p < rPilot * rPilot) := by
  intro rTool rPilot rOrbitMin
  have hOrbPos : 0 < rOrbitMin := by unfold rOrbitMin; grind
  have hOrbGt : leadClear < rOrbitMin := by unfold rOrbitMin; grind
  have hToolLt : rTool < rPilot - leadClear := by unfold rTool rPilot; grind
  have hToolLtPilot : rTool < rPilot := by unfold rTool rPilot; grind
  refine ⟨hOrbPos, hOrbGt, ?_⟩
  intro p hdisk
  unfold inDisk at hdisk
  have hsq1 : rTool * rTool < (rPilot - leadClear) * (rPilot - leadClear) := by
    have hpos : 0 < ((rPilot - leadClear) - rTool) * ((rPilot - leadClear) + rTool) :=
      Rat.mul_pos (by grind) (by unfold rTool; grind)
    grind
  have hsq2 : rTool * rTool < rPilot * rPilot := by
    have hpos : 0 < (rPilot - rTool) * (rPilot + rTool) :=
      Rat.mul_pos (by grind) (by unfold rTool; grind)
    grind
  exact ⟨by grind, by grind⟩

/-- Internal concave helical centerline feedrate scaled to achieve `wallFeed` at `dMajor`:
    `fCenter = wallFeed * (dMajor - dTool) / dMajor`. -/
def threadMillInternalCenterFeed (wallFeed dMajor dTool : Rat) : Rat :=
  wallFeed * ((dMajor - dTool) / dMajor)

/-- External convex helical centerline feedrate scaled to achieve `wallFeed` at `dMajor`:
    `fCenter = wallFeed * (dMajor + dTool) / dMajor`. -/
def threadMillExternalCenterFeed (wallFeed dMajor dTool : Rat) : Rat :=
  wallFeed * ((dMajor + dTool) / dMajor)

/-- Resulting peripheral cutting-edge feedrate at `dMajor` from a centerline feedrate `centerFeed`:
    - Internal concave: `centerFeed * (dMajor / (dMajor - dTool))`
    - External convex: `centerFeed * (dMajor / (dMajor + dTool))` -/
def threadMillPeripheralFeed (side : ThreadSide) (centerFeed dMajor dTool : Rat) : Rat :=
  match side with
  | .inside  => centerFeed * (dMajor / (dMajor - dTool))
  | .outside => centerFeed * (dMajor / (dMajor + dTool))

/-- **Theorem 2.3 (`thread_mill_helical_feed_scaling_exact`)**:
    For any cutter diameter `dTool > 0`, thread major diameter `dMajor > dTool`, and
    target cutting-edge feed `wallFeed > 0`:
    1. Internal concave scaling `(dMajor - dTool) / dMajor` produces strictly positive
       centerline feed `< wallFeed` whose resulting peripheral edge feed at `dMajor` equals
       `wallFeed` IDENTICALLY.
    2. External convex scaling `(dMajor + dTool) / dMajor` produces centerline feed
       `> wallFeed` whose resulting peripheral edge feed at `dMajor` equals `wallFeed`
       IDENTICALLY. -/
theorem thread_mill_helical_feed_scaling_exact
    (dMajor dTool wallFeed : Rat)
    (hDt : 0 < dTool) (hDm : dTool < dMajor) (hF : 0 < wallFeed) :
    let fInt := threadMillInternalCenterFeed wallFeed dMajor dTool
    let fExt := threadMillExternalCenterFeed wallFeed dMajor dTool
    threadMillPeripheralFeed .inside fInt dMajor dTool = wallFeed ∧
    (0 < fInt ∧ fInt < wallFeed) ∧
    threadMillPeripheralFeed .outside fExt dMajor dTool = wallFeed ∧
    wallFeed < fExt := by
  intro fInt fExt
  have hDmPos : 0 < dMajor := by grind
  have hGapPos : 0 < dMajor - dTool := by grind
  have hSumPos : 0 < dMajor + dTool := by grind
  have hDmNe : dMajor ≠ 0 := by grind
  have hGapNe : dMajor - dTool ≠ 0 := by grind
  have hSumNe : dMajor + dTool ≠ 0 := by grind
  have hIntExact : threadMillPeripheralFeed .inside fInt dMajor dTool = wallFeed := by
    unfold threadMillPeripheralFeed fInt threadMillInternalCenterFeed
    grind
  have hIntPos : 0 < fInt := by
    unfold fInt threadMillInternalCenterFeed
    exact Rat.mul_pos hF (rat_div_pos hGapPos hDmPos)
  have hIntLt : fInt < wallFeed := by
    unfold fInt threadMillInternalCenterFeed
    have hfrac : (dMajor - dTool) / dMajor < 1 := rat_div_lt_of_lt_mul hDmPos (by grind)
    have hdiff : 0 < wallFeed * (1 - (dMajor - dTool) / dMajor) := Rat.mul_pos hF (by grind)
    grind
  have hExtExact : threadMillPeripheralFeed .outside fExt dMajor dTool = wallFeed := by
    unfold threadMillPeripheralFeed fExt threadMillExternalCenterFeed
    grind
  have hExtGt : wallFeed < fExt := by
    unfold fExt threadMillExternalCenterFeed
    have hfrac : 1 < (dMajor + dTool) / dMajor := rat_lt_div_of_mul_lt hDmPos (by grind)
    have hdiff : 0 < wallFeed * ((dMajor + dTool) / dMajor - 1) := Rat.mul_pos hF (by grind)
    grind
  exact ⟨hIntExact, ⟨hIntPos, hIntLt⟩, hExtExact, hExtGt⟩

/-- **Concrete Witness 2.4 (SUS304 M10x1.5 Internal RH Climb Thread Mill, Ø7.5 mm Cutter)**:
    - ISO M10x1.5 (`dMajor = 10 mm`, pilot hole `dMinor = 8.5 mm`), Ø7.5 mm solid-carbide
      thread mill (`dTool = 7.5 mm`), `leadClear = 0.2 mm`, target peripheral edge feed
      `wallFeed = 120 mm/min`.
    - Kinematics resolve to `G03` (CCW) + bottom-up (`+Z`) + `G41` (climb, right-hand screw).
    - Pilot fit satisfies `7.5 + 2 * 0.2 = 7.9 < 8.5` (0.5 mm radial clearance > 0.2 mm).
    - Concave centerline feed scales by `(10 - 7.5) / 10 = 1/4` to `30 mm/min`, yielding
      EXACT `120 mm/min` at the Ø10 mm major thread wall! -/
theorem witness_sus304_m10x1p5_d7p5_thread_mill :
    let dMajor : Rat := 10
    let dMinor : Rat := 85 / 10
    let dTool  : Rat := 75 / 10
    let leadClear : Rat := 2 / 10
    let wallFeed : Rat := 120
    let k := resolveThreadKinematics .inside .right .climb
    k = ⟨.ccwG03, .bottomUp, .g41Left⟩ ∧
    dTool + 2 * leadClear < dMinor ∧
    threadMillInternalCenterFeed wallFeed dMajor dTool = 30 ∧
    threadMillPeripheralFeed .inside 30 dMajor dTool = wallFeed := by
  refine ⟨by decide, ?_, ?_, ?_⟩
  · grind
  · unfold threadMillInternalCenterFeed; grind
  · unfold threadMillPeripheralFeed; grind

end ThreadMilling

-- ============================================================================
-- SECTION 3: INTENT-ONLY AUTO-PARAMETERS & LIVE TOP-Z SOUNDNESS
-- ============================================================================

section AutoParamsAndLiveTopZ

/-- User-supplied optional operation field (`explicit` user value vs `omitted` intent-only). -/
inductive OptField (α : Type) where
  | explicit (val : α)
  | omitted
  deriving DecidableEq, Repr

/-- Resolve a single optional field without ever overriding an explicit user specification. -/
def OptField.resolve {α : Type} (field : OptField α) (autoVal : α) : α :=
  match field with
  | .explicit v => v
  | .omitted    => autoVal

/-- User-provided cutting parameter intent (`src/auto_params.rs`). -/
structure UserCutIntent where
  rpm : OptField Rat
  fz  : OptField Rat
  ap  : OptField Rat
  ae  : OptField Rat
  deriving DecidableEq, Repr

/-- Fully resolved milling cutting parameters `(rpm, fz, ap, ae)`. -/
structure ResolvedCutParams where
  rpm : Rat
  fz  : Rat
  ap  : Rat
  ae  : Rat
  deriving DecidableEq, Repr

/-- Machine, setup, material, and tool physical operating envelope for `auto_params`. -/
structure AutoParamEnvelope where
  machineMaxRpm : Rat
  setupMaxRpm   : Rat
  maxPowerKw    : Rat
  maxDeflUm     : Rat
  minRubbingFz  : Rat
  fzMax         : Rat
  kc            : Rat
  flutes        : Rat
  toolDia       : Rat
  beam          : EndmillBeam
  effEta        : Rat
  deriving DecidableEq, Repr

/-- Exact rational milling spindle power model (kW) matching `turning_geom::estimate_milling_power_kw`:
    `MRR = ap * ae * (fz * flutes * rpm)` (mm³/min), `P_kW = kc * MRR / (60,000,000 * eta)`. -/
def millingPowerKw (kc ap ae fz flutes rpm effEta : Rat) : Rat :=
  (kc * ap * ae * fz * flutes * rpm) / (60000000 * effEta)

/-- Exact rational Euler-Bernoulli endmill tip deflection (µm) at `(ap, ae, fz)` using
    `PocketEngagement.avgTangentialForce` and `EndmillBeam.deflectionUm`. -/
def millingDeflectionUm (beam : EndmillBeam) (kc ap ae fz flutes toolDia : Rat) : Rat :=
  beam.deflectionUm (radialForceFromTangential (avgTangentialForce kc ap ae fz flutes toolDia piLower))

/-- Physics-coupled auto-parameter derivation for omitted fields:
    1. Clamps `rpm` to `min(machineMaxRpm, setupMaxRpm)`.
    2. Clamps `fz` into `[minRubbingFz, fzMax]` (enforcing the work-hardening rubbing floor).
    3. Couples `ap` against BOTH spindle power ceiling `maxPowerKw` and Euler-Bernoulli
       deflection ceiling `maxDeflUm`. -/
def autoDeriveFromEnvelope (env : AutoParamEnvelope)
    (rpmTarget fzTarget apTarget aeTarget : Rat) : ResolvedCutParams :=
  let rpm0 := min rpmTarget (min env.machineMaxRpm env.setupMaxRpm)
  let fz0  := max env.minRubbingFz (min fzTarget env.fzMax)
  let ae0  := aeTarget
  let pPerAp := millingPowerKw env.kc 1 ae0 fz0 env.flutes rpm0 env.effEta
  let dPerAp := millingDeflectionUm env.beam env.kc 1 ae0 fz0 env.flutes env.toolDia
  let ap1 := if 0 < pPerAp then min apTarget (env.maxPowerKw / pPerAp) else apTarget
  let ap2 := if 0 < dPerAp then min ap1 (env.maxDeflUm / dPerAp) else ap1
  { rpm := rpm0, fz := fz0, ap := ap2, ae := ae0 }

/-- Top-level intent-only auto-parameter resolver (`AutoParamResolve`):
    preserves every `.explicit` user field identically and fills only `.omitted` fields
    from `autoDeriveFromEnvelope`. -/
def AutoParamResolve (user : UserCutIntent) (env : AutoParamEnvelope)
    (rpmTarget fzTarget apTarget aeTarget : Rat) : ResolvedCutParams :=
  let derived := autoDeriveFromEnvelope env rpmTarget fzTarget apTarget aeTarget
  { rpm := user.rpm.resolve derived.rpm
    fz  := user.fz.resolve  derived.fz
    ap  := user.ap.resolve  derived.ap
    ae  := user.ae.resolve  derived.ae }

/-- **Theorem 3.1 (`auto_params_never_overrides_explicit`)**:
    For ANY user intent, envelope, and physics targets, every explicitly supplied user field
    (`rpm`, `fz`, `ap`, `ae`) is preserved IDENTICALLY by `AutoParamResolve` (zero drift on
    explicit legacy programs!). -/
theorem auto_params_never_overrides_explicit
    (user : UserCutIntent) (env : AutoParamEnvelope)
    (rpmTarget fzTarget apTarget aeTarget : Rat) :
    let res := AutoParamResolve user env rpmTarget fzTarget apTarget aeTarget
    (∀ v, user.rpm = .explicit v → res.rpm = v) ∧
    (∀ v, user.fz  = .explicit v → res.fz  = v) ∧
    (∀ v, user.ap  = .explicit v → res.ap  = v) ∧
    (∀ v, user.ae  = .explicit v → res.ae  = v) := by
  intro res
  refine ⟨?_, ?_, ?_, ?_⟩
  · intro v h; unfold res AutoParamResolve; rw [h]; rfl
  · intro v h; unfold res AutoParamResolve; rw [h]; rfl
  · intro v h; unfold res AutoParamResolve; rw [h]; rfl
  · intro v h; unfold res AutoParamResolve; rw [h]; rfl

private theorem millingPowerKw_linear_in_ap (kc ap ae fz flutes rpm effEta : Rat) :
    millingPowerKw kc ap ae fz flutes rpm effEta =
      ap * millingPowerKw kc 1 ae fz flutes rpm effEta := by
  unfold millingPowerKw
  grind

private theorem millingDeflectionUm_linear_in_ap
    (beam : EndmillBeam) (kc ap ae fz flutes toolDia : Rat) :
    millingDeflectionUm beam kc ap ae fz flutes toolDia =
      ap * millingDeflectionUm beam kc 1 ae fz flutes toolDia := by
  unfold millingDeflectionUm EndmillBeam.deflectionUm EndmillBeam.deflectionMm
  unfold radialForceFromTangential avgTangentialForce
  grind

/-- **Theorem 3.2 (`auto_params_respects_rpm_power_deflection_and_rubbing_envelope`)**:
    Under any feasible positive machine/tool/material envelope (`minRubbingFz <= fzMax`,
    positive ceilings and physical parameters), every auto-derived tuple `(rpm, fz, ap, ae)`
    simultaneously satisfies ALL FOUR safety limits:
    1. `rpm <= min(machineMaxRpm, setupMaxRpm)`,
    2. `minRubbingFz <= fz <= fzMax` (clears the work-hardening rubbing floor),
    3. `millingPowerKw <= maxPowerKw`, AND
    4. `millingDeflectionUm <= maxDeflUm`! -/
theorem auto_params_respects_rpm_power_deflection_and_rubbing_envelope
    (env : AutoParamEnvelope) (rpmTarget fzTarget apTarget aeTarget : Rat)
    (hMachRpm : 0 < env.machineMaxRpm)
    (hSetupRpm : 0 < env.setupMaxRpm)
    (hRpmTgt : 0 < rpmTarget)
    (hPowMax : 0 < env.maxPowerKw)
    (hDeflMax : 0 < env.maxDeflUm)
    (hRubPos : 0 < env.minRubbingFz)
    (hFzFeas : env.minRubbingFz ≤ env.fzMax)
    (hKc : 0 < env.kc)
    (hFlutes : 0 < env.flutes)
    (hDia : 0 < env.toolDia)
    (hBeamDia : env.beam.toolDia = env.toolDia)
    (hStickPos : 0 < env.beam.stickoutL)
    (hYoungPos : 0 < env.beam.youngE)
    (hEta : 0 < env.effEta)
    (hApTgt : 0 < apTarget)
    (hAe : 0 < aeTarget) :
    let res := autoDeriveFromEnvelope env rpmTarget fzTarget apTarget aeTarget
    0 < res.ap ∧
    res.rpm ≤ min env.machineMaxRpm env.setupMaxRpm ∧
    (env.minRubbingFz ≤ res.fz ∧ res.fz ≤ env.fzMax) ∧
    millingPowerKw env.kc res.ap res.ae res.fz env.flutes res.rpm env.effEta ≤ env.maxPowerKw ∧
    millingDeflectionUm env.beam env.kc res.ap res.ae res.fz env.flutes env.toolDia ≤ env.maxDeflUm := by
  intro res
  let rpm0 := min rpmTarget (min env.machineMaxRpm env.setupMaxRpm)
  let fz0  := max env.minRubbingFz (min fzTarget env.fzMax)
  let pPerAp := millingPowerKw env.kc 1 aeTarget fz0 env.flutes rpm0 env.effEta
  let dPerAp := millingDeflectionUm env.beam env.kc 1 aeTarget fz0 env.flutes env.toolDia
  have hrpm_le : rpm0 ≤ min env.machineMaxRpm env.setupMaxRpm :=
    rat_min_le_right rpmTarget (min env.machineMaxRpm env.setupMaxRpm)
  have hrpm_pos : 0 < rpm0 :=
    rat_min_pos hRpmTgt (rat_min_pos hMachRpm hSetupRpm)
  have hfz_lo : env.minRubbingFz ≤ fz0 :=
    rat_le_max_left env.minRubbingFz (min fzTarget env.fzMax)
  have hfz_hi : fz0 ≤ env.fzMax :=
    rat_max_le hFzFeas (rat_min_le_right fzTarget env.fzMax)
  have hfz_pos : 0 < fz0 := by grind
  have hp_pos : 0 < pPerAp := by
    unfold pPerAp millingPowerKw
    have hnum : 0 < env.kc * 1 * aeTarget * fz0 * env.flutes * rpm0 :=
      Rat.mul_pos (Rat.mul_pos (Rat.mul_pos (Rat.mul_pos (Rat.mul_pos hKc (by grind)) hAe) hfz_pos) hFlutes) hrpm_pos
    have hden : 0 < 60000000 * env.effEta := Rat.mul_pos (by grind) hEta
    exact rat_div_pos hnum hden
  have hd_pos : 0 < dPerAp := by
    unfold dPerAp millingDeflectionUm EndmillBeam.deflectionUm EndmillBeam.deflectionMm
    unfold radialForceFromTangential avgTangentialForce
    have hft_num : 0 < env.kc * 1 * aeTarget * fz0 * env.flutes :=
      Rat.mul_pos (Rat.mul_pos (Rat.mul_pos (Rat.mul_pos hKc (by grind)) hAe) hfz_pos) hFlutes
    have hft_den : 0 < piLower * env.toolDia := Rat.mul_pos piLower_pos hDia
    have hft_pos : 0 < (env.kc * 1 * aeTarget * fz0 * env.flutes) / (piLower * env.toolDia) :=
      rat_div_pos hft_num hft_den
    have hfr_pos : 0 < (65 / 100 : Rat) * ((env.kc * 1 * aeTarget * fz0 * env.flutes) / (piLower * env.toolDia)) :=
      Rat.mul_pos (by grind) hft_pos
    have hL3 : 0 < env.beam.stickoutL * env.beam.stickoutL * env.beam.stickoutL :=
      Rat.mul_pos (Rat.mul_pos hStickPos hStickPos) hStickPos
    have hI : 0 < env.beam.inertiaLB := env.beam.inertiaLB_pos (by rw [hBeamDia]; exact hDia)
    have hden : 0 < 3 * env.beam.youngE * env.beam.inertiaLB :=
      Rat.mul_pos (Rat.mul_pos (by grind) hYoungPos) hI
    exact Rat.mul_pos (by grind) (rat_div_pos (Rat.mul_pos hfr_pos hL3) hden)
  have hres_ap : res.ap = min (min apTarget (env.maxPowerKw / pPerAp)) (env.maxDeflUm / dPerAp) := by
    have hEq : res.ap =
        if 0 < dPerAp then
          min (if 0 < pPerAp then min apTarget (env.maxPowerKw / pPerAp) else apTarget)
              (env.maxDeflUm / dPerAp)
        else
          (if 0 < pPerAp then min apTarget (env.maxPowerKw / pPerAp) else apTarget) := rfl
    rw [hEq]
    simp only [hd_pos, hp_pos, ↓reduceIte]
  have hap_pos : 0 < res.ap := by
    rw [hres_ap]
    exact rat_min_pos (rat_min_pos hApTgt (rat_div_pos hPowMax hp_pos)) (rat_div_pos hDeflMax hd_pos)
  have hap_le_pow : res.ap ≤ env.maxPowerKw / pPerAp := by
    rw [hres_ap]
    have h1 := rat_min_le_left (min apTarget (env.maxPowerKw / pPerAp)) (env.maxDeflUm / dPerAp)
    have h2 := rat_min_le_right apTarget (env.maxPowerKw / pPerAp)
    grind
  have hap_le_defl : res.ap ≤ env.maxDeflUm / dPerAp := by
    rw [hres_ap]
    exact rat_min_le_right (min apTarget (env.maxPowerKw / pPerAp)) (env.maxDeflUm / dPerAp)
  have hres_rpm : res.rpm = rpm0 := rfl
  have hres_fz  : res.fz  = fz0  := rfl
  have hres_ae  : res.ae  = aeTarget := rfl
  refine ⟨hap_pos, by rw [hres_rpm]; exact hrpm_le, ⟨by rw [hres_fz]; exact hfz_lo, by rw [hres_fz]; exact hfz_hi⟩, ?_, ?_⟩
  · rw [hres_rpm, hres_fz, hres_ae, millingPowerKw_linear_in_ap]
    have hmul : res.ap * pPerAp ≤ (env.maxPowerKw / pPerAp) * pPerAp := by
      have hdiff : 0 ≤ (env.maxPowerKw / pPerAp - res.ap) * pPerAp :=
        Rat.mul_nonneg (by grind) (by grind)
      grind
    have hcancel : (env.maxPowerKw / pPerAp) * pPerAp = env.maxPowerKw := by grind
    rw [hcancel] at hmul
    exact hmul
  · rw [hres_fz, hres_ae, millingDeflectionUm_linear_in_ap]
    have hmul : res.ap * dPerAp ≤ (env.maxDeflUm / dPerAp) * dPerAp := by
      have hdiff : 0 ≤ (env.maxDeflUm / dPerAp - res.ap) * dPerAp :=
        Rat.mul_nonneg (by grind) (by grind)
      grind
    have hcancel : (env.maxDeflUm / dPerAp) * dPerAp = env.maxDeflUm := by grind
    rw [hcancel] at hmul
    exact hmul

/-- Operation classification for work-plane live top-Z tracking (`src/auto_params.rs:1189`):
    - `fullPlaneFacing zFloor`: full-plane facing op covering the entire work plane down to `zFloor`.
    - `localCutOp zFloor`: pocket/slot/drill/profile removing stock only locally (leaves uncut
      stock elsewhere on the work plane at the existing top Z). -/
inductive WorkPlaneOp where
  | fullPlaneFacing (zFloor : Rat)
  | localCutOp (zFloor : Rat)
  deriving DecidableEq, Repr

/-- True physical maximum remaining stock elevation across the work plane after one op. -/
def stepActualStockTop (actualTop : Rat) : WorkPlaneOp → Rat
  | .fullPlaneFacing zFloor => min actualTop zFloor
  | .localCutOp _           => actualTop

/-- Conservative compiler-tracked `liveTopZ` state: lowers ONLY on a full-plane facing op
    that covers the entire plane down to `zFloor`. -/
def stepLiveTopZ (liveTop : Rat) : WorkPlaneOp → Rat
  | .fullPlaneFacing zFloor => min liveTop zFloor
  | .localCutOp _           => liveTop

/-- Sequential evolution of true maximum stock elevation across a list of work-plane ops. -/
def traceActualStockTop (z0 : Rat) : List WorkPlaneOp → Rat
  | []       => z0
  | op :: os => traceActualStockTop (stepActualStockTop z0 op) os

/-- Sequential evolution of tracked `liveTopZ` across a list of work-plane ops. -/
def traceLiveTopZ (z0 : Rat) : List WorkPlaneOp → Rat
  | []       => z0
  | op :: os => traceLiveTopZ (stepLiveTopZ z0 op) os

/-- **Theorem 3.3 (`live_top_z_never_overclaims_removed_stock`)**:
    Inductive soundness invariant over ANY sequence of milling operations on a work plane:
    if initially `actual0 <= live0`, then after executing ANY sequence `ops : List WorkPlaneOp`,
    `traceActualStockTop actual0 ops <= traceLiveTopZ live0 ops`!
    Consequently, any subsequent pocket starting at `zTop = traceLiveTopZ live0 ops`
    NEVER starts below uncut stock! -/
theorem live_top_z_never_overclaims_removed_stock
    (ops : List WorkPlaneOp) (actual0 live0 : Rat)
    (hinit : actual0 ≤ live0) :
    traceActualStockTop actual0 ops ≤ traceLiveTopZ live0 ops := by
  induction ops generalizing actual0 live0 with
  | nil =>
    simpa [traceActualStockTop, traceLiveTopZ] using hinit
  | cons op rest ih =>
    unfold traceActualStockTop traceLiveTopZ
    apply ih
    cases op with
    | fullPlaneFacing zFloor =>
      unfold stepActualStockTop stepLiveTopZ
      apply rat_le_min
      · have := rat_min_le_left actual0 zFloor; grind
      · exact rat_min_le_right actual0 zFloor
    | localCutOp _ =>
      simpa [stepActualStockTop, stepLiveTopZ] using hinit

/-- **Concrete Witness 3.4 (Face Mill + Pocket + Explicit Override Preservation)**:
    - Initial raw stock top `Z = +1.0 mm` (`live0 = 1.0`), followed by full-plane `face_mill`
      to `Z = 0.0`, then a local pocket to `Z = -8.0 mm`, then a drill to `Z = -12.0 mm`.
    - Tracked `liveTopZ` lowers cleanly to `0.0` (NOT `-8.0` or `-12.0`), matching the true
      remaining stock plane top `0.0`.
    - Explicit user RPM `4200` is preserved identically by `AutoParamResolve`. -/
theorem witness_auto_params_and_live_top_z :
    let ops : List WorkPlaneOp :=
      [.fullPlaneFacing 0, .localCutOp (-8), .localCutOp (-12)]
    let user : UserCutIntent := ⟨.explicit 4200, .omitted, .omitted, .omitted⟩
    let env : AutoParamEnvelope :=
      { machineMaxRpm := 12000, setupMaxRpm := 8000, maxPowerKw := 10, maxDeflUm := 22,
        minRubbingFz := 15 / 1000, fzMax := 45 / 1000, kc := 2400, flutes := 4, toolDia := 6,
        beam := ⟨6, 20, 580000⟩, effEta := 8 / 10 }
    traceActualStockTop 1 ops = 0 ∧
    traceLiveTopZ 1 ops = 0 ∧
    traceActualStockTop 1 ops ≤ traceLiveTopZ 1 ops ∧
    (AutoParamResolve user env 6000 (25 / 1000) 2 1).rpm = 4200 := by
  have h1 : traceActualStockTop 1 [.fullPlaneFacing 0, .localCutOp (-8), .localCutOp (-12)] = 0 := by
    simp only [traceActualStockTop, stepActualStockTop, min]; grind
  have h2 : traceLiveTopZ 1 [.fullPlaneFacing 0, .localCutOp (-8), .localCutOp (-12)] = 0 := by
    simp only [traceLiveTopZ, stepLiveTopZ, min]; grind
  exact ⟨h1, h2, by grind, rfl⟩

end AutoParamsAndLiveTopZ

-- ============================================================================
-- SECTION 4: 2D ADAPTIVE CLEARING, OPEN-POCKET ENTRY & FLOOR MICRO-LIFT
-- ============================================================================

section AdaptiveClearingAndOpenPocket

/-- Exact 3D point over `Rat`. -/
structure Pt3R where
  x : Rat
  y : Rat
  z : Rat
  deriving DecidableEq, Repr

/-- Exact linear interpolation along a 3D straight-line segment `p -> q` at `t ∈ [0, 1]`. -/
def segPt3R (p q : Pt3R) (t : Rat) : Pt3R :=
  ⟨p.x + t * (q.x - p.x), p.y + t * (q.y - p.y), p.z + t * (q.z - p.z)⟩

/-- Floor micro-lift elevation matching `src/adaptive_mill.rs::emit_micro_lift_return`:
    lifts by `microLift` above `zCut`, optionally capped at `zCap`. -/
def microLiftZ (zCut microLift zCap : Rat) : Rat :=
  min (zCut + microLift) zCap

/-- **Theorem 4.1 (`micro_lift_clears_machined_floor`)**:
    For any cutting depth `zCut`, positive floor micro-lift `microLift > 0` (e.g. `0.2 mm`),
    return chord endpoints `(x0, y0) -> (x1, y1)`, and ANY parameter `t ∈ [0, 1]`:
    1. Uncapped return chord elevation is identically `zCut + microLift > zCut` across all `t`.
    2. Capped return chord elevation `zLift = min (zCut + microLift) zCap` (with `zCut < zCap`)
       strictly clears the machined floor (`zCut < pt.z`) across the entire return segment! -/
theorem micro_lift_clears_machined_floor
    (x0 y0 x1 y1 zCut microLift zCap t : Rat)
    (hlift : 0 < microLift) (hcap : zCut < zCap)
    (_ht0 : 0 ≤ t) (_ht1 : t ≤ 1) :
    let pUncapped := segPt3R ⟨x0, y0, zCut + microLift⟩ ⟨x1, y1, zCut + microLift⟩ t
    let zL := microLiftZ zCut microLift zCap
    let pCapped := segPt3R ⟨x0, y0, zL⟩ ⟨x1, y1, zL⟩ t
    pUncapped.z = zCut + microLift ∧
    zCut < pUncapped.z ∧
    pCapped.z = zL ∧
    zCut < pCapped.z := by
  intro pUncapped zL pCapped
  have h1 : pUncapped.z = zCut + microLift := by unfold pUncapped segPt3R; grind
  have h2 : zCut < pUncapped.z := by rw [h1]; grind
  have h3 : pCapped.z = zL := by unfold pCapped segPt3R; grind
  have h4 : zCut < zL := by
    unfold zL microLiftZ
    simp only [min]
    split <;> grind
  exact ⟨h1, h2, h3, by rw [h3]; exact h4⟩

/-- Maximum safe radial chip-thinning (RCT) feed multiplier (`src/adaptive_mill.rs::MAX_RCT_FACTOR = 1.6`). -/
def maxRctFactor : Rat := 16 / 10

/-- Clamped RCT feed multiplier matching `src/adaptive_mill.rs::compute_rct_factor`:
    returns `1` whenever `D <= 0`, `ae <= 0`, or `ae >= D / 2` (heavy / full-slot engagement),
    and clamps raw chip-thinning boost to `[1, 16/10]` when `0 < ae < D / 2`. -/
def clampedRctFactor (ae toolDia rawRct : Rat) : Rat :=
  if toolDia ≤ 0 ∨ ae ≤ 0 ∨ toolDia / 2 ≤ ae then
    1
  else
    max 1 (min rawRct maxRctFactor)

/-- Exact squared RCT multiplier over `Rat` (zero `sqrt`):
    `1 / sin^2(theta) = 1 / chipThinningFactorSq(ae, D)` clamped to `[1, (16/10)^2]` for
    `0 < ae < D / 2`, and identically `1` for `ae >= D / 2` or non-positive inputs. -/
def exactRctFactorSq (ae toolDia : Rat) : Rat :=
  if toolDia ≤ 0 ∨ ae ≤ 0 ∨ toolDia / 2 ≤ ae then
    1
  else
    min (1 / chipThinningFactorSq ae toolDia) (maxRctFactor * maxRctFactor)

/-- **Theorem 4.2 (`rct_feed_multiplier_bounded_and_light_ae_only`)**:
    For ANY radial engagement `ae`, tool diameter `toolDia`, and raw chip-thinning ratio `rawRct`:
    1. `clampedRctFactor` is ALWAYS bounded in `[1, 16/10]` (`1 <= rct <= 1.6`).
    2. On heavy or full-slot engagement (`toolDia / 2 <= ae`), BOTH `clampedRctFactor` AND
       `exactRctFactorSq` equal `1` identically (never boosts feed on heavy engagement!).
    3. Boost (`1 < clampedRctFactor`) activates ONLY when `0 < toolDia ∧ 0 < ae ∧ ae < toolDia / 2`.
    4. For `0 < toolDia`: `exactRctFactorSq` is ALWAYS bounded in `[1, (16/10)^2]`, and is
       strictly `> 1` whenever `0 < ae < toolDia / 2`! -/
theorem rct_feed_multiplier_bounded_and_light_ae_only
    (ae toolDia rawRct : Rat) :
    (1 ≤ clampedRctFactor ae toolDia rawRct ∧ clampedRctFactor ae toolDia rawRct ≤ 16 / 10) ∧
    (toolDia / 2 ≤ ae → clampedRctFactor ae toolDia rawRct = 1 ∧ exactRctFactorSq ae toolDia = 1) ∧
    (1 < clampedRctFactor ae toolDia rawRct → 0 < toolDia ∧ 0 < ae ∧ ae < toolDia / 2) ∧
    (0 < toolDia →
      1 ≤ exactRctFactorSq ae toolDia ∧
      exactRctFactorSq ae toolDia ≤ (16 / 10) * (16 / 10) ∧
      (0 < ae → ae < toolDia / 2 → 1 < exactRctFactorSq ae toolDia)) := by
  refine ⟨?_, ?_, ?_, ?_⟩
  · unfold clampedRctFactor maxRctFactor
    split
    · grind
    · exact ⟨rat_le_max_left 1 _, rat_max_le (by grind) (rat_min_le_right rawRct (16 / 10))⟩
  · intro hheavy
    have hcond : toolDia ≤ 0 ∨ ae ≤ 0 ∨ toolDia / 2 ≤ ae := Or.inr (Or.inr hheavy)
    constructor
    · unfold clampedRctFactor; simp [hcond]
    · unfold exactRctFactorSq; simp [hcond]
  · intro hgt
    unfold clampedRctFactor at hgt
    by_cases hcond : toolDia ≤ 0 ∨ ae ≤ 0 ∨ toolDia / 2 ≤ ae
    · simp only [hcond, ↓reduceIte] at hgt; grind
    · grind
  · intro hD
    unfold exactRctFactorSq maxRctFactor
    by_cases hcond : toolDia ≤ 0 ∨ ae ≤ 0 ∨ toolDia / 2 ≤ ae
    · simp only [hcond, ↓reduceIte]
      refine ⟨by grind, by grind, ?_⟩
      intro hae_pos hae_lt
      grind
    · simp only [hcond, ↓reduceIte]
      have hae_pos : 0 < ae := by grind
      have hae_lt : ae < toolDia / 2 := by grind
      have hc_pos : 0 < chipThinningFactorSq ae toolDia :=
        (chipThinningFactorSq_bounds ae toolDia hD).1 hae_pos (by grind) |>.1
      have hc_lt1 : chipThinningFactorSq ae toolDia < 1 :=
        (chipThinningFactorSq_bounds ae toolDia hD).2.1 hae_pos hae_lt
      have hinv_gt1 : 1 < 1 / chipThinningFactorSq ae toolDia :=
        rat_lt_div_of_mul_lt hc_pos (by grind)
      refine ⟨rat_le_min (by grind) (by grind), rat_min_le_right _ _, ?_⟩
      intro _ _
      simp only [min]; split <;> grind

/-- 2D raw stock bounding box (`src/adaptive_mill.rs::StockBox2D`). -/
structure StockBox2D where
  xMin : Rat
  xMax : Rat
  yMin : Rat
  yMax : Rat
  deriving DecidableEq, Repr

/-- Closed 2D point containment inside the raw stock box. -/
def StockBox2D.contains (s : StockBox2D) (p : Pt2) : Prop :=
  s.xMin ≤ p.x ∧ p.x ≤ s.xMax ∧ s.yMin ≤ p.y ∧ p.y ≤ s.yMax

/-- **Theorem 4.3 (`open_pocket_outside_entry_clears_stock_face`)**:
    When an open pocket enters from outside ANY open stock face (`-X`, `+X`, `-Y`, or `+Y`)
    with cutter radius `rTool >= 0` and positive approach margin `margin > 0`:
    if the entry tool center `c` satisfies ANY of the four outside-face clearances:
      - `c.x <= stock.xMin - (rTool + margin)` (`-X` open face), OR
      - `stock.xMax + (rTool + margin) <= c.x` (`+X` open face), OR
      - `c.y <= stock.yMin - (rTool + margin)` (`-Y` open face), OR
      - `stock.yMax + (rTool + margin) <= c.y` (`+Y` open face),
    then EVERY point `p` inside the cutter disk `inDisk c rTool p` lies STRICTLY outside
    the raw stock box (`¬ stock.contains p`) — guaranteeing ZERO plunge into solid stock! -/
theorem open_pocket_outside_entry_clears_stock_face
    (stock : StockBox2D) (c : Pt2) (rTool margin : Rat)
    (hR : 0 ≤ rTool) (hM : 0 < margin)
    (hOutside :
      c.x ≤ stock.xMin - (rTool + margin) ∨
      stock.xMax + (rTool + margin) ≤ c.x ∨
      c.y ≤ stock.yMin - (rTool + margin) ∨
      stock.yMax + (rTool + margin) ≤ c.y) :
    ∀ p : Pt2, inDisk c rTool p → ¬ stock.contains p := by
  intro p hdisk hcont
  unfold inDisk distSq at hdisk
  unfold StockBox2D.contains at hcont
  have hxSq : (c.x - p.x) * (c.x - p.x) ≤ rTool * rTool := by
    have hy := rat_sq_nonneg (c.y - p.y); grind
  have hySq : (c.y - p.y) * (c.y - p.y) ≤ rTool * rTool := by
    have hx := rat_sq_nonneg (c.x - p.x); grind
  have hxB := rat_abs_le_of_sq_le hR hxSq
  have hyB := rat_abs_le_of_sq_le hR hySq
  rcases hOutside with hNegX | hPosX | hNegY | hPosY <;> grind

/-- **Concrete Witness 4.4 (Open Pocket Adaptive Entry, 0.2 mm Micro-Lift & 10% D RCT Clamp)**:
    - Stock `[-50, 50] × [-30, 30]`, Ø10 mm endmill (`rTool = 5 mm`), `margin = 2 mm`,
      entering from open `-X` face at `x = -57 mm`: every point on the Ø10 mm disk clears stock!
    - 0.2 mm floor micro-lift at `zCut = -6 mm` lifts return chord to `-5.8 mm > -6.0 mm`.
    - At 10% D (`ae = 1 mm`, `D = 10 mm`), `exactRctFactorSq = (16/10)^2 = 64/25` (clamped at 1.6x),
      whereas at 50% D (`ae = 5 mm`) and 100% full slot (`ae = 10 mm`), RCT is identically `1`. -/
theorem witness_adaptive_micro_lift_rct_open_entry :
    let stock : StockBox2D := ⟨-50, 50, -30, 30⟩
    (∀ p : Pt2, inDisk ⟨-57, 0⟩ 5 p → ¬ stock.contains p) ∧
    microLiftZ (-6) (2 / 10) 0 = -58 / 10 ∧
    (-6 : Rat) < microLiftZ (-6) (2 / 10) 0 ∧
    exactRctFactorSq 1 10 = 64 / 25 ∧
    exactRctFactorSq 5 10 = 1 ∧
    exactRctFactorSq 10 10 = 1 := by
  refine ⟨?_, ?_, ?_, ?_, ?_, ?_⟩
  · exact open_pocket_outside_entry_clears_stock_face ⟨-50, 50, -30, 30⟩ ⟨-57, 0⟩ 5 2
      (by grind) (by grind) (Or.inl (by grind))
  · unfold microLiftZ; simp only [min]; grind
  · unfold microLiftZ; simp only [min]; grind
  · have hfac : chipThinningFactorSq 1 10 = 9 / 25 := by
      unfold chipThinningFactorSq radialEngagementFrac; grind
    unfold exactRctFactorSq maxRctFactor
    rw [hfac]
    have hnot : ¬ ((10 : Rat) ≤ 0 ∨ (1 : Rat) ≤ 0 ∨ (10 : Rat) / 2 ≤ 1) := by grind
    simp only [hnot, ↓reduceIte, min]
    grind
  · exact (rct_feed_multiplier_bounded_and_light_ae_only 5 10 1).2.1 (by grind) |>.2
  · exact (rct_feed_multiplier_bounded_and_light_ae_only 10 10 1).2.1 (by grind) |>.2

end AdaptiveClearingAndOpenPocket

-- ============================================================================
-- SECTION 5: 2D STOCK-AWARE REST MACHINING (CONSERVATIVE CLEARED-STOCK SOUNDNESS)
-- ============================================================================

section RestMachining2D

/-- Conservative cleared-stock footprint left by a prior operation (`src/rest_stock2d.rs`):
    - `(centerX, centerY)`: prior tool centerline point (or nearest point on prior path),
    - `rPrev`: prior cutter radius `R_prev > 0`,
    - `leaveWall`: prior wall finishing allowance left uncut (`>= 0`),
    - `[zBotPrev, zTopPrev]`: Z-interval genuinely swept by the prior operation. -/
structure ClearedFootprint where
  centerX   : Rat
  centerY   : Rat
  rPrev     : Rat
  leaveWall : Rat
  zBotPrev  : Rat
  zTopPrev  : Rat
  deriving DecidableEq, Repr

/-- Rest-machining pass parameters for a smaller rest cutter (`src/rest_stock2d.rs`). -/
structure RestPass where
  rRest     : Rat  -- Rest cutter radius R_rest > 0
  stepOver  : Rat  -- Maximum radial stepover per corner cusp peel pass > 0
  zLevel    : Rat  -- Cutting Z elevation of this rest pass
  leaveWall : Rat  -- Target wall allowance for this rest pass (>= 0)
  deriving DecidableEq, Repr

/-- Conservative cleared-air classification for a single prior `ClearedFootprint`:
    a 3D point `(x, y, z)` at wall distance `wallDist` is classified as already cleared
    ONLY IF ALL THREE conservative conditions hold simultaneously:
    1. `z ∈ [zBotPrev, zTopPrev]` (prior cut actually covered this Z elevation),
    2. `distSq (centerX, centerY) (x, y) <= rPrev^2` (inside the prior cutter disk), AND
    3. `leaveWall <= wallDist` (outside the uncut wall allowance skin left by the prior op). -/
def ClearedFootprint.isCleared (fp : ClearedFootprint) (x y z wallDist : Rat) : Prop :=
  fp.zBotPrev ≤ z ∧ z ≤ fp.zTopPrev ∧
  distSq ⟨fp.centerX, fp.centerY⟩ ⟨x, y⟩ ≤ fp.rPrev * fp.rPrev ∧
  fp.leaveWall ≤ wallDist

/-- Multi-footprint cleared-air union across all prior operations recorded in `RestStock2D`. -/
def isClearedByPriorStock (fps : List ClearedFootprint) (x y z wallDist : Rat) : Prop :=
  ∃ fp ∈ fps, fp.isCleared x y z wallDist

/-- **Theorem 5.1 (`conservative_rest_stock_never_treats_uncut_as_air`)**:
    1. Single-footprint soundness: a point `(x, y, z)` at wall distance `wallDist` is NEVER
       classified as cleared air by `fp` if ANY of the three uncut conditions holds:
       - Uncovered depth (`z < fp.zBotPrev` or `fp.zTopPrev < z`),
       - Outside prior cutter sweep (`fp.rPrev^2 < distSq (centerX, centerY) (x, y)`), OR
       - Inside unremoved prior wall allowance (`wallDist < fp.leaveWall`).
    2. Union soundness over ANY recorded prior-stock list `fps`: if a `RestPass` cuts at
       `rp.zLevel` and no prior footprint simultaneously covers `rp.zLevel`, sweeps `(x, y)`
       within `rPrev`, and clears down to `wallDist >= fp.leaveWall`, then `(x, y, rp.zLevel)`
       is provably NOT classified as air — guaranteeing the rest tool never rapids/leads into
       uncut stock at uncovered depths or unremoved wall allowance! -/
theorem conservative_rest_stock_never_treats_uncut_as_air
    (fp : ClearedFootprint) (fps : List ClearedFootprint) (rp : RestPass)
    (x y z wallDist : Rat) :
    ((z < fp.zBotPrev ∨ fp.zTopPrev < z) → ¬ fp.isCleared x y z wallDist) ∧
    (fp.rPrev * fp.rPrev < distSq ⟨fp.centerX, fp.centerY⟩ ⟨x, y⟩ →
      ¬ fp.isCleared x y z wallDist) ∧
    (wallDist < fp.leaveWall → ¬ fp.isCleared x y z wallDist) ∧
    ((∀ f ∈ fps,
        f.zBotPrev > rp.zLevel ∨ rp.zLevel > f.zTopPrev ∨
        f.rPrev * f.rPrev < distSq ⟨f.centerX, f.centerY⟩ ⟨x, y⟩ ∨
        wallDist < f.leaveWall) →
      ¬ isClearedByPriorStock fps x y rp.zLevel wallDist) := by
  refine ⟨?_, ?_, ?_, ?_⟩
  · intro hz hclr
    unfold ClearedFootprint.isCleared at hclr
    rcases hz with hlo | hhi <;> grind
  · intro hout hclr
    unfold ClearedFootprint.isCleared at hclr
    grind
  · intro hwall hclr
    unfold ClearedFootprint.isCleared at hclr
    grind
  · intro hall hclr
    rcases hclr with ⟨f, hmem, hfclr⟩
    have hfail := hall f hmem
    unfold ClearedFootprint.isCleared at hfclr
    rcases hfail with h1 | h2 | h3 | h4 <;> grind

/-- Progressive inward corner-cusp peeling radius after `k` steps from prior radius `rPrev`
    toward rest cutter radius `rRest` in increments of `step`:
    `peelRadius rPrev rRest step k = max rRest (rPrev - k * step)`. -/
def peelRadius (rPrev rRest step : Rat) (k : Nat) : Rat :=
  max rRest (rPrev - (k : Rat) * step)

/-- Radial material engagement removed during corner-peeling pass `k -> k + 1`. -/
def peelPassEngagement (rPrev rRest step : Rat) (k : Nat) : Rat :=
  peelRadius rPrev rRest step k - peelRadius rPrev rRest step (k + 1)

/-- **Theorem 5.2 (`corner_cusp_peeling_bounds_engagement`)**:
    Multi-pass corner cusp peeling from prior rougher radius `rPrev` inward to rest cutter
    radius `rRest` (`0 < rRest <= rPrev`) with per-pass step `0 < step <= rp.stepOver`:
    1. Starts cleanly at the prior cleared boundary (`peelRadius ... 0 = rPrev`).
    2. Stays bounded within `[rRest, rPrev]` at every pass `k`.
    3. Every pass `k -> k + 1` has non-negative radial engagement bounded strictly by
       `step <= rp.stepOver` (`0 <= peelPassEngagement k <= rp.stepOver`).
    4. Once `(n : Rat) * step >= rPrev - rRest`, peeling reaches exact target radius
       `peelRadius ... n = rRest` (complete corner cusp removal with bounded load!). -/
theorem corner_cusp_peeling_bounds_engagement
    (rp : RestPass) (rPrev step : Rat)
    (hRestLePrev : rp.rRest ≤ rPrev)
    (hStepPos : 0 < step)
    (hStepBound : step ≤ rp.stepOver) :
    peelRadius rPrev rp.rRest step 0 = rPrev ∧
    (∀ k : Nat, rp.rRest ≤ peelRadius rPrev rp.rRest step k ∧
                peelRadius rPrev rp.rRest step k ≤ rPrev) ∧
    (∀ k : Nat, 0 ≤ peelPassEngagement rPrev rp.rRest step k ∧
                peelPassEngagement rPrev rp.rRest step k ≤ rp.stepOver) ∧
    (∀ n : Nat, rPrev - rp.rRest ≤ (n : Rat) * step →
                peelRadius rPrev rp.rRest step n = rp.rRest) := by
  refine ⟨?_, ?_, ?_, ?_⟩
  · unfold peelRadius
    have h0 : ((0 : Nat) : Rat) = 0 := rfl
    rw [h0]
    simp only [max]
    split <;> grind
  · intro k
    unfold peelRadius
    have hk_nn : (0 : Rat) ≤ (k : Rat) := by exact_mod_cast Nat.zero_le k
    have hkstep_nn : 0 ≤ (k : Rat) * step := Rat.mul_nonneg hk_nn (by grind)
    exact ⟨rat_le_max_left rp.rRest _, rat_max_le hRestLePrev (by grind)⟩
  · intro k
    unfold peelPassEngagement peelRadius
    have hsucc : ((k + 1 : Nat) : Rat) = (k : Rat) + 1 := by
      simp [Rat.natCast_add]
    rw [hsucc]
    simp only [max]
    split <;> split <;> grind
  · intro n hreach
    unfold peelRadius
    simp only [max]
    split <;> grind

/-- **Concrete Witness 5.3 (Ø12 mm Rougher -> Ø4 mm Rest Corner Cusp Peeling & Stock Guard)**:
    - Prior rougher Ø12 mm (`rPrev = 6 mm`, `leaveWall = 0.5 mm`, `Z ∈ [-10, 0]`).
    - Rest cutter Ø4 mm (`rRest = 2 mm`, `stepOver = 1 mm`, `zLevel = -10 mm`).
    - 4 inward peel passes (`6 -> 5 -> 4 -> 3 -> 2 mm`) bound every pass's radial engagement
      by `1 mm = stepOver` and reach exact target radius `2 mm`.
    - Deeper point at `Z = -12 mm` (below prior `zBotPrev = -10 mm`) and wall-skin point at
      `wallDist = 0.2 mm < 0.5 mm = leaveWall` are both provably NOT classified as cleared air! -/
theorem witness_rest_machining_12mm_to_4mm :
    let fp : ClearedFootprint := ⟨0, 0, 6, 5 / 10, -10, 0⟩
    let rp : RestPass := ⟨2, 1, -10, 0⟩
    ¬ fp.isCleared 0 0 (-12) 5 ∧
    ¬ fp.isCleared 0 0 (-5) (2 / 10) ∧
    peelRadius 6 rp.rRest 1 0 = 6 ∧
    peelRadius 6 rp.rRest 1 4 = 2 ∧
    (∀ k : Nat, peelPassEngagement 6 rp.rRest 1 k ≤ rp.stepOver) := by
  have hpeel := corner_cusp_peeling_bounds_engagement ⟨2, 1, -10, 0⟩ 6 1
    (by grind) (by grind) (by grind)
  refine ⟨?_, ?_, hpeel.1, ?_, ?_⟩
  · exact (conservative_rest_stock_never_treats_uncut_as_air ⟨0, 0, 6, 5 / 10, -10, 0⟩ [] ⟨2, 1, -10, 0⟩ 0 0 (-12) 5).1
      (Or.inl (by grind))
  · exact (conservative_rest_stock_never_treats_uncut_as_air ⟨0, 0, 6, 5 / 10, -10, 0⟩ [] ⟨2, 1, -10, 0⟩ 0 0 (-5) (2 / 10)).2.2.1
      (by grind)
  · exact hpeel.2.2.2 4 (by grind)
  · intro k; exact (hpeel.2.2.1 k).2

end RestMachining2D

end ClearNCProofs.AdvancedCamSafety
