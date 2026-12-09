/-
  ClearNC Formal Verification — Advanced Process Geometry & Machining Safety Proofs
  =================================================================================

  Pure Lean 4 (no Mathlib, exact integer & rational arithmetic, total functions,
  standard Lean logical foundations only).

  Machine-checked proofs covering five core CNC process-geometry domains:
  1. **Swept-Arc 3D Keep-Out Bounds & Exact Arc Radius Consistency**:
     - `arcRadiusConsistentB_iff`: exact equivalence between the O(1) pure-integer
       squared-radius consistency predicate
       `(|rStartSq - rEndSq| ≤ tol^2) ∨ ((|rStartSq - rEndSq| - tol^2)^2 ≤ 4 * tol^2 * min(rStartSq, rEndSq))`
       and `|rStart - rEnd| ≤ tol` over exact `Rat` squares (zero floating point, zero `sqrt`),
       catching corrupted or 270-degree inverted circular arcs.
     - `sweptArcBox_disjoint_implies_arc_clears_keepOut`: if the 3D swept bounding box
       `[cx - R, cx + R] × [cy - R, cy + R] × [min z0 z1, max z0 z1]` is disjoint from a
       `KeepOutBox`, then EVERY 3D point `(x, y, z)` on the circular/helical arc strictly
       clears the keep-out volume.
  2. **Stepped 3D Tool-Assembly (Flutes -> Shank -> Holder) Clearance**:
     - `ToolTier`, `ToolAssembly`, exact 1D/2D closest-distance-to-AABB bounds over `Rat`.
     - `toolAssembly_clears_keepOut_sound`: if every cylindrical tier clears a `KeepOutBox`
       (either vertically disjoint in Z or horizontal separation exceeds `tier.rad`), then NO
       point anywhere on flutes, shank, or collet/holder intersects the keep-out box at full
       pocket depth.
     - Concrete witnesses showing Ø10 mm flutes/shank clear a strap clamp while a Ø32 mm holder
       clips it mid-pocket at `(13000, 0, 22000)` unless raised or offset laterally.
  3. **Synchronized Rigid Tapping & Blind-Hole Depth Proofs**:
     - `rigid_tap_pitch_sync_zero_lead_error`: exact rational theorem that `feed = rpm * pitch`
       implies `feed / rpm = pitch` and identically zero cumulative axial thread error across
       any number `N` of revolutions, plus `rigid_tap_pitch_error_bound` bounding axial drift
       when `|feed - rpm * pitch| ≤ eps`.
     - `blind_tap_clears_drill_cone`: requiring `tapDepth + hChamfer ≤ dFull` guarantees the
       tap stops strictly above the drill cone transition (`tapDepth < dFull`), clears the
       drill tip by `hCone > 0`, and operates exclusively in the full-diameter cylindrical zone
       (never bottoming into tapered stock).
  4. **Cutter Compensation (`G41`/`G42`) & Internal Concave-Arc Non-Gouge**:
     - `concave_arc_gt_tool_radius_no_overcut`: `R_arc > R_tool + wear` guarantees strictly
       positive compensated path radius `R_arc - (R_tool + wear) > 0` AND proves via the 2D
       triangle inequality that every point on the cutter disk stays inside the concave arc.
     - `linear_lead_in_clears_opposite_wall`: exact bidirectional equivalence (`↔`) on a tight
       slot of width `W` with `leave_wall = aw` and tool radius `R_tool` proving a linear
       centerline lead-in of length `L_lead` clears BOTH walls by at least `R_tool + aw` along
       the entire segment iff `L_lead ≤ W/2 - R_tool - aw` (formalizing Issue #32 tight-slot
       lead-in clamping).
  5. **Multi-Setup Datum Survival, Proper SO(3) Flip Handedness & Turning / Sub-Spindle Handoff**:
     - `datum_survival_across_ops`: if every Op 1 cut stays outside a datum preservation zone,
       every point of the datum survives intact for Op 2 probing.
     - `proper_rot_det_plus_one_preserves_orientation`: 3D determinant `+1` strictly preserves
       signed volume / right-handedness (verified for all canonical 180-degree X/Y/Z part flips,
       contrasted against `-1` mirror flips).
     - `turning_insert_relief_clears_backwall`: trailing relief slope `mSeg < mRelief` guarantees
       strictly positive trailing-edge clearance along the entire back-wall flank (zero gouge).
     - `subspindle_handoff_state_machine_safe`: inductive trace-safety invariant proving part-off
       and main-chuck unclamp NEVER occur unless sub-spindle speed is phase-synchronized and the
       sub-chuck is clamped.
-/

import ClearNCProofs.SafetyGate
import ClearNCProofs.MillingGeometry
import ClearNCProofs.FiveAxisKinematics
import ClearNCProofs.Transforms

namespace ClearNCProofs.ProcessGeometry

open ClearNCProofs.SafetyGate
open ClearNCProofs.MillingGeometry
open ClearNCProofs.FiveAxisKinematics
open ClearNCProofs.Transforms

-- ============================================================================
-- HELPER ARITHMETIC OVER `Int` AND `Rat`
-- ============================================================================

section Helpers

/-- Exact integer absolute value (avoids `Int.natAbs` cast overhead in proofs). -/
def intAbs (x : Int) : Int :=
  if 0 ≤ x then x else -x

theorem intAbs_nonneg (x : Int) : 0 ≤ intAbs x := by
  unfold intAbs
  split <;> omega

theorem intAbs_sub_eq_max_sub_min (a b : Int) :
    intAbs (a - b) = max a b - min a b := by
  unfold intAbs
  simp only [max, min]
  split <;> split <;> omega

theorem rat_min_eq_left {a b : Rat} (h : a ≤ b) : min a b = a := by
  simp only [min]
  split <;> grind

theorem rat_min_eq_right {a b : Rat} (h : b ≤ a) : min a b = b := by
  simp only [min]
  split <;> grind

theorem rat_max_eq_left {a b : Rat} (h : b ≤ a) : max a b = a := by
  simp only [max]
  split <;> grind

theorem rat_max_eq_right {a b : Rat} (h : a ≤ b) : max a b = b := by
  simp only [max]
  split <;> grind

theorem int_min_eq_left {a b : Int} (h : a ≤ b) : min a b = a := by
  simp only [min]
  split <;> omega

theorem int_min_eq_right {a b : Int} (h : b ≤ a) : min a b = b := by
  simp only [min]
  split <;> omega

theorem int_max_eq_left {a b : Int} (h : b ≤ a) : max a b = a := by
  simp only [max]
  split <;> omega

theorem int_max_eq_right {a b : Int} (h : a ≤ b) : max a b = b := by
  simp only [max]
  split <;> omega

theorem rat_sq_le_sq_iff {a b : Rat} (ha : 0 ≤ a) (hb : 0 ≤ b) :
    a * a ≤ b * b ↔ a ≤ b := by
  constructor
  · intro h
    exact (rat_abs_le_of_sq_le hb h).2
  · intro h
    exact rat_sq_le_of_abs_le (by grind) h

theorem rat_div_mul_cancel_right {a b : Rat} (hb : b ≠ 0) :
    (a * b) / b = a := by
  have hinv : b * b⁻¹ = 1 := Rat.mul_inv_cancel b hb
  rw [Rat.div_def, Rat.mul_assoc, hinv, Rat.mul_one]

theorem rat_mul_div_cancel_left {a b : Rat} (ha : a ≠ 0) :
    (a * b) / a = b := by
  rw [Rat.mul_comm a b]
  exact rat_div_mul_cancel_right ha

theorem rat_div_nonneg {a b : Rat} (ha : 0 ≤ a) (hb : 0 < b) : 0 ≤ a / b := by
  rw [Rat.div_def]
  have hinv : 0 < b⁻¹ := Rat.inv_pos.mpr hb
  exact Rat.mul_nonneg ha (by grind)

theorem rat_div_le_div_of_le {a b c : Rat} (hab : a ≤ b) (hc : 0 < c) :
    a / c ≤ b / c := by
  have hdiff : 0 ≤ (b - a) / c := rat_div_nonneg (by grind) hc
  have hsub : (b - a) / c = b / c - a / c := by
    rw [Rat.div_def, Rat.div_def, Rat.div_def]
    grind
  rw [hsub] at hdiff
  grind

/-- Exact 3D axis-aligned bounding box over `Rat`. -/
structure Box3R where
  xMin : Rat
  xMax : Rat
  yMin : Rat
  yMax : Rat
  zMin : Rat
  zMax : Rat
  deriving DecidableEq, Repr

/-- Exact 3D point containment inside a rational AABB. -/
def Box3R.contains (b : Box3R) (p : Pt3) : Prop :=
  b.xMin ≤ p.x ∧ p.x ≤ b.xMax ∧
  b.yMin ≤ p.y ∧ p.y ≤ b.yMax ∧
  b.zMin ≤ p.z ∧ p.z ≤ b.zMax

/-- Two rational 3D AABBs are strictly disjoint along at least one separating axis. -/
def Box3R.disjoint (a b : Box3R) : Prop :=
  a.xMax < b.xMin ∨ b.xMax < a.xMin ∨
  a.yMax < b.yMin ∨ b.yMax < a.yMin ∨
  a.zMax < b.zMin ∨ b.zMax < a.zMin

/-- Executable boolean separating-axis disjointness test for two rational 3D AABBs. -/
def Box3R.disjointB (a b : Box3R) : Bool :=
  decide (a.xMax < b.xMin) || decide (b.xMax < a.xMin) ||
  decide (a.yMax < b.yMin) || decide (b.yMax < a.yMin) ||
  decide (a.zMax < b.zMin) || decide (b.zMax < a.zMin)

theorem Box3R.disjointB_eq_true_iff (a b : Box3R) :
    a.disjointB b = true ↔ a.disjoint b := by
  simp only [Box3R.disjointB, Box3R.disjoint, Bool.or_eq_true, decide_eq_true_eq, or_assoc]

theorem Box3R.disjoint_no_common_point {a b : Box3R} (h : a.disjoint b) (p : Pt3) :
    a.contains p → ¬ b.contains p := by
  intro ha hb
  unfold Box3R.disjoint at h
  unfold Box3R.contains at ha hb
  rcases h with h | h | h | h | h | h <;> grind

/-- Embed an integer `KeepOutBox` into exact `Rat` coordinates. -/
def keepOutToBox3R (k : KeepOutBox) : Box3R :=
  { xMin := (k.xMin : Rat)
    xMax := (k.xMax : Rat)
    yMin := (k.yMin : Rat)
    yMax := (k.yMax : Rat)
    zMin := (k.zMin : Rat)
    zMax := (k.zMax : Rat) }

theorem keepOutToBox3R_contains_iff (k : KeepOutBox) (x y z : Rat) :
    (keepOutToBox3R k).contains ⟨x, y, z⟩ ↔ k.containsR x y z := by
  simp [keepOutToBox3R, Box3R.contains, KeepOutBox.containsR]

end Helpers

-- ============================================================================
-- SECTION 1: SWEPT-ARC 3D KEEP-OUT BOUNDS & EXACT ARC RADIUS CONSISTENCY
-- ============================================================================

section SweptArcAndRadiusConsistency

/-- Pure-integer O(1) circular arc radius consistency check (zero `sqrt`, zero floats).
    Given exact integer squared start/end radii `rStartSq`, `rEndSq` and tolerance `tol > 0`:
    returns `true` iff `|rStartSq - rEndSq| ≤ tol^2` OR
    `(|rStartSq - rEndSq| - tol^2)^2 ≤ 4 * tol^2 * min(rStartSq, rEndSq)`. -/
def arcRadiusConsistentB (rStartSq rEndSq tol : Int) : Bool :=
  let diff := intAbs (rStartSq - rEndSq)
  let tolSq := tol * tol
  let minSq := min rStartSq rEndSq
  decide (diff ≤ tolSq) || decide ((diff - tolSq) * (diff - tolSq) ≤ 4 * tolSq * minSq)

/-- **Theorem 1.1 (`arcRadiusConsistentB_iff`) — Exact Integer Arc Radius Consistency**:
    For exact integer squared radii `rStartSq = rStart^2`, `rEndSq = rEnd^2` (`rStart, rEnd ≥ 0`
    over `Rat`) and positive tolerance `tol > 0`, the pure-integer check `arcRadiusConsistentB`
    is **EXACTLY EQUIVALENT** to `|rStart - rEnd| ≤ tol` (stated without `sqrt`).

    Eliminates all floating-point rounding ambiguity and catches corrupted or 270-degree
    inverted circular arcs in O(1) integer arithmetic. -/
theorem arcRadiusConsistentB_iff
    (rStartSq rEndSq tol : Int) (rStart rEnd : Rat)
    (htol : 0 < tol)
    (hr1 : 0 ≤ rStart) (hr2 : 0 ≤ rEnd)
    (hsq1 : (rStartSq : Rat) = rStart * rStart)
    (hsq2 : (rEndSq : Rat) = rEnd * rEnd) :
    arcRadiusConsistentB rStartSq rEndSq tol = true ↔
      -(tol : Rat) ≤ rStart - rEnd ∧ rStart - rEnd ≤ (tol : Rat) := by
  have htolR : (0 : Rat) ≤ (tol : Rat) := by
    have : (0 : Int) ≤ tol := by omega
    exact Rat.intCast_le_intCast.mpr this
  let M : Rat := max rStart rEnd
  let m : Rat := min rStart rEnd
  have hm_nonneg : 0 ≤ m := by
    dsimp [m]
    by_cases h : rStart ≤ rEnd
    · rw [rat_min_eq_left h]; exact hr1
    · rw [rat_min_eq_right (by grind)]; exact hr2
  have hM_ge_m : m ≤ M := by
    dsimp [M, m]
    by_cases h : rStart ≤ rEnd
    · rw [rat_max_eq_right h, rat_min_eq_left h]; exact h
    · have hle : rEnd ≤ rStart := by grind
      rw [rat_max_eq_left hle, rat_min_eq_right hle]; exact hle
  have hM_nonneg : 0 ≤ M := by grind
  have hMsq : ((max rStartSq rEndSq : Int) : Rat) = M * M := by
    by_cases h : rStart ≤ rEnd
    · have hsqLe : rStart * rStart ≤ rEnd * rEnd := (rat_sq_le_sq_iff hr1 hr2).mpr h
      have hintLe : rStartSq ≤ rEndSq := by
        exact Rat.intCast_le_intCast.mp (by rw [hsq1, hsq2]; exact hsqLe)
      rw [int_max_eq_right hintLe, hsq2]
      dsimp [M]; rw [rat_max_eq_right h]
    · have hle : rEnd ≤ rStart := by grind
      have hsqLe : rEnd * rEnd ≤ rStart * rStart := (rat_sq_le_sq_iff hr2 hr1).mpr hle
      have hintLe : rEndSq ≤ rStartSq := by
        exact Rat.intCast_le_intCast.mp (by rw [hsq1, hsq2]; exact hsqLe)
      rw [int_max_eq_left hintLe, hsq1]
      dsimp [M]; rw [rat_max_eq_left hle]
  have hmsq : ((min rStartSq rEndSq : Int) : Rat) = m * m := by
    by_cases h : rStart ≤ rEnd
    · have hsqLe : rStart * rStart ≤ rEnd * rEnd := (rat_sq_le_sq_iff hr1 hr2).mpr h
      have hintLe : rStartSq ≤ rEndSq := by
        exact Rat.intCast_le_intCast.mp (by rw [hsq1, hsq2]; exact hsqLe)
      rw [int_min_eq_left hintLe, hsq1]
      dsimp [m]; rw [rat_min_eq_left h]
    · have hle : rEnd ≤ rStart := by grind
      have hsqLe : rEnd * rEnd ≤ rStart * rStart := (rat_sq_le_sq_iff hr2 hr1).mpr hle
      have hintLe : rEndSq ≤ rStartSq := by
        exact Rat.intCast_le_intCast.mp (by rw [hsq1, hsq2]; exact hsqLe)
      rw [int_min_eq_right hintLe, hsq2]
      dsimp [m]; rw [rat_min_eq_right hle]
  have hdiffR : ((intAbs (rStartSq - rEndSq) : Int) : Rat) = M * M - m * m := by
    rw [intAbs_sub_eq_max_sub_min, Rat.intCast_sub, hMsq, hmsq]
  have habs_iff :
      (-(tol : Rat) ≤ rStart - rEnd ∧ rStart - rEnd ≤ (tol : Rat)) ↔ M - m ≤ (tol : Rat) := by
    dsimp [M, m]
    by_cases h : rStart ≤ rEnd
    · rw [rat_max_eq_right h, rat_min_eq_left h]
      constructor <;> intro h1 <;> grind
    · have hle : rEnd ≤ rStart := by grind
      rw [rat_max_eq_left hle, rat_min_eq_right hle]
      constructor <;> intro h1 <;> grind
  rw [habs_iff]
  have hMle_iff : M - m ≤ (tol : Rat) ↔ M * M - m * m - (tol : Rat) * (tol : Rat) ≤ 2 * (tol : Rat) * m := by
    have h1 : M - m ≤ (tol : Rat) ↔ M ≤ m + (tol : Rat) := by constructor <;> intro h <;> grind
    rw [h1]
    have h2 : M ≤ m + (tol : Rat) ↔ M * M ≤ (m + (tol : Rat)) * (m + (tol : Rat)) :=
      (rat_sq_le_sq_iff hM_nonneg (by grind)).symm
    rw [h2]
    have hexp : (m + (tol : Rat)) * (m + (tol : Rat)) =
        m * m + 2 * (tol : Rat) * m + (tol : Rat) * (tol : Rat) := by grind
    rw [hexp]
    constructor <;> intro h <;> grind
  rw [hMle_iff]
  unfold arcRadiusConsistentB
  simp only [Bool.or_eq_true, decide_eq_true_eq]
  have hcond1_iff :
      intAbs (rStartSq - rEndSq) ≤ tol * tol ↔ M * M - m * m ≤ (tol : Rat) * (tol : Rat) := by
    constructor
    · intro h
      have hr : ((intAbs (rStartSq - rEndSq) : Int) : Rat) ≤ ((tol * tol : Int) : Rat) :=
        Rat.intCast_le_intCast.mpr h
      rw [hdiffR, Rat.intCast_mul] at hr
      exact hr
    · intro h
      apply Rat.intCast_le_intCast.mp
      rw [hdiffR, Rat.intCast_mul]
      exact h
  have hcond2_iff :
      (intAbs (rStartSq - rEndSq) - tol * tol) * (intAbs (rStartSq - rEndSq) - tol * tol) ≤
        4 * (tol * tol) * min rStartSq rEndSq ↔
      (M * M - m * m - (tol : Rat) * (tol : Rat)) * (M * M - m * m - (tol : Rat) * (tol : Rat)) ≤
        (2 * (tol : Rat) * m) * (2 * (tol : Rat) * m) := by
    have hrhs_eq :
        ((4 * (tol * tol) * min rStartSq rEndSq : Int) : Rat) =
          (2 * (tol : Rat) * m) * (2 * (tol : Rat) * m) := by
      rw [Rat.intCast_mul, Rat.intCast_mul, Rat.intCast_mul, hmsq]
      have h4 : ((4 : Int) : Rat) = 4 := rfl
      rw [h4]
      grind
    have hlhs_eq :
        (((intAbs (rStartSq - rEndSq) - tol * tol) * (intAbs (rStartSq - rEndSq) - tol * tol) : Int) : Rat) =
          (M * M - m * m - (tol : Rat) * (tol : Rat)) * (M * M - m * m - (tol : Rat) * (tol : Rat)) := by
      rw [Rat.intCast_mul, Rat.intCast_sub, Rat.intCast_mul, hdiffR]
    constructor
    · intro h
      have hr := Rat.intCast_le_intCast.mpr h
      rw [hlhs_eq, hrhs_eq] at hr
      exact hr
    · intro h
      apply Rat.intCast_le_intCast.mp
      rw [hlhs_eq, hrhs_eq]
      exact h
  rw [hcond1_iff, hcond2_iff]
  have h2tm_nonneg : 0 ≤ 2 * (tol : Rat) * m := by
    have htm := Rat.mul_nonneg htolR hm_nonneg
    grind
  constructor
  · intro h
    rcases h with hle | hsq
    · grind
    · exact (rat_abs_le_of_sq_le h2tm_nonneg hsq).2
  · intro h
    by_cases hle : M * M - m * m ≤ (tol : Rat) * (tol : Rat)
    · exact Or.inl hle
    · right
      have hpos : 0 ≤ M * M - m * m - (tol : Rat) * (tol : Rat) := by grind
      exact (rat_sq_le_sq_iff hpos h2tm_nonneg).mpr h

/-- Conservative 3D swept axis-aligned bounding box of a circular/helical arc centered at
    `(cx, cy)` with radius `R ≥ 0` spanning Z between `z0` and `z1`. -/
def sweptArcBox (cx cy R z0 z1 : Rat) : Box3R :=
  { xMin := cx - R
    xMax := cx + R
    yMin := cy - R
    yMax := cy + R
    zMin := min z0 z1
    zMax := max z0 z1 }

/-- **Theorem 1.2 (`sweptArcBox_disjoint_implies_arc_clears_keepOut`)**:
    For any circular or helical arc centered at `(cx, cy)` with radius `R ≥ 0` spanning Z in
    `[min z0 z1, max z0 z1]`, if the swept bounding box `[cx - R, cx + R] × [cy - R, cy + R]
    × [min z0 z1, max z0 z1]` is disjoint from a `KeepOutBox`, then **EVERY** 3D point
    `(x, y, z)` on that arc (`(x - cx)^2 + (y - cy)^2 = R^2` and `min z0 z1 ≤ z ≤ max z0 z1`)
    strictly clears the keep-out box. -/
theorem sweptArcBox_disjoint_implies_arc_clears_keepOut
    (cx cy R z0 z1 : Rat) (hR : 0 ≤ R)
    (box : KeepOutBox)
    (hdisj : (sweptArcBox cx cy R z0 z1).disjoint (keepOutToBox3R box))
    (x y z : Rat)
    (honArc : (x - cx) * (x - cx) + (y - cy) * (y - cy) = R * R)
    (hzLo : min z0 z1 ≤ z) (hzHi : z ≤ max z0 z1) :
    ¬ box.containsR x y z := by
  have hxSq : (x - cx) * (x - cx) ≤ R * R := by
    have hy := rat_sq_nonneg (y - cy)
    grind
  have hySq : (y - cy) * (y - cy) ≤ R * R := by
    have hx := rat_sq_nonneg (x - cx)
    grind
  have hxB := rat_abs_le_of_sq_le hR hxSq
  have hyB := rat_abs_le_of_sq_le hR hySq
  have hinSwept : (sweptArcBox cx cy R z0 z1).contains ⟨x, y, z⟩ := by
    unfold sweptArcBox Box3R.contains
    exact ⟨by grind, by grind, by grind, by grind, hzLo, hzHi⟩
  intro hcont
  have hinBox : (keepOutToBox3R box).contains ⟨x, y, z⟩ :=
    (keepOutToBox3R_contains_iff box x y z).mpr hcont
  exact Box3R.disjoint_no_common_point hdisj ⟨x, y, z⟩ hinSwept hinBox

/-- Executable boolean corollary for `sweptArcBox_disjoint_implies_arc_clears_keepOut`. -/
theorem sweptArcBox_disjointB_implies_arc_clears_keepOut
    (cx cy R z0 z1 : Rat) (hR : 0 ≤ R)
    (box : KeepOutBox)
    (hdisj : (sweptArcBox cx cy R z0 z1).disjointB (keepOutToBox3R box) = true)
    (x y z : Rat)
    (honArc : (x - cx) * (x - cx) + (y - cy) * (y - cy) = R * R)
    (hzLo : min z0 z1 ≤ z) (hzHi : z ≤ max z0 z1) :
    ¬ box.containsR x y z :=
  sweptArcBox_disjoint_implies_arc_clears_keepOut cx cy R z0 z1 hR box
    ((Box3R.disjointB_eq_true_iff _ _).mp hdisj) x y z honArc hzLo hzHi

/-- Concrete witness: valid 90° arc (`R = 10 mm = 10000 µm`, 49 µm endpoint drift < 50 µm tol)
    passes `arcRadiusConsistentB`, whereas 51 µm drift and a corrupted/inverted arc center
    (`I = +10000` instead of `-10000`) are both rejected by the kernel. -/
theorem witness_arcRadiusConsistent_pass_and_reject :
    arcRadiusConsistentB (10000 * 10000) (10049 * 10049) 50 = true ∧
    arcRadiusConsistentB (10000 * 10000) (10051 * 10051) 50 = false ∧
    arcRadiusConsistentB (10000 * 10000) (20000 * 20000 + 10000 * 10000) 50 = false := by
  decide

/-- Concrete witness: a helical arc centered at `(0, 0)` of radius `R = 10000 µm` descending
    from `Z = -2000` to `Z = -8000` has swept box `[-10000, 10000]^2 × [-8000, -2000]`,
    disjoint in Z (and X) from a clamp box `[15000, 40000] × [-10000, 10000] × [0, 25000]`,
    so EVERY point on the arc strictly clears the clamp. -/
theorem witness_sweptArc_clears_clamp (x y z : Rat)
    (honArc : (x - 0) * (x - 0) + (y - 0) * (y - 0) = 10000 * 10000)
    (hzLo : min (-2000 : Rat) (-8000) ≤ z) (hzHi : z ≤ max (-2000 : Rat) (-8000)) :
    ¬ ({ name := "vise_clamp", xMin := 15000, xMax := 40000,
         yMin := -10000, yMax := 10000, zMin := 0, zMax := 25000 } : KeepOutBox).containsR x y z :=
  sweptArcBox_disjoint_implies_arc_clears_keepOut 0 0 10000 (-2000) (-8000) (by grind) _
    (by left; unfold sweptArcBox keepOutToBox3R; grind) x y z honArc hzLo hzHi

end SweptArcAndRadiusConsistency

-- ============================================================================
-- SECTION 2: STEPPED 3D TOOL-ASSEMBLY (FLUTES -> SHANK -> HOLDER) CLEARANCE
-- ============================================================================

section SteppedToolAssembly

/-- A single cylindrical tier of a stepped CNC tool assembly (cutting flutes, shank,
    collet nut, or tool holder), anchored relative to tool tip `(tx, ty, tz)`. -/
structure ToolTier where
  name      : String
  zLoOffset : Rat
  zHiOffset : Rat
  rad       : Rat
  deriving DecidableEq, Repr

/-- Exact 3D cylindrical volume membership for a single `ToolTier` anchored at `(tx, ty, tz)`. -/
def ToolTier.containsPoint (tier : ToolTier) (tx ty tz x y z : Rat) : Prop :=
  tz + tier.zLoOffset ≤ z ∧ z ≤ tz + tier.zHiOffset ∧
  (x - tx) * (x - tx) + (y - ty) * (y - ty) ≤ tier.rad * tier.rad

/-- Exact clamping of a coordinate `c` onto the closed interval `[lo, hi]`. -/
def clampRat (c lo hi : Rat) : Rat :=
  if c < lo then lo else if hi < c then hi else c

/-- Signed 1D offset from `c` to the closest point in `[lo, hi]`. -/
def dist1DToInterval (c lo hi : Rat) : Rat :=
  c - clampRat c lo hi

/-- Fundamental 1D projection bound: for any `x ∈ [lo, hi]`, the squared distance from `c`
    to the clamped projection is at most `(x - c)^2`. -/
theorem dist1DToInterval_sq_le (c lo hi x : Rat) (hlo : lo ≤ x) (hhi : x ≤ hi) :
    dist1DToInterval c lo hi * dist1DToInterval c lo hi ≤ (x - c) * (x - c) := by
  unfold dist1DToInterval clampRat
  by_cases h1 : c < lo
  · simp only [h1, ↓reduceIte]
    have ha : 0 ≤ lo - c := by grind
    have hb : 0 ≤ x - c := by grind
    have hle : lo - c ≤ x - c := by grind
    have hsq := (rat_sq_le_sq_iff ha hb).mpr hle
    have hid : (c - lo) * (c - lo) = (lo - c) * (lo - c) := by grind
    rw [hid]
    exact hsq
  · simp only [h1, ↓reduceIte]
    by_cases h2 : hi < c
    · simp only [h2, ↓reduceIte]
      have ha : 0 ≤ c - hi := by grind
      have hb : 0 ≤ c - x := by grind
      have hle : c - hi ≤ c - x := by grind
      have hsq := (rat_sq_le_sq_iff ha hb).mpr hle
      have hid : (c - x) * (c - x) = (x - c) * (x - c) := by grind
      rw [hid] at hsq
      exact hsq
    · simp only [h2, ↓reduceIte]
      have h0 : (c - c) * (c - c) = 0 := by grind
      rw [h0]
      exact rat_sq_nonneg (x - c)

/-- Exact minimum squared horizontal (XY) Euclidean distance from `(tx, ty)` to `box`. -/
def closestXYDistSq (tx ty : Rat) (box : KeepOutBox) : Rat :=
  let dx := dist1DToInterval tx (box.xMin : Rat) (box.xMax : Rat)
  let dy := dist1DToInterval ty (box.yMin : Rat) (box.yMax : Rat)
  dx * dx + dy * dy

theorem closestXYDistSq_le_point (tx ty x y z : Rat) (box : KeepOutBox)
    (hcont : box.containsR x y z) :
    closestXYDistSq tx ty box ≤ (x - tx) * (x - tx) + (y - ty) * (y - ty) := by
  unfold closestXYDistSq
  unfold KeepOutBox.containsR at hcont
  have hx := dist1DToInterval_sq_le tx (box.xMin : Rat) (box.xMax : Rat) x hcont.1 hcont.2.1
  have hy := dist1DToInterval_sq_le ty (box.yMin : Rat) (box.yMax : Rat) y hcont.2.2.1 hcont.2.2.2.1
  grind

/-- Exact clearance predicate for one cylindrical tool tier against a `KeepOutBox`:
    either vertically disjoint in Z OR horizontal distance strictly exceeds `tier.rad`. -/
def ToolTier.clearsKeepOut (tier : ToolTier) (tx ty tz : Rat) (box : KeepOutBox) : Prop :=
  (box.zMax : Rat) < tz + tier.zLoOffset ∨
  tz + tier.zHiOffset < (box.zMin : Rat) ∨
  tier.rad * tier.rad < closestXYDistSq tx ty box

/-- Executable boolean clearance check for one cylindrical tool tier against a `KeepOutBox`. -/
def ToolTier.clearsKeepOutB (tier : ToolTier) (tx ty tz : Rat) (box : KeepOutBox) : Bool :=
  decide ((box.zMax : Rat) < tz + tier.zLoOffset) ||
  decide (tz + tier.zHiOffset < (box.zMin : Rat)) ||
  decide (tier.rad * tier.rad < closestXYDistSq tx ty box)

theorem ToolTier.clearsKeepOutB_eq_true_iff (tier : ToolTier) (tx ty tz : Rat) (box : KeepOutBox) :
    tier.clearsKeepOutB tx ty tz box = true ↔ tier.clearsKeepOut tx ty tz box := by
  simp only [ToolTier.clearsKeepOutB, ToolTier.clearsKeepOut, Bool.or_eq_true,
             decide_eq_true_eq, or_assoc]

/-- A stepped 3D tool assembly is an ordered list of cylindrical tiers (flutes, shank, holder). -/
abbrev ToolAssembly := List ToolTier

/-- Exact 3D point containment inside ANY tier of the stepped tool assembly. -/
def ToolAssembly.containsPoint (asm : ToolAssembly) (tx ty tz x y z : Rat) : Prop :=
  ∃ tier ∈ asm, tier.containsPoint tx ty tz x y z

/-- Executable clearance check across every tier (flutes, shank, collet/holder) of `asm`. -/
def ToolAssembly.clearsKeepOutB (asm : ToolAssembly) (tx ty tz : Rat) (box : KeepOutBox) : Bool :=
  asm.all (fun tier => tier.clearsKeepOutB tx ty tz box)

/-- **Theorem 2.1 (`toolAssembly_clears_keepOut_sound`)**:
    If every tier of a stepped tool assembly (flutes, shank, collet/holder) clears a
    `KeepOutBox` (either vertically disjoint in Z OR horizontal distance from `(tx, ty)`
    to the box exceeds `tier.rad`), then **NO** 3D point anywhere on the flutes, shank,
    or holder intersects the keep-out box at full pocket depth. -/
theorem toolAssembly_clears_keepOut_sound
    (asm : ToolAssembly) (tx ty tz : Rat) (box : KeepOutBox)
    (hclear : asm.clearsKeepOutB tx ty tz box = true) :
    ∀ x y z : Rat, asm.containsPoint tx ty tz x y z → ¬ box.containsR x y z := by
  intro x y z htool hbox
  rcases htool with ⟨tier, hmem, htierPt⟩
  have htierB : tier.clearsKeepOutB tx ty tz box = true := by
    unfold ToolAssembly.clearsKeepOutB at hclear
    exact List.all_eq_true.mp hclear tier hmem
  have htierClear := (ToolTier.clearsKeepOutB_eq_true_iff tier tx ty tz box).mp htierB
  unfold ToolTier.containsPoint at htierPt
  unfold KeepOutBox.containsR at hbox
  rcases htierClear with hZabove | hZbelow | hXYclear
  · grind
  · grind
  · have hdist := closestXYDistSq_le_point tx ty x y z box hbox
    grind

-- Concrete Stepped Tool-Assembly Witness (microns: 1000 = 1 mm):
-- Ø10 mm endmill (25 mm flutes, 15 mm shank) in a Ø32 mm ER20 collet holder (starting at +40 mm),
-- cutting a 20 mm deep pocket (tz = -20000 µm) 12 mm horizontally from a 25 mm tall strap clamp.

def witnessFlutes : ToolTier :=
  { name := "flutes_D10", zLoOffset := 0, zHiOffset := 25000, rad := 5000 }

def witnessShank : ToolTier :=
  { name := "shank_D10", zLoOffset := 25000, zHiOffset := 40000, rad := 5000 }

def witnessHolderD32 : ToolTier :=
  { name := "holder_ER20_D32", zLoOffset := 40000, zHiOffset := 90000, rad := 16000 }

def witnessToolAssembly : ToolAssembly :=
  [witnessFlutes, witnessShank, witnessHolderD32]

def witnessStrapClamp : KeepOutBox :=
  { name := "strap_clamp_right"
    xMin := 12000, xMax := 40000
    yMin := -15000, yMax := 15000
    zMin := 0, zMax := 25000 }

/-- **Concrete Witness 2.2**: At full 20 mm pocket depth (`tx = 0, ty = 0, tz = -20000`),
    the Ø10 mm flutes and shank BOTH clear the strap clamp (`12 mm > 5 mm`), yet the wider
    Ø32 mm holder (`rad = 16 mm`) clips the clamp at `(13000, 0, 22000)`!
    Raising the tool to `tz = -14000` (holder base at `Z = +26 mm > 25 mm`) OR shifting
    laterally to `tx = -5000` (`17 mm > 16 mm`) makes the entire assembly strictly collision-free. -/
theorem witness_holder_clips_while_flutes_clear :
    witnessFlutes.clearsKeepOutB 0 0 (-20000) witnessStrapClamp = true ∧
    witnessShank.clearsKeepOutB 0 0 (-20000) witnessStrapClamp = true ∧
    witnessHolderD32.clearsKeepOutB 0 0 (-20000) witnessStrapClamp = false ∧
    witnessToolAssembly.clearsKeepOutB 0 0 (-20000) witnessStrapClamp = false ∧
    witnessToolAssembly.clearsKeepOutB 0 0 (-14000) witnessStrapClamp = true ∧
    witnessToolAssembly.clearsKeepOutB (-5000) 0 (-20000) witnessStrapClamp = true := by
  have hxy0 : closestXYDistSq 0 0 witnessStrapClamp = 12000 * 12000 := by
    unfold closestXYDistSq dist1DToInterval clampRat witnessStrapClamp
    have h1 : (0 : Rat) < ((12000 : Int) : Rat) := by grind
    have h2 : ¬ ((0 : Rat) < ((-15000 : Int) : Rat)) := by grind
    have h3 : ¬ (((15000 : Int) : Rat) < (0 : Rat)) := by grind
    simp only [h1, h2, h3, ↓reduceIte]
    grind
  have hxyShift : closestXYDistSq (-5000) 0 witnessStrapClamp = 17000 * 17000 := by
    unfold closestXYDistSq dist1DToInterval clampRat witnessStrapClamp
    have h1 : (-5000 : Rat) < ((12000 : Int) : Rat) := by grind
    have h2 : ¬ ((0 : Rat) < ((-15000 : Int) : Rat)) := by grind
    have h3 : ¬ (((15000 : Int) : Rat) < (0 : Rat)) := by grind
    simp only [h1, h2, h3, ↓reduceIte]
    grind
  have hFlutes : witnessFlutes.clearsKeepOutB 0 0 (-20000) witnessStrapClamp = true := by
    rw [ToolTier.clearsKeepOutB_eq_true_iff]
    unfold ToolTier.clearsKeepOut
    right; right; rw [hxy0]; unfold witnessFlutes; grind
  have hShank : witnessShank.clearsKeepOutB 0 0 (-20000) witnessStrapClamp = true := by
    rw [ToolTier.clearsKeepOutB_eq_true_iff]
    unfold ToolTier.clearsKeepOut
    right; right; rw [hxy0]; unfold witnessShank; grind
  have hHolderFalse : witnessHolderD32.clearsKeepOutB 0 0 (-20000) witnessStrapClamp = false := by
    cases h : witnessHolderD32.clearsKeepOutB 0 0 (-20000) witnessStrapClamp with
    | false => rfl
    | true =>
      exfalso
      have hc := (ToolTier.clearsKeepOutB_eq_true_iff _ _ _ _ _).mp h
      unfold ToolTier.clearsKeepOut at hc
      rw [hxy0] at hc
      unfold witnessHolderD32 witnessStrapClamp at hc
      rcases hc with h1 | h2 | h3 <;> grind
  have hAsmFalse : witnessToolAssembly.clearsKeepOutB 0 0 (-20000) witnessStrapClamp = false := by
    simp [ToolAssembly.clearsKeepOutB, witnessToolAssembly, hFlutes, hShank, hHolderFalse]
  have hRaised : witnessToolAssembly.clearsKeepOutB 0 0 (-14000) witnessStrapClamp = true := by
    have h1 : witnessFlutes.clearsKeepOutB 0 0 (-14000) witnessStrapClamp = true := by
      rw [ToolTier.clearsKeepOutB_eq_true_iff]
      unfold ToolTier.clearsKeepOut
      right; right; rw [hxy0]; unfold witnessFlutes; grind
    have h2 : witnessShank.clearsKeepOutB 0 0 (-14000) witnessStrapClamp = true := by
      rw [ToolTier.clearsKeepOutB_eq_true_iff]
      unfold ToolTier.clearsKeepOut
      right; right; rw [hxy0]; unfold witnessShank; grind
    have h3 : witnessHolderD32.clearsKeepOutB 0 0 (-14000) witnessStrapClamp = true := by
      rw [ToolTier.clearsKeepOutB_eq_true_iff]
      unfold ToolTier.clearsKeepOut witnessHolderD32 witnessStrapClamp
      left; grind
    simp [ToolAssembly.clearsKeepOutB, witnessToolAssembly, h1, h2, h3]
  have hShifted : witnessToolAssembly.clearsKeepOutB (-5000) 0 (-20000) witnessStrapClamp = true := by
    have h1 : witnessFlutes.clearsKeepOutB (-5000) 0 (-20000) witnessStrapClamp = true := by
      rw [ToolTier.clearsKeepOutB_eq_true_iff]
      unfold ToolTier.clearsKeepOut
      right; right; rw [hxyShift]; unfold witnessFlutes; grind
    have h2 : witnessShank.clearsKeepOutB (-5000) 0 (-20000) witnessStrapClamp = true := by
      rw [ToolTier.clearsKeepOutB_eq_true_iff]
      unfold ToolTier.clearsKeepOut
      right; right; rw [hxyShift]; unfold witnessShank; grind
    have h3 : witnessHolderD32.clearsKeepOutB (-5000) 0 (-20000) witnessStrapClamp = true := by
      rw [ToolTier.clearsKeepOutB_eq_true_iff]
      unfold ToolTier.clearsKeepOut
      right; right; rw [hxyShift]; unfold witnessHolderD32; grind
    simp [ToolAssembly.clearsKeepOutB, witnessToolAssembly, h1, h2, h3]
  exact ⟨hFlutes, hShank, hHolderFalse, hAsmFalse, hRaised, hShifted⟩

/-- Explicit 3D collision point `(13000, 0, 22000)` lying simultaneously inside the Ø32 mm
    holder AND inside the strap clamp at full pocket depth `tz = -20000`. -/
theorem witness_holder_collision_point :
    witnessToolAssembly.containsPoint 0 0 (-20000) 13000 0 22000 ∧
    witnessStrapClamp.containsR 13000 0 22000 := by
  constructor
  · refine ⟨witnessHolderD32, by simp [witnessToolAssembly], ?_⟩
    unfold ToolTier.containsPoint witnessHolderD32
    grind
  · unfold KeepOutBox.containsR witnessStrapClamp
    grind

/-- Once raised to `tz = -14000`, every point on flutes, shank, and Ø32 mm holder strictly
    clears the strap clamp (direct instantiation of `toolAssembly_clears_keepOut_sound`). -/
theorem witness_raised_assembly_clears_clamp :
    ∀ x y z : Rat,
      witnessToolAssembly.containsPoint 0 0 (-14000) x y z →
      ¬ witnessStrapClamp.containsR x y z :=
  toolAssembly_clears_keepOut_sound witnessToolAssembly 0 0 (-14000) witnessStrapClamp
    witness_holder_clips_while_flutes_clear.2.2.2.2.1

end SteppedToolAssembly

-- ============================================================================
-- SECTION 3: SYNCHRONIZED RIGID TAPPING & BLIND-HOLE DEPTH PROOFS
-- ============================================================================

section RigidTappingAndBlindHole

/-- **Theorem 3.1 (`rigid_tap_pitch_sync_zero_lead_error`)**:
    In synchronized rigid tapping (`G84`), commanding `feed = rpm * pitch` (with `rpm > 0`)
    yields exact per-revolution advance `feed / rpm = pitch` AND identically zero cumulative
    axial thread pitch error `feed * (N / rpm) - N * pitch = 0` across ANY number `N` of
    spindle revolutions. -/
theorem rigid_tap_pitch_sync_zero_lead_error
    (feed rpm pitch N : Rat)
    (hrpm : 0 < rpm)
    (hsync : feed = rpm * pitch) :
    feed / rpm = pitch ∧ feed * (N / rpm) - N * pitch = 0 := by
  have hrpm_ne : rpm ≠ 0 := by grind
  have hperRev : feed / rpm = pitch := by
    rw [hsync]
    exact rat_mul_div_cancel_left hrpm_ne
  refine ⟨hperRev, ?_⟩
  have hmul : feed * (N / rpm) = N * (feed / rpm) := by
    rw [Rat.div_def, Rat.div_def]
    grind
  rw [hmul, hperRev]
  grind

/-- **Theorem 3.2 (`rigid_tap_pitch_error_bound`)**:
    When feedrate deviates from exact synchronization by `|feed - rpm * pitch| ≤ eps`
    (`rpm > 0`, `eps ≥ 0`), per-revolution lead error is bounded by `eps / rpm`, and
    cumulative axial error across `N ≥ 0` revolutions is bounded by `N * eps / rpm`. -/
theorem rigid_tap_pitch_error_bound
    (feed rpm pitch eps N : Rat)
    (hrpm : 0 < rpm) (hN : 0 ≤ N)
    (hlo : -eps ≤ feed - rpm * pitch) (hhi : feed - rpm * pitch ≤ eps) :
    (-(eps / rpm) ≤ feed / rpm - pitch ∧ feed / rpm - pitch ≤ eps / rpm) ∧
    (-(N * eps / rpm) ≤ feed * (N / rpm) - N * pitch ∧
      feed * (N / rpm) - N * pitch ≤ N * eps / rpm) := by
  have hrpm_ne : rpm ≠ 0 := by grind
  have hper_eq : feed / rpm - pitch = (feed - rpm * pitch) / rpm := by
    have h1 : (rpm * pitch) / rpm = pitch := rat_mul_div_cancel_left hrpm_ne
    rw [Rat.div_def, Rat.div_def, ← h1, Rat.div_def]
    grind
  have hperLo : -(eps / rpm) ≤ feed / rpm - pitch := by
    rw [hper_eq]
    have h := rat_div_le_div_of_le hlo hrpm
    have hneg : (-eps) / rpm = -(eps / rpm) := by
      rw [Rat.div_def, Rat.div_def]; grind
    rw [hneg] at h
    exact h
  have hperHi : feed / rpm - pitch ≤ eps / rpm := by
    rw [hper_eq]
    exact rat_div_le_div_of_le hhi hrpm
  have hcum_eq : feed * (N / rpm) - N * pitch = N * (feed / rpm - pitch) := by
    rw [Rat.div_def, Rat.div_def]
    grind
  have hbound_eq : N * (eps / rpm) = N * eps / rpm := by
    rw [Rat.div_def, Rat.div_def]
    grind
  have hcumLo : -(N * eps / rpm) ≤ feed * (N / rpm) - N * pitch := by
    rw [hcum_eq, ← hbound_eq]
    have hdiff := Rat.mul_nonneg hN (show 0 ≤ (feed / rpm - pitch) - (-(eps / rpm)) by grind)
    grind
  have hcumHi : feed * (N / rpm) - N * pitch ≤ N * eps / rpm := by
    rw [hcum_eq, ← hbound_eq]
    have hdiff := Rat.mul_nonneg hN (show 0 ≤ (eps / rpm) - (feed / rpm - pitch) by grind)
    grind
  exact ⟨⟨hperLo, hperHi⟩, ⟨hcumLo, hcumHi⟩⟩

/-- Available drilled blind-hole diameter at axial depth `d ≥ 0` from the workpiece surface:
    - Full cylindrical diameter `D` throughout `0 ≤ d ≤ dFull`.
    - Linearly tapering drill point cone `D * (dFull + hCone - d) / hCone` for `dFull < d ≤ dFull + hCone`.
    - Zero below the drill tip (`d > dFull + hCone`). -/
def holeDiaAtDepth (D dFull hCone d : Rat) : Rat :=
  if d ≤ dFull then D
  else if d ≤ dFull + hCone then D * (dFull + hCone - d) / hCone
  else 0

/-- Inside the drill point cone (`dFull < d ≤ dFull + hCone`), the available hole diameter
    is strictly smaller than the nominal drill diameter `D` (tapered uncut stock!). -/
theorem drill_cone_strictly_tapers
    (D dFull hCone d : Rat)
    (hD : 0 < D) (hConePos : 0 < hCone)
    (hgt : dFull < d) (hle : d ≤ dFull + hCone) :
    holeDiaAtDepth D dFull hCone d < D := by
  unfold holeDiaAtDepth
  have hnotle : ¬ (d ≤ dFull) := by grind
  simp only [hnotle, ↓reduceIte, hle]
  have hCone_ne : hCone ≠ 0 := by grind
  have hsub : D - D * (dFull + hCone - d) / hCone = D * (d - dFull) / hCone := by
    have h1 : D = D * hCone / hCone := (rat_div_mul_cancel_right hCone_ne).symm
    conv => lhs; lhs; rw [h1]
    rw [Rat.div_def, Rat.div_def, Rat.div_def]
    grind
  have hposNum : 0 < D * (d - dFull) := Rat.mul_pos hD (by grind)
  have hposInv : 0 < hCone⁻¹ := Rat.inv_pos.mpr hConePos
  have hpos : 0 < D * (d - dFull) / hCone := by
    rw [Rat.div_def]
    exact Rat.mul_pos hposNum hposInv
  grind

/-- **Theorem 3.3 (`blind_tap_clears_drill_cone`)**:
    Given drill diameter `D > 0`, point cone height `hCone > 0`, drilled full-diameter depth
    `dFull`, and tap lead chamfer `hChamfer > 0`, requiring `tapDepth + hChamfer ≤ dFull`
    guarantees:
    1. Full-thread `tapDepth < dFull` (stops strictly above the drill cone transition),
    2. Tap tip `tapDepth + hChamfer < dFull + hCone` (clears drill point bottom by `≥ hCone`),
    3. Every depth `d ∈ [0, tapDepth + hChamfer]` along the tap stroke sees the full drilled
       cylindrical diameter `D` (never bottoms into tapered stock). -/
theorem blind_tap_clears_drill_cone
    (D hCone dFull tapDepth hChamfer : Rat)
    (hD : 0 < D) (hConePos : 0 < hCone) (hChamferPos : 0 < hChamfer)
    (hsafe : tapDepth + hChamfer ≤ dFull) :
    tapDepth < dFull ∧
    tapDepth + hChamfer < dFull + hCone ∧
    (∀ d : Rat, 0 ≤ d → d ≤ tapDepth + hChamfer →
      holeDiaAtDepth D dFull hCone d = D ∧ 0 < holeDiaAtDepth D dFull hCone d) := by
  refine ⟨by grind, by grind, ?_⟩
  intro d _ hdLe
  unfold holeDiaAtDepth
  have hleFull : d ≤ dFull := by grind
  simp [hleFull, hD]

/-- Concrete witness: M10×1.5 rigid tap (`rpm = 600`, `pitch = 3/2 mm`, `feed = 900 mm/min`)
    has zero lead error across 10 revolutions, and a 3P plug tap (`hChamfer = 9/2 mm`) tapping
    `15 mm` into a `20 mm` full-depth Ø8.5 mm hole clears the drill cone completely. -/
theorem witness_m10_blind_rigid_tap :
    (900 : Rat) / 600 = (3 / 2 : Rat) ∧
    (15 : Rat) + (9 / 2 : Rat) ≤ 20 ∧
    holeDiaAtDepth (17 / 2) 20 (51 / 20) (15 + 9 / 2) = (17 / 2 : Rat) := by
  have h1 : (900 : Rat) / 600 = (3 / 2 : Rat) :=
    (rigid_tap_pitch_sync_zero_lead_error 900 600 (3 / 2) 10 (by grind) (by grind)).1
  have h2 : (15 : Rat) + (9 / 2 : Rat) ≤ 20 := by grind
  have h3 : holeDiaAtDepth (17 / 2) 20 (51 / 20) (15 + 9 / 2) = (17 / 2 : Rat) := by
    unfold holeDiaAtDepth
    simp [h2]
  exact ⟨h1, h2, h3⟩

end RigidTappingAndBlindHole

-- ============================================================================
-- SECTION 4: CUTTER COMPENSATION (`G41`/`G42`) & CONCAVE-ARC NON-GOUGE
-- ============================================================================

section CutterCompAndTightSlot

/-- **Theorem 4.1 (`concave_arc_gt_tool_radius_no_overcut`)**:
    For an internal concave circular arc of radius `R_arc` centered at `(cx, cy)` and cutter
    with effective compensated radius `R_eff = R_tool + wear ≥ 0`:
    whenever `R_tool + wear < R_arc`:
    1. The compensated tool-center path radius `R_arc - (R_tool + wear)` is **strictly positive**
       (preventing CNC controller overcut alarm / zero-radius singularity / inverted arc), AND
    2. **Geometric Non-Gouge**: for EVERY tool center `(tx, ty)` on the compensated path
       `(tx - cx)^2 + (ty - cy)^2 = (R_arc - (R_tool + wear))^2` and EVERY point `(px, py)`
       inside the cutter disk `(px - tx)^2 + (py - ty)^2 ≤ (R_tool + wear)^2`, the cutter
       remains strictly within the concave arc wall: `(px - cx)^2 + (py - cy)^2 ≤ R_arc^2`. -/
theorem concave_arc_gt_tool_radius_no_overcut
    (R_arc R_tool wear : Rat)
    (heff : 0 ≤ R_tool + wear)
    (hgt : R_tool + wear < R_arc) :
    0 < R_arc - (R_tool + wear) ∧
    ∀ cx cy tx ty px py : Rat,
      (tx - cx) * (tx - cx) + (ty - cy) * (ty - cy) =
        (R_arc - (R_tool + wear)) * (R_arc - (R_tool + wear)) →
      (px - tx) * (px - tx) + (py - ty) * (py - ty) ≤
        (R_tool + wear) * (R_tool + wear) →
      (px - cx) * (px - cx) + (py - cy) * (py - cy) ≤ R_arc * R_arc := by
  have hpos : 0 < R_arc - (R_tool + wear) := by grind
  refine ⟨hpos, ?_⟩
  intro cx cy tx ty px py hpath hdisk
  have hpathLe : (tx - cx) * (tx - cx) + (ty - cy) * (ty - cy) ≤
      (R_arc - (R_tool + wear)) * (R_arc - (R_tool + wear)) := by grind
  have hdot := dot_le_mul_of_sq_le (by grind) heff hpathLe hdisk
  have hexp :
      (px - cx) * (px - cx) + (py - cy) * (py - cy) =
        ((tx - cx) * (tx - cx) + (ty - cy) * (ty - cy)) +
        2 * ((tx - cx) * (px - tx) + (ty - cy) * (py - ty)) +
        ((px - tx) * (px - tx) + (py - ty) * (py - ty)) := by
    grind
  have hrhs :
      R_arc * R_arc =
        (R_arc - (R_tool + wear)) * (R_arc - (R_tool + wear)) +
        2 * ((R_arc - (R_tool + wear)) * (R_tool + wear)) +
        (R_tool + wear) * (R_tool + wear) := by
    grind
  grind

/-- Converse singularity check: if `R_arc ≤ R_tool + wear`, the compensated path radius
    collapses to zero or inverts (`R_arc - (R_tool + wear) ≤ 0`), triggering an overcut alarm. -/
theorem concave_arc_le_tool_radius_singularity
    (R_arc R_tool wear : Rat) (hle : R_arc ≤ R_tool + wear) :
    R_arc - (R_tool + wear) ≤ 0 := by
  grind

/-- **Theorem 4.2 (`linear_lead_in_clears_opposite_wall`) — Issue #32 Tight-Slot Lead-In**:
    On a tight slot of width `W` centered at `yCenter` (finished walls at `yCenter ± W/2`)
    with wall finishing allowance `aw` and tool radius `R_tool`, a linear cutter-comp lead-in
    starting at the slot centerline `yCenter` of length `L_lead ≥ 0` in either wall direction
    (`dir ∈ {+1, -1}`) clears **BOTH** slot walls by at least `R_tool + aw` along the entire
    continuous segment `t ∈ [0, 1]` **IF AND ONLY IF** `L_lead ≤ W / 2 - R_tool - aw`. -/
theorem linear_lead_in_clears_opposite_wall
    (yCenter W R_tool aw L_lead : Rat) (hL : 0 ≤ L_lead)
    (dir : Rat) (hdir : dir = 1 ∨ dir = -1) :
    (∀ t : Rat, 0 ≤ t → t ≤ 1 →
      let y := yCenter + t * dir * L_lead
      R_tool + aw ≤ (yCenter + W / 2) - y ∧
      R_tool + aw ≤ y - (yCenter - W / 2)) ↔
    L_lead ≤ W / 2 - R_tool - aw := by
  constructor
  · intro hall
    have h1 := hall 1 (by decide) (by decide)
    rcases hdir with rfl | rfl
    · grind
    · grind
  · intro hbound t ht0 ht1
    have htL_nonneg : 0 ≤ t * L_lead := Rat.mul_nonneg ht0 hL
    have htL_le : t * L_lead ≤ L_lead := by
      have h1mt := Rat.mul_nonneg (show 0 ≤ 1 - t by grind) hL
      grind
    rcases hdir with rfl | rfl
    · constructor <;> grind
    · constructor <;> grind

/-- Clamping a nominal lead-in length `L_nom ≥ 0` to `min L_nom (W / 2 - R_tool - aw)`
    (whenever the slot fits the tool + allowance, `R_tool + aw ≤ W / 2`) always guarantees
    both walls clear along the entire linear comp lead-in. -/
theorem clamped_tight_slot_lead_in_clears
    (yCenter W R_tool aw L_nom : Rat)
    (hLnom : 0 ≤ L_nom) (hfit : R_tool + aw ≤ W / 2)
    (dir : Rat) (hdir : dir = 1 ∨ dir = -1) :
    let L_clamped := min L_nom (W / 2 - R_tool - aw)
    ∀ t : Rat, 0 ≤ t → t ≤ 1 →
      let y := yCenter + t * dir * L_clamped
      R_tool + aw ≤ (yCenter + W / 2) - y ∧
      R_tool + aw ≤ y - (yCenter - W / 2) := by
  intro L_clamped
  have hLnonneg : 0 ≤ L_clamped := by
    dsimp [L_clamped]
    by_cases h : L_nom ≤ W / 2 - R_tool - aw
    · rw [rat_min_eq_left h]; exact hLnom
    · rw [rat_min_eq_right (by grind)]; grind
  have hLle : L_clamped ≤ W / 2 - R_tool - aw := by
    dsimp [L_clamped]
    by_cases h : L_nom ≤ W / 2 - R_tool - aw
    · rw [rat_min_eq_left h]; exact h
    · rw [rat_min_eq_right (by grind)]; grind
  exact (linear_lead_in_clears_opposite_wall yCenter W R_tool aw L_clamped hLnonneg dir hdir).mpr hLle

/-- Concrete Issue #32 tight-slot witness: `W = 12 mm`, Ø10 mm endmill (`R_tool = 5 mm`),
    `leave_wall = 0.25 mm` (`aw = 1/4`). Maximum safe lead-in is `6 - 5 - 1/4 = 3/4 mm`:
    a `0.75 mm` lead-in clears BOTH walls along the entire segment, while a `1.0 mm` lead-in
    violates the wall allowance! -/
theorem witness_tight_slot_issue32 :
    (∀ t : Rat, 0 ≤ t → t ≤ 1 →
      let y := (0 : Rat) + t * 1 * (3 / 4)
      (5 : Rat) + 1 / 4 ≤ (0 + 12 / 2) - y ∧ (5 : Rat) + 1 / 4 ≤ y - (0 - 12 / 2)) ∧
    ¬ (∀ t : Rat, 0 ≤ t → t ≤ 1 →
      let y := (0 : Rat) + t * 1 * 1
      (5 : Rat) + 1 / 4 ≤ (0 + 12 / 2) - y ∧ (5 : Rat) + 1 / 4 ≤ y - (0 - 12 / 2)) := by
  constructor
  · exact (linear_lead_in_clears_opposite_wall 0 12 5 (1 / 4) (3 / 4)
      (by grind) 1 (Or.inl rfl)).mpr (by grind)
  · intro hall
    have hbad := (linear_lead_in_clears_opposite_wall 0 12 5 (1 / 4) 1
      (by grind) 1 (Or.inl rfl)).mp hall
    grind

end CutterCompAndTightSlot

-- ============================================================================
-- SECTION 5: MULTI-SETUP DATUM SURVIVAL, SO(3) FLIPS, TURNING RELIEF &
--            SUB-SPINDLE HANDOFF STATE-MACHINE SAFETY
-- ============================================================================

section MultiSetupTurningAndSubSpindle

/-! ### 5.1 Multi-Setup Datum Survival Across Op 1 -> Op 2 Pickup -/

/-- A 3D datum feature preservation zone (face, boss, edge, or bore) required intact
    for Op 2 probing / WCS datum pickup. -/
structure DatumZone where
  name : String
  box  : Box3R
  deriving DecidableEq, Repr

/-- One Op 1 material-removal cut bounded by its 3D swept volume `sweptBox`. -/
structure CutVolume where
  opId     : String
  sweptBox : Box3R
  deriving DecidableEq, Repr

/-- Mathematical invariant: every 3D point of the datum preservation zone survives intact
    (is untouched by every Op 1 cut prior to Op 2 pickup). -/
def datumIntactAfterOps (datum : DatumZone) (cuts : List CutVolume) : Prop :=
  ∀ p : Pt3, datum.box.contains p → ∀ c ∈ cuts, ¬ c.sweptBox.contains p

/-- Executable Op 1 datum-preservation check: every cut volume prior to Op 2 pickup is
    disjoint from the datum feature's XY/Z preservation zone. -/
def op1PreservesDatumB (datum : DatumZone) (cuts : List CutVolume) : Bool :=
  cuts.all (fun c => c.sweptBox.disjointB datum.box)

/-- **Theorem 5.1 (`datum_survival_across_ops`)**:
    If every Op 1 cut prior to Op 2 pickup stays outside the datum feature's Z/XY
    preservation zone (`op1PreservesDatumB = true`), then EVERY 3D point of the datum
    feature survives completely intact for Op 2 probing. -/
theorem datum_survival_across_ops
    (datum : DatumZone) (cuts : List CutVolume)
    (hpres : op1PreservesDatumB datum cuts = true) :
    datumIntactAfterOps datum cuts := by
  intro p hp c hmem hcut
  unfold op1PreservesDatumB at hpres
  have hdisjB : c.sweptBox.disjointB datum.box = true :=
    List.all_eq_true.mp hpres c hmem
  have hdisj : c.sweptBox.disjoint datum.box :=
    (Box3R.disjointB_eq_true_iff c.sweptBox datum.box).mp hdisjB
  exact Box3R.disjoint_no_common_point hdisj p hcut hp

/-- Compositional survival: appending two datum-preserving Op 1 sub-programs preserves the datum. -/
theorem datum_survival_append
    (datum : DatumZone) (cuts1 cuts2 : List CutVolume)
    (h1 : datumIntactAfterOps datum cuts1)
    (h2 : datumIntactAfterOps datum cuts2) :
    datumIntactAfterOps datum (cuts1 ++ cuts2) := by
  intro p hp c hmem
  rcases List.mem_append.mp hmem with hm1 | hm2
  · exact h1 p hp c hm1
  · exact h2 p hp c hm2

/-- Concrete Op 1 -> Op 2 datum survival witness: an Op 1 top facing cut (`Z ∈ [-1, 5]`) and
    central pocket (`X ∈ [20, 80]`) both stay strictly outside a bottom-left Op 2 datum boss
    (`[0, 10] × [0, 10] × [-20, -5]`), so every point on the datum boss survives intact. -/
theorem witness_op1_datum_survives :
    let datum : DatumZone :=
      { name := "op2_corner_datum"
        box := ⟨0, 10, 0, 10, -20, -5⟩ }
    let cuts : List CutVolume :=
      [ { opId := "op1_face", sweptBox := ⟨0, 100, 0, 100, -1, 5⟩ }
      , { opId := "op1_pocket", sweptBox := ⟨20, 80, 20, 80, -18, 0⟩ } ]
    datumIntactAfterOps datum cuts := by
  intro datum cuts
  apply datum_survival_across_ops
  unfold op1PreservesDatumB
  have h1 : ({ opId := "op1_face", sweptBox := ⟨0, 100, 0, 100, -1, 5⟩ } : CutVolume).sweptBox.disjointB
      datum.box = true := by
    rw [Box3R.disjointB_eq_true_iff]
    unfold Box3R.disjoint datum; right; right; right; right; right; grind
  have h2 : ({ opId := "op1_pocket", sweptBox := ⟨20, 80, 20, 80, -18, 0⟩ } : CutVolume).sweptBox.disjointB
      datum.box = true := by
    rw [Box3R.disjointB_eq_true_iff]
    unfold Box3R.disjoint datum; right; left; grind
  simp [cuts, h1, h2]

/-! ### 5.2 Proper SO(3) 180-Degree Part Flips & Orientation Preservation -/

/-- Signed 3D volume (scalar triple product `a · (b × c)`) of three vectors,
    measuring right-handed orientation. -/
def signedVolInt (a b c : Vec3 Int) : Int :=
  (Mat3.mk a b c).det

/-- Canonical 180-degree part flip about the X-axis: `(x, y, z) ↦ (x, -y, -z)`. -/
def flipX180 : Mat3 Int := Mat3.rotX (-1) 0

/-- Canonical 180-degree part flip about the Y-axis: `(x, y, z) ↦ (-x, y, -z)`. -/
def flipY180 : Mat3 Int := Mat3.rotY (-1) 0

/-- Canonical 180-degree part flip about the Z-axis: `(x, y, z) ↦ (-x, -y, z)`. -/
def flipZ180 : Mat3 Int := Mat3.rotZ (-1) 0

/-- Accidental mirror reflection across the XY plane (`z ↦ -z`, improper `det = -1`). -/
def mirrorZ : Mat3 Int := ⟨Vec3.e1, Vec3.e2, ⟨0, 0, -1⟩⟩

/-- **Theorem 5.2 (`proper_rot_det_plus_one_preserves_orientation`)**:
    1. Any 3D linear transform `M` with `det M = +1` strictly preserves signed volume /
       right-handed orientation for ALL triples `(a, b, c)`:
       `signedVol(M*a, M*b, M*c) = signedVol(a, b, c)`.
    2. All three canonical 180-degree part flips (`flipX180`, `flipY180`, `flipZ180`) belong
       to `SO(3)` with `det = +1` (NEVER accidental mirror `-1`), and therefore preserve
       right-handedness across Op 1 -> Op 2 setups. -/
theorem proper_rot_det_plus_one_preserves_orientation
    (M : Mat3 Int) (hdet : M.det = 1) (a b c : Vec3 Int) :
    signedVolInt (M.mulVec a) (M.mulVec b) (M.mulVec c) = signedVolInt a b c := by
  unfold signedVolInt
  change (M.mul (Mat3.mk a b c)).det = (Mat3.mk a b c).det
  rw [Mat3.det_mul_int, hdet]
  omega

theorem canonical_180_flips_are_SO3 :
    flipX180.IsSO3 ∧ flipY180.IsSO3 ∧ flipZ180.IsSO3 ∧
    flipX180.det = 1 ∧ flipY180.det = 1 ∧ flipZ180.det = 1 := by
  have hx : flipX180.IsSO3 := Mat3.rotX_isSO3 (by decide)
  have hy : flipY180.IsSO3 := Mat3.rotY_isSO3 (by decide)
  have hz : flipZ180.IsSO3 := Mat3.rotZ_isSO3 (by decide)
  exact ⟨hx, hy, hz, hx.2, hy.2, hz.2⟩

/-- Every canonical 180-degree part flip about X, Y, or Z strictly preserves 3D orientation
    (`det = +1 ≠ -1`) for all basis triples `(a, b, c)`. -/
theorem canonical_180_flips_preserve_orientation (a b c : Vec3 Int) :
    signedVolInt (flipX180.mulVec a) (flipX180.mulVec b) (flipX180.mulVec c) = signedVolInt a b c ∧
    signedVolInt (flipY180.mulVec a) (flipY180.mulVec b) (flipY180.mulVec c) = signedVolInt a b c ∧
    signedVolInt (flipZ180.mulVec a) (flipZ180.mulVec b) (flipZ180.mulVec c) = signedVolInt a b c :=
  ⟨proper_rot_det_plus_one_preserves_orientation flipX180 canonical_180_flips_are_SO3.2.2.2.1 a b c,
   proper_rot_det_plus_one_preserves_orientation flipY180 canonical_180_flips_are_SO3.2.2.2.2.1 a b c,
   proper_rot_det_plus_one_preserves_orientation flipZ180 canonical_180_flips_are_SO3.2.2.2.2.2 a b c⟩

/-- Contrast witness: an accidental mirror (`mirrorZ`, `det = -1`) negates signed volume,
    inverting thread handedness and flipping climb vs. conventional milling! -/
theorem mirror_reverses_orientation (a b c : Vec3 Int) :
    mirrorZ.det = -1 ∧
    signedVolInt (mirrorZ.mulVec a) (mirrorZ.mulVec b) (mirrorZ.mulVec c) =
      -(signedVolInt a b c) := by
  have hdet : mirrorZ.det = -1 := by decide
  refine ⟨hdet, ?_⟩
  unfold signedVolInt
  change (mirrorZ.mul (Mat3.mk a b c)).det = -(Mat3.mk a b c).det
  rw [Mat3.det_mul_int, hdet]
  omega

/-! ### 5.3 Turning Insert Trailing Relief Angle Back-Wall Clearance -/

/-- Radial height of a receding back-wall cut segment at axial offset `dz` behind the nose tip. -/
def backWallRadius (r0 mSeg dz : Rat) : Rat :=
  r0 + mSeg * dz

/-- Radial height of the turning insert's trailing relief flank at axial offset `dz` behind the tip. -/
def insertTrailingFlankRadius (r0 mRelief dz : Rat) : Rat :=
  r0 + mRelief * dz

/-- **Theorem 5.3 (`turning_insert_relief_clears_backwall`)**:
    For a turning insert with trailing relief flank slope `mRelief` cutting a back-wall
    segment of slope `mSeg`, requiring `mSeg < mRelief` guarantees strictly positive
    trailing-edge radial clearance (`insertTrailingFlankRadius - backWallRadius > 0`, i.e.,
    zero back-wall gouge) at EVERY positive axial offset `dz > 0` along the trailing flank. -/
theorem turning_insert_relief_clears_backwall
    (r0 mSeg mRelief : Rat)
    (hclear : mSeg < mRelief) :
    ∀ dz : Rat, 0 < dz →
      backWallRadius r0 mSeg dz < insertTrailingFlankRadius r0 mRelief dz ∧
      0 < insertTrailingFlankRadius r0 mRelief dz - backWallRadius r0 mSeg dz := by
  intro dz hdz
  unfold backWallRadius insertTrailingFlankRadius
  have hdiff : (r0 + mRelief * dz) - (r0 + mSeg * dz) = (mRelief - mSeg) * dz := by grind
  have hpos : 0 < (mRelief - mSeg) * dz := Rat.mul_pos (by grind) hdz
  grind

/-- Converse gouge witness: if `mRelief < mSeg` (e.g., CNMG 80° insert with 5° trailing relief
    attempting a 30° back-taper), the trailing flank penetrates strictly inside the back wall. -/
theorem turning_insert_steep_backwall_gouges
    (r0 mSeg mRelief : Rat)
    (hgouge : mRelief < mSeg) :
    ∀ dz : Rat, 0 < dz →
      insertTrailingFlankRadius r0 mRelief dz < backWallRadius r0 mSeg dz := by
  intro dz hdz
  unfold backWallRadius insertTrailingFlankRadius
  have hdiff : (r0 + mSeg * dz) - (r0 + mRelief * dz) = (mSeg - mRelief) * dz := by grind
  have hpos : 0 < (mSeg - mRelief) * dz := Rat.mul_pos (by grind) hdz
  grind

/-- Concrete witness: VNMG 35° insert (`mRelief = 119/100`) clears a 30° back-taper
    (`mSeg = 577/1000`), while CNMG 80° (`mRelief = 87/1000`) gouges it. -/
theorem witness_vnmg_clears_cnmg_gouges_backwall :
    (577 / 1000 : Rat) < (119 / 100 : Rat) ∧ (87 / 1000 : Rat) < (577 / 1000 : Rat) := by
  grind

/-! ### 5.4 Twin-Spindle / Sub-Spindle Handoff State-Machine Safety -/

/-- Operational state of a twin-spindle (Main + Sub-Spindle) CNC lathe during part handoff. -/
structure SubSpindleState where
  mainRpm          : Int
  subRpm           : Int
  phaseSyncActive  : Bool
  mainChuckClamped : Bool
  subChuckClamped  : Bool
  partedOff        : Bool
  deriving DecidableEq, Repr

/-- Commands in a twin-spindle synchronous part-transfer sequence. -/
inductive HandoffCmd where
  | setMainRpm (rpm : Int)
  | engagePhaseSync
  | disengagePhaseSync
  | clampSubChuck
  | unclampSubChuck
  | executePartOff
  | unclampMainChuck
  | clampMainChuck
  deriving DecidableEq, Repr

/-- Interlock violations caught by the sub-spindle handoff safety controller. -/
inductive HandoffViolation where
  | syncMismatchAtSubClamp
  | partOffWithoutPhaseSync
  | partOffWithoutSubClamp
  | mainUnclampWithoutPhaseSync
  | mainUnclampWithoutSubClamp
  | speedChangeWhileDualClampedUnsynced
  | syncCancelWhileDualClamped
  | subUnclampDropsPart
  deriving DecidableEq, Repr

/-- State invariant for safe twin-spindle part handling:
    1. Whenever phase sync is active, sub-spindle RPM identically matches main-spindle RPM.
    2. At least one chuck always clamps and supports the workpiece (part is never dropped).
    3. Once parted off, the sub-chuck holds the separated workpiece. -/
def SubSpindleSafe (st : SubSpindleState) : Prop :=
  (st.phaseSyncActive = true → st.subRpm = st.mainRpm) ∧
  (st.mainChuckClamped = true ∨ st.subChuckClamped = true) ∧
  (st.partedOff = true → st.subChuckClamped = true)

/-- Predicate stating that a state satisfies the full synchronous handoff precondition:
    phase sync is active, sub-spindle speed matches main-spindle speed, and sub-chuck is clamped. -/
def ReadyForPartOffOrMainUnclamp (st : SubSpindleState) : Prop :=
  st.phaseSyncActive = true ∧ st.subRpm = st.mainRpm ∧ st.subChuckClamped = true

/-- Step-level safety condition enforced on every executed command in a handoff trace. -/
def HandoffStepSafe (pre : SubSpindleState) (cmd : HandoffCmd) : Prop :=
  (cmd = .executePartOff → ReadyForPartOffOrMainUnclamp pre) ∧
  (cmd = .unclampMainChuck → ReadyForPartOffOrMainUnclamp pre)

/-- Executable interlocked state transition for a single twin-spindle handoff command. -/
def stepHandoff (st : SubSpindleState) (cmd : HandoffCmd) :
    Except HandoffViolation SubSpindleState :=
  match cmd with
  | .setMainRpm rpm =>
    if st.mainChuckClamped && st.subChuckClamped && !st.phaseSyncActive then
      .error .speedChangeWhileDualClampedUnsynced
    else
      .ok { st with
        mainRpm := rpm
        subRpm := if st.phaseSyncActive then rpm else st.subRpm }
  | .engagePhaseSync =>
    .ok { st with subRpm := st.mainRpm, phaseSyncActive := true }
  | .disengagePhaseSync =>
    if st.mainChuckClamped && st.subChuckClamped && !st.partedOff then
      .error .syncCancelWhileDualClamped
    else
      .ok { st with phaseSyncActive := false }
  | .clampSubChuck =>
    if !st.phaseSyncActive || st.subRpm != st.mainRpm then
      .error .syncMismatchAtSubClamp
    else
      .ok { st with subChuckClamped := true }
  | .unclampSubChuck =>
    if !st.mainChuckClamped || st.partedOff then
      .error .subUnclampDropsPart
    else
      .ok { st with subChuckClamped := false }
  | .executePartOff =>
    if !st.phaseSyncActive || st.subRpm != st.mainRpm then
      .error .partOffWithoutPhaseSync
    else if !st.subChuckClamped then
      .error .partOffWithoutSubClamp
    else
      .ok { st with partedOff := true }
  | .unclampMainChuck =>
    if !st.phaseSyncActive || st.subRpm != st.mainRpm then
      .error .mainUnclampWithoutPhaseSync
    else if !st.subChuckClamped then
      .error .mainUnclampWithoutSubClamp
    else
      .ok { st with mainChuckClamped := false }
  | .clampMainChuck =>
    .ok { st with mainChuckClamped := true }

/-- Execute a full handoff command sequence, returning the final state and the list of
    `(preState, cmd)` transitions executed along the way. -/
def runHandoffTrace (st : SubSpindleState) (cmds : List HandoffCmd) :
    Except HandoffViolation (SubSpindleState × List (SubSpindleState × HandoffCmd)) :=
  match cmds with
  | [] => .ok (st, [])
  | cmd :: rest =>
    match stepHandoff st cmd with
    | .error e => .error e
    | .ok stNext =>
      match runHandoffTrace stNext rest with
      | .error e => .error e
      | .ok (stFinal, trace) => .ok (stFinal, (st, cmd) :: trace)

/-- Single-step preservation lemma: every accepted transition preserves `SubSpindleSafe` AND
    enforces `HandoffStepSafe` on the pre-state. -/
theorem stepHandoff_preserves_safe
    (st stNext : SubSpindleState) (cmd : HandoffCmd)
    (hsafe : SubSpindleSafe st)
    (hstep : stepHandoff st cmd = .ok stNext) :
    SubSpindleSafe stNext ∧ HandoffStepSafe st cmd := by
  rcases hsafe with ⟨hsync, hsupp, hpart⟩
  cases cmd with
  | setMainRpm rpm =>
    simp only [stepHandoff] at hstep
    split at hstep
    · cases hstep
    · cases hstep
      refine ⟨⟨?_, hsupp, hpart⟩, ⟨fun h => (nomatch h), fun h => (nomatch h)⟩⟩
      intro hps
      have hps' : st.phaseSyncActive = true := hps
      simp only [hps', ↓reduceIte]
  | engagePhaseSync =>
    simp only [stepHandoff] at hstep
    cases hstep
    exact ⟨⟨fun _ => rfl, hsupp, hpart⟩, ⟨fun h => (nomatch h), fun h => (nomatch h)⟩⟩
  | disengagePhaseSync =>
    simp only [stepHandoff] at hstep
    split at hstep
    · cases hstep
    · cases hstep
      exact ⟨⟨fun h => (nomatch h), hsupp, hpart⟩, ⟨fun h => (nomatch h), fun h => (nomatch h)⟩⟩
  | clampSubChuck =>
    simp only [stepHandoff] at hstep
    split at hstep
    · cases hstep
    · cases hstep
      exact ⟨⟨hsync, Or.inr rfl, fun _ => rfl⟩,
             ⟨fun h => (nomatch h), fun h => (nomatch h)⟩⟩
  | unclampSubChuck =>
    simp only [stepHandoff] at hstep
    split at hstep
    · cases hstep
    · rename_i hcond
      cases hstep
      have hmain : st.mainChuckClamped = true := by
        cases hm : st.mainChuckClamped <;> simp [hm] at hcond; rfl
      have hnotPart : st.partedOff = false := by
        cases hp : st.partedOff <;> simp [hp, hmain] at hcond; rfl
      refine ⟨⟨hsync, Or.inl hmain, ?_⟩,
              ⟨fun h => (nomatch h), fun h => (nomatch h)⟩⟩
      intro hp; rw [hnotPart] at hp; cases hp
  | executePartOff =>
    simp only [stepHandoff] at hstep
    split at hstep
    · cases hstep
    · rename_i hsyncCond
      split at hstep
      · cases hstep
      · rename_i hsubCond
        cases hstep
        have hps : st.phaseSyncActive = true := by
          cases h : st.phaseSyncActive <;> simp [h] at hsyncCond; rfl
        have hrpm : st.subRpm = st.mainRpm := by
          simp [hps] at hsyncCond
          exact hsyncCond
        have hsub : st.subChuckClamped = true := by
          cases h : st.subChuckClamped <;> simp [h] at hsubCond; rfl
        exact ⟨⟨hsync, Or.inr hsub, fun _ => hsub⟩,
               ⟨fun _ => ⟨hps, hrpm, hsub⟩, fun h => (nomatch h)⟩⟩
  | unclampMainChuck =>
    simp only [stepHandoff] at hstep
    split at hstep
    · cases hstep
    · rename_i hsyncCond
      split at hstep
      · cases hstep
      · rename_i hsubCond
        cases hstep
        have hps : st.phaseSyncActive = true := by
          cases h : st.phaseSyncActive <;> simp [h] at hsyncCond; rfl
        have hrpm : st.subRpm = st.mainRpm := by
          simp [hps] at hsyncCond
          exact hsyncCond
        have hsub : st.subChuckClamped = true := by
          cases h : st.subChuckClamped <;> simp [h] at hsubCond; rfl
        exact ⟨⟨hsync, Or.inr hsub, fun _ => hsub⟩,
               ⟨fun h => (nomatch h), fun _ => ⟨hps, hrpm, hsub⟩⟩⟩
  | clampMainChuck =>
    simp only [stepHandoff] at hstep
    cases hstep
    exact ⟨⟨hsync, Or.inl rfl, hpart⟩,
           ⟨fun h => (nomatch h), fun h => (nomatch h)⟩⟩

/-- **Theorem 5.4 (`subspindle_handoff_state_machine_safe`)**:
    Inductive trace-safety invariant over arbitrary-length twin-spindle handoff programs:
    starting from any safe state `st0` (`SubSpindleSafe st0`), if `runHandoffTrace` accepts
    a command sequence `cmds`, then:
    1. The final state `stFinal` satisfies `SubSpindleSafe stFinal` (workpiece always supported,
       speeds matched when synced, parted piece held by sub-chuck), AND
    2. At **EVERY** step `(pre, cmd)` in the executed trace, neither `.executePartOff` nor
       `.unclampMainChuck` EVER occurs unless `pre.phaseSyncActive = true`,
       `pre.subRpm = pre.mainRpm`, AND `pre.subChuckClamped = true`. -/
theorem subspindle_handoff_state_machine_safe
    (st0 stFinal : SubSpindleState) (cmds : List HandoffCmd)
    (trace : List (SubSpindleState × HandoffCmd))
    (hsafe0 : SubSpindleSafe st0)
    (hrun : runHandoffTrace st0 cmds = .ok (stFinal, trace)) :
    SubSpindleSafe stFinal ∧
    (∀ entry ∈ trace, HandoffStepSafe entry.1 entry.2) := by
  induction cmds generalizing st0 trace with
  | nil =>
    simp only [runHandoffTrace] at hrun
    cases hrun
    exact ⟨hsafe0, fun _ he => by cases he⟩
  | cons cmd rest ih =>
    simp only [runHandoffTrace] at hrun
    cases hstep : stepHandoff st0 cmd with
    | error e =>
      simp [hstep] at hrun
    | ok stNext =>
      simp only [hstep] at hrun
      cases hrest : runHandoffTrace stNext rest with
      | error e =>
        simp [hrest] at hrun
      | ok res =>
        rcases res with ⟨stEnd, trRest⟩
        simp only [hrest] at hrun
        cases hrun
        have ⟨hsafeNext, hcmdSafe⟩ := stepHandoff_preserves_safe st0 stNext cmd hsafe0 hstep
        have ⟨hsafeEnd, htrSafe⟩ := ih stNext trRest hsafeNext hrest
        refine ⟨hsafeEnd, ?_⟩
        intro entry hmem
        rcases List.mem_cons.mp hmem with rfl | htail
        · exact hcmdSafe
        · exact htrSafe entry htail

-- Concrete Sub-Spindle Handoff Witnesses (valid cycle & crash-injection rejections)

def initSubSpindleState : SubSpindleState :=
  { mainRpm := 1500
    subRpm := 0
    phaseSyncActive := false
    mainChuckClamped := true
    subChuckClamped := false
    partedOff := false }

theorem initSubSpindleState_safe : SubSpindleSafe initSubSpindleState := by
  unfold SubSpindleSafe initSubSpindleState
  decide

/-- Valid 5-step synchronous sub-spindle transfer sequence is accepted. -/
theorem witness_valid_subspindle_handoff :
    (runHandoffTrace initSubSpindleState
      [.engagePhaseSync, .clampSubChuck, .executePartOff, .unclampMainChuck, .disengagePhaseSync]).isOk = true := by
  decide

/-- Crash-injection witnesses: attempting part-off or main-chuck unclamp without phase sync
    or without sub-chuck clamped is deterministically rejected by the interlock. -/
theorem witness_invalid_handoffs_rejected :
    stepHandoff initSubSpindleState .executePartOff = .error .partOffWithoutPhaseSync ∧
    stepHandoff { initSubSpindleState with subRpm := 1500, phaseSyncActive := true }
      .executePartOff = .error .partOffWithoutSubClamp ∧
    stepHandoff initSubSpindleState .unclampMainChuck = .error .mainUnclampWithoutPhaseSync ∧
    stepHandoff { initSubSpindleState with subRpm := 1500, phaseSyncActive := true }
      .unclampMainChuck = .error .mainUnclampWithoutSubClamp ∧
    stepHandoff { initSubSpindleState with subChuckClamped := true }
      .unclampMainChuck = .error .mainUnclampWithoutPhaseSync :=
  ⟨rfl, rfl, rfl, rfl, rfl⟩

end MultiSetupTurningAndSubSpindle

end ClearNCProofs.ProcessGeometry
