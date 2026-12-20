/-
  ClearNC Formal Verification — Multi-Stage Workholding, Under-Part Parallels & 5-Axis Retract Ordering
  =========================================================================================================
  Pure Lean 4 (no Mathlib, zero `sorry`, zero custom axioms, zero `partial`, zero `native_decide`).

  Formalizes and proves soundness of three key shop-floor safety guarantees from `src/workholding_stages.rs`,
  `src/validator.rs`, and `src/certify.rs`:
    1. Multi-stage clamp keep-out + protruding stud (`stud_z_top`) clearance soundness:
       - Every active rapid and cutting move clears both the clamp body AABB and its protruding
         threaded stud / flange nut (`stud_z_top`) AABB across the entire 3D straight-line segment.
       - Raising `retractZ > effectiveZTop` guarantees clearance of both clamp body and stud.
       - Consecutive-stage XY disjointness ensures safe clamp-before-unclamp handoff.
    2. Under-part parallels / risers Z-floor keep-out soundness:
       - Both flat cutters and twist drills (accounting for the conical drill point `coneHeight`)
         stay strictly clear of every under-part parallel / riser AABB.
       - Explicit theorem showing a through-drill whose full-diameter depth stops at or above a
         parallel still crashes its conical tip into the parallel unless cleared in XY or Z.
    3. 5-axis `G68.2` / `G43.4` safe-retract ordering theorem:
       - In any `checkMill5Program`-accepted trace, whenever the tool is below safe rotary clearance
         and later executes a `G68.2` TWP activation, 3+2 rotary index, or `G43.4` RTCP rapid
         re-orientation, an explicit Z-retract block strictly precedes that re-orientation!
-/

import ClearNCProofs.SafetyGate
import ClearNCProofs.SafetyGateMill5

namespace ClearNCProofs.MultiStageSafety

open ClearNCProofs.SafetyGate
open ClearNCProofs.SafetyGateMill5

private theorem list_append_eq_nil_ms {α : Type} (xs ys : List α) :
    xs ++ ys = [] ↔ xs = [] ∧ ys = [] := by
  cases xs with
  | nil => simp
  | cons _ _ => simp

-- ============================================================================
-- SECTION 1: MULTI-STAGE CLAMP KEEP-OUT + PROTRUDING STUD (`stud_z_top`)
-- ============================================================================

section MultiStageClamps

/-- Clamp specification for a workholding stage: physical clamp body AABB plus an optional
    protruding threaded stud / flange nut AABB (`stud_z_top`). -/
structure StageClampSpec where
  name     : String
  bodyBox  : KeepOutBox
  studBox? : Option KeepOutBox := none
  deriving Repr, DecidableEq

/-- Effective top Z height of a clamp including any protruding stud (`max(z_top, stud_z_top)`). -/
def StageClampSpec.effectiveZTop (c : StageClampSpec) : Micron :=
  match c.studBox? with
  | none    => c.bodyBox.zMax
  | some sb => max c.bodyBox.zMax sb.zMax

/-- Expand a clamp into its 3D keep-out boxes (clamp body + optional protruding stud). -/
def StageClampSpec.toKeepOutBoxes (c : StageClampSpec) : List KeepOutBox :=
  match c.studBox? with
  | none    => [c.bodyBox]
  | some sb => [c.bodyBox, sb]

/-- Mathematical predicate: a 3D straight-line segment `(x0,y0,z0) -> (x1,y1,z1)` clears both
    the clamp body AABB and (when present) the protruding stud AABB at every `t ∈ [0, 1]`. -/
def StageClampSpec.clearsSegment (c : StageClampSpec)
    (x0 y0 z0 x1 y1 z1 : Micron) : Prop :=
  c.bodyBox.segmentClears x0 y0 z0 x1 y1 z1 ∧
  (∀ sb, c.studBox? = some sb → sb.segmentClears x0 y0 z0 x1 y1 z1)

/-- One named workholding stage containing active clamps. -/
structure WorkholdingStage where
  index  : Nat
  name   : String
  clamps : List StageClampSpec
  deriving Repr, DecidableEq

/-- Flatten all clamp body + protruding stud keep-out boxes for a stage's clamp list. -/
def stageKeepOutBoxes : List StageClampSpec → List KeepOutBox
  | []      => []
  | c :: cs => c.toKeepOutBoxes ++ stageKeepOutBoxes cs

private theorem mem_stageKeepOutBoxes_body (c : StageClampSpec) (clamps : List StageClampSpec)
    (hc : c ∈ clamps) : c.bodyBox ∈ stageKeepOutBoxes clamps := by
  induction clamps with
  | nil => cases hc
  | cons x xs ih =>
    simp only [stageKeepOutBoxes, List.mem_append]
    rcases List.mem_cons.mp hc with rfl | hrest
    · left
      unfold StageClampSpec.toKeepOutBoxes
      cases c.studBox? <;> simp
    · exact Or.inr (ih hrest)

private theorem mem_stageKeepOutBoxes_stud (c : StageClampSpec) (sb : KeepOutBox)
    (clamps : List StageClampSpec) (hc : c ∈ clamps) (hsb : c.studBox? = some sb) :
    sb ∈ stageKeepOutBoxes clamps := by
  induction clamps with
  | nil => cases hc
  | cons x xs ih =>
    simp only [stageKeepOutBoxes, List.mem_append]
    rcases List.mem_cons.mp hc with rfl | hrest
    · left
      unfold StageClampSpec.toKeepOutBoxes
      rw [hsb]
      simp
    · exact Or.inr (ih hrest)

/-- Active cutting or rapid linear move tagged with its active workholding `stageIdx`. -/
structure StageMove where
  lineNo   : Nat
  stageIdx : Nat
  isRapid  : Bool
  x0       : Micron
  y0       : Micron
  z0       : Micron
  x1       : Micron
  y1       : Micron
  z1       : Micron
  deriving Repr, DecidableEq

structure StageViolation where
  lineNo   : Nat
  stageIdx : Nat
  detail   : String
  deriving Repr, DecidableEq

/-- Mathematical predicate: move `m` executes in a valid stage and its entire 3D segment
    (and endpoints) clears every active clamp body AND protruding `stud_z_top` envelope. -/
def StageMoveSafe (stages : List WorkholdingStage) (m : StageMove) : Prop :=
  ∃ st : WorkholdingStage,
    stages[m.stageIdx]? = some st ∧
    ∀ c ∈ st.clamps,
      c.clearsSegment m.x0 m.y0 m.z0 m.x1 m.y1 m.z1 ∧
      ¬ c.bodyBox.contains m.x0 m.y0 m.z0 ∧
      ¬ c.bodyBox.contains m.x1 m.y1 m.z1 ∧
      (∀ sb, c.studBox? = some sb →
        ¬ sb.contains m.x0 m.y0 m.z0 ∧ ¬ sb.contains m.x1 m.y1 m.z1)

/-- Pure-functional checker verifying a single `StageMove` against active stage clamps & studs. -/
def checkStageMove (stages : List WorkholdingStage) (m : StageMove) : List StageViolation :=
  match stages[m.stageIdx]? with
  | none =>
    [{ lineNo := m.lineNo, stageIdx := m.stageIdx
       detail := s!"Invalid workholding stage index {m.stageIdx} (stages={stages.length})." }]
  | some st =>
    match findSegmentKeepOutCollision (stageKeepOutBoxes st.clamps) m.x0 m.y0 m.z0 m.x1 m.y1 m.z1 with
    | some boxName =>
      [{ lineNo := m.lineNo, stageIdx := m.stageIdx
         detail := s!"Move collides with active stage '{st.name}' keep-out '{boxName}'." }]
    | none => []

/-- Pure-functional checker verifying an entire multi-stage cutting/rapid trace. -/
def checkStageMoves (stages : List WorkholdingStage) : List StageMove → List StageViolation
  | []      => []
  | m :: ms => checkStageMove stages m ++ checkStageMoves stages ms

private theorem checkStageMove_sound (stages : List WorkholdingStage) (m : StageMove)
    (h : checkStageMove stages m = []) :
    StageMoveSafe stages m := by
  unfold checkStageMove at h
  cases hst : stages[m.stageIdx]? with
  | none =>
    rw [hst] at h
    cases h
  | some st =>
    rw [hst] at h
    dsimp only at h
    cases hcol : findSegmentKeepOutCollision (stageKeepOutBoxes st.clamps)
        m.x0 m.y0 m.z0 m.x1 m.y1 m.z1 with
    | some _ =>
      rw [hcol] at h
      cases h
    | none =>
      have hsegAll := findSegmentKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ _ hcol
      refine ⟨st, hst, fun c hc => ?_⟩
      have hBodySeg := hsegAll c.bodyBox (mem_stageKeepOutBoxes_body c st.clamps hc)
      have hBodyEnd := KeepOutBox.segmentClears_implies_endpoints_outside c.bodyBox
        m.x0 m.y0 m.z0 m.x1 m.y1 m.z1 hBodySeg
      refine ⟨⟨hBodySeg, fun sb hsb => ?_⟩, hBodyEnd.1, hBodyEnd.2, fun sb hsb => ?_⟩
      · exact hsegAll sb (mem_stageKeepOutBoxes_stud c sb st.clamps hc hsb)
      · exact KeepOutBox.segmentClears_implies_endpoints_outside sb m.x0 m.y0 m.z0 m.x1 m.y1 m.z1
          (hsegAll sb (mem_stageKeepOutBoxes_stud c sb st.clamps hc hsb))

/-- **Theorem 1.1 (`multiStage_clamp_and_stud_clearance_sound`)**:
    Whenever `checkStageMoves stages moves = []`, EVERY active cutting and rapid move in `moves`
    strictly clears EVERY active stage clamp body AND protruding `stud_z_top` AABB envelope
    at all intermediate points `t ∈ [0, 1]` and at both endpoints. -/
theorem multiStage_clamp_and_stud_clearance_sound
    (stages : List WorkholdingStage) (moves : List StageMove)
    (h : checkStageMoves stages moves = []) :
    ∀ m ∈ moves, StageMoveSafe stages m := by
  induction moves with
  | nil =>
    intro _ hm
    cases hm
  | cons m ms ih =>
    unfold checkStageMoves at h
    rw [list_append_eq_nil_ms] at h
    intro x hx
    rcases List.mem_cons.mp hx with rfl | hrest
    · exact checkStageMove_sound stages x h.1
    · exact ih h.2 x hrest

/-- **Theorem 1.2 (`stage_retract_clears_clamp_and_stud`)**:
    If `retractZ > c.effectiveZTop` and both segment endpoints stay at or above `retractZ`,
    then the entire segment `t ∈ [0, 1]` strictly clears both the clamp body and its
    protruding `stud_z_top` box. -/
theorem stage_retract_clears_clamp_and_stud (c : StageClampSpec)
    (x0 y0 z0 x1 y1 z1 retractZ : Micron)
    (hrz : retractZ > c.effectiveZTop)
    (hz0 : z0 ≥ retractZ) (hz1 : z1 ≥ retractZ) :
    c.clearsSegment x0 y0 z0 x1 y1 z1 := by
  have hBodyTop : c.bodyBox.zMax ≤ c.effectiveZTop := by
    unfold StageClampSpec.effectiveZTop
    cases c.studBox? with
    | none => exact Int.le_refl _
    | some sb => exact Int.le_max_left _ _
  unfold Micron at *
  have hBodyGt0 : z0 > c.bodyBox.zMax := by omega
  have hBodyGt1 : z1 > c.bodyBox.zMax := by omega
  constructor
  · intro t ht0 ht1 hcont
    have hlt := segment_clears_z_gt_of_endpoints z0 z1 c.bodyBox.zMax hBodyGt0 hBodyGt1 t ht0 ht1
    have hle := hcont.2.2.2.2.2
    grind
  · intro sb hsb t ht0 ht1 hcont
    have hStudTop : sb.zMax ≤ c.effectiveZTop := by
      unfold StageClampSpec.effectiveZTop
      rw [hsb]
      exact Int.le_max_right _ _
    unfold Micron at *
    have hStudGt0 : z0 > sb.zMax := by omega
    have hStudGt1 : z1 > sb.zMax := by omega
    have hlt := segment_clears_z_gt_of_endpoints z0 z1 sb.zMax hStudGt0 hStudGt1 t ht0 ht1
    have hle := hcont.2.2.2.2.2
    grind

/-- Mathematical predicate: two 2D XY rectangles `[xMin, xMax] × [yMin, yMax]` are strictly disjoint. -/
def BoxesDisjointXY (a b : KeepOutBox) : Prop :=
  ∀ x y : Rat,
    ¬ ((a.xMin : Rat) ≤ x ∧ x ≤ (a.xMax : Rat) ∧
       (a.yMin : Rat) ≤ y ∧ y ≤ (a.yMax : Rat) ∧
       (b.xMin : Rat) ≤ x ∧ x ≤ (b.xMax : Rat) ∧
       (b.yMin : Rat) ≤ y ∧ y ≤ (b.yMax : Rat))

/-- Executable separating-axis XY disjointness check for two keep-out boxes. -/
def boxesDisjointXYB (a b : KeepOutBox) : Bool :=
  decide (a.xMax < b.xMin) || decide (b.xMax < a.xMin) ||
  decide (a.yMax < b.yMin) || decide (b.yMax < a.yMin)

theorem boxesDisjointXYB_sound (a b : KeepOutBox) (h : boxesDisjointXYB a b = true) :
    BoxesDisjointXY a b := by
  intro x y ⟨hx1, hx2, hy1, hy2, hx3, hx4, hy3, hy4⟩
  unfold boxesDisjointXYB at h
  simp only [Bool.or_eq_true, decide_eq_true_eq] at h
  rcases h with ((h1 | h2) | h3) | h4
  · have hr := Rat.intCast_lt_intCast.mpr h1; grind
  · have hr := Rat.intCast_lt_intCast.mpr h2; grind
  · have hr := Rat.intCast_lt_intCast.mpr h3; grind
  · have hr := Rat.intCast_lt_intCast.mpr h4; grind

/-- Executable consecutive-stage XY disjointness check (`CNC-M18`): every clamp in `s1` is
    XY-disjoint from every clamp in `s2` so Stage `k+1` clamps can be tightened before removing Stage `k`. -/
def stagesDisjointXYB (s1 s2 : WorkholdingStage) : Bool :=
  s1.clamps.all (fun c1 => s2.clamps.all (fun c2 => boxesDisjointXYB c1.bodyBox c2.bodyBox))

/-- **Theorem 1.3 (`stage_transition_disjoint_sound`)**:
    Whenever `stagesDisjointXYB s1 s2 = true`, no XY point `(x, y)` lies simultaneously inside
    any clamp of `s1` and any clamp of `s2`. -/
theorem stage_transition_disjoint_sound (s1 s2 : WorkholdingStage)
    (h : stagesDisjointXYB s1 s2 = true) :
    ∀ c1 ∈ s1.clamps, ∀ c2 ∈ s2.clamps, BoxesDisjointXY c1.bodyBox c2.bodyBox := by
  unfold stagesDisjointXYB at h
  simp only [List.all_eq_true] at h
  intro c1 hc1 c2 hc2
  exact boxesDisjointXYB_sound c1.bodyBox c2.bodyBox (h c1 hc1 c2 hc2)

end MultiStageClamps

-- ============================================================================
-- SECTION 2: UNDER-PART PARALLELS / RISERS Z-FLOOR KEEP-OUT SOUNDNESS
-- ============================================================================

section UnderPartParallels

/-- Tool tip geometry for under-part parallels/risers clearance:
    - Flat cutter of radius `rad` (tip Z equals programmed Z)
    - Twist drill of radius `rad` and conical point height `coneHeight`
      (when `zProgrammed` is full-diameter depth, the drill tip reaches `zProgrammed - coneHeight`). -/
inductive UnderSupportOpKind where
  | cutter (rad : Micron)
  | drill (rad : Micron) (coneHeight : Micron)
  deriving Repr, DecidableEq

structure UnderSupportOp where
  lineNo      : Nat
  tx          : Micron
  ty          : Micron
  zProgrammed : Micron
  kind        : UnderSupportOpKind
  deriving Repr, DecidableEq

def UnderSupportOp.rad (op : UnderSupportOp) : Micron :=
  match op.kind with
  | .cutter r  => r
  | .drill r _ => r

def UnderSupportOp.coneHeight (op : UnderSupportOp) : Micron :=
  match op.kind with
  | .cutter _  => 0
  | .drill _ h => h

/-- Lowest Z coordinate reached by the tool tip (including drill conical point height). -/
def UnderSupportOp.effectiveTipZ (op : UnderSupportOp) : Micron :=
  op.zProgrammed - op.coneHeight

/-- Exact 3D swept tool volume for an operation over under-part parallels:
    - Cylinder `[zProgrammed, +∞)` of radius `rad`
    - Plus for drills with `coneHeight > 0`, the conical drill point `[effectiveTipZ, zProgrammed)`
      whose squared radius scales linearly/quadratically as `(rad * (z - effectiveTipZ) / coneHeight)^2`. -/
def UnderSupportOp.containsPoint (op : UnderSupportOp) (x y z : Rat) : Prop :=
  let r2 := (x - (op.tx : Rat)) * (x - (op.tx : Rat)) + (y - (op.ty : Rat)) * (y - (op.ty : Rat))
  let radR : Rat := (op.rad : Rat)
  match op.kind with
  | .cutter _ =>
    ((op.zProgrammed : Int) : Rat) ≤ z ∧ r2 ≤ radR * radR
  | .drill _ h =>
    if h ≤ 0 then
      ((op.effectiveTipZ : Int) : Rat) ≤ z ∧ r2 ≤ radR * radR
    else
      (((op.effectiveTipZ : Int) : Rat) ≤ z ∧ z < ((op.zProgrammed : Int) : Rat) ∧
        r2 * ((h : Int) : Rat) * ((h : Int) : Rat) ≤
          (radR * (z - ((op.effectiveTipZ : Int) : Rat))) * (radR * (z - ((op.effectiveTipZ : Int) : Rat)))) ∨
      (((op.zProgrammed : Int) : Rat) ≤ z ∧ r2 ≤ radR * radR)

private theorem rat_sq_le_of_mul_le {a b : Rat} (ha : 0 ≤ a) (_hb : 0 ≤ b) (hab : a ≤ b) :
    a * a ≤ b * b := by
  have h1 : 0 ≤ b - a := by grind
  have h2 : 0 ≤ b + a := by grind
  have hmul := Rat.mul_nonneg h1 h2
  grind

private theorem rat_cone_rad_le {r2 radR zSpan hR : Rat}
    (hrad : 0 ≤ radR) (hh : 0 < hR) (hz0 : 0 ≤ zSpan) (hz1 : zSpan ≤ hR)
    (hcone : r2 * hR * hR ≤ (radR * zSpan) * (radR * zSpan)) :
    r2 ≤ radR * radR := by
  have hrz_nn : 0 ≤ radR * zSpan := Rat.mul_nonneg hrad hz0
  have hrh_nn : 0 ≤ radR * hR := Rat.mul_nonneg hrad (by grind)
  have hrz_le : radR * zSpan ≤ radR * hR := by
    have := Rat.mul_nonneg hrad (show 0 ≤ hR - zSpan by grind)
    grind
  have hsq : (radR * zSpan) * (radR * zSpan) ≤ (radR * hR) * (radR * hR) :=
    rat_sq_le_of_mul_le hrz_nn hrh_nn hrz_le
  have hh2 : 0 < hR * hR := Rat.mul_pos hh hh
  by_cases hgt : radR * radR < r2
  · have hmul : (radR * radR) * (hR * hR) < r2 * (hR * hR) := by
      have := Rat.mul_pos (show 0 < r2 - radR * radR by grind) hh2
      grind
    have heq1 : (radR * radR) * (hR * hR) = (radR * hR) * (radR * hR) := by grind
    have heq2 : r2 * (hR * hR) = r2 * hR * hR := by grind
    grind
  · grind

/-- Every point inside a cutter or conical-tip drill lies inside the enveloping cylinder
    `z ≥ effectiveTipZ` and `(x - tx)^2 + (y - ty)^2 ≤ rad^2`. -/
theorem UnderSupportOp.containsPoint_implies_cylinder (op : UnderSupportOp)
    (hrad : 0 ≤ op.rad) (hcone : 0 ≤ op.coneHeight) (x y z : Rat)
    (hpt : op.containsPoint x y z) :
    ((op.effectiveTipZ + 0 : Int) : Rat) ≤ z ∧
    (x - (op.tx : Rat)) * (x - (op.tx : Rat)) + (y - (op.ty : Rat)) * (y - (op.ty : Rat)) ≤
      ((op.rad * op.rad : Int) : Rat) := by
  unfold Micron at *
  have hradR : (0 : Rat) ≤ (op.rad : Rat) := Rat.intCast_le_intCast.mpr hrad
  have hradSq : ((op.rad * op.rad : Int) : Rat) = (op.rad : Rat) * (op.rad : Rat) :=
    Rat.intCast_mul op.rad op.rad
  have hadd0 : op.effectiveTipZ + 0 = op.effectiveTipZ := by simp
  rw [hadd0, hradSq]
  cases hk : op.kind with
  | cutter r =>
    unfold UnderSupportOp.containsPoint at hpt
    rw [hk] at hpt
    dsimp only at hpt
    have htip : op.effectiveTipZ = op.zProgrammed := by
      unfold UnderSupportOp.effectiveTipZ UnderSupportOp.coneHeight
      rw [hk]; simp
    have hradEq : op.rad = r := by unfold UnderSupportOp.rad; rw [hk]
    rw [hradEq] at hpt
    rw [htip, hradEq]
    exact hpt
  | drill r h =>
    unfold UnderSupportOp.containsPoint at hpt
    rw [hk] at hpt
    dsimp only at hpt
    have hradEq : op.rad = r := by unfold UnderSupportOp.rad; rw [hk]
    have hconeEq : op.coneHeight = h := by unfold UnderSupportOp.coneHeight; rw [hk]
    have hconeNN : 0 ≤ h := by rw [← hconeEq]; exact hcone
    unfold Micron at *
    by_cases hh0 : h ≤ 0
    · have hhzero : h = 0 := by omega
      rw [ite_eq_left hh0] at hpt
      rw [hradEq] at hpt
      rw [hradEq]
      exact hpt
    · have hhpos : 0 < h := by omega
      rw [ite_eq_right hh0] at hpt
      have htipDef : op.effectiveTipZ = op.zProgrammed - h := by
        unfold UnderSupportOp.effectiveTipZ UnderSupportOp.coneHeight
        rw [hk]
      unfold Micron at *
      have htipLeProg : ((op.effectiveTipZ : Int) : Rat) ≤ ((op.zProgrammed : Int) : Rat) := by
        apply Rat.intCast_le_intCast.mpr
        omega
      rcases hpt with ⟨hzLo, hzHi, hconeIneq⟩ | ⟨hzProg, hr2⟩
      · refine ⟨hzLo, ?_⟩
        have hhR : (0 : Rat) < ((h : Int) : Rat) := Rat.intCast_lt_intCast.mpr hhpos
        have hzSpan0 : 0 ≤ z - ((op.effectiveTipZ : Int) : Rat) := by grind
        have hzSpan1 : z - ((op.effectiveTipZ : Int) : Rat) ≤ ((h : Int) : Rat) := by
          have hdiff : ((op.zProgrammed : Int) : Rat) - ((op.effectiveTipZ : Int) : Rat) = ((h : Int) : Rat) := by
            rw [htipDef, Rat.intCast_sub]; grind
          grind
        rw [hradEq] at hconeIneq ⊢
        exact rat_cone_rad_le (by rw [← hradEq]; exact hradR) hhR hzSpan0 hzSpan1 hconeIneq
      · refine ⟨by grind, ?_⟩
        rw [hradEq] at hr2
        rw [hradEq]
        exact hr2

structure UnderSupportViolation where
  lineNo      : Nat
  supportName : String
  detail      : String
  deriving Repr, DecidableEq

/-- Pure-functional checker verifying every cutter/drill op clears all under-part parallels & risers. -/
def checkOpAgainstSupports (supports : List KeepOutBox) (op : UnderSupportOp) :
    List UnderSupportViolation :=
  if decide (op.rad < 0) || decide (op.coneHeight < 0) then
    [{ lineNo := op.lineNo, supportName := "tool_params"
       detail := "Negative tool radius or drill cone height rejected fail-closed." }]
  else
    match findHolderKeepOutCollision supports op.tx op.ty op.effectiveTipZ op.rad 0 with
    | some sname =>
      [{ lineNo := op.lineNo, supportName := sname
         detail := s!"Tool tip (effective Z={op.effectiveTipZ}um) collides with under-part support '{sname}'." }]
    | none => []

def checkUnderSupports (supports : List KeepOutBox) :
    List UnderSupportOp → List UnderSupportViolation
  | []      => []
  | o :: os => checkOpAgainstSupports supports o ++ checkUnderSupports supports os

/-- **Theorem 2.1 (`underSupports_sound`)**:
    Whenever `checkUnderSupports supports ops = []`, EVERY cutter tip and EVERY twist drill
    (including its full conical drill point!) strictly clears every under-part parallel / riser
    keep-out box `sup ∈ supports` (`¬ sup.containsR x y z`). -/
theorem underSupports_sound (supports : List KeepOutBox) (ops : List UnderSupportOp)
    (h : checkUnderSupports supports ops = []) :
    ∀ op ∈ ops, ∀ sup ∈ supports, ∀ x y z : Rat,
      op.containsPoint x y z → ¬ sup.containsR x y z := by
  induction ops with
  | nil =>
    intro _ hm
    cases hm
  | cons op rest ih =>
    unfold checkUnderSupports at h
    rw [list_append_eq_nil_ms] at h
    intro o ho sup hsup x y z hpt
    rcases List.mem_cons.mp ho with rfl | hrest
    · have hop := h.1
      unfold checkOpAgainstSupports at hop
      by_cases hbad : (decide (o.rad < 0) || decide (o.coneHeight < 0)) = true
      · rw [ite_eq_left hbad] at hop; cases hop
      · rw [ite_eq_right hbad] at hop
        simp only [Bool.or_eq_true, decide_eq_true_eq, not_or] at hbad
        unfold Micron at *
        have hrad : 0 ≤ o.rad := Int.not_lt.mp hbad.1
        have hcone : 0 ≤ o.coneHeight := Int.not_lt.mp hbad.2
        cases hcol : findHolderKeepOutCollision supports o.tx o.ty o.effectiveTipZ o.rad 0 with
        | some _ => rw [hcol] at hop; cases hop
        | none =>
          have hAll := findHolderKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ hcol
          have ⟨hz, hr2⟩ := UnderSupportOp.containsPoint_implies_cylinder o hrad hcone x y z hpt
          exact hAll sup hsup x y z hz hr2
    · exact ih h.2 o hrest sup hsup x y z hpt

/-- **Theorem 2.2 (`through_drill_cone_crashes_if_above_parallel`)**:
    Even when a through-drill's full-diameter depth `zFull` equals or exceeds `sup.zMax`
    (the parallel top face), if the drill center `(tx, ty)` lies over the parallel footprint
    and `sup.zMin + coneHeight ≤ zFull ≤ sup.zMax + coneHeight` with `coneHeight > 0`,
    the drill's conical tip `(tx, ty, zFull - coneHeight)` penetrates INSIDE the parallel `sup`! -/
theorem through_drill_cone_crashes_if_above_parallel
    (sup : KeepOutBox) (tx ty zFull coneHeight : Micron)
    (hcone : coneHeight > 0)
    (hxy : sup.xMin ≤ tx ∧ tx ≤ sup.xMax ∧ sup.yMin ≤ ty ∧ ty ≤ sup.yMax)
    (hzLo : sup.zMin + coneHeight ≤ zFull)
    (hzHi : zFull ≤ sup.zMax + coneHeight) :
    let zTip := zFull - coneHeight
    zTip < zFull ∧ sup.contains tx ty zTip := by
  unfold Micron at *
  refine ⟨by omega, ?_⟩
  unfold KeepOutBox.contains
  let zmin : Int := sup.zMin
  let zmax : Int := sup.zMax
  have hzLo' : zmin + coneHeight ≤ zFull := hzLo
  have hzHi' : zFull ≤ zmax + coneHeight := hzHi
  have hzTipLo : zmin ≤ zFull - coneHeight := by omega
  have hzTipHi : zFull - coneHeight ≤ zmax := by omega
  exact ⟨hxy.1, hxy.2.1, hxy.2.2.1, hxy.2.2.2, hzTipLo, hzTipHi⟩

end UnderPartParallels

-- ============================================================================
-- SECTION 3: 5-AXIS `G68.2` / `G43.4` SAFE-RETRACT ORDERING THEOREM
-- ============================================================================

section FiveAxisRetractOrdering

/-- A 5-axis rotary re-orientation event (`G68.2` / `G254` / `CYCLE800` / `OO88` TWP activation,
    3+2 non-RTCP rotary indexing, or `G43.4` / `G234` / `TRAORI` / `G169` RTCP rapid rotary move). -/
def isFiveAxisReorient (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  r.block.isTwpOn = true ∨
  (r.block.isMotionBlock cfg.dialect = true ∧
   r.block.hasRotaryAxis = true ∧
   (r.pre.rtcpActive = false ∨ updateMill5Motion r.pre.motion r.block = .rapid))

/-- Executable boolean version of `Mill5SafeRetract`. -/
def mill5SafeRetractB (cfg : Mill5Config) (st : Mill5State) : Bool :=
  st.zAtHome || decide (st.curZ ≥ cfg.safeRotaryZ)

theorem mill5SafeRetractB_eq_true_iff (cfg : Mill5Config) (st : Mill5State) :
    mill5SafeRetractB cfg st = true ↔ Mill5SafeRetract cfg st := by
  unfold mill5SafeRetractB Mill5SafeRetract
  simp only [Bool.or_eq_true, decide_eq_true_eq]

/-- An explicit Z-retract block (machine Z-home retract, linear/rapid `Z >= safeRotaryZ`,
    or canned cycle `R >= safeRotaryZ`). -/
def isZRetractBlock (cfg : Mill5Config) (b : Mill5Block) : Prop :=
  b.isZHomeRetract cfg.dialect = true ∨
  (∃ zv, b.z = some zv ∧ zv ≥ cfg.safeRotaryZ) ∨
  (∃ rv, b.r = some rv ∧ rv ≥ cfg.safeRotaryZ)

private theorem exists_bool_transition (f : Nat → Bool) (i j : Nat)
    (hij : i < j) (hfi : f i = false) (hfj : f j = true) :
    ∃ k : Nat, i ≤ k ∧ k < j ∧ f k = false ∧ f (k + 1) = true := by
  induction j with
  | zero => omega
  | succ j' ih =>
    by_cases heq : i = j'
    · subst heq
      exact ⟨i, Nat.le_refl i, Nat.lt_succ_self i, hfi, hfj⟩
    · have hij' : i < j' := by omega
      cases hfj' : f j' with
      | true =>
        have ⟨k, hik, hkj, hfk, hfk1⟩ := ih hij' hfj'
        exact ⟨k, hik, by omega, hfk, hfk1⟩
      | false =>
        exact ⟨j', by omega, Nat.lt_succ_self j', hfj', hfj⟩

private theorem execMill5Trace_length (cfg : Mill5Config) (st : Mill5State)
    (prog : List Mill5Block) :
    (execMill5Trace cfg st prog).length = prog.length := by
  induction prog generalizing st with
  | nil => rfl
  | cons _ _ ih => simp [execMill5Trace, ih]

private theorem execMill5Trace_pre_succ (cfg : Mill5Config) (st : Mill5State)
    (prog : List Mill5Block) (k : Nat)
    (hk : k + 1 < (execMill5Trace cfg st prog).length) :
    (execMill5Trace cfg st prog)[k + 1].pre = (execMill5Trace cfg st prog)[k].post := by
  induction prog generalizing st k with
  | nil => simp [execMill5Trace] at hk
  | cons b bs ih =>
    cases k with
    | zero =>
      cases bs with
      | nil => simp [execMill5Trace] at hk
      | cons b2 bs2 =>
        simp [execMill5Trace]
    | succ k' =>
      simp only [execMill5Trace, List.getElem_cons_succ]
      have hk' : k' + 1 < (execMill5Trace cfg (stepMill5 cfg st b) bs).length := by
        simp only [execMill5Trace, List.length_cons] at hk
        omega
      exact ih (stepMill5 cfg st b) k' hk'

private theorem option_getD_none {α : Type} (d : α) : Option.getD none d = d := rfl
private theorem option_getD_some {α : Type} (a d : α) : Option.getD (some a) d = a := rfl

private theorem stepMill5_retract_transition (cfg : Mill5Config) (r : Mill5StepRecord)
    (hstep : r.post = stepMill5 cfg r.pre r.block)
    (hsafe : Mill5RotaryIndexSafe cfg r)
    (hpre : ¬ Mill5SafeRetract cfg r.pre)
    (hpost : Mill5SafeRetract cfg r.post) :
    isZRetractBlock cfg r.block := by
  have hpreHome : r.pre.zAtHome = false := by
    cases h : r.pre.zAtHome with
    | false => rfl
    | true => exact absurd (Or.inl h) hpre
  have hpreZ : r.pre.curZ < cfg.safeRotaryZ := by
    by_cases hge : r.pre.curZ ≥ cfg.safeRotaryZ
    · exact absurd (Or.inr hge) hpre
    · exact Int.not_le.mp hge
  rw [hstep] at hpost
  unfold stepMill5 at hpost
  dsimp only at hpost
  unfold Mill5SafeRetract at hpost
  dsimp only at hpost
  by_cases h1 : r.block.isMachineCoordMove cfg.dialect = true
  · rw [ite_eq_left h1] at hpost
    by_cases h1z : r.block.isZHomeRetract cfg.dialect = true
    · exact Or.inl h1z
    · rw [ite_eq_right h1z] at hpost
      rcases hpost with hzHome | hzGe
      · rw [hpreHome] at hzHome; cases hzHome
      · exfalso; exact (Int.not_lt.mpr hzGe) hpreZ
  · rw [ite_eq_right h1] at hpost
    by_cases h2 : (r.block.hasM 6 || r.block.isProgramEnd cfg.dialect || r.block.transOn || r.block.transOff ||
        r.block.siemensMcallDrill || r.block.siemensMcallTap || r.block.siemensMcallOff) = true
    · rw [ite_eq_left h2] at hpost
      rcases hpost with hzHome | hzGe
      · rw [hpreHome] at hzHome; cases hzHome
      · exfalso; exact (Int.not_lt.mpr hzGe) hpreZ
    · rw [ite_eq_right h2] at hpost
      by_cases h3 : r.block.isTwpOn = true
      · exact absurd (hsafe.1 h3).1 hpre
      · rw [ite_eq_right h3] at hpost
        by_cases h4 : r.block.isTwpOff = true
        · rw [ite_eq_left h4] at hpost
          rcases hpost with hzHome | hzGe
          · rw [hpreHome] at hzHome; cases hzHome
          · exfalso; exact (Int.not_lt.mpr hzGe) hpreZ
        · rw [ite_eq_right h4] at hpost
          by_cases h5 : (r.block.isCannedCycle ||
              (r.pre.cannedActive && !r.block.hasG 80 && r.block.hasLateralAxis)) = true
          · rw [ite_eq_left h5] at hpost
            rcases hpost with hzHome | hzGe
            · cases hzHome
            · cases hr : r.block.r with
              | none =>
                rw [hr, option_getD_none] at hzGe
                exfalso; exact (Int.not_lt.mpr hzGe) hpreZ
              | some rv =>
                rw [hr, option_getD_some] at hzGe
                exact Or.inr (Or.inr ⟨rv, hr, hzGe⟩)
          · rw [ite_eq_right h5] at hpost
            by_cases h6 : r.block.siemensCycle = true
            · rw [ite_eq_left h6] at hpost
              rcases hpost with hzHome | hzGe
              · cases hzHome
              · exfalso; exact (Int.not_lt.mpr hzGe) hpreZ
            · rw [ite_eq_right h6] at hpost
              by_cases h7 : (r.block.hasLinearAxis || r.block.hasRotaryAxis) = true
              · rw [ite_eq_left h7] at hpost
                rcases hpost with hzHome | hzGe
                · cases hbz : r.block.z.isSome <;> simp [hbz, hpreHome] at hzHome
                · cases hz : r.block.z with
                  | none =>
                    rw [hz, option_getD_none] at hzGe
                    exfalso; exact (Int.not_lt.mpr hzGe) hpreZ
                  | some zv =>
                    rw [hz, option_getD_some] at hzGe
                    exact Or.inr (Or.inl ⟨zv, hz, hzGe⟩)
              · rw [ite_eq_right h7] at hpost
                rcases hpost with hzHome | hzGe
                · rw [hpreHome] at hzHome; cases hzHome
                · exfalso; exact (Int.not_lt.mpr hzGe) hpreZ

private theorem execMill5Trace_step_eq (cfg : Mill5Config) (st : Mill5State)
    (prog : List Mill5Block) (k : Nat)
    (hk : k < (execMill5Trace cfg st prog).length) :
    (execMill5Trace cfg st prog)[k].post =
      stepMill5 cfg (execMill5Trace cfg st prog)[k].pre (execMill5Trace cfg st prog)[k].block := by
  induction prog generalizing st k with
  | nil => simp [execMill5Trace] at hk
  | cons b bs ih =>
    cases k with
    | zero => rfl
    | succ k' =>
      simp only [execMill5Trace, List.getElem_cons_succ]
      have hk' : k' < (execMill5Trace cfg (stepMill5 cfg st b) bs).length := by
        simp only [execMill5Trace, List.length_cons] at hk
        omega
      exact ih (stepMill5 cfg st b) k' hk'

/-- **Theorem 3.1 (`fiveAxis_retract_before_reorient_ordering`)**:
    In any 5-axis program accepted by `checkMill5Program`, if at step `i` the tool is at cut
    depth below safe rotary clearance (`zAtHome = false ∧ curZ < safeRotaryZ`), and at any later
    step `j > i` a `G68.2` TWP activation, 3+2 rotary index, or `G43.4` RTCP rapid re-orientation
    occurs, then:
    1. At step `j`, the pre-state already satisfies `Mill5SafeRetract cfg tr[j].pre`; AND
    2. There exists a strictly intermediate step `k` (`i < k ∧ k < j`) where the tool transitioned
       from unsafe Z to `Mill5SafeRetract` via an explicit Z-retract block `isZRetractBlock`. -/
theorem fiveAxis_retract_before_reorient_ordering
    (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n)
    (i j : Nat) (hij : i < j)
    (hj : j < (execMill5Trace cfg initMill5State prog).length)
    (hdepth : (execMill5Trace cfg initMill5State prog)[i].post.zAtHome = false ∧
              (execMill5Trace cfg initMill5State prog)[i].post.curZ < cfg.safeRotaryZ)
    (hreorient : isFiveAxisReorient cfg (execMill5Trace cfg initMill5State prog)[j]) :
    Mill5SafeRetract cfg (execMill5Trace cfg initMill5State prog)[j].pre ∧
    ∃ (k : Nat) (hk : k < (execMill5Trace cfg initMill5State prog).length),
      i < k ∧ k < j ∧
      ¬ Mill5SafeRetract cfg (execMill5Trace cfg initMill5State prog)[k].pre ∧
      Mill5SafeRetract cfg (execMill5Trace cfg initMill5State prog)[k].post ∧
      isZRetractBlock cfg (execMill5Trace cfg initMill5State prog)[k].block := by
  let tr := execMill5Trace cfg initMill5State prog
  have hj_tr : j < tr.length := hj
  have hdepth_tr : tr[i].post.zAtHome = false ∧ tr[i].post.curZ < cfg.safeRotaryZ := hdepth
  have hrotJ : Mill5RotaryIndexSafe cfg tr[j] :=
    mill5_soundness_rotary_index_safety cfg prog n hacc tr[j] (List.getElem_mem hj)
  have hjRetract : Mill5SafeRetract cfg tr[j].pre := by
    rcases hreorient with htwp | ⟨hmot, hrot, hmode⟩
    · exact (hrotJ.1 htwp).1
    · rcases hmode with hrtcpF | hrap
      · exact ((hrotJ.2.2 hmot hrot).2.1 hrtcpF).1
      · by_cases hrtcp : tr[j].pre.rtcpActive = true
        · exact ((hrotJ.2.2 hmot hrot).2.2 hrtcp hrap).1
        · have hrtcpF : tr[j].pre.rtcpActive = false := by
            cases hr : tr[j].pre.rtcpActive with
            | false => rfl
            | true => exact absurd hr hrtcp
          exact ((hrotJ.2.2 hmot hrot).2.1 hrtcpF).1
  have hi1Lt : i + 1 ≤ j := hij
  have hi1Len : i + 1 < tr.length := by omega
  have hi1Pre : tr[i + 1].pre = tr[i].post := execMill5Trace_pre_succ cfg initMill5State prog i hi1Len
  have hnotSafeI1 : ¬ Mill5SafeRetract cfg tr[i + 1].pre := by
    rw [hi1Pre]
    intro hsafe
    rcases hsafe with hh | hz
    · rw [hdepth_tr.1] at hh; cases hh
    · exact (Int.not_lt.mpr hz) hdepth_tr.2
  by_cases hi1EqJ : i + 1 = j
  · exfalso
    have hnotSafeJ : ¬ Mill5SafeRetract cfg tr[j].pre := by
      simpa [hi1EqJ] using hnotSafeI1
    exact hnotSafeJ hjRetract
  · have hi1LtJ : i + 1 < j := by omega
    let f : Nat → Bool := fun idx =>
      if h : idx < tr.length then mill5SafeRetractB cfg tr[idx].pre else false
    have hfi1 : f (i + 1) = false := by
      dsimp only [f]
      rw [dite_eq_left hi1Len]
      cases hb : mill5SafeRetractB cfg tr[i + 1].pre with
      | false => rfl
      | true => exact absurd ((mill5SafeRetractB_eq_true_iff cfg tr[i + 1].pre).mp hb) hnotSafeI1
    have hfj : f j = true := by
      dsimp only [f]
      rw [dite_eq_left hj]
      exact (mill5SafeRetractB_eq_true_iff cfg tr[j].pre).mpr hjRetract
    have ⟨k, hik, hkj, hfk, hfk1⟩ := exists_bool_transition f (i + 1) j hi1LtJ hfi1 hfj
    have hkLen : k < tr.length := by omega
    have hk1Len : k + 1 < tr.length := by omega
    have hkPreNot : ¬ Mill5SafeRetract cfg tr[k].pre := by
      dsimp only [f] at hfk
      rw [dite_eq_left hkLen] at hfk
      intro hs
      have hbt := (mill5SafeRetractB_eq_true_iff cfg tr[k].pre).mpr hs
      rw [hbt] at hfk; cases hfk
    have hkPost : Mill5SafeRetract cfg tr[k].post := by
      dsimp only [f] at hfk1
      rw [dite_eq_left hk1Len] at hfk1
      have hsucc := execMill5Trace_pre_succ cfg initMill5State prog k hk1Len
      rw [← hsucc]
      exact (mill5SafeRetractB_eq_true_iff cfg tr[k + 1].pre).mp hfk1
    have hrotK : Mill5RotaryIndexSafe cfg tr[k] :=
      mill5_soundness_rotary_index_safety cfg prog n hacc tr[k] (List.getElem_mem hkLen)
    have hstepK := execMill5Trace_step_eq cfg initMill5State prog k hkLen
    have hzRet : isZRetractBlock cfg tr[k].block :=
      stepMill5_retract_transition cfg tr[k] hstepK hrotK hkPreNot hkPost
    exact ⟨hjRetract, k, hkLen, by omega, hkj, hkPreNot, hkPost, hzRet⟩

end FiveAxisRetractOrdering

-- ============================================================================
-- SECTION 4: CONCRETE KERNEL-CHECKED WITNESSES
-- ============================================================================

section MultiStageWitnesses

def witnessStage1Clamp : StageClampSpec :=
  { name := "op1_left"
    bodyBox := { name := "op1_left", xMin := -130000, xMax := -100000, yMin := -20000, yMax := 20000, zMin := 0, zMax := 18000 }
    studBox? := some { name := "op1_left_stud", xMin := -126000, xMax := -104000, yMin := -11000, yMax := 11000, zMin := 0, zMax := 48000 } }

def witnessStage2Clamp : StageClampSpec :=
  { name := "op2_front"
    bodyBox := { name := "op2_front", xMin := -20000, xMax := 20000, yMin := -110000, yMax := -80000, zMin := 0, zMax := 18000 }
    studBox? := none }

def witnessStages : List WorkholdingStage :=
  [ { index := 0, name := "Stage1", clamps := [witnessStage1Clamp] }
  , { index := 1, name := "Stage2", clamps := [witnessStage2Clamp] } ]

/-- A traverse at `Z = 25 mm` clears the `18 mm` clamp body yet clips the `48 mm` protruding stud,
    whereas retracting to `Z = 50 mm > stud_z_top` clears both; Stages 1 & 2 are XY-disjoint! -/
theorem witness_multiStage_stud_and_disjoint :
    (checkStageMoves witnessStages
      [{ lineNo := 10, stageIdx := 0, isRapid := true, x0 := -140000, y0 := 0, z0 := 25000, x1 := -80000, y1 := 0, z1 := 25000 }]).isEmpty = false ∧
    checkStageMoves witnessStages
      [{ lineNo := 10, stageIdx := 0, isRapid := true, x0 := -140000, y0 := 0, z0 := 50000, x1 := -80000, y1 := 0, z1 := 50000 }] = [] ∧
    stagesDisjointXYB { index := 0, name := "Stage1", clamps := [witnessStage1Clamp] }
                      { index := 1, name := "Stage2", clamps := [witnessStage2Clamp] } = true := by
  decide

def witnessParallelLeft : KeepOutBox :=
  { name := "parallel_left", xMin := -40000, xMax := -25000, yMin := -50000, yMax := 50000, zMin := -45000, zMax := -20000 }

/-- A Ø10 mm drill (`rad = 5 mm`, `coneHeight = 3 mm`) drilling full diameter to `Z = -19 mm`
    directly over `parallel_left` (`zMax = -20 mm`) crashes its conical tip (`-22 mm`) into the parallel,
    whereas shifting X to `0` or stopping at `Z = -16 mm` (tip `-19 mm > -20 mm`) is accepted! -/
theorem witness_parallel_drill_cone_check :
    (checkUnderSupports [witnessParallelLeft]
      [{ lineNo := 5, tx := -32000, ty := 0, zProgrammed := -19000, kind := .drill 5000 3000 }]).isEmpty = false ∧
    checkUnderSupports [witnessParallelLeft]
      [{ lineNo := 5, tx := -32000, ty := 0, zProgrammed := -16000, kind := .drill 5000 3000 }] = [] ∧
    checkUnderSupports [witnessParallelLeft]
      [{ lineNo := 5, tx := 0, ty := 0, zProgrammed := -25000, kind := .drill 5000 3000 }] = [] := by
  decide

end MultiStageWitnesses

end ClearNCProofs.MultiStageSafety
