/-
  ClearNC Formally Verified CNC Safety Gatekeeper ("Proof-Carrying G-Code")
  =========================================================================
  Pure Lean 4 (no Mathlib, zero `sorry`, zero custom axioms, zero `partial`)
  formalization of:
  1. Exact integer micron (1 unit = 1 um = 0.001 mm) CNC geometry, axis travel
     limits, and chuck / vise / clamp keep-out zones.
  2. Independent operational semantics (`stepLathe`, `execLatheTrace`, `stepMill3`,
     `execMill3Trace`) for 2-axis CNC turning (Syntec 22TA / Fanuc ISO) and
     3-axis VMC milling (Mitsubishi M80 / Fanuc ISO) modal controllers.
  3. Executable safety gatekeepers (`checkLatheProgram`, `checkMill3Program`)
     returning either `.accept n` or a pinpoint `SafetyViolation`.
  4. Machine-checked soundness theorems (by induction over arbitrary-length
     G-code programs) proving that whenever the gatekeeper returns `.accept`:
     - No rapid (`G00`) move ever enters chuck/vise/clamp keep-out zones or
       plunges below clearance into uncut stock/envelope.
     - Turning CSS (`G96`) is NEVER active without a valid prior max-RPM clamp
       (`G50 S...`) within machine RPM limits.
     - Lathe turret tool change (`Txxoo`) NEVER happens inside the unsafe
       envelope or while TNRC (`G41`/`G42`) is active.
     - Coordinate rotation (`G68`) is NEVER leaked across a tool change (`M06`)
       or left active at program end (`M30`/`M02`).
     - Every commanded motion stays within configured machine axis travel limits.
     - Milling cuts (`G01`/`G02`/`G03`/`G84`) always have active `G43` tool-length
       compensation, running spindle, and `G90` absolute mode.
  5. Concrete non-vacuity & crash-rejection witness theorems verified by the kernel.
-/

namespace ClearNCProofs.SafetyGate

/-! ## 1. Exact Micron Units, Axis Travel Bounds & Keep-Out Volumes -/

/-- Coordinate unit: 1 Micron = 0.001 mm (standard Fanuc/Mitsubishi/Syntec IS-B resolution). -/
abbrev Micron := Int

/-- Spindle speed in revolutions per minute (RPM). -/
abbrev Rpm := Int

/-- Machine axis travel envelope in microns. -/
structure AxisBounds where
  xMin : Micron
  xMax : Micron
  yMin : Micron
  yMax : Micron
  zMin : Micron
  zMax : Micron
  deriving Repr, DecidableEq

/-- Mathematical predicate: point `(x, y, z)` lies within machine travel bounds. -/
def AxisBounds.contains (b : AxisBounds) (x y z : Micron) : Prop :=
  b.xMin ≤ x ∧ x ≤ b.xMax ∧
  b.yMin ≤ y ∧ y ≤ b.yMax ∧
  b.zMin ≤ z ∧ z ≤ b.zMax

/-- Executable boolean check for axis travel bounds. -/
def AxisBounds.containsB (b : AxisBounds) (x y z : Micron) : Bool :=
  decide (b.xMin ≤ x) && decide (x ≤ b.xMax) &&
  decide (b.yMin ≤ y) && decide (y ≤ b.yMax) &&
  decide (b.zMin ≤ z) && decide (z ≤ b.zMax)

theorem AxisBounds.containsB_eq_true_iff (b : AxisBounds) (x y z : Micron) :
    b.containsB x y z = true ↔ b.contains x y z := by
  simp only [AxisBounds.containsB, AxisBounds.contains, Bool.and_eq_true, decide_eq_true_eq, and_assoc]

/-- Axis-aligned 3D keep-out box (strap clamp, vise jaw, chuck body, fixture obstacle). -/
structure KeepOutBox where
  name : String
  xMin : Micron
  xMax : Micron
  yMin : Micron
  yMax : Micron
  zMin : Micron
  zMax : Micron
  deriving Repr, DecidableEq

/-- Mathematical predicate: point `(x, y, z)` lies inside a keep-out box. -/
def KeepOutBox.contains (box : KeepOutBox) (x y z : Micron) : Prop :=
  box.xMin ≤ x ∧ x ≤ box.xMax ∧
  box.yMin ≤ y ∧ y ≤ box.yMax ∧
  box.zMin ≤ z ∧ z ≤ box.zMax

/-- Executable boolean test for keep-out box membership. -/
def KeepOutBox.containsB (box : KeepOutBox) (x y z : Micron) : Bool :=
  decide (box.xMin ≤ x) && decide (x ≤ box.xMax) &&
  decide (box.yMin ≤ y) && decide (y ≤ box.yMax) &&
  decide (box.zMin ≤ z) && decide (z ≤ box.zMax)

theorem KeepOutBox.containsB_eq_true_iff (box : KeepOutBox) (x y z : Micron) :
    box.containsB x y z = true ↔ box.contains x y z := by
  simp only [KeepOutBox.containsB, KeepOutBox.contains, Bool.and_eq_true, decide_eq_true_eq, and_assoc]

/-- Mathematical predicate: point `(x, y, z)` avoids every keep-out box in `boxes`. -/
def outsideAllKeepOuts (boxes : List KeepOutBox) (x y z : Micron) : Prop :=
  ∀ box ∈ boxes, ¬ box.contains x y z

/-- Find the first keep-out box colliding with `(x, y, z)`, if any. -/
def findKeepOutCollision (boxes : List KeepOutBox) (x y z : Micron) : Option String :=
  match boxes with
  | [] => none
  | box :: rest =>
    if box.containsB x y z then some box.name
    else findKeepOutCollision rest x y z

theorem findKeepOutCollision_eq_none_iff (boxes : List KeepOutBox) (x y z : Micron) :
    findKeepOutCollision boxes x y z = none ↔ outsideAllKeepOuts boxes x y z := by
  induction boxes with
  | nil =>
    simp [findKeepOutCollision, outsideAllKeepOuts]
  | cons box rest ih =>
    simp only [findKeepOutCollision, outsideAllKeepOuts, List.mem_cons]
    constructor
    · intro h b hb
      cases hbox : box.containsB x y z with
      | true =>
        rw [hbox] at h
        simp at h
      | false =>
        rw [hbox] at h
        simp at h
        rcases hb with rfl | hmem
        · intro hcont
          have htrue := (KeepOutBox.containsB_eq_true_iff b x y z).mpr hcont
          rw [hbox] at htrue
          cases htrue
        · exact (ih.mp h) b hmem
    · intro hall
      have hnot : ¬ box.contains x y z := hall box (Or.inl rfl)
      have hfalse : box.containsB x y z = false := by
        cases hc : box.containsB x y z with
        | false => rfl
        | true =>
          exfalso
          exact hnot ((KeepOutBox.containsB_eq_true_iff box x y z).mp hc)
      rw [hfalse]
      simp only [Bool.false_eq_true, ↓reduceIte]
      apply ih.mpr
      intro b hmem
      exact hall b (Or.inr hmem)

/-- Linear interpolation along 1D coordinate segment `p0 -> p1` at `t ∈ [0, 1]` over exact `Rat`. -/
def segCoord (p0 p1 : Micron) (t : Rat) : Rat :=
  (p0 : Rat) + t * ((p1 : Rat) - (p0 : Rat))

/-- Mathematical predicate: exact rational 3D point `(x, y, z)` lies inside `box`. -/
def KeepOutBox.containsR (box : KeepOutBox) (x y z : Rat) : Prop :=
  (box.xMin : Rat) ≤ x ∧ x ≤ (box.xMax : Rat) ∧
  (box.yMin : Rat) ≤ y ∧ y ≤ (box.yMax : Rat) ∧
  (box.zMin : Rat) ≤ z ∧ z ≤ (box.zMax : Rat)

/-- Mathematical predicate: the ENTIRE 3D straight-line rapid segment from `(x0, y0, z0)`
    to `(x1, y1, z1)` clears `box` at every intermediate parameter `t ∈ [0, 1]` mid-flight. -/
def KeepOutBox.segmentClears (box : KeepOutBox) (x0 y0 z0 x1 y1 z1 : Micron) : Prop :=
  ∀ t : Rat, 0 ≤ t → t ≤ 1 →
    ¬ box.containsR (segCoord x0 x1 t) (segCoord y0 y1 t) (segCoord z0 z1 t)

/-- Mathematical predicate: the entire 3D straight-line segment clears EVERY keep-out box. -/
def segmentClearsAllKeepOuts (boxes : List KeepOutBox) (x0 y0 z0 x1 y1 z1 : Micron) : Prop :=
  ∀ box ∈ boxes, box.segmentClears x0 y0 z0 x1 y1 z1

/-- Exact integer 1D Kay-Kajiya slab interval `{ t ∈ [0, 1] | bMin <= p0 + t*(p1 - p0) <= bMax }`
    represented as `some (lo, hi, d)` with `d > 0` encoding `[lo/d, hi/d] ⊆ [0, 1]`.
    100% pure integer arithmetic (zero `Rat` division, reduces instantly under `decide`/`rfl`). -/
def axisSlabInt (p0 p1 bMin bMax : Micron) : Option (Int × Int × Int) :=
  if p1 == p0 then
    if decide (bMin ≤ p0) && decide (p0 ≤ bMax) then some (0, 1, 1) else none
  else if p1 > p0 then
    let d  := p1 - p0
    let lo := max 0 (bMin - p0)
    let hi := min d (bMax - p0)
    if decide (lo ≤ hi) then some (lo, hi, d) else none
  else
    let d  := p0 - p1
    let lo := max 0 (p0 - bMax)
    let hi := min d (p0 - bMin)
    if decide (lo ≤ hi) then some (lo, hi, d) else none

/-- Exact executable 3D segment-vs-AABB intersection test using pure integer cross-multiplied
    1D Helly overlap of the X, Y, Z slab intervals (zero floating point, zero approximation). -/
def KeepOutBox.segmentIntersectsB (box : KeepOutBox) (x0 y0 z0 x1 y1 z1 : Micron) : Bool :=
  match axisSlabInt x0 x1 box.xMin box.xMax,
        axisSlabInt y0 y1 box.yMin box.yMax,
        axisSlabInt z0 z1 box.zMin box.zMax with
  | some (ax0, ax1, ad), some (by0, by1, bd), some (cz0, cz1, cd) =>
    decide (ax0 * bd ≤ by1 * ad) && decide (by0 * ad ≤ ax1 * bd) &&
    decide (ax0 * cd ≤ cz1 * ad) && decide (cz0 * ad ≤ ax1 * cd) &&
    decide (by0 * cd ≤ cz1 * bd) && decide (cz0 * bd ≤ by1 * cd)
  | _, _, _ => false

/-- Find the first keep-out box pierced anywhere along the 3D straight-line segment `P0 -> P1`. -/
def findSegmentKeepOutCollision (boxes : List KeepOutBox)
    (x0 y0 z0 x1 y1 z1 : Micron) : Option String :=
  match boxes with
  | [] => none
  | box :: rest =>
    if box.segmentIntersectsB x0 y0 z0 x1 y1 z1 then some box.name
    else findSegmentKeepOutCollision rest x0 y0 z0 x1 y1 z1

private theorem axisSlabInt_sound (p0 p1 bMin bMax : Micron) (t : Rat)
    (ht0 : 0 ≤ t) (ht1 : t ≤ 1)
    (hlo : (bMin : Rat) ≤ segCoord p0 p1 t)
    (hhi : segCoord p0 p1 t ≤ (bMax : Rat)) :
    ∃ lo hi d : Int, axisSlabInt p0 p1 bMin bMax = some (lo, hi, d) ∧
      0 < d ∧ (lo : Rat) ≤ t * (d : Rat) ∧ t * (d : Rat) ≤ (hi : Rat) := by
  unfold segCoord at hlo hhi
  unfold axisSlabInt
  by_cases heq : p1 = p0
  · have hbeq : (p1 == p0) = true := beq_iff_eq.mpr heq
    simp only [hbeq, ↓reduceIte]
    subst heq
    have hlo' : (bMin : Rat) ≤ (p1 : Rat) := by grind
    have hhi' : (p1 : Rat) ≤ (bMax : Rat) := by grind
    have hloI : bMin ≤ p1 := Rat.intCast_le_intCast.mp hlo'
    have hhiI : p1 ≤ bMax := Rat.intCast_le_intCast.mp hhi'
    have hcond : (decide (bMin ≤ p1) && decide (p1 ≤ bMax)) = true := by simp [hloI, hhiI]
    simp only [hcond, ↓reduceIte]
    exact ⟨0, 1, 1, rfl, by omega, by grind, by grind⟩
  · have hbeq : (p1 == p0) = false := beq_false_of_ne heq
    simp only [hbeq, Bool.false_eq_true, ↓reduceIte]
    by_cases hgt : p1 > p0
    · simp only [hgt, ↓reduceIte]
      have hdpos : 0 < p1 - p0 := by unfold Micron at *; omega
      have hcast_d : ((p1 - p0 : Int) : Rat) = (p1 : Rat) - (p0 : Rat) := Rat.intCast_sub p1 p0
      have hcast_lo : ((bMin - p0 : Int) : Rat) = (bMin : Rat) - (p0 : Rat) := Rat.intCast_sub bMin p0
      have hcast_hi : ((bMax - p0 : Int) : Rat) = (bMax : Rat) - (p0 : Rat) := Rat.intCast_sub bMax p0
      have htd_nn : (0 : Rat) ≤ t * ((p1 - p0 : Int) : Rat) :=
        Rat.mul_nonneg ht0 (by have := Rat.intCast_lt_intCast.mpr hdpos; grind)
      have htd_le_d : t * ((p1 - p0 : Int) : Rat) ≤ ((p1 - p0 : Int) : Rat) := by
        have hd_nn : (0 : Rat) ≤ ((p1 - p0 : Int) : Rat) := by have := Rat.intCast_lt_intCast.mpr hdpos; grind
        have := Rat.mul_nonneg (show 0 ≤ 1 - t by grind) hd_nn
        grind
      have h1 : ((max 0 (bMin - p0) : Int) : Rat) ≤ t * ((p1 - p0 : Int) : Rat) := by
        simp only [Int.max_def]
        split <;> grind
      have h2 : t * ((p1 - p0 : Int) : Rat) ≤ ((min (p1 - p0) (bMax - p0) : Int) : Rat) := by
        simp only [Int.min_def]
        split <;> grind
      have hlohiR : ((max 0 (bMin - p0) : Int) : Rat) ≤ ((min (p1 - p0) (bMax - p0) : Int) : Rat) := by grind
      have hlohi : max 0 (bMin - p0) ≤ min (p1 - p0) (bMax - p0) := Rat.intCast_le_intCast.mp hlohiR
      have hdec : decide (max 0 (bMin - p0) ≤ min (p1 - p0) (bMax - p0)) = true := decide_eq_true hlohi
      simp only [hdec, ↓reduceIte]
      exact ⟨max 0 (bMin - p0), min (p1 - p0) (bMax - p0), p1 - p0, rfl, hdpos, h1, h2⟩
    · simp only [hgt, ↓reduceIte]
      have hdpos : 0 < p0 - p1 := by unfold Micron at *; omega
      have hcast_d : ((p0 - p1 : Int) : Rat) = (p0 : Rat) - (p1 : Rat) := Rat.intCast_sub p0 p1
      have hcast_lo : ((p0 - bMax : Int) : Rat) = (p0 : Rat) - (bMax : Rat) := Rat.intCast_sub p0 bMax
      have hcast_hi : ((p0 - bMin : Int) : Rat) = (p0 : Rat) - (bMin : Rat) := Rat.intCast_sub p0 bMin
      have htd_nn : (0 : Rat) ≤ t * ((p0 - p1 : Int) : Rat) :=
        Rat.mul_nonneg ht0 (by have := Rat.intCast_lt_intCast.mpr hdpos; grind)
      have htd_le_d : t * ((p0 - p1 : Int) : Rat) ≤ ((p0 - p1 : Int) : Rat) := by
        have hd_nn : (0 : Rat) ≤ ((p0 - p1 : Int) : Rat) := by have := Rat.intCast_lt_intCast.mpr hdpos; grind
        have := Rat.mul_nonneg (show 0 ≤ 1 - t by grind) hd_nn
        grind
      have h1 : ((max 0 (p0 - bMax) : Int) : Rat) ≤ t * ((p0 - p1 : Int) : Rat) := by
        simp only [Int.max_def]
        split <;> grind
      have h2 : t * ((p0 - p1 : Int) : Rat) ≤ ((min (p0 - p1) (p0 - bMin) : Int) : Rat) := by
        simp only [Int.min_def]
        split <;> grind
      have hlohiR : ((max 0 (p0 - bMax) : Int) : Rat) ≤ ((min (p0 - p1) (p0 - bMin) : Int) : Rat) := by grind
      have hlohi : max 0 (p0 - bMax) ≤ min (p0 - p1) (p0 - bMin) := Rat.intCast_le_intCast.mp hlohiR
      have hdec : decide (max 0 (p0 - bMax) ≤ min (p0 - p1) (p0 - bMin)) = true := decide_eq_true hlohi
      simp only [hdec, ↓reduceIte]
      exact ⟨max 0 (p0 - bMax), min (p0 - p1) (p0 - bMin), p0 - p1, rfl, hdpos, h1, h2⟩

private theorem slab_pair_overlap {aLo aHi aD bLo bHi bD : Int} {t : Rat}
    (haD : 0 < aD) (hbD : 0 < bD)
    (ha1 : (aLo : Rat) ≤ t * (aD : Rat)) (ha2 : t * (aD : Rat) ≤ (aHi : Rat))
    (hb1 : (bLo : Rat) ≤ t * (bD : Rat)) (hb2 : t * (bD : Rat) ≤ (bHi : Rat)) :
    aLo * bD ≤ bHi * aD ∧ bLo * aD ≤ aHi * bD := by
  have haDR : (0 : Rat) ≤ (aD : Rat) := by have := Rat.intCast_lt_intCast.mpr haD; grind
  have hbDR : (0 : Rat) ≤ (bD : Rat) := by have := Rat.intCast_lt_intCast.mpr hbD; grind
  have h1 : (aLo : Rat) * (bD : Rat) ≤ (bHi : Rat) * (aD : Rat) := by
    have hA : (aLo : Rat) * (bD : Rat) ≤ (t * (aD : Rat)) * (bD : Rat) := by
      have := Rat.mul_nonneg (show 0 ≤ t * (aD : Rat) - (aLo : Rat) by grind) hbDR; grind
    have hB : (t * (bD : Rat)) * (aD : Rat) ≤ (bHi : Rat) * (aD : Rat) := by
      have := Rat.mul_nonneg (show 0 ≤ (bHi : Rat) - t * (bD : Rat) by grind) haDR; grind
    grind
  have h2 : (bLo : Rat) * (aD : Rat) ≤ (aHi : Rat) * (bD : Rat) := by
    have hA : (bLo : Rat) * (aD : Rat) ≤ (t * (bD : Rat)) * (aD : Rat) := by
      have := Rat.mul_nonneg (show 0 ≤ t * (bD : Rat) - (bLo : Rat) by grind) haDR; grind
    have hB : (t * (aD : Rat)) * (bD : Rat) ≤ (aHi : Rat) * (bD : Rat) := by
      have := Rat.mul_nonneg (show 0 ≤ (aHi : Rat) - t * (aD : Rat) by grind) hbDR; grind
    grind
  have hc1 : ((aLo * bD : Int) : Rat) ≤ ((bHi * aD : Int) : Rat) := by
    rw [Rat.intCast_mul, Rat.intCast_mul]; exact h1
  have hc2 : ((bLo * aD : Int) : Rat) ≤ ((aHi * bD : Int) : Rat) := by
    rw [Rat.intCast_mul, Rat.intCast_mul]; exact h2
  exact ⟨Rat.intCast_le_intCast.mp hc1, Rat.intCast_le_intCast.mp hc2⟩

/-- **Exact 3D Swept-Path Segment Keep-Out Soundness Theorem**:
    Whenever `box.segmentIntersectsB x0 y0 z0 x1 y1 z1 = false`, EVERY point along the
    entire 3D straight-line rapid path `P(t)` for ALL `t ∈ [0, 1]` strictly clears `box`! -/
theorem KeepOutBox.segmentIntersectsB_eq_false_implies_clears (box : KeepOutBox)
    (x0 y0 z0 x1 y1 z1 : Micron)
    (hfalse : box.segmentIntersectsB x0 y0 z0 x1 y1 z1 = false) :
    box.segmentClears x0 y0 z0 x1 y1 z1 := by
  intro t ht0 ht1 hcont
  obtain ⟨hx0, hx1, hy0, hy1, hz0, hz1⟩ := hcont
  obtain ⟨ax0, ax1, ad, hsx, had, hax0, hax1⟩ := axisSlabInt_sound x0 x1 box.xMin box.xMax t ht0 ht1 hx0 hx1
  obtain ⟨by0, by1, bd, hsy, hbd, hby0, hby1⟩ := axisSlabInt_sound y0 y1 box.yMin box.yMax t ht0 ht1 hy0 hy1
  obtain ⟨cz0, cz1, cd, hsz, hcd, hcz0, hcz1⟩ := axisSlabInt_sound z0 z1 box.zMin box.zMax t ht0 ht1 hz0 hz1
  obtain ⟨hxy1, hxy2⟩ := slab_pair_overlap had hbd hax0 hax1 hby0 hby1
  obtain ⟨hxz1, hxz2⟩ := slab_pair_overlap had hcd hax0 hax1 hcz0 hcz1
  obtain ⟨hyz1, hyz2⟩ := slab_pair_overlap hbd hcd hby0 hby1 hcz0 hcz1
  unfold KeepOutBox.segmentIntersectsB at hfalse
  rw [hsx, hsy, hsz] at hfalse
  simp [hxy1, hxy2, hxz1, hxz2, hyz1, hyz2] at hfalse

/-- Swept-path clearance strictly implies BOTH endpoints (`t = 0` and `t = 1`) avoid `box`. -/
theorem KeepOutBox.segmentClears_implies_endpoints_outside (box : KeepOutBox)
    (x0 y0 z0 x1 y1 z1 : Micron)
    (hclr : box.segmentClears x0 y0 z0 x1 y1 z1) :
    ¬ box.contains x0 y0 z0 ∧ ¬ box.contains x1 y1 z1 := by
  constructor
  · intro hc
    apply hclr 0 (by grind) (by grind)
    unfold KeepOutBox.contains at hc
    unfold KeepOutBox.containsR segCoord
    refine ⟨?_, ?_, ?_, ?_, ?_, ?_⟩
    · have := Rat.intCast_le_intCast.mpr hc.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.2.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.2.2.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.2.2.2.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.2.2.2.2; grind
  · intro hc
    apply hclr 1 (by grind) (by grind)
    unfold KeepOutBox.contains at hc
    unfold KeepOutBox.containsR segCoord
    refine ⟨?_, ?_, ?_, ?_, ?_, ?_⟩
    · have := Rat.intCast_le_intCast.mpr hc.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.2.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.2.2.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.2.2.2.1; grind
    · have := Rat.intCast_le_intCast.mpr hc.2.2.2.2.2; grind

theorem findSegmentKeepOutCollision_eq_none_implies_clears (boxes : List KeepOutBox)
    (x0 y0 z0 x1 y1 z1 : Micron)
    (hnone : findSegmentKeepOutCollision boxes x0 y0 z0 x1 y1 z1 = none) :
    segmentClearsAllKeepOuts boxes x0 y0 z0 x1 y1 z1 := by
  induction boxes with
  | nil => intro _ hm; cases hm
  | cons box rest ih =>
    unfold findSegmentKeepOutCollision at hnone
    cases hbox : box.segmentIntersectsB x0 y0 z0 x1 y1 z1 with
    | true => rw [hbox] at hnone; simp at hnone
    | false =>
      rw [hbox] at hnone
      simp only [Bool.false_eq_true, ↓reduceIte] at hnone
      intro b hb
      rcases List.mem_cons.mp hb with rfl | hrest
      · exact KeepOutBox.segmentIntersectsB_eq_false_implies_clears b x0 y0 z0 x1 y1 z1 hbox
      · exact ih hnone b hrest

/-- **Swept-Path Half-Space Convexity (Chuck Jaw / Vise Floor Lower Bound)**:
    If both endpoints `z0, z1` satisfy `z > zFloor`, then EVERY intermediate point
    `segCoord z0 z1 t` (`t ∈ [0, 1]`) strictly clears `zFloor` mid-flight! -/
theorem segment_clears_z_gt_of_endpoints (z0 z1 zFloor : Micron)
    (h0 : z0 > zFloor) (h1 : z1 > zFloor) :
    ∀ t : Rat, 0 ≤ t → t ≤ 1 → (zFloor : Rat) < segCoord z0 z1 t := by
  intro t ht0 ht1
  have hz0 : (zFloor : Rat) < (z0 : Rat) := Rat.intCast_lt_intCast.mpr h0
  have hz1 : (zFloor : Rat) < (z1 : Rat) := Rat.intCast_lt_intCast.mpr h1
  unfold segCoord
  have hcomb : (z0 : Rat) + t * ((z1 : Rat) - (z0 : Rat)) - (zFloor : Rat) =
      (1 - t) * ((z0 : Rat) - (zFloor : Rat)) + t * ((z1 : Rat) - (zFloor : Rat)) := by
    grind
  by_cases htzero : t = 0
  · subst htzero; grind
  · have htpos : 0 < t := by grind
    have hA : 0 ≤ (1 - t) * ((z0 : Rat) - (zFloor : Rat)) :=
      Rat.mul_nonneg (by grind) (by grind)
    have hB : 0 < t * ((z1 : Rat) - (zFloor : Rat)) :=
      Rat.mul_pos htpos (by grind)
    grind

/-- **Swept-Path Half-Space Convexity (Sub-Spindle Chuck Upper Bound)**:
    If both endpoints `z0, z1` satisfy `z < zCeil`, then EVERY intermediate point
    `segCoord z0 z1 t` (`t ∈ [0, 1]`) strictly stays below `zCeil` mid-flight! -/
theorem segment_clears_z_lt_of_endpoints (z0 z1 zCeil : Micron)
    (h0 : z0 < zCeil) (h1 : z1 < zCeil) :
    ∀ t : Rat, 0 ≤ t → t ≤ 1 → segCoord z0 z1 t < (zCeil : Rat) := by
  intro t ht0 ht1
  have hz0 : (z0 : Rat) < (zCeil : Rat) := Rat.intCast_lt_intCast.mpr h0
  have hz1 : (z1 : Rat) < (zCeil : Rat) := Rat.intCast_lt_intCast.mpr h1
  unfold segCoord
  have hcomb : (zCeil : Rat) - ((z0 : Rat) + t * ((z1 : Rat) - (z0 : Rat))) =
      (1 - t) * ((zCeil : Rat) - (z0 : Rat)) + t * ((zCeil : Rat) - (z1 : Rat)) := by
    grind
  by_cases htzero : t = 0
  · subst htzero; grind
  · have htpos : 0 < t := by grind
    have hA : 0 ≤ (1 - t) * ((zCeil : Rat) - (z0 : Rat)) :=
      Rat.mul_nonneg (by grind) (by grind)
    have hB : 0 < t * ((zCeil : Rat) - (z1 : Rat)) :=
      Rat.mul_pos htpos (by grind)
    grind

/-! ### Exact Pure-Integer Arc Consistency, Swept-Arc Keep-Out & Stepped Holder Clearance -/

/-- Default radial consistency tolerance for G02/G03 I/J arcs: 50 microns (0.05 mm). -/
def arcConsistencyTol : Micron := 50

/-- Clamp integer `v` to `[lo, hi]`. -/
def clampInt (v lo hi : Int) : Int :=
  if v < lo then lo else if v > hi then hi else v

/-- Pure-integer O(1) exact geometric consistency check for an XY circular arc from `(x0, y0)` to
    `(x1, y1)` with center offset `(iOff, jOff)` and radial tolerance `tol >= 0`.
    Verifies `rStartSq = iOff^2 + jOff^2 > 0` AND `|√rStartSq - √rEndSq| <= tol`
    algebraically without `sqrt` or `Rat` division, catching corrupted or inverted arcs. -/
def arcConsistentIntB (x0 y0 x1 y1 iOff jOff tol : Int) : Bool :=
  let rStartSq := iOff * iOff + jOff * jOff
  let dxEnd := x1 - (x0 + iOff)
  let dyEnd := y1 - (y0 + jOff)
  let rEndSq := dxEnd * dxEnd + dyEnd * dyEnd
  let diff := if rStartSq ≥ rEndSq then rStartSq - rEndSq else rEndSq - rStartSq
  let minSq := min rStartSq rEndSq
  let tolSq := tol * tol
  decide (0 < rStartSq) &&
  (decide (diff ≤ tolSq) || decide ((diff - tolSq) * (diff - tolSq) ≤ 4 * tolSq * minSq))

/-- Mathematical predicate: an XY arc has strictly positive start radius and any non-negative
    rational radii `rStart, rEnd` matching `rStartSq, rEndSq` differ by at most `tol`. -/
def ArcConsistentProp (x0 y0 x1 y1 iOff jOff tol : Int) : Prop :=
  let rStartSq := iOff * iOff + jOff * jOff
  let dxEnd := x1 - (x0 + iOff)
  let dyEnd := y1 - (y0 + jOff)
  let rEndSq := dxEnd * dxEnd + dyEnd * dyEnd
  0 < rStartSq ∧
  ∀ rStart rEnd : Rat,
    0 ≤ rStart → 0 ≤ rEnd →
    rStart * rStart = (rStartSq : Rat) →
    rEnd * rEnd = (rEndSq : Rat) →
    rStart - rEnd ≤ (tol : Rat) ∧ rEnd - rStart ≤ (tol : Rat)

private theorem arc_rad_diff_le_of_sq_cond {aSq bSq tol : Int} (htol : 0 ≤ tol)
    (hcond : (if aSq ≥ bSq then aSq - bSq else bSq - aSq) ≤ tol * tol ∨
             ((if aSq ≥ bSq then aSq - bSq else bSq - aSq) - tol * tol) *
             ((if aSq ≥ bSq then aSq - bSq else bSq - aSq) - tol * tol) ≤
               4 * (tol * tol) * min aSq bSq)
    {a b : Rat} (_ha0 : 0 ≤ a) (hb0 : 0 ≤ b)
    (haSq : a * a = (aSq : Rat)) (hbSq : b * b = (bSq : Rat)) :
    a - b ≤ (tol : Rat) := by
  by_cases hle : a - b ≤ (tol : Rat)
  · exact hle
  · exfalso
    have htolR : (0 : Rat) ≤ (tol : Rat) := by
      have := Rat.intCast_le_intCast.mpr htol; grind
    have hgt : b + (tol : Rat) < a := by grind
    have hbt0 : (0 : Rat) ≤ b + (tol : Rat) := by grind
    have hsqGt : (b + (tol : Rat)) * (b + (tol : Rat)) < a * a := by
      have hdiffPos : (0 : Rat) < a - (b + (tol : Rat)) := by grind
      have hsumPos : (0 : Rat) < a + (b + (tol : Rat)) := by grind
      have hmul := Rat.mul_pos hdiffPos hsumPos
      grind
    have hgap : (2 : Rat) * (tol : Rat) * b + (tol : Rat) * (tol : Rat) < (aSq : Rat) - (bSq : Rat) := by
      grind
    have h2tb_nn : (0 : Rat) ≤ (2 : Rat) * (tol : Rat) * b := by
      have := Rat.mul_nonneg htolR hb0; grind
    have htolSq_nn : (0 : Rat) ≤ (tol : Rat) * (tol : Rat) := Rat.mul_nonneg htolR htolR
    have hbaR : (bSq : Rat) < (aSq : Rat) := by grind
    have hge : aSq ≥ bSq := by
      have hltI : bSq < aSq := Rat.intCast_lt_intCast.mp hbaR
      omega
    have hmin : min aSq bSq = bSq := by
      simp only [Int.min_def]
      split <;> omega
    have hdiff_gt_tolSq : (tol : Rat) * (tol : Rat) < ((aSq - bSq : Int) : Rat) := by
      rw [Rat.intCast_sub]; grind
    have hdiff_not_le : ¬ (aSq - bSq ≤ tol * tol) := by
      intro hleI
      have hleR := Rat.intCast_le_intCast.mpr hleI
      rw [Rat.intCast_mul] at hleR
      grind
    simp only [hge, ↓reduceIte, hmin] at hcond
    rcases hcond with h1 | h2
    · exact hdiff_not_le h1
    · have hdsub_gt : (2 : Rat) * (tol : Rat) * b < ((aSq - bSq - tol * tol : Int) : Rat) := by
        rw [Rat.intCast_sub, Rat.intCast_sub, Rat.intCast_mul]; grind
      have hsq2 : ((2 : Rat) * (tol : Rat) * b) * ((2 : Rat) * (tol : Rat) * b) <
          (((aSq - bSq - tol * tol : Int) : Rat)) * (((aSq - bSq - tol * tol : Int) : Rat)) := by
        have h1p : (0 : Rat) < ((aSq - bSq - tol * tol : Int) : Rat) - (2 : Rat) * (tol : Rat) * b := by grind
        have h2p : (0 : Rat) < ((aSq - bSq - tol * tol : Int) : Rat) + (2 : Rat) * (tol : Rat) * b := by grind
        have hmul := Rat.mul_pos h1p h2p
        grind
      have h2R := Rat.intCast_le_intCast.mpr h2
      rw [Rat.intCast_mul, Rat.intCast_mul, Rat.intCast_mul, Rat.intCast_mul] at h2R
      have h4eq : ((2 : Rat) * (tol : Rat) * b) * ((2 : Rat) * (tol : Rat) * b) =
          ((4 : Int) : Rat) * ((tol : Rat) * (tol : Rat)) * (bSq : Rat) := by
        rw [← hbSq]
        have h4 : ((4 : Int) : Rat) = (4 : Rat) := rfl
        rw [h4]
        grind
      grind

/-- **Exact Pure-Integer Arc Consistency Soundness Theorem**:
    Whenever `arcConsistentIntB x0 y0 x1 y1 iOff jOff tol = true` (with `tol >= 0`), the start
    radius is strictly positive AND any non-negative rational start/end radii satisfy
    `|rStart - rEnd| <= tol`. -/
theorem arcConsistentIntB_eq_true_implies_consistent
    (x0 y0 x1 y1 iOff jOff tol : Int) (htol : 0 ≤ tol)
    (h : arcConsistentIntB x0 y0 x1 y1 iOff jOff tol = true) :
    ArcConsistentProp x0 y0 x1 y1 iOff jOff tol := by
  unfold arcConsistentIntB at h
  unfold ArcConsistentProp
  dsimp only at h ⊢
  simp only [Bool.and_eq_true, Bool.or_eq_true, decide_eq_true_eq] at h
  refine ⟨h.1, fun rStart rEnd hS0 hE0 hSSq hESq => ?_⟩
  constructor
  · exact arc_rad_diff_le_of_sq_cond htol h.2 hS0 hE0 hSSq hESq
  · have hsym :
        (if ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) ≥
            (iOff * iOff + jOff * jOff)
         then ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) -
              (iOff * iOff + jOff * jOff)
         else (iOff * iOff + jOff * jOff) -
              ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff)))) =
        (if (iOff * iOff + jOff * jOff) ≥
            ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff)))
         then (iOff * iOff + jOff * jOff) -
              ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff)))
         else ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) -
              (iOff * iOff + jOff * jOff)) := by
      split <;> split <;> omega
    have hminSym :
        min ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff)))
            (iOff * iOff + jOff * jOff) =
        min (iOff * iOff + jOff * jOff)
            ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) := by
      simp only [Int.min_def]; split <;> split <;> omega
    have hcondSym :
        (if ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) ≥
            (iOff * iOff + jOff * jOff)
         then ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) -
              (iOff * iOff + jOff * jOff)
         else (iOff * iOff + jOff * jOff) -
              ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff)))) ≤ tol * tol ∨
        ((if ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) ≥
             (iOff * iOff + jOff * jOff)
          then ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) -
               (iOff * iOff + jOff * jOff)
          else (iOff * iOff + jOff * jOff) -
               ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff)))) - tol * tol) *
        ((if ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) ≥
             (iOff * iOff + jOff * jOff)
          then ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff))) -
               (iOff * iOff + jOff * jOff)
          else (iOff * iOff + jOff * jOff) -
               ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff)))) - tol * tol) ≤
          4 * (tol * tol) *
          min ((x1 - (x0 + iOff)) * (x1 - (x0 + iOff)) + (y1 - (y0 + jOff)) * (y1 - (y0 + jOff)))
              (iOff * iOff + jOff * jOff) := by
      rw [hsym, hminSym]
      exact h.2
    exact arc_rad_diff_le_of_sq_cond htol hcondSym hE0 hS0 hESq hSSq

private theorem clampInt_sq_le (c lo hi : Int) (x : Rat)
    (hlo : (lo : Rat) ≤ x) (hhi : x ≤ (hi : Rat)) :
    (((clampInt c lo hi - c) * (clampInt c lo hi - c) : Int) : Rat) ≤
      (x - (c : Rat)) * (x - (c : Rat)) := by
  unfold clampInt
  by_cases h1 : c < lo
  · simp only [h1, ↓reduceIte]
    rw [Rat.intCast_mul, Rat.intCast_sub]
    have hcl : (0 : Rat) ≤ (lo : Rat) - (c : Rat) := by
      have := Rat.intCast_lt_intCast.mpr h1; grind
    have h1' : (0 : Rat) ≤ (x - (c : Rat)) - ((lo : Rat) - (c : Rat)) := by grind
    have h2' : (0 : Rat) ≤ (x - (c : Rat)) + ((lo : Rat) - (c : Rat)) := by grind
    have hmul := Rat.mul_nonneg h1' h2'
    grind
  · simp only [h1, ↓reduceIte]
    by_cases h2 : c > hi
    · simp only [h2, ↓reduceIte]
      rw [Rat.intCast_mul, Rat.intCast_sub]
      have hch : (0 : Rat) ≤ (c : Rat) - (hi : Rat) := by
        have := Rat.intCast_lt_intCast.mpr h2; grind
      have h1' : (0 : Rat) ≤ ((c : Rat) - x) - ((c : Rat) - (hi : Rat)) := by grind
      have h2' : (0 : Rat) ≤ ((c : Rat) - x) + ((c : Rat) - (hi : Rat)) := by grind
      have hmul := Rat.mul_nonneg h1' h2'
      grind
    · simp only [h2, ↓reduceIte]
      have hsq : (0 : Rat) ≤ (x - (c : Rat)) * (x - (c : Rat)) := by
        by_cases hx : (0 : Rat) ≤ x - (c : Rat)
        · exact Rat.mul_nonneg hx hx
        · have hneg : (0 : Rat) ≤ (c : Rat) - x := by grind
          have := Rat.mul_nonneg hneg hneg; grind
      have hzero : (((c - c) * (c - c) : Int) : Rat) = 0 := by simp
      rw [hzero]; exact hsq

private theorem sq_le_max_endpoints (c lo hi : Int) (x : Rat)
    (hlo : (lo : Rat) ≤ x) (hhi : x ≤ (hi : Rat)) :
    (x - (c : Rat)) * (x - (c : Rat)) ≤
      ((max ((lo - c) * (lo - c)) ((hi - c) * (hi - c)) : Int) : Rat) := by
  have hmax : ∀ a b : Int, (a : Rat) ≤ ((max a b : Int) : Rat) ∧ (b : Rat) ≤ ((max a b : Int) : Rat) := by
    intro a b
    constructor
    · exact Rat.intCast_le_intCast.mpr (Int.le_max_left a b)
    · exact Rat.intCast_le_intCast.mpr (Int.le_max_right a b)
  have hm := hmax ((lo - c) * (lo - c)) ((hi - c) * (hi - c))
  by_cases hpos : (0 : Rat) ≤ x - (c : Rat)
  · have h1 : (0 : Rat) ≤ ((hi : Rat) - (c : Rat)) - (x - (c : Rat)) := by grind
    have h2 : (0 : Rat) ≤ ((hi : Rat) - (c : Rat)) + (x - (c : Rat)) := by grind
    have hmul := Rat.mul_nonneg h1 h2
    have hhiSq : (((hi - c) * (hi - c) : Int) : Rat) = ((hi : Rat) - (c : Rat)) * ((hi : Rat) - (c : Rat)) := by
      rw [Rat.intCast_mul, Rat.intCast_sub]
    grind
  · have hneg : (0 : Rat) ≤ (c : Rat) - x := by grind
    have h1 : (0 : Rat) ≤ ((c : Rat) - (lo : Rat)) - ((c : Rat) - x) := by grind
    have h2 : (0 : Rat) ≤ ((c : Rat) - (lo : Rat)) + ((c : Rat) - x) := by grind
    have hmul := Rat.mul_nonneg h1 h2
    have hloSq : (((lo - c) * (lo - c) : Int) : Rat) = ((lo : Rat) - (c : Rat)) * ((lo : Rat) - (c : Rat)) := by
      rw [Rat.intCast_mul, Rat.intCast_sub]
    grind

/-- Pure-integer closest squared XY distance from `(tx, ty)` to `box`'s XY footprint. -/
def KeepOutBox.closestXYDistSq (box : KeepOutBox) (tx ty : Micron) : Int :=
  let px := clampInt tx box.xMin box.xMax
  let py := clampInt ty box.yMin box.yMax
  (px - tx) * (px - tx) + (py - ty) * (py - ty)

/-- Mathematical predicate: EVERY 3D point `(x, y, z)` on the circular/helical arc cylinder
    `(x - (x0 + iOff))^2 + (y - (y0 + jOff))^2 = iOff^2 + jOff^2` with `z ∈ [min z0 z1, max z0 z1]`
    lies strictly outside `box`. -/
def KeepOutBox.arcClears (box : KeepOutBox) (x0 y0 z0 _x1 _y1 z1 iOff jOff : Micron) : Prop :=
  ∀ x y z : Rat,
    (x - ((x0 + iOff : Int) : Rat)) * (x - ((x0 + iOff : Int) : Rat)) +
    (y - ((y0 + jOff : Int) : Rat)) * (y - ((y0 + jOff : Int) : Rat)) =
      ((iOff * iOff + jOff * jOff : Int) : Rat) →
    ((min z0 z1 : Int) : Rat) ≤ z →
    z ≤ ((max z0 z1 : Int) : Rat) →
    ¬ box.containsR x y z

/-- Mathematical predicate: the swept 3D circular/helical arc clears EVERY keep-out box. -/
def arcClearsAllKeepOuts (boxes : List KeepOutBox)
    (x0 y0 z0 x1 y1 z1 iOff jOff : Micron) : Prop :=
  ∀ box ∈ boxes, box.arcClears x0 y0 z0 x1 y1 z1 iOff jOff

/-- Pure-integer O(1) swept-arc 3D keep-out intersection test (fast-path Z-interval disjoint check,
    then exact full-circle vs AABB intersection via closest point and farthest corner). -/
def KeepOutBox.arcIntersectsB (box : KeepOutBox)
    (x0 y0 z0 _x1 _y1 z1 iOff jOff : Micron) : Bool :=
  if !(decide (box.xMin ≤ box.xMax) && decide (box.yMin ≤ box.yMax) && decide (box.zMin ≤ box.zMax)) then
    false
  else
    let zLo := min z0 z1
    let zHi := max z0 z1
    if decide (zHi < box.zMin) || decide (box.zMax < zLo) then
      false
    else
      let cx := x0 + iOff
      let cy := y0 + jOff
      let rSq := iOff * iOff + jOff * jOff
      let closestDistSq := box.closestXYDistSq cx cy
      let dxMin := box.xMin - cx
      let dxMax := box.xMax - cx
      let dyMin := box.yMin - cy
      let dyMax := box.yMax - cy
      let farDistSq := max (dxMin * dxMin) (dxMax * dxMax) + max (dyMin * dyMin) (dyMax * dyMax)
      decide (closestDistSq ≤ rSq) && decide (rSq ≤ farDistSq)

/-- Find the first keep-out box intersected by a swept 3D XY circular/helical arc. -/
def findArcKeepOutCollision (boxes : List KeepOutBox)
    (x0 y0 z0 x1 y1 z1 iOff jOff : Micron) : Option String :=
  match boxes with
  | [] => none
  | box :: rest =>
    if box.arcIntersectsB x0 y0 z0 x1 y1 z1 iOff jOff then some box.name
    else findArcKeepOutCollision rest x0 y0 z0 x1 y1 z1 iOff jOff

/-- **Exact Swept-Arc 3D Keep-Out Clearance Soundness Theorem**:
    Whenever `box.arcIntersectsB x0 y0 z0 x1 y1 z1 iOff jOff = false`, EVERY 3D point `(x, y, z)`
    with `(x - cx)^2 + (y - cy)^2 = rSq` and `z ∈ [min z0 z1, max z0 z1]` strictly clears `box`! -/
theorem KeepOutBox.arcIntersectsB_eq_false_implies_clears (box : KeepOutBox)
    (x0 y0 z0 x1 y1 z1 iOff jOff : Micron)
    (hfalse : box.arcIntersectsB x0 y0 z0 x1 y1 z1 iOff jOff = false) :
    box.arcClears x0 y0 z0 x1 y1 z1 iOff jOff := by
  intro x y z hcirc hzLo hzHi hcont
  obtain ⟨hx0, hx1, hy0, hy1, hz0, hz1⟩ := hcont
  have hbx : box.xMin ≤ box.xMax := Rat.intCast_le_intCast.mp (by grind)
  have hby : box.yMin ≤ box.yMax := Rat.intCast_le_intCast.mp (by grind)
  have hbz : box.zMin ≤ box.zMax := Rat.intCast_le_intCast.mp (by grind)
  have hwf : (decide (box.xMin ≤ box.xMax) && decide (box.yMin ≤ box.yMax) && decide (box.zMin ≤ box.zMax)) = true := by
    simp [hbx, hby, hbz]
  have hzNotLt1 : ¬ (max z0 z1 < box.zMin) := by
    intro hlt
    have hltR := Rat.intCast_lt_intCast.mpr hlt
    grind
  have hzNotLt2 : ¬ (box.zMax < min z0 z1) := by
    intro hlt
    have hltR := Rat.intCast_lt_intCast.mpr hlt
    grind
  have hzDisj : (decide (max z0 z1 < box.zMin) || decide (box.zMax < min z0 z1)) = false := by
    simp [hzNotLt1, hzNotLt2]
  have hcx := clampInt_sq_le (x0 + iOff) box.xMin box.xMax x hx0 hx1
  have hcy := clampInt_sq_le (y0 + jOff) box.yMin box.yMax y hy0 hy1
  have hfx := sq_le_max_endpoints (x0 + iOff) box.xMin box.xMax x hx0 hx1
  have hfy := sq_le_max_endpoints (y0 + jOff) box.yMin box.yMax y hy0 hy1
  have hcloseR : ((box.closestXYDistSq (x0 + iOff) (y0 + jOff) : Int) : Rat) ≤
      ((iOff * iOff + jOff * jOff : Int) : Rat) := by
    unfold KeepOutBox.closestXYDistSq
    rw [Rat.intCast_add]
    grind
  have hfarR : ((iOff * iOff + jOff * jOff : Int) : Rat) ≤
      ((max ((box.xMin - (x0 + iOff)) * (box.xMin - (x0 + iOff)))
            ((box.xMax - (x0 + iOff)) * (box.xMax - (x0 + iOff))) +
        max ((box.yMin - (y0 + jOff)) * (box.yMin - (y0 + jOff)))
            ((box.yMax - (y0 + jOff)) * (box.yMax - (y0 + jOff))) : Int) : Rat) := by
    rw [Rat.intCast_add]
    grind
  have hcloseI : box.closestXYDistSq (x0 + iOff) (y0 + jOff) ≤ iOff * iOff + jOff * jOff :=
    Rat.intCast_le_intCast.mp hcloseR
  have hfarI : iOff * iOff + jOff * jOff ≤
      max ((box.xMin - (x0 + iOff)) * (box.xMin - (x0 + iOff)))
          ((box.xMax - (x0 + iOff)) * (box.xMax - (x0 + iOff))) +
      max ((box.yMin - (y0 + jOff)) * (box.yMin - (y0 + jOff)))
          ((box.yMax - (y0 + jOff)) * (box.yMax - (y0 + jOff))) :=
    Rat.intCast_le_intCast.mp hfarR
  unfold KeepOutBox.arcIntersectsB at hfalse
  simp only [hwf, Bool.not_true, Bool.false_eq_true, ↓reduceIte, hzDisj] at hfalse
  simp only [hcloseI, decide_true, hfarI, Bool.and_self] at hfalse
  cases hfalse

theorem findArcKeepOutCollision_eq_none_implies_clears (boxes : List KeepOutBox)
    (x0 y0 z0 x1 y1 z1 iOff jOff : Micron)
    (hnone : findArcKeepOutCollision boxes x0 y0 z0 x1 y1 z1 iOff jOff = none) :
    arcClearsAllKeepOuts boxes x0 y0 z0 x1 y1 z1 iOff jOff := by
  induction boxes with
  | nil => intro _ hm; cases hm
  | cons box rest ih =>
    unfold findArcKeepOutCollision at hnone
    cases hbox : box.arcIntersectsB x0 y0 z0 x1 y1 z1 iOff jOff with
    | true => rw [hbox] at hnone; simp at hnone
    | false =>
      rw [hbox] at hnone
      simp only [Bool.false_eq_true, ↓reduceIte] at hnone
      intro b hb
      rcases List.mem_cons.mp hb with rfl | hrest
      · exact KeepOutBox.arcIntersectsB_eq_false_implies_clears b x0 y0 z0 x1 y1 z1 iOff jOff hbox
      · exact ih hnone b hrest

/-- Mathematical predicate: EVERY 3D point `(x, y, z)` on the cylindrical tool-holder volume
    `z >= tipZ + fluteLen` and `(x - tx)^2 + (y - ty)^2 <= holderRad^2` strictly clears `box`. -/
def KeepOutBox.holderClears (box : KeepOutBox)
    (tx ty tipZ holderRad fluteLen : Micron) : Prop :=
  ∀ x y z : Rat,
    ((tipZ + fluteLen : Int) : Rat) ≤ z →
    (x - (tx : Rat)) * (x - (tx : Rat)) + (y - (ty : Rat)) * (y - (ty : Rat)) ≤
      ((holderRad * holderRad : Int) : Rat) →
    ¬ box.containsR x y z

/-- Mathematical predicate: the cylindrical tool-holder tier clears EVERY keep-out box. -/
def holderClearsAllKeepOuts (boxes : List KeepOutBox)
    (tx ty tipZ holderRad fluteLen : Micron) : Prop :=
  ∀ box ∈ boxes, box.holderClears tx ty tipZ holderRad fluteLen

/-- Pure-integer O(1) stepped tool-assembly holder keep-out intersection test:
    checks whether the cylindrical holder `[tipZ + fluteLen, +∞)` of radius `holderRad`
    intersects `box`. -/
def KeepOutBox.holderIntersectsB (box : KeepOutBox)
    (tx ty tipZ holderRad fluteLen : Micron) : Bool :=
  if !(decide (box.xMin ≤ box.xMax) && decide (box.yMin ≤ box.yMax) && decide (box.zMin ≤ box.zMax)) then
    false
  else
    decide (tipZ + fluteLen ≤ box.zMax) &&
    decide (box.closestXYDistSq tx ty ≤ holderRad * holderRad)

/-- Find the first keep-out box clipped by the stepped tool-holder tier. -/
def findHolderKeepOutCollision (boxes : List KeepOutBox)
    (tx ty tipZ holderRad fluteLen : Micron) : Option String :=
  match boxes with
  | [] => none
  | box :: rest =>
    if box.holderIntersectsB tx ty tipZ holderRad fluteLen then some box.name
    else findHolderKeepOutCollision rest tx ty tipZ holderRad fluteLen

/-- **Exact Stepped Tool-Holder 3D Keep-Out Clearance Soundness Theorem**:
    Whenever `box.holderIntersectsB tx ty tipZ holderRad fluteLen = false`, EVERY 3D point
    `(x, y, z)` on the cylindrical holder `[tipZ + fluteLen, +∞)` of radius `holderRad`
    strictly clears `box`! -/
theorem KeepOutBox.holderIntersectsB_eq_false_implies_clears (box : KeepOutBox)
    (tx ty tipZ holderRad fluteLen : Micron)
    (hfalse : box.holderIntersectsB tx ty tipZ holderRad fluteLen = false) :
    box.holderClears tx ty tipZ holderRad fluteLen := by
  intro x y z hz hrad hcont
  obtain ⟨hx0, hx1, hy0, hy1, hz0, hz1⟩ := hcont
  have hbx : box.xMin ≤ box.xMax := Rat.intCast_le_intCast.mp (by grind)
  have hby : box.yMin ≤ box.yMax := Rat.intCast_le_intCast.mp (by grind)
  have hbz : box.zMin ≤ box.zMax := Rat.intCast_le_intCast.mp (by grind)
  have hwf : (decide (box.xMin ≤ box.xMax) && decide (box.yMin ≤ box.yMax) && decide (box.zMin ≤ box.zMax)) = true := by
    simp [hbx, hby, hbz]
  have hzI : tipZ + fluteLen ≤ box.zMax := Rat.intCast_le_intCast.mp (by grind)
  have hcx := clampInt_sq_le tx box.xMin box.xMax x hx0 hx1
  have hcy := clampInt_sq_le ty box.yMin box.yMax y hy0 hy1
  have hcloseR : ((box.closestXYDistSq tx ty : Int) : Rat) ≤ ((holderRad * holderRad : Int) : Rat) := by
    unfold KeepOutBox.closestXYDistSq
    rw [Rat.intCast_add]
    grind
  have hcloseI : box.closestXYDistSq tx ty ≤ holderRad * holderRad :=
    Rat.intCast_le_intCast.mp hcloseR
  unfold KeepOutBox.holderIntersectsB at hfalse
  simp only [hwf, Bool.not_true, Bool.false_eq_true, ↓reduceIte, hzI, decide_true, hcloseI, Bool.and_self] at hfalse
  cases hfalse

theorem findHolderKeepOutCollision_eq_none_implies_clears (boxes : List KeepOutBox)
    (tx ty tipZ holderRad fluteLen : Micron)
    (hnone : findHolderKeepOutCollision boxes tx ty tipZ holderRad fluteLen = none) :
    holderClearsAllKeepOuts boxes tx ty tipZ holderRad fluteLen := by
  induction boxes with
  | nil => intro _ hm; cases hm
  | cons box rest ih =>
    unfold findHolderKeepOutCollision at hnone
    cases hbox : box.holderIntersectsB tx ty tipZ holderRad fluteLen with
    | true => rw [hbox] at hnone; simp at hnone
    | false =>
      rw [hbox] at hnone
      simp only [Bool.false_eq_true, ↓reduceIte] at hnone
      intro b hb
      rcases List.mem_cons.mp hb with rfl | hrest
      · exact KeepOutBox.holderIntersectsB_eq_false_implies_clears b tx ty tipZ holderRad fluteLen hbox
      · exact ih hnone b hrest

/-- Pure-integer absolute difference `|a - b|`. -/
def absDiffInt (a b : Int) : Int :=
  if a ≥ b then a - b else b - a

/-- Exact pure-integer degenerate near-zero-chord full-circle arc detector:
    flags suspicious non-zero sub-20 um endpoint gaps (`0 < chord <= 20 um`, i.e., `0 < chordSq <= 400`)
    on arcs with radius `R >= 100 um` (`rSq >= 10000`). Exact full circles (`chordSq == 0`) remain allowed! -/
def degenerateArcIntB (x0 y0 x1 y1 iOff jOff : Micron) : Bool :=
  let dx := x1 - x0
  let dy := y1 - y0
  let chordSq := dx * dx + dy * dy
  let rSq := iOff * iOff + jOff * jOff
  decide (0 < chordSq) && decide (chordSq ≤ 400) && decide (10000 ≤ rSq)

/-- Mathematical predicate: an XY arc is NOT a degenerate near-zero-chord full-circle sweep. -/
def DegenerateArcSafeProp (x0 y0 x1 y1 iOff jOff : Micron) : Prop :=
  let dx := x1 - x0
  let dy := y1 - y0
  let chordSq := dx * dx + dy * dy
  let rSq := iOff * iOff + jOff * jOff
  ¬ (0 < chordSq ∧ chordSq ≤ 400 ∧ 10000 ≤ rSq)

/-- **Exact Pure-Integer Degenerate Arc Soundness Theorem**:
    Whenever `degenerateArcIntB x0 y0 x1 y1 iOff jOff = false`, the arc is guaranteed NOT to be
    a degenerate near-zero-chord (`0 < chord <= 20 um`, `R >= 100 um`) accidental full-circle sweep! -/
theorem degenerateArcIntB_eq_false_implies_safe (x0 y0 x1 y1 iOff jOff : Micron)
    (h : degenerateArcIntB x0 y0 x1 y1 iOff jOff = false) :
    DegenerateArcSafeProp x0 y0 x1 y1 iOff jOff := by
  unfold degenerateArcIntB at h
  unfold DegenerateArcSafeProp
  dsimp only at h ⊢
  intro ⟨h1, h2, h3⟩
  simp [h1, h2, h3] at h

/-- Mathematical predicate: a previously drilled hole `(hx, hy, hz)` exists within 0.5 mm (500 um)
    of `(tx, ty)` and (when both depths are negative) reaches at least `tz + 500 um`. -/
def hasPriorDrilledHole (holes : List (Micron × Micron × Micron)) (tx ty tz : Micron) : Prop :=
  ∃ h ∈ holes,
    absDiffInt h.1 tx ≤ 500 ∧
    absDiffInt h.2.1 ty ≤ 500 ∧
    ((h.2.2 < 0 ∧ tz < 0) → h.2.2 ≤ tz + 500)

/-- Executable pure-integer check for a prior matching drilled hole. -/
def hasPriorDrilledHoleB (holes : List (Micron × Micron × Micron)) (tx ty tz : Micron) : Bool :=
  holes.any (fun h =>
    decide (absDiffInt h.1 tx ≤ 500) &&
    decide (absDiffInt h.2.1 ty ≤ 500) &&
    (!(decide (h.2.2 < 0) && decide (tz < 0)) || decide (h.2.2 ≤ tz + 500)))

theorem hasPriorDrilledHoleB_eq_true_iff (holes : List (Micron × Micron × Micron)) (tx ty tz : Micron) :
    hasPriorDrilledHoleB holes tx ty tz = true ↔ hasPriorDrilledHole holes tx ty tz := by
  unfold hasPriorDrilledHoleB hasPriorDrilledHole
  simp only [List.any_eq_true, Bool.and_eq_true, Bool.or_eq_true, Bool.not_eq_true',
             Bool.and_eq_false_iff, decide_eq_true_eq, decide_eq_false_iff_not]
  constructor
  · intro ⟨h, hmem, ⟨⟨hx, hy⟩, hdep⟩⟩
    refine ⟨h, hmem, hx, hy, ?_⟩
    intro ⟨hneg1, hneg2⟩
    rcases hdep with (hn1 | hn2) | hle
    · exact absurd hneg1 hn1
    · exact absurd hneg2 hn2
    · exact hle
  · intro ⟨h, hmem, hx, hy, hdep⟩
    refine ⟨h, hmem, ⟨⟨hx, hy⟩, ?_⟩⟩
    by_cases hneg1 : h.2.2 < 0
    · by_cases hneg2 : tz < 0
      · exact Or.inr (hdep ⟨hneg1, hneg2⟩)
      · exact Or.inl (Or.inr hneg2)
    · exact Or.inl (Or.inl hneg1)

/-! ## 2. CNC G-Code Block AST, Fail-Closed Whitelists & Modal Controller Enums -/

/-- Active G-code motion group (Modal Group 1). -/
inductive MotionMode where
  | none
  | rapid      -- G00
  | linear     -- G01
  | arcCW      -- G02
  | arcCCW     -- G03
  | cannedOff  -- G80
  deriving Repr, DecidableEq

/-- Lathe spindle speed control mode (Modal Group 13). -/
inductive SpindleMode where
  | stopped
  | cssG96     -- Constant Surface Speed (requires prior G50 max-RPM clamp)
  | rpmG97     -- Fixed RPM
  deriving Repr, DecidableEq

/-- Active work coordinate offset (Modal Group 14). -/
inductive WorkOffset where
  | none
  | g54
  | g55
  | g56
  | g57
  | g58
  | g59
  deriving Repr, DecidableEq

/-- Active interpolation plane (Modal Group 2: G17 XY, G18 XZ, G19 YZ). -/
inductive PlaneMode where
  | g17XY
  | g18XZ
  | g19YZ
  deriving Repr, DecidableEq

/-- Tool nose / cutter radius compensation mode (Modal Group 7). -/
inductive CompMode where
  | offG40
  | leftG41
  | rightG42
  deriving Repr, DecidableEq

/-- Supported 3-axis CNC controller dialect families (`isoGeneric` default preserves CLI compatibility). -/
inductive Mill3Dialect where
  | isoGeneric
  | fanucIso
  | haasNgc
  | siemens840d
  | okumaOsp
  deriving Repr, DecidableEq

/-- Active canned/modal hole cycle classification for tap-before-drill verification. -/
inductive CannedKind where
  | none
  | drill
  | tap
  deriving Repr, DecidableEq

/-- Parsed NC block in exact integer/micron units (with fail-closed subcode & unknown-command tracking). -/
structure Block where
  lineNo            : Nat
  gCodes            : List Int := []
  gSubCodes         : List (Int × Int) := []
  mCodes            : List Int := []
  x                 : Option Micron := none
  y                 : Option Micron := none
  z                 : Option Micron := none
  i                 : Option Micron := none
  j                 : Option Micron := none
  k                 : Option Micron := none
  u                 : Option Micron := none
  w                 : Option Micron := none
  s                 : Option Rpm := none
  f                 : Option Int := none
  t                 : Option Int := none
  h                 : Option Int := none
  d                 : Option Int := none
  r                 : Option Micron := none
  p                 : Option Int := none
  q                 : Option Int := none
  e                 : Option Micron := none
  cycle800On        : Bool := false
  cycle800Off       : Bool := false
  cycle832On        : Bool := false
  cycle832Off       : Bool := false
  traoriOn          : Bool := false
  trafoof           : Bool := false
  supa              : Bool := false
  oo88On            : Bool := false
  oo88Off           : Bool := false
  siemensDrillCycle : Bool := false
  siemensTapCycle   : Bool := false
  siemensMcallDrill : Bool := false
  siemensMcallTap   : Bool := false
  siemensMcallOff   : Bool := false
  siemensCycleDepth : Option Micron := none
  transOn           : Bool := false
  transOff          : Bool := false
  isStageSwap       : Bool := false
  unknownCmds       : List String := []
  deriving Repr, DecidableEq

/-- Fail-closed per-dialect isolation check: finds the first command belonging to a FOREIGN
    controller dialect (`none` iff the block contains no foreign-dialect commands).
    Note: on `okumaOsp`, `G56 H<n>` is Okuma's native tool-length compensation and is allowed,
    whereas bare `G56` (no `H`) and `G54`/`G55`/`G57`/`G58`/`G59` are forbidden Fanuc WCS codes. -/
def findForbiddenDialectCmd (d : Mill3Dialect)
    (gCodes : List Int) (gSubCodes : List (Int × Int)) (hWord : Option Int)
    (cycle800On cycle800Off traoriOn trafoof supa oo88On oo88Off : Bool) : Option String :=
  match d with
  | .isoGeneric => none
  | .siemens840d =>
    if oo88On || oo88Off then some "CALL OO88"
    else if gSubCodes.contains (43, 4) then some "G43.4"
    else if gSubCodes.contains (43, 5) then some "G43.5"
    else if gSubCodes.contains (68, 2) then some "G68.2"
    else
      let badG : List Int := [65, 43, 49, 69, 52, 28, 187, 234, 254, 255, 169, 170, 130, 131]
      match gCodes.find? (fun g => badG.contains g) with
      | some g => some s!"G{g}"
      | none => none
  | .okumaOsp =>
    if cycle800On || cycle800Off then some "CYCLE800"
    else if traoriOn then some "TRAORI"
    else if trafoof then some "TRAFOOF"
    else if supa then some "SUPA"
    else if gSubCodes.contains (43, 4) then some "G43.4"
    else if gSubCodes.contains (43, 5) then some "G43.5"
    else if gSubCodes.contains (68, 2) then some "G68.2"
    else
      let badG : List Int := [54, 55, 57, 58, 59, 65, 43, 49, 52, 28, 234, 254, 255, 187]
      match gCodes.find? (fun g => badG.contains g || (g == 56 && hWord.isNone)) with
      | some g => some s!"G{g}"
      | none => none
  | .haasNgc =>
    if cycle800On || cycle800Off then some "CYCLE800"
    else if traoriOn then some "TRAORI"
    else if trafoof then some "TRAFOOF"
    else if supa then some "SUPA"
    else if oo88On || oo88Off then some "CALL OO88"
    else if gSubCodes.contains (68, 2) then some "G68.2"
    else if gSubCodes.contains (43, 4) then some "G43.4"
    else if gSubCodes.contains (43, 5) then some "G43.5"
    else
      let badG : List Int := [169, 170, 130, 131]
      match gCodes.find? (fun g => badG.contains g) with
      | some g => some s!"G{g}"
      | none => none
  | .fanucIso =>
    if cycle800On || cycle800Off then some "CYCLE800"
    else if traoriOn then some "TRAORI"
    else if trafoof then some "TRAFOOF"
    else if supa then some "SUPA"
    else if oo88On || oo88Off then some "CALL OO88"
    else
      let badG : List Int := [234, 254, 255, 187, 169, 170, 130, 131]
      match gCodes.find? (fun g => badG.contains g) with
      | some g => some s!"G{g}"
      | none => none

/-- Mathematical predicate: a block contains ZERO foreign-dialect commands for dialect `d`. -/
def DialectClean (d : Mill3Dialect)
    (gCodes : List Int) (gSubCodes : List (Int × Int)) (hWord : Option Int)
    (cycle800On cycle800Off traoriOn trafoof supa oo88On oo88Off : Bool) : Prop :=
  findForbiddenDialectCmd d gCodes gSubCodes hWord
    cycle800On cycle800Off traoriOn trafoof supa oo88On oo88Off = none

/-- Explicitly verified Renishaw / Fanuc probe macro `G65 P...` program numbers. -/
def allowedProbeMacroP : List Int :=
  [9810, 9811, 9812, 9814, 9815, 9816, 9817, 9818, 9821, 9822, 9823, 9832, 9833, 9843, 9858, 9995]

/-- Fail-closed whitelist of recognized 2-axis Lathe G-codes. -/
def allowedLatheG : List Int :=
  [0, 1, 2, 3, 4, 10, 15, 18, 20, 21, 28, 32, 33, 40, 41, 42, 50, 52, 53, 54, 55, 56, 57, 58, 59,
   65, 70, 71, 74, 76, 80, 84, 90, 91, 92, 96, 97, 98, 99]

def allowedLatheGSub : List (Int × Int) :=
  [(54, 1)]

/-- Fail-closed whitelist of recognized 2-axis Lathe M-codes (excludes `M98`/`M99` unverified subprograms). -/
def allowedLatheM : List Int :=
  [0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 21, 22, 29, 30, 31, 32, 33, 50, 51, 88, 89]

/-- Fail-closed whitelist of recognized 3-axis VMC G-codes. -/
def allowedMill3G : List Int :=
  [0, 1, 2, 3, 4, 5, 10, 15, 17, 18, 19, 20, 21, 28, 30, 31, 40, 41, 42, 43, 49, 52, 53, 54, 55,
   56, 57, 58, 59, 64, 65, 68, 69, 70, 71, 73, 74, 80, 81, 82, 83, 84, 90, 91, 94, 95, 98, 99,
   130, 131, 187, 274, 284]

def allowedMill3GSub : List (Int × Int) :=
  [(5, 1), (38, 2), (54, 1)]

/-- Fail-closed whitelist of recognized 3-axis VMC M-codes (excludes `M98`/`M99` unverified subprograms). -/
def allowedMill3M : List Int :=
  [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 19, 29, 30, 50, 51, 53, 83, 84, 88, 89]

/-- Mathematical predicate: every command, G-code, fractional G-subcode, M-code, and `G65` macro
    in a block belongs strictly to the explicitly verified whitelist (fail-closed gatekeeper). -/
def BlockFailClosed (allowedG : List Int) (allowedGSub : List (Int × Int)) (allowedM : List Int)
    (unknownCmds : List String) (gCodes : List Int) (gSubCodes : List (Int × Int))
    (mCodes : List Int) (pWord : Option Int) : Prop :=
  unknownCmds = [] ∧
  (∀ g ∈ gCodes, g ∈ allowedG) ∧
  (∀ gs ∈ gSubCodes, gs ∈ allowedGSub) ∧
  (∀ m ∈ mCodes, m ∈ allowedM) ∧
  (65 ∈ gCodes → ∃ p, pWord = some p ∧ p ∈ allowedProbeMacroP)

/-- Find the first disallowed/unrecognized command in a block (`none` iff strictly fail-closed). -/
def findDisallowedCommand (allowedG : List Int) (allowedGSub : List (Int × Int)) (allowedM : List Int)
    (unknownCmds : List String) (gCodes : List Int) (gSubCodes : List (Int × Int))
    (mCodes : List Int) (pWord : Option Int) : Option String :=
  match unknownCmds with
  | cmd :: _ => some cmd
  | [] =>
    match gCodes.find? (fun g => !allowedG.contains g) with
    | some g => some s!"G{g}"
    | none =>
      match gSubCodes.find? (fun gs => !allowedGSub.contains gs) with
      | some (maj, mn) => some s!"G{maj}.{mn}"
      | none =>
        match mCodes.find? (fun m => !allowedM.contains m) with
        | some m => some s!"M{m}"
        | none =>
          if gCodes.contains 65 then
            match pWord with
            | some p => if allowedProbeMacroP.contains p then none else some s!"G65 P{p}"
            | none   => some "G65 (missing P)"
          else none

private theorem find?_not_contains_eq_none_iff {α : Type} [BEq α] [LawfulBEq α]
    (allowed xs : List α) :
    xs.find? (fun x => !allowed.contains x) = none ↔ ∀ x ∈ xs, x ∈ allowed := by
  induction xs with
  | nil => simp
  | cons a rest ih =>
    simp only [List.find?]
    cases hc : allowed.contains a with
    | false =>
      simp only [Bool.not_false, reduceCtorEq, false_iff]
      intro hall
      have hmem := hall a (List.mem_cons_self ..)
      have htrue : allowed.contains a = true := List.contains_iff_mem.mpr hmem
      rw [hc] at htrue; cases htrue
    | true =>
      simp only [Bool.not_true]
      rw [ih]
      constructor
      · intro hrest x hx
        rcases List.mem_cons.mp hx with rfl | hr
        · exact List.contains_iff_mem.mp hc
        · exact hrest x hr
      · intro hall x hx
        exact hall x (List.mem_cons_of_mem _ hx)

/-- **Exact Fail-Closed Equivalence Theorem**:
    `findDisallowedCommand ... = none` IF AND ONLY IF every token, G-code, fractional G-subcode,
    M-code, and `G65` macro call in the block lies in the explicitly verified whitelist! -/
theorem findDisallowedCommand_eq_none_iff
    (allowedG : List Int) (allowedGSub : List (Int × Int)) (allowedM : List Int)
    (unknownCmds : List String) (gCodes : List Int) (gSubCodes : List (Int × Int))
    (mCodes : List Int) (pWord : Option Int) :
    findDisallowedCommand allowedG allowedGSub allowedM unknownCmds gCodes gSubCodes mCodes pWord = none ↔
      BlockFailClosed allowedG allowedGSub allowedM unknownCmds gCodes gSubCodes mCodes pWord := by
  unfold findDisallowedCommand BlockFailClosed
  cases unknownCmds with
  | cons cmd rest =>
    simp
  | nil =>
    dsimp only
    cases hg : gCodes.find? (fun g => !allowedG.contains g) with
    | some g =>
      simp only [reduceCtorEq, false_iff]
      intro ⟨_, hallG, _, _, _⟩
      have hnone := (find?_not_contains_eq_none_iff allowedG gCodes).mpr hallG
      rw [hnone] at hg; cases hg
    | none =>
      dsimp only
      cases hgs : gSubCodes.find? (fun gs => !allowedGSub.contains gs) with
      | some gs =>
        simp only [reduceCtorEq, false_iff]
        intro ⟨_, _, hallGS, _, _⟩
        have hnone := (find?_not_contains_eq_none_iff allowedGSub gSubCodes).mpr hallGS
        rw [hnone] at hgs; cases hgs
      | none =>
        dsimp only
        cases hm : mCodes.find? (fun m => !allowedM.contains m) with
        | some m =>
          simp only [reduceCtorEq, false_iff]
          intro ⟨_, _, _, hallM, _⟩
          have hnone := (find?_not_contains_eq_none_iff allowedM mCodes).mpr hallM
          rw [hnone] at hm; cases hm
        | none =>
          dsimp only
          have hG := (find?_not_contains_eq_none_iff allowedG gCodes).mp hg
          have hGS := (find?_not_contains_eq_none_iff allowedGSub gSubCodes).mp hgs
          have hM := (find?_not_contains_eq_none_iff allowedM mCodes).mp hm
          cases h65 : gCodes.contains 65 with
          | false =>
            simp only [Bool.false_eq_true, ↓reduceIte, true_iff]
            refine ⟨trivial, hG, hGS, hM, ?_⟩
            intro hmem
            have htrue := List.contains_iff_mem.mpr hmem
            rw [h65] at htrue; cases htrue
          | true =>
            simp only [↓reduceIte]
            have hmem65 : (65 : Int) ∈ gCodes := List.contains_iff_mem.mp h65
            cases hp : pWord with
            | none =>
              simp only [reduceCtorEq, false_iff]
              intro ⟨_, _, _, _, hmac⟩
              obtain ⟨p, hpeq, _⟩ := hmac hmem65
              cases hpeq
            | some p =>
              dsimp only
              cases hpa : allowedProbeMacroP.contains p with
              | false =>
                simp only [Bool.false_eq_true, ↓reduceIte, reduceCtorEq, false_iff]
                intro ⟨_, _, _, _, hmac⟩
                obtain ⟨p', hp', hpmem⟩ := hmac hmem65
                injection hp' with hpeq; subst hpeq
                have htrue := List.contains_iff_mem.mpr hpmem
                rw [hpa] at htrue; cases htrue
              | true =>
                simp only [↓reduceIte, true_iff]
                exact ⟨trivial, hG, hGS, hM, fun _ => ⟨p, rfl, List.contains_iff_mem.mp hpa⟩⟩

def Block.hasG (b : Block) (code : Int) : Bool :=
  b.gCodes.contains code

def Block.hasGSub (b : Block) (major minor : Int) : Bool :=
  b.gSubCodes.contains (major, minor)

def Block.hasM (b : Block) (code : Int) : Bool :=
  b.mCodes.contains code

def Block.hasAxisWord (b : Block) : Bool :=
  b.x.isSome || b.y.isSome || b.z.isSome

def Block.hasIJ (b : Block) : Bool :=
  b.i.isSome || b.j.isSome

def Block.hasCompG (b : Block) : Bool :=
  b.hasG 40 || b.hasG 41 || b.hasG 42

def Block.hasMotionG (b : Block) : Bool :=
  b.hasG 0 || b.hasG 1 || b.hasG 2 || b.hasG 3

/-- Last plane-selection G-code (`G17`/`G18`/`G19`) present in `gs`, if any. -/
def lastPlaneMode : List Int → Option PlaneMode
  | [] => none
  | g :: gs =>
    match lastPlaneMode gs with
    | some p => some p
    | none =>
      if g == 17 then some .g17XY
      else if g == 18 then some .g18XZ
      else if g == 19 then some .g19YZ
      else none

/-- Update high-speed contour smoothing modal state across ISO/Fanuc/Haas/Okuma/Siemens dialects:
    - ON:  `G05.1 Q>0`, `G05 P>0`, `G131`, `G187` with `P` or `E`, `CYCLE832(...)`
    - OFF: `G05.1 Q0`, `G05 P0`, `G130`, bare `G187` (no `P`/`E`), `CYCLE832()` / `_OFF`. -/
def updateSmoothing (cur : Bool) (gCodes : List Int) (gSubCodes : List (Int × Int))
    (p q : Option Int) (e : Option Micron) (cycle832On cycle832Off : Bool) : Bool :=
  if cycle832Off then false
  else if cycle832On then true
  else if gSubCodes.contains (5, 1) then
    decide (q.getD 0 > 0)
  else if gCodes.contains 5 then
    decide (p.getD 0 > 0)
  else if gCodes.contains 130 then false
  else if gCodes.contains 131 then true
  else if gCodes.contains 187 then
    p.isSome || e.isSome
  else cur

/-- Last motion-group G-code (`G00`/`G01`/`G02`/`G03`/`G80`) present in `gs`, if any. -/
def lastMotionG : List Int → Option MotionMode
  | [] => none
  | g :: gs =>
    match lastMotionG gs with
    | some m => some m
    | none =>
      if g == 0 then some .rapid
      else if g == 1 then some .linear
      else if g == 2 then some .arcCW
      else if g == 3 then some .arcCCW
      else if g == 80 then some .cannedOff
      else none

/-- Effective motion mode on a block (explicit motion G-code overrides modal state). -/
def effectiveMotionMode (cur : MotionMode) (b : Block) : MotionMode :=
  match lastMotionG b.gCodes with
  | some m => m
  | none => cur

/-- Last work offset (`G54`..`G59`) present in `gs`, if any. -/
def lastWorkOffset : List Int → Option WorkOffset
  | [] => none
  | g :: gs =>
    match lastWorkOffset gs with
    | some w => some w
    | none =>
      if g == 54 then some .g54
      else if g == 55 then some .g55
      else if g == 56 then some .g56
      else if g == 57 then some .g57
      else if g == 58 then some .g58
      else if g == 59 then some .g59
      else none

/-- Last cutter/tool-nose compensation mode (`G40`/`G41`/`G42`) in `gs`, if any. -/
def lastCompMode : List Int → Option CompMode
  | [] => none
  | g :: gs =>
    match lastCompMode gs with
    | some c => some c
    | none =>
      if g == 40 then some .offG40
      else if g == 41 then some .leftG41
      else if g == 42 then some .rightG42
      else none

/-- Check whether `MotionMode` is an interpolated motion command (`G00`/`G01`/`G02`/`G03`). -/
def MotionMode.isMove : MotionMode → Bool
  | .rapid | .linear | .arcCW | .arcCCW => true
  | .none | .cannedOff => false

/-- Check whether `MotionMode` is a feed/arc cutting move (`G01`/`G02`/`G03`). -/
def MotionMode.isCut : MotionMode → Bool
  | .linear | .arcCW | .arcCCW => true
  | .none | .rapid | .cannedOff => false

/-! ## 3. Safety Violations & Checker Result Types -/

inductive ViolationKind where
  | rapidIntoChuck
  | rapidIntoViseFloor
  | rapidIntoKeepOut (boxName : String)
  | rapidPlungeIntoStock
  | rapidLateralBelowClearance
  | cssWithoutG50Clamp
  | invalidG50Rpm
  | unsafeTurretIndex
  | toolChangeWithTnrc
  | toolChangeWithoutZHome
  | g68LeakedAcrossToolChange
  | g68ActiveAtProgramEnd
  | axisTravelExceeded
  | cuttingWithoutToolLengthComp
  | cuttingWithSpindleStopped
  | motionInIncrementalG91
  | spindleRunningAtProgramEnd
  | cannedCycleActiveAtEnd
  | missingProgramEnd
  | threadingInCssG96
  | unrecognizedCommand (cmd : String)
  | arcGeometryInconsistent
  | arcIntoKeepOut (boxName : String)
  | compOnArc
  | compActiveAtToolChangeOrEnd
  | tappingModalConflict
  | holderIntoKeepOut (boxName : String)
  | tapWithoutPriorDrill
  | dialectCommandForbidden (cmd : String)
  | transActiveAtToolChangeOrEnd
  | degenerateFullCircleArc
  | missingSetupFlipStop
  deriving Repr, DecidableEq

structure SafetyViolation where
  lineNo : Nat
  kind   : ViolationKind
  detail : String
  deriving Repr, DecidableEq

inductive CheckResult where
  | accept (blocksChecked : Nat)
  | reject (violation : SafetyViolation)
  deriving Repr, DecidableEq

/-- Helper guard for clean compositional safety checks in `Except`. -/
def requireBool (cond : Bool) (err : SafetyViolation) : Except SafetyViolation Unit :=
  if cond then .ok () else .error err

theorem requireBool_eq_ok_iff (cond : Bool) (err : SafetyViolation) :
    requireBool cond err = .ok () ↔ cond = true := by
  unfold requireBool
  cases cond <;> simp

theorem bind_requireBool_ok {α : Type} {cond : Bool} {err : SafetyViolation}
    {k : Unit → Except SafetyViolation α} {res : α}
    (h : (requireBool cond err >>= k) = .ok res) :
    cond = true ∧ k () = .ok res := by
  unfold requireBool at h
  cases cond with
  | false => simp [Bind.bind, Except.bind] at h
  | true => simp [Bind.bind, Except.bind] at h; exact ⟨rfl, h⟩

theorem bind_unit_ok {α : Type} {m : Except SafetyViolation Unit}
    {k : Unit → Except SafetyViolation α} {res : α}
    (h : (m >>= k) = .ok res) :
    m = .ok () ∧ k () = .ok res := by
  cases m with
  | error e => simp [Bind.bind, Except.bind] at h
  | ok u => cases u; simp [Bind.bind, Except.bind] at h; exact ⟨rfl, h⟩

/-! ## 4. 2-Axis CNC Lathe Modal State Machine & Soundness Proofs -/

/-- Safety configuration for a 2-axis turning center (Syntec 22TA / Fanuc ISO). -/
structure LatheConfig where
  bounds        : AxisBounds
  chuckJawFaceZ : Micron            -- Z <= chuckJawFaceZ is chuck jaw keep-out zone
  stockOdDia    : Micron            -- Raw bar OD diameter (um)
  stockFrontZ   : Micron            -- Front Z boundary of stock envelope (um, typically 0)
  safeIndexMinX : Micron            -- Safe turret index X diameter threshold (um)
  safeIndexMinZ : Micron            -- Safe turret index Z threshold (um)
  maxMachineRpm : Rpm               -- Machine spindle maximum RPM limit
  keepOuts      : List KeepOutBox := []
  deriving Repr, DecidableEq

/-- Default Syntec 22TA turning center profile matching `src/machines/lathe.rs`. -/
def defaultLatheConfig : LatheConfig := {
  bounds        := { xMin := -10000, xMax := 210000, yMin := -1000, yMax := 1000, zMin := -520000, zMax := 200000 }
  chuckJawFaceZ := -95000     -- -95.000 mm (matches `drive_shaft_lathe.cnc` jaw_face_z)
  stockOdDia    := 45000      --  45.000 mm raw bar OD
  stockFrontZ   := 0          --   0.000 mm finished front face
  safeIndexMinX := 100000     -- 100.000 mm diameter clear of bar & chuck
  safeIndexMinZ := 20000      --  20.000 mm in front of part face
  maxMachineRpm := 4000       -- Syntec 22TA 4000 RPM limit
  keepOuts      := []
}

/-- Operational modal state of a 2-axis CNC lathe controller. -/
structure LatheState where
  motionMode       : MotionMode
  spindleMode      : SpindleMode
  spindleOn        : Bool
  g50Clamp         : Option Rpm
  workOffset       : WorkOffset
  compMode         : CompMode
  inTapCycle       : Bool
  curX             : Micron
  curZ             : Micron
  atSafeHome       : Bool
  hasEnded         : Bool
  hasCenterPilot   : Bool := false
  pilotDepthZ      : Micron := 0
  pendingIdCut     : Option (Micron × Micron) := none
  clearedBores     : List (Micron × Micron) := []
  activeWorkOffset : Option Int := none
  hasCutInSetup    : Bool := false
  sawM00SinceCut   : Bool := false
  deriving Repr, DecidableEq

def LatheState.initial (cfg : LatheConfig) : LatheState := {
  motionMode       := .none
  spindleMode      := .stopped
  spindleOn        := false
  g50Clamp         := none
  workOffset       := .none
  compMode         := .offG40
  inTapCycle       := false
  curX             := cfg.safeIndexMinX
  curZ             := cfg.safeIndexMinZ
  atSafeHome       := true
  hasEnded         := false
  hasCenterPilot   := false
  pilotDepthZ      := 0
  pendingIdCut     := none
  clearedBores     := []
  activeWorkOffset := none
  hasCutInSetup    := false
  sawM00SinceCut   := false
}

/-- Extract active lathe work-offset identifier (`54`..`59` for `G54`..`G59`, or `1000+h` for Okuma `G15 H<h>`). -/
def latheBlockWorkOffset (b : Block) : Option Int :=
  match lastWorkOffset b.gCodes with
  | some .g54 => some 54
  | some .g55 => some 55
  | some .g56 => some 56
  | some .g57 => some 57
  | some .g58 => some 58
  | some .g59 => some 59
  | some .none | none =>
    if b.hasG 15 then b.h.map (fun hv => 1000 + hv) else none

/-- Whether block `b` switches to a DIFFERENT lathe work offset than the currently active setup offset. -/
def isLatheWorkOffsetSwitch (st : LatheState) (b : Block) : Bool :=
  match st.activeWorkOffset, latheBlockWorkOffset b with
  | some oldW, some newW => oldW != newW
  | _, _ => false

/-- Mathematical predicate: rapid move `(curX -> nextX, nextZ)` lies strictly inside a
    previously confirmed cleared ID bore cylinder `[0 <= X < boreDia, boreBotZ <= Z <= stockFrontZ]`. -/
def inClearedBore (bores : List (Micron × Micron)) (curX nextX nextZ : Micron) : Prop :=
  ∃ b ∈ bores, curX < b.1 ∧ nextX < b.1 ∧ b.2 ≤ nextZ

/-- Executable boolean test for cleared ID bore containment. -/
def inClearedBoreB (bores : List (Micron × Micron)) (curX nextX nextZ : Micron) : Bool :=
  bores.any (fun b => decide (curX < b.1) && decide (nextX < b.1) && decide (b.2 ≤ nextZ))

theorem inClearedBoreB_eq_true_iff (bores : List (Micron × Micron)) (curX nextX nextZ : Micron) :
    inClearedBoreB bores curX nextX nextZ = true ↔ inClearedBore bores curX nextX nextZ := by
  unfold inClearedBoreB inClearedBore
  simp only [List.any_eq_true, Bool.and_eq_true, decide_eq_true_eq, and_assoc]

/-- Program-end block (`M30` or `M02`). -/
def isLatheEndBlock (b : Block) : Bool :=
  b.hasM 30 || b.hasM 2

/-- Machine-home return (`G28` or `G53`). -/
def isLatheHomeBlock (b : Block) : Bool :=
  b.hasG 28 || b.hasG 53

/-- Non-motion control block (end/home/dwell/shift/macro/pause/tool-change). -/
def isLatheNonMotionBlock (b : Block) : Bool :=
  isLatheEndBlock b || isLatheHomeBlock b ||
  b.hasG 4 || b.hasG 52 || b.hasG 65 || b.hasG 10 ||
  b.hasM 0 || b.hasM 1 || b.t.isSome || b.transOn || b.transOff

/-- G92 / G76 single-point threading cycle block. -/
def isLatheThreadG92 (b : Block) : Bool :=
  !isLatheNonMotionBlock b && (b.hasG 92 || b.hasG 76)

/-- G74 peck-drill cutting block (second block with Z depth). -/
def isLathePeckG74Cut (b : Block) : Bool :=
  !isLatheNonMotionBlock b && b.hasG 74 && b.z.isSome

/-- G84 / Siemens CYCLE84 centerline tapping cycle block. -/
def isLatheTapG84 (b : Block) : Bool :=
  !isLatheNonMotionBlock b && (b.hasG 84 || b.siemensTapCycle || b.siemensMcallTap)

/-- Standard interpolated motion (`G00`/`G01`/`G02`/`G03`) with axis coordinates. -/
def isLatheStdMotion (st : LatheState) (b : Block) : Bool :=
  !isLatheNonMotionBlock b && !b.hasG 92 && !b.hasG 76 && !b.hasG 74 && !b.hasG 84 &&
  b.hasAxisWord && (effectiveMotionMode st.motionMode b).isMove

/-- `G00` rapid motion block. -/
def isLatheRapidMotion (st : LatheState) (b : Block) : Bool :=
  isLatheStdMotion st b && effectiveMotionMode st.motionMode b == .rapid

/-- Target `(nextX, nextZ)` of a lathe block relative to current state `st`. -/
def latheTargetXZ (st : LatheState) (b : Block) : Micron × Micron :=
  (b.x.getD st.curX, b.z.getD st.curZ)

/-- Next G50 clamp value produced by block `b`. -/
def nextLatheG50 (st : LatheState) (b : Block) : Option Rpm :=
  if b.hasG 50 then
    match b.s with
    | some s => some s
    | none   => st.g50Clamp
  else st.g50Clamp

/-- Next spindle mode produced by block `b`. -/
def nextLatheSpindleMode (st : LatheState) (b : Block) : SpindleMode :=
  if b.hasG 96 then .cssG96
  else if b.hasG 97 then .rpmG97
  else if b.hasM 5 then .stopped
  else st.spindleMode

/-- Independent operational semantics of a 2-axis CNC lathe executing one block. -/
def stepLathe (cfg : LatheConfig) (st : LatheState) (b : Block) : LatheState :=
  let workOffset'  := (lastWorkOffset b.gCodes).getD st.workOffset
  let compMode'    := (lastCompMode b.gCodes).getD st.compMode
  let g50Clamp'    := nextLatheG50 st b
  let spindleMode' := nextLatheSpindleMode st b
  let spindleOn'   :=
    if b.hasM 5 then false
    else if b.hasM 3 || b.hasM 4 then true
    else st.spindleOn
  let inTapCycle'  :=
    if b.hasG 80 then false
    else if b.hasG 84 then true
    else st.inTapCycle
  let motionMode0  := effectiveMotionMode st.motionMode b
  let woSwitch     := isLatheWorkOffsetSwitch st b
  let activeWO'    := match latheBlockWorkOffset b with | some w => some w | none => st.activeWorkOffset
  let isCutNow     :=
    (isLatheStdMotion st b && motionMode0.isCut) ||
    isLathePeckG74Cut b || isLatheTapG84 b || isLatheThreadG92 b
  let hasCut'      := if woSwitch then isCutNow else (st.hasCutInSetup || isCutNow)
  let sawM00'      :=
    if woSwitch then false
    else if isCutNow then false
    else if b.hasM 0 then true
    else st.sawM00SinceCut
  let baseHasPilot := if woSwitch then false else st.hasCenterPilot
  let basePilotZ   := if woSwitch then 0 else st.pilotDepthZ
  let baseBores    := if woSwitch then [] else st.clearedBores

  if isLatheEndBlock b then
    { st with
      motionMode := motionMode0, spindleMode := spindleMode', spindleOn := spindleOn',
      g50Clamp := g50Clamp', workOffset := workOffset', compMode := compMode',
      inTapCycle := inTapCycle', hasEnded := true, pendingIdCut := none,
      hasCenterPilot := baseHasPilot, pilotDepthZ := basePilotZ, clearedBores := baseBores,
      activeWorkOffset := activeWO', hasCutInSetup := hasCut', sawM00SinceCut := sawM00' }
  else if isLatheHomeBlock b then
    let nx := if b.u.isSome || b.x.isSome then cfg.safeIndexMinX else st.curX
    let nz := if b.w.isSome || b.z.isSome then cfg.safeIndexMinZ else st.curZ
    { st with
      motionMode := motionMode0, spindleMode := spindleMode', spindleOn := spindleOn',
      g50Clamp := g50Clamp', workOffset := workOffset', compMode := compMode',
      inTapCycle := inTapCycle', curX := nx, curZ := nz, atSafeHome := true, pendingIdCut := none,
      hasCenterPilot := baseHasPilot, pilotDepthZ := basePilotZ, clearedBores := baseBores,
      activeWorkOffset := activeWO', hasCutInSetup := hasCut', sawM00SinceCut := sawM00' }
  else if b.t.isSome then
    { st with
      motionMode := .none, spindleMode := spindleMode', spindleOn := spindleOn',
      g50Clamp := g50Clamp', workOffset := workOffset', compMode := compMode',
      inTapCycle := inTapCycle', pendingIdCut := none,
      hasCenterPilot := baseHasPilot, pilotDepthZ := basePilotZ, clearedBores := baseBores,
      activeWorkOffset := activeWO', hasCutInSetup := hasCut', sawM00SinceCut := sawM00' }
  else if isLatheStdMotion st b then
    let (nx, nz) := latheTargetXZ st b
    let isPilotDrill := (motionMode0 == .linear) && decide (nx == 0) && decide (nz < cfg.stockFrontZ)
    let hasCenterPilot' := baseHasPilot || isPilotDrill
    let pilotDepthZ' := if isPilotDrill then min basePilotZ nz else basePilotZ
    let clearedBores' :=
      match st.pendingIdCut with
      | some (cutDia, cutZ) =>
        if !woSwitch && decide (nx < cutDia) && decide (st.curZ < cfg.stockFrontZ) && decide (nz ≤ cutZ + 1000) then
          baseBores ++ [(cutDia, cutZ)]
        else
          baseBores
      | none => baseBores
    let isCandidateIdBore :=
      baseHasPilot &&
      (motionMode0 == .linear) &&
      decide (nx == st.curX) &&
      decide (nx > 0) &&
      decide (nx < cfg.stockOdDia) &&
      decide (nz < st.curZ) &&
      decide (nz < cfg.stockFrontZ) &&
      decide (nz ≥ basePilotZ) &&
      (decide (st.curZ ≥ cfg.stockFrontZ) || decide (st.curZ ≥ basePilotZ))
    let pendingIdCut' := if isCandidateIdBore then some (nx, nz) else none
    { st with
      motionMode := motionMode0, spindleMode := spindleMode', spindleOn := spindleOn',
      g50Clamp := g50Clamp', workOffset := workOffset', compMode := compMode',
      inTapCycle := inTapCycle', curX := nx, curZ := nz, atSafeHome := false,
      hasCenterPilot := hasCenterPilot', pilotDepthZ := pilotDepthZ',
      pendingIdCut := pendingIdCut', clearedBores := clearedBores',
      activeWorkOffset := activeWO', hasCutInSetup := hasCut', sawM00SinceCut := sawM00' }
  else
    let isCycle := isLathePeckG74Cut b || isLatheTapG84 b || isLatheThreadG92 b
    let (nx, nz) := latheTargetXZ st b
    let isPilotCycle := isLathePeckG74Cut b && decide (nx == 0) && decide (nz < cfg.stockFrontZ)
    let hasCenterPilot' := baseHasPilot || isPilotCycle
    let pilotDepthZ' := if isPilotCycle then min basePilotZ nz else basePilotZ
    let pendingIdCut' := if isCycle || woSwitch then none else st.pendingIdCut
    { st with
      motionMode := motionMode0, spindleMode := spindleMode', spindleOn := spindleOn',
      g50Clamp := g50Clamp', workOffset := workOffset', compMode := compMode',
      inTapCycle := inTapCycle',
      hasCenterPilot := hasCenterPilot', pilotDepthZ := pilotDepthZ',
      pendingIdCut := pendingIdCut', clearedBores := baseBores,
      activeWorkOffset := activeWO', hasCutInSetup := hasCut', sawM00SinceCut := sawM00' }

private theorem stepLathe_g50Clamp (cfg : LatheConfig) (st : LatheState) (b : Block) :
    (stepLathe cfg st b).g50Clamp = nextLatheG50 st b := by
  unfold stepLathe
  dsimp only
  by_cases h1 : isLatheEndBlock b = true
  · simp [h1]
  · simp only [h1, Bool.false_eq_true, ↓reduceIte]
    by_cases h2 : isLatheHomeBlock b = true
    · simp [h2]
    · simp only [h2, Bool.false_eq_true, ↓reduceIte]
      by_cases h3 : b.t.isSome = true
      · simp [h3]
      · simp only [h3, Bool.false_eq_true, ↓reduceIte]
        by_cases h4 : isLatheStdMotion st b = true <;> simp [h4]

private theorem stepLathe_spindleMode (cfg : LatheConfig) (st : LatheState) (b : Block) :
    (stepLathe cfg st b).spindleMode = nextLatheSpindleMode st b := by
  unfold stepLathe
  dsimp only
  by_cases h1 : isLatheEndBlock b = true
  · simp [h1]
  · simp only [h1, Bool.false_eq_true, ↓reduceIte]
    by_cases h2 : isLatheHomeBlock b = true
    · simp [h2]
    · simp only [h2, Bool.false_eq_true, ↓reduceIte]
      by_cases h3 : b.t.isSome = true
      · simp [h3]
      · simp only [h3, Bool.false_eq_true, ↓reduceIte]
        by_cases h4 : isLatheStdMotion st b = true <;> simp [h4]

/-- Single step record in a lathe controller execution trace. -/
structure LatheStepRecord where
  lineNo : Nat
  pre    : LatheState
  blk    : Block
  post   : LatheState
  deriving Repr, DecidableEq

/-- Full step-by-step execution trace of a lathe G-code program. -/
def execLatheTrace (cfg : LatheConfig) (st : LatheState) : List Block → List LatheStepRecord
  | [] => []
  | b :: bs =>
    let st' := stepLathe cfg st b
    { lineNo := b.lineNo, pre := st, blk := b, post := st' } :: execLatheTrace cfg st' bs

/-- Final controller state after executing a lathe program. -/
def execLatheState (cfg : LatheConfig) (st : LatheState) : List Block → LatheState
  | [] => st
  | b :: bs => execLatheState cfg (stepLathe cfg st b) bs

/-! ### Lathe Mathematical Safety Specifications (`Prop`) -/

/-- Invariant 1 (Lathe — Swept-Path 3D Segment Clearance): No rapid (`G00`) move enters the
    chuck jaw keep-out zone or ANY 3D keep-out box ANYWHERE along its straight-line path `t ∈ [0, 1]`
    mid-flight, nor plunges axially below `stockFrontZ` inside raw stock OD unless strictly inside
    a previously drilled & inward-retract-confirmed cleared ID bore cylinder. -/
def LatheSafeRapid (cfg : LatheConfig) (rec : LatheStepRecord) : Prop :=
  isLatheRapidMotion rec.pre rec.blk = true →
    rec.post.curZ > cfg.chuckJawFaceZ ∧
    (∀ t : Rat, 0 ≤ t → t ≤ 1 → (cfg.chuckJawFaceZ : Rat) < segCoord rec.pre.curZ rec.post.curZ t) ∧
    outsideAllKeepOuts cfg.keepOuts rec.post.curX 0 rec.post.curZ ∧
    segmentClearsAllKeepOuts cfg.keepOuts rec.pre.curX 0 rec.pre.curZ rec.post.curX 0 rec.post.curZ ∧
    ((rec.post.curZ < rec.pre.curZ ∧ rec.post.curZ < cfg.stockFrontZ) →
      ((rec.pre.curX ≥ cfg.stockOdDia ∧ rec.post.curX ≥ cfg.stockOdDia) ∨
       inClearedBore rec.pre.clearedBores rec.pre.curX rec.post.curX rec.post.curZ))

/-- Invariant 7 (Lathe — Fail-Closed Gatekeeper): Every block contains ONLY explicitly
    verified lathe G-codes, fractional G-subcodes, M-codes, and approved probe macros. -/
def LatheFailClosed (rec : LatheStepRecord) : Prop :=
  BlockFailClosed allowedLatheG allowedLatheGSub allowedLatheM
    rec.blk.unknownCmds rec.blk.gCodes rec.blk.gSubCodes rec.blk.mCodes rec.blk.p

/-- Invariant 2 (Lathe): Constant Surface Speed (`G96`) is NEVER active without
    a valid prior `G50 S<max>` clamp within `(0, maxMachineRpm]`. -/
def LatheCssClamped (cfg : LatheConfig) (rec : LatheStepRecord) : Prop :=
  rec.post.spindleMode = .cssG96 →
    ∃ s : Rpm, rec.post.g50Clamp = some s ∧ 0 < s ∧ s ≤ cfg.maxMachineRpm

/-- Invariant 3 (Lathe): Turret tool change (`Txxoo`) never indexes inside the
    unsafe envelope and never indexes while TNRC (`G41`/`G42`) is active. -/
def LatheSafeToolIndex (cfg : LatheConfig) (rec : LatheStepRecord) : Prop :=
  rec.blk.t.isSome = true →
    (rec.pre.atSafeHome = true ∨
     rec.pre.curX ≥ cfg.safeIndexMinX ∨
     rec.pre.curZ ≥ cfg.safeIndexMinZ) ∧
    rec.pre.compMode = .offG40

/-- Invariant 4 (Lathe): Every commanded motion stays within configured machine
    axis travel limits and outside the chuck jaw keep-out zone. -/
def LatheWithinTravel (cfg : LatheConfig) (rec : LatheStepRecord) : Prop :=
  (isLatheStdMotion rec.pre rec.blk = true →
    cfg.bounds.contains rec.post.curX 0 rec.post.curZ ∧
    rec.post.curZ > cfg.chuckJawFaceZ) ∧
  ((isLatheThreadG92 rec.blk = true ∨ isLathePeckG74Cut rec.blk = true ∨ isLatheTapG84 rec.blk = true) →
    let (tx, tz) := latheTargetXZ rec.pre rec.blk
    cfg.bounds.contains tx 0 tz ∧ tz > cfg.chuckJawFaceZ)

/-- Invariant 5 (Lathe): Synchronized threading (`G92`) and tapping (`G84`) never run in `G96` CSS. -/
def LatheSafeSyncCycles (rec : LatheStepRecord) : Prop :=
  (isLatheThreadG92 rec.blk = true ∨ isLatheTapG84 rec.blk = true) →
    rec.post.spindleMode ≠ .cssG96

/-- Invariant 6 (Lathe): Program end (`M30`/`M02`) requires spindle off, TNRC off, and no open tap cycle. -/
def LatheSafeEnd (rec : LatheStepRecord) : Prop :=
  isLatheEndBlock rec.blk = true →
    rec.post.spindleOn = false ∧
    rec.post.compMode = .offG40 ∧
    rec.post.inTapCycle = false

/-- Invariant 8 (Lathe — Multi-Setup Flip Stop & Centerline Tap Prerequisite):
    1. Switching to a different work offset (`G54`..`G59` / `G15 H<n>`) after cutting in the
       current setup requires an intervening `M00` operator pause for chuck flip / re-chuck.
    2. Centerline tapping (`G84` / `CYCLE84`) requires a previously drilled center pilot hole. -/
def LatheFlipStopAndTapSafe (rec : LatheStepRecord) : Prop :=
  (isLatheWorkOffsetSwitch rec.pre rec.blk = true → rec.pre.hasCutInSetup = true →
    rec.pre.sawM00SinceCut = true ∨ rec.blk.hasM 0 = true) ∧
  (isLatheTapG84 rec.blk = true → rec.pre.hasCenterPilot = true)

/-- Inductive state invariant maintained across every step of an accepted lathe program. -/
def LatheStateInv (cfg : LatheConfig) (st : LatheState) : Prop :=
  (∀ s : Rpm, st.g50Clamp = some s → 0 < s ∧ s ≤ cfg.maxMachineRpm) ∧
  (st.spindleMode = .cssG96 → ∃ s : Rpm, st.g50Clamp = some s ∧ 0 < s ∧ s ≤ cfg.maxMachineRpm)

/-! ### Executable Lathe Safety Gatekeeper -/

/-- Guard: Multi-setup `M00` flip-stop enforcement and centerline tap-before-drill prerequisite. -/
def guardLatheFlipStopAndTap (st : LatheState) (b : Block) : Except SafetyViolation Unit := do
  requireBool
    (!(isLatheWorkOffsetSwitch st b && st.hasCutInSetup) || (st.sawM00SinceCut || b.hasM 0))
    { lineNo := b.lineNo, kind := .missingSetupFlipStop,
      detail := "Multi-setup lathe work offset switched after cutting without intervening M00 operator flip/re-chuck stop." }
  requireBool
    (!isLatheTapG84 b || st.hasCenterPilot)
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill,
      detail := "Lathe centerline tapping cycle G84 commanded without a prior drilled centerline pilot hole." }

/-- Validate one lathe block against every safety rule sequentially (no rule can shadow another). -/
def checkLatheBlock (cfg : LatheConfig) (st : LatheState) (b : Block) : Except SafetyViolation LatheState := do
  -- 0. Fail-closed gatekeeper: reject any unrecognized command, G/M code, or unverified macro
  match findDisallowedCommand allowedLatheG allowedLatheGSub allowedLatheM
          b.unknownCmds b.gCodes b.gSubCodes b.mCodes b.p with
  | some badCmd =>
    .error { lineNo := b.lineNo, kind := .unrecognizedCommand badCmd,
             detail := s!"Fail-closed gatekeeper rejected unrecognized/unverified lathe command '{badCmd}'." }
  | none =>
  -- 0b. Multi-setup flip-stop M00 & centerline tap-before-drill prerequisite
  guardLatheFlipStopAndTap st b
  let st' := stepLathe cfg st b
  -- 1. G50 spindle speed clamp range check
  requireBool
    (!b.hasG 50 || match b.s with
      | some s => decide (0 < s) && decide (s ≤ cfg.maxMachineRpm)
      | none   => false)
    { lineNo := b.lineNo, kind := .invalidG50Rpm,
      detail := s!"G50 spindle clamp missing or outside valid range (1..={cfg.maxMachineRpm} RPM)." }
  -- 2. G96 CSS requires an active G50 max-RPM clamp
  requireBool
    (!(b.hasG 96 && st'.g50Clamp.isNone))
    { lineNo := b.lineNo, kind := .cssWithoutG50Clamp,
      detail := "Constant surface speed G96 activated without prior G50 S<max_rpm> spindle clamp." }
  -- 3. Turret tool change safe-envelope & TNRC checks
  requireBool
    (!b.t.isSome || (st.atSafeHome || decide (st.curX ≥ cfg.safeIndexMinX) || decide (st.curZ ≥ cfg.safeIndexMinZ)))
    { lineNo := b.lineNo, kind := .unsafeTurretIndex,
      detail := s!"Turret index T commanded inside unsafe envelope at X={st.curX}um, Z={st.curZ}um." }
  requireBool
    (!b.t.isSome || st.compMode == .offG40)
    { lineNo := b.lineNo, kind := .toolChangeWithTnrc,
      detail := "Turret index commanded while TNRC G41/G42 is active (cancel with G40)." }
  -- 4. Program end checks (M30 / M02)
  requireBool
    (!isLatheEndBlock b || !st'.spindleOn)
    { lineNo := b.lineNo, kind := .spindleRunningAtProgramEnd,
      detail := "Lathe spindle still running at program end (missing M05)." }
  requireBool
    (!isLatheEndBlock b || st'.compMode == .offG40)
    { lineNo := b.lineNo, kind := .toolChangeWithTnrc,
      detail := "TNRC G41/G42 still active at program end (missing G40)." }
  requireBool
    (!isLatheEndBlock b || !st'.inTapCycle)
    { lineNo := b.lineNo, kind := .cannedCycleActiveAtEnd,
      detail := "Lathe tapping cycle G84 still active at program end (missing G80)." }
  -- 5. Threading G92 / Peck G74 / Tap G84 checks
  let isSyncCycle := isLatheThreadG92 b || isLatheTapG84 b
  let isAnyCycle  := isSyncCycle || isLathePeckG74Cut b
  let (tx, tz)    := latheTargetXZ st b
  requireBool
    (!isSyncCycle || st'.spindleMode != .cssG96)
    { lineNo := b.lineNo, kind := .threadingInCssG96,
      detail := "Synchronized threading/tapping cycle executed in G96 CSS mode (switch to G97)." }
  requireBool
    (!isAnyCycle || decide (tz > cfg.chuckJawFaceZ))
    { lineNo := b.lineNo, kind := .rapidIntoChuck,
      detail := s!"Cycle target Z={tz}um breaches chuck jaw keep-out face Z={cfg.chuckJawFaceZ}um." }
  requireBool
    (!isAnyCycle || cfg.bounds.containsB tx 0 tz)
    { lineNo := b.lineNo, kind := .axisTravelExceeded,
      detail := s!"Cycle target (X={tx}um, Z={tz}um) exceeds lathe axis travel limits." }
  -- 6. Standard interpolated motion checks (G00 / G01 / G02 / G03)
  let isStd := isLatheStdMotion st b
  let isRap := isLatheRapidMotion st b
  requireBool
    (!isStd || decide (st'.curZ > cfg.chuckJawFaceZ))
    { lineNo := b.lineNo, kind := .rapidIntoChuck,
      detail := s!"Motion target Z={st'.curZ}um enters chuck jaw keep-out zone (Z <= {cfg.chuckJawFaceZ}um)." }
  requireBool
    (!isStd || cfg.bounds.containsB st'.curX 0 st'.curZ)
    { lineNo := b.lineNo, kind := .axisTravelExceeded,
      detail := s!"Motion target (X={st'.curX}um, Z={st'.curZ}um) exceeds lathe axis travel limits." }
  -- 7. Swept-path 3D segment rapid keep-out boxes, chuck jaw swept path & axial plunge into bar stock
  if isRap then
    requireBool
      (decide (st.curZ > cfg.chuckJawFaceZ))
      { lineNo := b.lineNo, kind := .rapidIntoChuck,
        detail := s!"Rapid G00 starts inside chuck jaw keep-out zone (curZ={st.curZ}um <= {cfg.chuckJawFaceZ}um)." }
    match findSegmentKeepOutCollision cfg.keepOuts st.curX 0 st.curZ st'.curX 0 st'.curZ with
    | some boxName =>
      .error { lineNo := b.lineNo, kind := .rapidIntoKeepOut boxName,
               detail := s!"Rapid G00 swept segment ({st.curX}um, {st.curZ}um) -> ({st'.curX}um, {st'.curZ}um) intersects keep-out box '{boxName}'." }
    | none =>
      requireBool
        (!(decide (st'.curZ < st.curZ) && decide (st'.curZ < cfg.stockFrontZ) &&
           !(decide (st.curX ≥ cfg.stockOdDia) && decide (st'.curX ≥ cfg.stockOdDia)) &&
           !inClearedBoreB st.clearedBores st.curX st'.curX st'.curZ))
        { lineNo := b.lineNo, kind := .rapidPlungeIntoStock,
          detail := s!"Rapid G00 plunges axially into bar stock envelope (X={st.curX}->{st'.curX}um < OD {cfg.stockOdDia}um, Z={st.curZ}->{st'.curZ}um)." }
      pure st'
  else
    pure st'

/-- Structural recursion checking every block of a lathe program. -/
def checkLatheLoop (cfg : LatheConfig) (st : LatheState) (count : Nat) : List Block → CheckResult
  | [] =>
    if st.hasEnded then .accept count
    else .reject { lineNo := count, kind := .missingProgramEnd,
                   detail := "Lathe program reached EOF without M30/M02 program end." }
  | b :: bs =>
    match checkLatheBlock cfg st b with
    | .error v => .reject v
    | .ok st'  => checkLatheLoop cfg st' (count + 1) bs

/-- Top-level executable safety gatekeeper for 2-axis lathe G-code programs. -/
def checkLatheProgram (cfg : LatheConfig) (prog : List Block) : CheckResult :=
  checkLatheLoop cfg (LatheState.initial cfg) 0 prog

/-! ### Lathe Soundness Lemmas & Machine-Checked Induction Theorems -/

private theorem guardLatheFlipStopAndTap_sound {cfg : LatheConfig} {st : LatheState} {b : Block}
    (hok : guardLatheFlipStopAndTap st b = .ok ()) :
    LatheFlipStopAndTapSafe { lineNo := b.lineNo, pre := st, blk := b, post := stepLathe cfg st b } := by
  unfold guardLatheFlipStopAndTap at hok
  obtain ⟨h1, hok⟩ := bind_requireBool_ok hok
  have h2 := (requireBool_eq_ok_iff _ _).mp hok
  dsimp only [LatheFlipStopAndTapSafe]
  refine ⟨?_, ?_⟩
  · intro hsw hcut
    simp only [hsw, hcut, Bool.and_self, Bool.not_true, Bool.false_or, Bool.or_eq_true] at h1
    exact h1
  · intro htap
    simp only [htap, Bool.not_true, Bool.false_or] at h2
    exact h2

private theorem checkLatheBlock_extract {cfg : LatheConfig} {st st' : LatheState} {b : Block}
    (hok : checkLatheBlock cfg st b = .ok st') :
    st' = stepLathe cfg st b ∧
    findDisallowedCommand allowedLatheG allowedLatheGSub allowedLatheM
      b.unknownCmds b.gCodes b.gSubCodes b.mCodes b.p = none ∧
    guardLatheFlipStopAndTap st b = .ok () ∧
    (!b.hasG 50 || match b.s with
      | some s => decide (0 < s) && decide (s ≤ cfg.maxMachineRpm)
      | none   => false) = true ∧
    (!(b.hasG 96 && st'.g50Clamp.isNone)) = true ∧
    (!b.t.isSome || (st.atSafeHome || decide (st.curX ≥ cfg.safeIndexMinX) || decide (st.curZ ≥ cfg.safeIndexMinZ))) = true ∧
    (!b.t.isSome || st.compMode == .offG40) = true ∧
    (!isLatheEndBlock b || !st'.spindleOn) = true ∧
    (!isLatheEndBlock b || st'.compMode == .offG40) = true ∧
    (!isLatheEndBlock b || !st'.inTapCycle) = true ∧
    (!(isLatheThreadG92 b || isLatheTapG84 b) || st'.spindleMode != .cssG96) = true ∧
    (!((isLatheThreadG92 b || isLatheTapG84 b) || isLathePeckG74Cut b) || decide ((latheTargetXZ st b).2 > cfg.chuckJawFaceZ)) = true ∧
    (!((isLatheThreadG92 b || isLatheTapG84 b) || isLathePeckG74Cut b) || cfg.bounds.containsB (latheTargetXZ st b).1 0 (latheTargetXZ st b).2) = true ∧
    (!isLatheStdMotion st b || decide (st'.curZ > cfg.chuckJawFaceZ)) = true ∧
    (!isLatheStdMotion st b || cfg.bounds.containsB st'.curX 0 st'.curZ) = true ∧
    (isLatheRapidMotion st b = true →
      decide (st.curZ > cfg.chuckJawFaceZ) = true ∧
      findSegmentKeepOutCollision cfg.keepOuts st.curX 0 st.curZ st'.curX 0 st'.curZ = none ∧
      (!(decide (st'.curZ < st.curZ) && decide (st'.curZ < cfg.stockFrontZ) &&
         !(decide (st.curX ≥ cfg.stockOdDia) && decide (st'.curX ≥ cfg.stockOdDia)) &&
         !inClearedBoreB st.clearedBores st.curX st'.curX st'.curZ)) = true) := by
  unfold checkLatheBlock at hok
  cases hfc : findDisallowedCommand allowedLatheG allowedLatheGSub allowedLatheM
      b.unknownCmds b.gCodes b.gSubCodes b.mCodes b.p with
  | some _ => rw [hfc] at hok; cases hok
  | none =>
  rw [hfc] at hok
  dsimp only at hok
  obtain ⟨hft, hok⟩ := bind_unit_ok hok
  obtain ⟨h1, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h2, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h3, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h4, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h5, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h6, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h7, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h8, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h9, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h10, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h11, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h12, hok⟩ := bind_requireBool_ok hok
  by_cases hrap : isLatheRapidMotion st b = true
  · simp only [hrap, ↓reduceIte] at hok
    obtain ⟨hpreZ, hok⟩ := bind_requireBool_ok hok
    cases hko : findSegmentKeepOutCollision cfg.keepOuts st.curX 0 st.curZ
                  (stepLathe cfg st b).curX 0 (stepLathe cfg st b).curZ with
    | some _ => rw [hko] at hok; cases hok
    | none =>
      rw [hko] at hok
      obtain ⟨h13, hok⟩ := bind_requireBool_ok hok
      simp only [pure, Except.pure, Except.ok.injEq] at hok
      subst hok
      exact ⟨rfl, rfl, hft, h1, h2, h3, h4, h5, h6, h7, h8, h9, h10, h11, h12,
        fun _ => ⟨hpreZ, hko, h13⟩⟩
  · have hrapF : isLatheRapidMotion st b = false := Bool.eq_false_iff.mpr hrap
    simp only [hrapF, Bool.false_eq_true, ↓reduceIte, pure, Except.pure, Except.ok.injEq] at hok
    subst hok
    exact ⟨rfl, rfl, hft, h1, h2, h3, h4, h5, h6, h7, h8, h9, h10, h11, h12, fun h => absurd h hrap⟩

private theorem checkLatheBlock_step_sound {cfg : LatheConfig} {st st' : LatheState} {b : Block}
    (hinv : LatheStateInv cfg st)
    (hok : checkLatheBlock cfg st b = .ok st') :
    let stepRec : LatheStepRecord := { lineNo := b.lineNo, pre := st, blk := b, post := st' }
    LatheStateInv cfg st' ∧
    LatheSafeRapid cfg stepRec ∧
    LatheCssClamped cfg stepRec ∧
    LatheSafeToolIndex cfg stepRec ∧
    LatheWithinTravel cfg stepRec ∧
    LatheSafeSyncCycles stepRec ∧
    LatheSafeEnd stepRec ∧
    LatheFailClosed stepRec ∧
    LatheFlipStopAndTapSafe stepRec := by
  obtain ⟨hst', hfc, hft, h1, h2, h3, h4, h5, h6, h7, h8, h9, h10, h11, h12, hrap⟩ :=
    checkLatheBlock_extract hok
  -- Prove LatheStateInv cfg st'
  have hg50_valid : ∀ s, st'.g50Clamp = some s → 0 < s ∧ s ≤ cfg.maxMachineRpm := by
    intro s hs
    rw [hst', stepLathe_g50Clamp] at hs
    unfold nextLatheG50 at hs
    by_cases hg50 : b.hasG 50 = true
    · simp only [hg50, ↓reduceIte] at hs
      simp only [hg50, Bool.not_true, Bool.false_or] at h1
      cases hbs : b.s with
      | none => rw [hbs] at h1; cases h1
      | some sv =>
        rw [hbs] at hs h1
        simp only [Option.some.injEq] at hs
        subst hs
        simp only [Bool.and_eq_true, decide_eq_true_eq] at h1
        exact h1
    · simp only [hg50] at hs
      exact hinv.1 s hs
  have hcss_inv : st'.spindleMode = .cssG96 →
      ∃ s : Rpm, st'.g50Clamp = some s ∧ 0 < s ∧ s ≤ cfg.maxMachineRpm := by
    intro hcss
    rw [hst', stepLathe_spindleMode] at hcss
    unfold nextLatheSpindleMode at hcss
    by_cases hg96 : b.hasG 96 = true
    · cases hc : st'.g50Clamp with
      | none =>
        simp only [hg96, hc, Option.isNone_none, Bool.and_self, Bool.not_true] at h2
        cases h2
      | some sv =>
        exact ⟨sv, rfl, hg50_valid sv hc⟩
    · simp only [hg96] at hcss
      by_cases hg97 : b.hasG 97 = true
      · simp only [hg97, ↓reduceIte] at hcss; cases hcss
      · simp only [hg97] at hcss
        by_cases hm5 : b.hasM 5 = true
        · simp only [hm5, ↓reduceIte] at hcss; cases hcss
        · simp only [hm5] at hcss
          obtain ⟨s0, hs0, _⟩ := hinv.2 hcss
          cases hc : st'.g50Clamp with
          | none =>
            exfalso
            rw [hst', stepLathe_g50Clamp] at hc
            unfold nextLatheG50 at hc
            by_cases hg50 : b.hasG 50 = true
            · simp only [hg50, ↓reduceIte] at hc
              cases hbs : b.s with
              | none => rw [hbs, hs0] at hc; cases hc
              | some sv => rw [hbs] at hc; cases hc
            · simp only [hg50, hs0] at hc; cases hc
          | some sv =>
            exact ⟨sv, rfl, hg50_valid sv hc⟩
  have hinv' : LatheStateInv cfg st' := ⟨hg50_valid, hcss_inv⟩
  have hftSound : LatheFlipStopAndTapSafe { lineNo := b.lineNo, pre := st, blk := b, post := st' } := by
    rw [hst']
    exact guardLatheFlipStopAndTap_sound (cfg := cfg) hft
  dsimp only
  refine ⟨hinv', ?_, hcss_inv, ?_, ?_, ?_, ?_, ?_, hftSound⟩
  · -- LatheSafeRapid (full 3D swept-path clearance!)
    intro hr
    have hstd : isLatheStdMotion st b = true := by
      unfold isLatheRapidMotion at hr
      simp only [Bool.and_eq_true] at hr
      exact hr.1
    obtain ⟨hpreZ, hko, hplunge⟩ := hrap hr
    simp only [hstd, Bool.not_true, Bool.false_or, decide_eq_true_eq] at h11
    simp only [decide_eq_true_eq] at hpreZ
    have hsegClr := findSegmentKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ _ hko
    have hendOut : outsideAllKeepOuts cfg.keepOuts st'.curX 0 st'.curZ :=
      fun box hb => (box.segmentClears_implies_endpoints_outside _ _ _ _ _ _ (hsegClr box hb)).2
    refine ⟨h11, segment_clears_z_gt_of_endpoints st.curZ st'.curZ cfg.chuckJawFaceZ hpreZ h11,
            hendOut, hsegClr, ?_⟩
    intro ⟨hlt1, hlt2⟩
    have hd1 : decide (st'.curZ < st.curZ) = true := decide_eq_true hlt1
    have hd2 : decide (st'.curZ < cfg.stockFrontZ) = true := decide_eq_true hlt2
    simp only [hd1, hd2, Bool.true_and, Bool.not_eq_true', Bool.and_eq_false_iff, Bool.not_eq_false'] at hplunge
    rcases hplunge with hod | hbore
    · left
      simp only [Bool.and_eq_true, decide_eq_true_eq] at hod
      exact hod
    · right
      exact (inClearedBoreB_eq_true_iff st.clearedBores st.curX st'.curX st'.curZ).mp hbore
  · -- LatheSafeToolIndex
    intro ht
    simp only [ht, Bool.not_true, Bool.false_or, Bool.or_eq_true, decide_eq_true_eq, beq_iff_eq] at h3 h4
    constructor
    · rcases h3 with (hhome | hx) | hz
      · exact Or.inl hhome
      · exact Or.inr (Or.inl hx)
      · exact Or.inr (Or.inr hz)
    · exact h4
  · -- LatheWithinTravel
    constructor
    · intro hstd
      simp only [hstd, Bool.not_true, Bool.false_or, decide_eq_true_eq] at h11 h12
      exact ⟨(AxisBounds.containsB_eq_true_iff _ _ _ _).mp h12, h11⟩
    · intro hcyc
      have hcycB : ((isLatheThreadG92 b || isLatheTapG84 b) || isLathePeckG74Cut b) = true := by
        rcases hcyc with h | h | h <;> simp [h]
      simp only [hcycB, Bool.not_true, Bool.false_or, decide_eq_true_eq] at h9 h10
      exact ⟨(AxisBounds.containsB_eq_true_iff _ _ _ _).mp h10, h9⟩
  · -- LatheSafeSyncCycles
    intro hsync
    have hsyncB : (isLatheThreadG92 b || isLatheTapG84 b) = true := by
      rcases hsync with h | h <;> simp [h]
    simp only [hsyncB, Bool.not_true, Bool.false_or, bne_iff_ne] at h8
    exact h8
  · -- LatheSafeEnd
    intro hend
    simp only [hend, Bool.not_true, Bool.false_or, Bool.not_eq_true', beq_iff_eq] at h5 h6 h7
    exact ⟨h5, h6, h7⟩
  · -- LatheFailClosed
    exact (findDisallowedCommand_eq_none_iff _ _ _ _ _ _ _ _).mp hfc

/-- Inductive loop soundness for arbitrary-length lathe programs. -/
private theorem checkLatheLoop_sound (cfg : LatheConfig) (prog : List Block)
    (st : LatheState) (count n : Nat)
    (hinv : LatheStateInv cfg st)
    (hacc : checkLatheLoop cfg st count prog = .accept n) :
    (∀ rec ∈ execLatheTrace cfg st prog,
      LatheSafeRapid cfg rec ∧
      LatheCssClamped cfg rec ∧
      LatheSafeToolIndex cfg rec ∧
      LatheWithinTravel cfg rec ∧
      LatheSafeSyncCycles rec ∧
      LatheSafeEnd rec ∧
      LatheFailClosed rec ∧
      LatheFlipStopAndTapSafe rec) ∧
    (execLatheState cfg st prog).hasEnded = true := by
  induction prog generalizing st count with
  | nil =>
    simp only [checkLatheLoop] at hacc
    split at hacc
    · rename_i hend
      exact ⟨(fun _ h => nomatch h), hend⟩
    · cases hacc
  | cons b bs ih =>
    simp only [checkLatheLoop] at hacc
    cases hchk : checkLatheBlock cfg st b with
    | error _ => rw [hchk] at hacc; cases hacc
    | ok st' =>
      rw [hchk] at hacc
      have hst' := (checkLatheBlock_extract hchk).1
      obtain ⟨hinv', hs1, hs2, hs3, hs4, hs5, hs6, hs7, hs8⟩ := checkLatheBlock_step_sound hinv hchk
      obtain ⟨hrest, hend⟩ := ih st' (count + 1) hinv' hacc
      subst hst'
      constructor
      · intro rec hmem
        simp only [execLatheTrace, List.mem_cons] at hmem
        rcases hmem with rfl | htail
        · exact ⟨hs1, hs2, hs3, hs4, hs5, hs6, hs7, hs8⟩
        · exact hrest rec htail
      · simpa [execLatheState] using hend

private theorem latheState_initial_inv (cfg : LatheConfig) :
    LatheStateInv cfg (LatheState.initial cfg) := by
  constructor
  · intro s hs; cases hs
  · intro hcss; cases hcss

/-- **Master Soundness Theorem (Lathe)**:
    For EVERY lathe configuration `cfg` and EVERY G-code program `prog` of arbitrary length,
    if `checkLatheProgram cfg prog = .accept n`, then EVERY step in the full execution trace
    satisfies 3D swept-path rapid safety, CSS G50 clamping, safe turret indexing, machine
    travel limits, synchronized cycle safety, clean program termination, fail-closed
    command/macro whitelisting, AND multi-setup flip-stop `M00` + centerline tap prerequisite. -/
theorem lathe_soundness_master (cfg : LatheConfig) (prog : List Block) (n : Nat)
    (h : checkLatheProgram cfg prog = .accept n) :
    (∀ rec ∈ execLatheTrace cfg (LatheState.initial cfg) prog,
      LatheSafeRapid cfg rec ∧
      LatheCssClamped cfg rec ∧
      LatheSafeToolIndex cfg rec ∧
      LatheWithinTravel cfg rec ∧
      LatheSafeSyncCycles rec ∧
      LatheSafeEnd rec ∧
      LatheFailClosed rec ∧
      LatheFlipStopAndTapSafe rec) ∧
    (execLatheState cfg (LatheState.initial cfg) prog).hasEnded = true :=
  checkLatheLoop_sound cfg prog (LatheState.initial cfg) 0 n (latheState_initial_inv cfg) h

/-- Soundness Theorem L1: No rapid (`G00`) 3D straight-line path ever pierces the chuck jaw
    keep-out face or any 3D keep-out box mid-flight, nor plunges axially into uncut bar stock. -/
theorem lathe_soundness_rapid_safety (cfg : LatheConfig) (prog : List Block) (n : Nat)
    (h : checkLatheProgram cfg prog = .accept n) :
    ∀ rec ∈ execLatheTrace cfg (LatheState.initial cfg) prog, LatheSafeRapid cfg rec :=
  fun rec hmem => ((lathe_soundness_master cfg prog n h).1 rec hmem).1

/-- Soundness Theorem L2: Turning CSS (`G96`) is NEVER active without a valid prior
    max-RPM clamp (`G50 S...` within `(0, maxMachineRpm]`). -/
theorem lathe_soundness_css_clamped (cfg : LatheConfig) (prog : List Block) (n : Nat)
    (h : checkLatheProgram cfg prog = .accept n) :
    ∀ rec ∈ execLatheTrace cfg (LatheState.initial cfg) prog, LatheCssClamped cfg rec :=
  fun rec hmem => ((lathe_soundness_master cfg prog n h).1 rec hmem).2.1

/-- Soundness Theorem L3: Turret tool change (`Txxoo`) NEVER indexes inside the unsafe
    workpiece/chuck envelope or while TNRC (`G41`/`G42`) is active. -/
theorem lathe_soundness_safe_turret_index (cfg : LatheConfig) (prog : List Block) (n : Nat)
    (h : checkLatheProgram cfg prog = .accept n) :
    ∀ rec ∈ execLatheTrace cfg (LatheState.initial cfg) prog, LatheSafeToolIndex cfg rec :=
  fun rec hmem => ((lathe_soundness_master cfg prog n h).1 rec hmem).2.2.1

/-- Soundness Theorem L4: Every commanded lathe move stays strictly within machine
    axis travel limits and clear of the chuck jaw face. -/
theorem lathe_soundness_travel_bounds (cfg : LatheConfig) (prog : List Block) (n : Nat)
    (h : checkLatheProgram cfg prog = .accept n) :
    ∀ rec ∈ execLatheTrace cfg (LatheState.initial cfg) prog, LatheWithinTravel cfg rec :=
  fun rec hmem => ((lathe_soundness_master cfg prog n h).1 rec hmem).2.2.2.1

/-- Soundness Theorem L5 (Fail-Closed Gatekeeper): No unrecognized motion, G/M code,
    subprogram call, or unverified macro is ever silently skipped in an accepted lathe program. -/
theorem lathe_soundness_fail_closed (cfg : LatheConfig) (prog : List Block) (n : Nat)
    (h : checkLatheProgram cfg prog = .accept n) :
    ∀ rec ∈ execLatheTrace cfg (LatheState.initial cfg) prog, LatheFailClosed rec :=
  fun rec hmem => ((lathe_soundness_master cfg prog n h).1 rec hmem).2.2.2.2.2.2.1

/-- Soundness Theorem L6 (Multi-Setup Flip Stop & Centerline Tap Prerequisite):
    Every work-offset switch after cutting in a lathe setup is preceded by an `M00` operator
    flip/re-chuck stop, and every centerline `G84`/`CYCLE84` tap has a prior drilled pilot hole. -/
theorem lathe_soundness_flip_stop_and_tap (cfg : LatheConfig) (prog : List Block) (n : Nat)
    (h : checkLatheProgram cfg prog = .accept n) :
    ∀ rec ∈ execLatheTrace cfg (LatheState.initial cfg) prog, LatheFlipStopAndTapSafe rec :=
  fun rec hmem => ((lathe_soundness_master cfg prog n h).1 rec hmem).2.2.2.2.2.2.2

/-! ## 5. 3-Axis VMC Milling Modal State Machine & Soundness Proofs -/

/-- Safety configuration for a 3-axis vertical machining center (Mitsubishi M80 / Fanuc ISO). -/
structure Mill3Config where
  dialect       : Mill3Dialect := .isoGeneric
  bounds        : AxisBounds
  retractZ      : Micron             -- Safe Z retract height (um)
  clearanceZ    : Micron             -- Minimum clearance height for lateral XY rapid traverses (um)
  plungeMarginZ : Micron := 500      -- Minimum air gap above uncut/cleared Z on vertical Z rapids (um)
  stockTopZ     : Micron             -- Initial uncut stock top Z (um, typically 0)
  viseJawTopZ   : Micron             -- Global vise/table keep-out Z ceiling (rapids must stay > viseJawTopZ)
  keepOuts       : List KeepOutBox := []
  stageKeepOuts  : List (List KeepOutBox) := [] -- Per-stage active keep-out boxes (indexed by `stageIdx`)
  baseClearanceZ : Option Micron := none        -- Optional lowered clearance plane after final stage faces down to `stockTopZ`
  holderRad      : Micron := 0                  -- Stepped tool-holder radius (um; 0 = disabled)
  fluteLen       : Micron := 0                  -- Flute/neck clearance length below holder (um; 0 = disabled)
  deriving Repr, DecidableEq

/-- Active 3D keep-out boxes for the current workholding `stageIdx`:
    combines global `cfg.keepOuts` with the active stage's keep-outs `cfg.stageKeepOuts[stageIdx]?`.
    When `cfg.stageKeepOuts = []` (legacy single-stage `--keep-out`), reduces identically to `cfg.keepOuts`. -/
def Mill3Config.activeKeepOuts (cfg : Mill3Config) (stageIdx : Nat) : List KeepOutBox :=
  cfg.keepOuts ++ (cfg.stageKeepOuts[stageIdx]?.getD [])

@[simp]
theorem Mill3Config.activeKeepOuts_of_nil (cfg : Mill3Config) (stageIdx : Nat)
    (h : cfg.stageKeepOuts = []) :
    cfg.activeKeepOuts stageIdx = cfg.keepOuts := by
  unfold Mill3Config.activeKeepOuts
  rw [h]
  simp

/-- Active lateral rapid clearance plane for the current workholding stage:
    when `cfg.baseClearanceZ = some baseZ`, lowers from raised `cfg.clearanceZ` to `baseZ`
    once the final workholding stage has cut down to `≤ cfg.stockTopZ`. -/
def Mill3Config.activeClearanceZ (cfg : Mill3Config) (stageIdx : Nat) (stageDeepestCutZ : Micron) : Micron :=
  match cfg.baseClearanceZ with
  | some baseZ =>
    if decide (stageIdx + 1 ≥ cfg.stageKeepOuts.length) && decide (stageDeepestCutZ ≤ cfg.stockTopZ) then
      baseZ
    else
      cfg.clearanceZ
  | none => cfg.clearanceZ

/-- Default Mitsubishi M80 3-axis VMC profile matching `src/machines/mill3.rs`. -/
def defaultMill3Config : Mill3Config := {
  bounds        := { xMin := -400000, xMax := 400000, yMin := -250000, yMax := 250000, zMin := -300000, zMax := 300000 }
  retractZ      := 35000       --  35.000 mm safe retract
  clearanceZ    := 2000        --   2.000 mm lateral rapid clearance plane
  plungeMarginZ := 500         --   0.500 mm vertical rapid approach margin above uncut stock / cleared floor
  stockTopZ     := 0           --   0.000 mm datum top face
  viseJawTopZ   := -50000      -- -50.000 mm table / vise floor keep-out
  keepOuts      := []
}

/-- Operational modal state of a 3-axis VMC controller. -/
structure Mill3State where
  motionMode       : MotionMode
  absMode          : Bool          -- true = G90 absolute, false = G91 incremental
  metricMode       : Bool          -- G21
  planeG17         : Bool          -- G17
  planeMode        : PlaneMode := .g17XY
  compMode         : CompMode := .offG40
  smoothingActive  : Bool := false
  spindleOn        : Bool
  tlcActive        : Bool          -- G43 H>0 active, cancelled by G49 or M06
  g68Active        : Bool          -- G68 coordinate rotation active, cancelled by G69
  transActive      : Bool := false -- Siemens `TRANS X.. Y.. Z..` local datum shift active
  workOffset       : WorkOffset
  inCannedCycle    : Bool          -- G81/G82/G83/G73/G84/G74/G284/G274 active, cancelled by G80
  cannedKind       : CannedKind := .none
  cannedZ          : Micron        -- Modal canned cycle bottom Z depth
  cannedRetractZ   : Micron        -- Modal canned cycle return Z height (G98 initial Z or G99 R-plane)
  siemensMcallKind : CannedKind := .none
  siemensMcallZ    : Micron := 0
  drilledHoles     : List (Micron × Micron × Micron) := []
  zAtHome          : Bool          -- Z retracted to machine home via G28/G53
  curX             : Micron
  curY             : Micron
  curZ             : Micron
  deepestCutZ      : Micron        -- Deepest Z already machined (initialized to stockTopZ)
  stageIdx         : Nat := 0      -- Active workholding stage index (advances on M00 clamp-swap boundaries)
  stageDeepestCutZ : Micron := 0   -- Deepest Z machined within the current workholding stage
  hasEnded         : Bool
  deriving Repr, DecidableEq

def Mill3State.initial (cfg : Mill3Config) : Mill3State := {
  motionMode       := .none
  absMode          := true
  metricMode       := false
  planeG17         := false
  planeMode        := .g17XY
  compMode         := .offG40
  smoothingActive  := false
  spindleOn        := false
  tlcActive        := false
  g68Active        := false
  transActive      := false
  workOffset       := .none
  inCannedCycle    := false
  cannedKind       := .none
  cannedZ          := cfg.stockTopZ
  cannedRetractZ   := cfg.retractZ
  siemensMcallKind := .none
  siemensMcallZ    := 0
  drilledHoles     := []
  zAtHome          := false
  curX             := 0
  curY             := 0
  curZ             := cfg.retractZ
  deepestCutZ      := cfg.stockTopZ
  stageIdx         := 0
  stageDeepestCutZ := cfg.retractZ
  hasEnded         := false
}

/-- Program-end block (`M30` or `M02`). -/
def isMill3EndBlock (b : Block) : Bool :=
  b.hasM 30 || b.hasM 2

/-- Machine-home return (`G28`, `G53`, Okuma `G30`, or Siemens `SUPA`). -/
def isMill3HomeBlock (b : Block) : Bool :=
  b.hasG 28 || b.hasG 53 || b.hasG 30 || b.supa

/-- Non-motion control block (end/home/dwell/G52/G10/G65/G68/G69/TRANS/MCALL/standalone G43/M06/M00/M01/G05).
    Combined `G00 G43 H.. Z..` blocks carry an axis word and are verified as real rapid moves. -/
def isMill3NonMotionBlock (b : Block) : Bool :=
  isMill3EndBlock b || isMill3HomeBlock b ||
  b.hasG 4 || b.hasG 5 || b.hasG 10 || (b.hasG 43 && !b.hasAxisWord) || b.hasG 52 ||
  b.hasG 65 || b.hasG 68 || b.hasG 69 ||
  b.hasM 0 || b.hasM 1 || b.hasM 6 ||
  b.transOn || b.transOff ||
  b.cycle800On || b.cycle800Off || b.traoriOn || b.trafoof || b.oo88On || b.oo88Off ||
  b.siemensMcallDrill || b.siemensMcallTap || b.siemensMcallOff

/-- ISO canned drilling cycle start (`G81`/`G82`/`G83`/`G73`). -/
def isMill3DrillStart (b : Block) : Bool :=
  !isMill3NonMotionBlock b && (b.hasG 81 || b.hasG 82 || b.hasG 83 || b.hasG 73)

/-- ISO rigid tapping cycle start (`G84`/`G74`/`G284`/`G274`). -/
def isMill3IsoTapStart (b : Block) : Bool :=
  !isMill3NonMotionBlock b && (b.hasG 84 || b.hasG 74 || b.hasG 284 || b.hasG 274)

/-- ISO canned drilling / peck / rigid-tapping cycle start (`G81`/`G82`/`G83`/`G73`/`G84`/`G74`/`G284`/`G274`). -/
def isMill3CannedStart (b : Block) : Bool :=
  isMill3DrillStart b || isMill3IsoTapStart b

/-- Modal hole XY continuation inside an active ISO canned cycle. -/
def isMill3CannedCont (st : Mill3State) (b : Block) : Bool :=
  !isMill3NonMotionBlock b && !isMill3CannedStart b && !b.hasG 80 && !b.hasMotionG &&
  st.inCannedCycle && b.hasAxisWord

/-- Standard interpolated motion (`G00`/`G01`/`G02`/`G03`) with axis target. -/
def isMill3StdMotion (st : Mill3State) (b : Block) : Bool :=
  !isMill3NonMotionBlock b && !isMill3CannedStart b && !isMill3CannedCont st b &&
  b.hasAxisWord && (effectiveMotionMode st.motionMode b).isMove

/-- `G00` rapid motion block (including combined `G00 G43 H.. Z..` safe Z-approach blocks). -/
def isMill3RapidMotion (st : Mill3State) (b : Block) : Bool :=
  isMill3StdMotion st b && effectiveMotionMode st.motionMode b == .rapid

/-- Feed or arc cutting motion (`G01`/`G02`/`G03`). -/
def isMill3CutMotion (st : Mill3State) (b : Block) : Bool :=
  isMill3StdMotion st b && (effectiveMotionMode st.motionMode b).isCut

/-- Rigid tapping cycle block (`G84`, `G74`, `G284`, `G274`, or Siemens `CYCLE84` / `MCALL CYCLE84`). -/
def isMill3TapBlock (b : Block) : Bool :=
  (!isMill3NonMotionBlock b && (b.hasG 84 || b.hasG 74 || b.hasG 284 || b.hasG 274 || b.siemensTapCycle)) ||
  b.siemensMcallTap

/-- Whether block `b` executes a hole positioning move while a Siemens `MCALL CYCLE81/83/84` is armed. -/
def isMill3SiemensMcallHole (b : Block) : Bool :=
  !isMill3NonMotionBlock b && !isMill3CannedStart b && (b.x.isSome || b.y.isSome)

/-- `G17` XY circular/helical arc move (`G02`/`G03`) with explicit `I`/`J` center offsets. -/
def isMill3ArcIJ (st : Mill3State) (b : Block) : Bool :=
  let mot := effectiveMotionMode st.motionMode b
  let plane' := (lastPlaneMode b.gCodes).getD st.planeMode
  !isMill3NonMotionBlock b && !isMill3CannedStart b && !isMill3CannedCont st b &&
  (mot == .arcCW || mot == .arcCCW) && plane' == .g17XY && b.hasIJ

/-- Whether block `b` executes on a circular arc (`G02`/`G03`) where cutter comp activation/cancel is illegal. -/
def isMill3ArcForComp (st : Mill3State) (b : Block) : Bool :=
  let mot := effectiveMotionMode st.motionMode b
  b.hasG 2 || b.hasG 3 || ((mot == .arcCW || mot == .arcCCW) && (b.hasAxisWord || b.hasIJ))

/-- Absolute/incremental target coordinates `(nx, ny, nz)` of a mill3 block. -/
def mill3TargetXYZ (st : Mill3State) (absMode' : Bool) (b : Block) : Micron × Micron × Micron :=
  if absMode' then
    (b.x.getD st.curX, b.y.getD st.curY, b.z.getD st.curZ)
  else
    (st.curX + b.x.getD 0, st.curY + b.y.getD 0, st.curZ + b.z.getD 0)

/-- Independent operational semantics of a 3-axis VMC executing one block. -/
def stepMill3 (cfg : Mill3Config) (st : Mill3State) (b : Block) : Mill3State :=
  let absMode' :=
    if b.hasG 91 then false
    else if b.hasG 90 then true
    else st.absMode
  let metricMode'      := if b.hasG 21 then true else st.metricMode
  let planeG17'        := if b.hasG 17 then true else st.planeG17
  let planeMode'       := (lastPlaneMode b.gCodes).getD st.planeMode
  let compMode'        := (lastCompMode b.gCodes).getD st.compMode
  let smoothingActive' := updateSmoothing st.smoothingActive b.gCodes b.gSubCodes b.p b.q b.e b.cycle832On b.cycle832Off
  let workOffset'      := (lastWorkOffset b.gCodes).getD st.workOffset
  let g68Active'  :=
    if b.hasG 69 then false
    else if b.hasG 68 then true
    else st.g68Active
  let transActive' :=
    if b.transOff then false
    else if b.transOn then true
    else st.transActive
  let spindleOn'  :=
    if b.hasM 5 then false
    else if b.hasM 3 || b.hasM 4 || b.hasM 29 then true
    else st.spindleOn
  let tlcActive'  :=
    if b.hasM 6 || b.hasG 49 || (b.supa && b.d == some 0) then false
    else if (b.hasG 43 && (b.h.getD 0 > 0)) || b.hasG 56 then true
    else if b.d.isSome && b.gCodes.isEmpty && b.mCodes.isEmpty && !b.hasAxisWord then
      decide (b.d.getD 0 > 0)
    else st.tlcActive
  let inCanned'   :=
    if b.hasG 80 || b.hasM 6 then false
    else if isMill3CannedStart b then true
    else st.inCannedCycle
  let cannedKind' :=
    if b.hasG 80 || b.hasM 6 then CannedKind.none
    else if isMill3DrillStart b then CannedKind.drill
    else if isMill3IsoTapStart b then CannedKind.tap
    else st.cannedKind
  let (siemensMcallKind', siemensMcallZ') :=
    if b.siemensMcallOff || b.hasM 6 || isMill3EndBlock b then
      (CannedKind.none, st.siemensMcallZ)
    else if b.siemensMcallDrill then
      (CannedKind.drill, b.siemensCycleDepth.getD st.curZ)
    else if b.siemensMcallTap then
      (CannedKind.tap, b.siemensCycleDepth.getD st.curZ)
    else
      (st.siemensMcallKind, st.siemensMcallZ)
  let motionMode0 := effectiveMotionMode st.motionMode b
  let stageSwapNow := b.hasM 0 && b.isStageSwap && decide (st.stageIdx + 1 < cfg.stageKeepOuts.length)
  let stageIdx' := if stageSwapNow then st.stageIdx + 1 else st.stageIdx
  let stageDeepestBase := if stageSwapNow then cfg.retractZ else st.stageDeepestCutZ

  if isMill3EndBlock b then
    { st with
      motionMode := motionMode0, absMode := absMode', metricMode := metricMode',
      planeG17 := planeG17', planeMode := planeMode', compMode := compMode',
      smoothingActive := smoothingActive', spindleOn := spindleOn', tlcActive := tlcActive',
      g68Active := g68Active', transActive := transActive', workOffset := workOffset',
      inCannedCycle := inCanned', cannedKind := cannedKind',
      siemensMcallKind := siemensMcallKind', siemensMcallZ := siemensMcallZ',
      stageIdx := stageIdx', stageDeepestCutZ := stageDeepestBase,
      hasEnded := true }
  else if isMill3HomeBlock b then
    let zHome' := if b.z.isSome || b.hasG 30 || b.supa then true else st.zAtHome
    let curZ'  := if b.z.isSome || b.hasG 30 || b.supa then cfg.retractZ else st.curZ
    { st with
      motionMode := motionMode0, absMode := absMode', metricMode := metricMode',
      planeG17 := planeG17', planeMode := planeMode', compMode := compMode',
      smoothingActive := smoothingActive', spindleOn := spindleOn', tlcActive := tlcActive',
      g68Active := g68Active', transActive := transActive', workOffset := workOffset',
      inCannedCycle := inCanned', cannedKind := cannedKind',
      siemensMcallKind := siemensMcallKind', siemensMcallZ := siemensMcallZ',
      stageIdx := stageIdx', stageDeepestCutZ := stageDeepestBase,
      zAtHome := zHome', curZ := curZ' }
  else if b.hasM 6 then
    { st with
      motionMode := .none, absMode := absMode', metricMode := metricMode',
      planeG17 := planeG17', planeMode := planeMode', compMode := compMode',
      smoothingActive := smoothingActive', spindleOn := spindleOn', tlcActive := false,
      g68Active := g68Active', transActive := transActive', workOffset := workOffset',
      inCannedCycle := inCanned', cannedKind := cannedKind',
      siemensMcallKind := siemensMcallKind', siemensMcallZ := siemensMcallZ',
      stageIdx := stageIdx', stageDeepestCutZ := stageDeepestBase }
  else if isMill3CannedStart b then
    let (tx, ty, tz) := mill3TargetXYZ st absMode' b
    let retZ := if b.hasG 98 then st.curZ else b.r.getD st.curZ
    let holes' := if isMill3DrillStart b then st.drilledHoles ++ [(tx, ty, tz)] else st.drilledHoles
    { st with
      motionMode := motionMode0, absMode := absMode', metricMode := metricMode',
      planeG17 := planeG17', planeMode := planeMode', compMode := compMode',
      smoothingActive := smoothingActive', spindleOn := spindleOn', tlcActive := tlcActive',
      g68Active := g68Active', transActive := transActive', workOffset := workOffset',
      inCannedCycle := true, cannedKind := cannedKind',
      cannedZ := tz, cannedRetractZ := retZ,
      siemensMcallKind := siemensMcallKind', siemensMcallZ := siemensMcallZ',
      drilledHoles := holes',
      zAtHome := false, curX := tx, curY := ty, curZ := retZ,
      deepestCutZ := min st.deepestCutZ tz,
      stageIdx := stageIdx', stageDeepestCutZ := min stageDeepestBase tz }
  else if isMill3CannedCont st b then
    let (tx, ty, _) := mill3TargetXYZ st absMode' b
    let holes' := if st.cannedKind == .drill then st.drilledHoles ++ [(tx, ty, st.cannedZ)] else st.drilledHoles
    { st with
      motionMode := motionMode0, absMode := absMode', metricMode := metricMode',
      planeG17 := planeG17', planeMode := planeMode', compMode := compMode',
      smoothingActive := smoothingActive', spindleOn := spindleOn', tlcActive := tlcActive',
      g68Active := g68Active', transActive := transActive', workOffset := workOffset',
      inCannedCycle := true, cannedKind := cannedKind',
      siemensMcallKind := siemensMcallKind', siemensMcallZ := siemensMcallZ',
      drilledHoles := holes',
      zAtHome := false, curX := tx, curY := ty, curZ := st.cannedRetractZ,
      deepestCutZ := min st.deepestCutZ st.cannedZ,
      stageIdx := stageIdx', stageDeepestCutZ := min stageDeepestBase st.cannedZ }
  else if isMill3StdMotion st b then
    let (nx, ny, nz) := mill3TargetXYZ st absMode' b
    let zHome' := if b.z.isSome then false else st.zAtHome
    let deepest' :=
      if (effectiveMotionMode st.motionMode b).isCut then min st.deepestCutZ nz
      else st.deepestCutZ
    let stageDeepest' :=
      if (effectiveMotionMode st.motionMode b).isCut then min stageDeepestBase nz
      else stageDeepestBase
    let holes' :=
      if st.siemensMcallKind == .drill && isMill3SiemensMcallHole b then
        st.drilledHoles ++ [(nx, ny, st.siemensMcallZ)]
      else st.drilledHoles
    { st with
      motionMode := motionMode0, absMode := absMode', metricMode := metricMode',
      planeG17 := planeG17', planeMode := planeMode', compMode := compMode',
      smoothingActive := smoothingActive', spindleOn := spindleOn', tlcActive := tlcActive',
      g68Active := g68Active', transActive := transActive', workOffset := workOffset',
      inCannedCycle := inCanned', cannedKind := cannedKind',
      siemensMcallKind := siemensMcallKind', siemensMcallZ := siemensMcallZ',
      drilledHoles := holes',
      zAtHome := zHome', curX := nx, curY := ny, curZ := nz, deepestCutZ := deepest',
      stageIdx := stageIdx', stageDeepestCutZ := stageDeepest' }
  else
    let (tx, ty, _) := mill3TargetXYZ st absMode' b
    let holes' :=
      if !isMill3NonMotionBlock b && b.siemensDrillCycle && !b.siemensMcallDrill then
        st.drilledHoles ++ [(st.curX, st.curY, b.siemensCycleDepth.getD st.curZ)]
      else if st.siemensMcallKind == .drill && isMill3SiemensMcallHole b then
        st.drilledHoles ++ [(tx, ty, st.siemensMcallZ)]
      else st.drilledHoles
    { st with
      motionMode := motionMode0, absMode := absMode', metricMode := metricMode',
      planeG17 := planeG17', planeMode := planeMode', compMode := compMode',
      smoothingActive := smoothingActive', spindleOn := spindleOn', tlcActive := tlcActive',
      g68Active := g68Active', transActive := transActive', workOffset := workOffset',
      inCannedCycle := inCanned', cannedKind := cannedKind',
      siemensMcallKind := siemensMcallKind', siemensMcallZ := siemensMcallZ',
      drilledHoles := holes',
      stageIdx := stageIdx', stageDeepestCutZ := stageDeepestBase }

/-- Single step record in a 3-axis mill execution trace. -/
structure Mill3StepRecord where
  lineNo : Nat
  pre    : Mill3State
  blk    : Block
  post   : Mill3State
  deriving Repr, DecidableEq

/-- Full step-by-step execution trace of a 3-axis milling G-code program. -/
def execMill3Trace (cfg : Mill3Config) (st : Mill3State) : List Block → List Mill3StepRecord
  | [] => []
  | b :: bs =>
    let st' := stepMill3 cfg st b
    { lineNo := b.lineNo, pre := st, blk := b, post := st' } :: execMill3Trace cfg st' bs

/-- Final controller state after executing a 3-axis milling program. -/
def execMill3State (cfg : Mill3Config) (st : Mill3State) : List Block → Mill3State
  | [] => st
  | b :: bs => execMill3State cfg (stepMill3 cfg st b) bs

/-! ### Mill3 Mathematical Safety Specifications (`Prop`) -/

/-- Invariant 1 (Mill3 — Swept-Path 3D Segment Clearance): No `G00` rapid 3D straight-line
    segment pierces the vise floor or ANY strap-clamp/fixture keep-out box mid-flight (`∀ t ∈ [0, 1]`),
    traverses laterally in XY below `clearanceZ`, or plunges vertically below `deepestCutZ + plungeMarginZ`. -/
def Mill3SafeRapid (cfg : Mill3Config) (rec : Mill3StepRecord) : Prop :=
  isMill3RapidMotion rec.pre rec.blk = true →
    let activeBoxes := cfg.activeKeepOuts rec.pre.stageIdx
    let activeClrZ := cfg.activeClearanceZ rec.pre.stageIdx rec.pre.stageDeepestCutZ
    rec.post.curZ > cfg.viseJawTopZ ∧
    (∀ t : Rat, 0 ≤ t → t ≤ 1 → (cfg.viseJawTopZ : Rat) < segCoord rec.pre.curZ rec.post.curZ t) ∧
    outsideAllKeepOuts activeBoxes rec.post.curX rec.post.curY rec.post.curZ ∧
    segmentClearsAllKeepOuts activeBoxes
      rec.pre.curX rec.pre.curY rec.pre.curZ rec.post.curX rec.post.curY rec.post.curZ ∧
    ((rec.post.curX ≠ rec.pre.curX ∨ rec.post.curY ≠ rec.pre.curY) →
      rec.pre.curZ ≥ activeClrZ ∧ rec.post.curZ ≥ activeClrZ) ∧
    (rec.post.curZ < rec.pre.curZ →
      rec.post.curZ ≥ rec.pre.deepestCutZ + cfg.plungeMarginZ)

/-- Invariant 6 (Mill3 — Fail-Closed Gatekeeper): Every block contains ONLY explicitly
    verified 3-axis VMC G-codes, fractional G-subcodes, M-codes, and approved probe macros. -/
def Mill3FailClosed (rec : Mill3StepRecord) : Prop :=
  BlockFailClosed allowedMill3G allowedMill3GSub allowedMill3M
    rec.blk.unknownCmds rec.blk.gCodes rec.blk.gSubCodes rec.blk.mCodes rec.blk.p

/-- Invariant 2 (Mill3): Coordinate rotation (`G68`) is NEVER leaked across a tool
    change (`M06`), and tool change NEVER occurs unless Z is retracted to machine home. -/
def Mill3NoG68LeakToolChange (rec : Mill3StepRecord) : Prop :=
  rec.blk.hasM 6 = true →
    rec.pre.g68Active = false ∧
    rec.post.g68Active = false ∧
    rec.pre.zAtHome = true

/-- Invariant 3 (Mill3): Coordinate rotation (`G68`) is NEVER left active at program end
    (`M30`/`M02`), spindle is stopped, and no canned cycle remains open. -/
def Mill3NoG68AtProgramEnd (rec : Mill3StepRecord) : Prop :=
  isMill3EndBlock rec.blk = true →
    rec.post.g68Active = false ∧
    rec.post.spindleOn = false ∧
    rec.post.inCannedCycle = false

/-- Invariant 4 (Mill3): Every commanded motion (`G00`/`G01`/`G02`/`G03`/`G81`..`G84` + modal holes)
    stays within configured machine axis travel limits. -/
def Mill3WithinTravel (cfg : Mill3Config) (rec : Mill3StepRecord) : Prop :=
  (isMill3StdMotion rec.pre rec.blk = true →
    cfg.bounds.contains rec.post.curX rec.post.curY rec.post.curZ) ∧
  (isMill3CannedStart rec.blk = true →
    let (tx, ty, tz) := mill3TargetXYZ rec.pre rec.post.absMode rec.blk
    cfg.bounds.contains tx ty tz ∧
    cfg.bounds.contains rec.post.curX rec.post.curY rec.post.curZ) ∧
  (isMill3CannedCont rec.pre rec.blk = true →
    cfg.bounds.contains rec.post.curX rec.post.curY rec.pre.cannedZ ∧
    cfg.bounds.contains rec.post.curX rec.post.curY rec.post.curZ)

/-- Invariant 5 (Mill3): Cutting moves (`G01`/`G02`/`G03`/`G81`..`G84` + modal holes) always have
    active `G43` tool-length compensation, running spindle, and `G90` absolute coordinates. -/
def Mill3CuttingModalSafety (rec : Mill3StepRecord) : Prop :=
  (isMill3CutMotion rec.pre rec.blk = true ∨
   isMill3CannedStart rec.blk = true ∨
   isMill3CannedCont rec.pre rec.blk = true) →
    rec.post.tlcActive = true ∧
    rec.post.spindleOn = true ∧
    rec.post.absMode = true

/-- Invariant 7 (Mill3 — Arc Geometric Consistency, Degenerate-Chord Rejection & Swept-Arc Keep-Out):
    Every `G17` XY circular/helical arc (`G02`/`G03` with `I`/`J`) has positive start radius,
    radial endpoint discrepancy within `arcConsistencyTol` (50 um), is NOT a degenerate non-helical
    near-zero-chord (`0 < chord <= 20 um`, `R >= 100 um`) sweep, and clears every 3D keep-out box. -/
def Mill3ArcSafe (cfg : Mill3Config) (rec : Mill3StepRecord) : Prop :=
  isMill3ArcIJ rec.pre rec.blk = true →
    let (nx, ny, nz) := mill3TargetXYZ rec.pre rec.post.absMode rec.blk
    let iOff := rec.blk.i.getD 0
    let jOff := rec.blk.j.getD 0
    ArcConsistentProp rec.pre.curX rec.pre.curY nx ny iOff jOff arcConsistencyTol ∧
    (nz = rec.pre.curZ → DegenerateArcSafeProp rec.pre.curX rec.pre.curY nx ny iOff jOff) ∧
    arcClearsAllKeepOuts (cfg.activeKeepOuts rec.pre.stageIdx) rec.pre.curX rec.pre.curY rec.pre.curZ nx ny nz iOff jOff

/-- Invariant 8 (Mill3 — Cutter Comp `G41`/`G42` & Rigid Tapping / Smoothing Exclusion):
    1. Cutter comp (`G40`/`G41`/`G42`) is never activated or cancelled on a circular arc (`G02`/`G03`).
    2. Cutter comp is never left active across `M06` tool change or `M30`/`M02` program end.
    3. Rigid tapping (`G84`/`G74`/`G284`/`G274`/`CYCLE84`) never runs while high-speed smoothing
       (`G05`/`G05.1`/`G131`/`G187`/`CYCLE832`) or cutter comp (`G41`/`G42`) is active. -/
def Mill3CompAndTapSafe (rec : Mill3StepRecord) : Prop :=
  (rec.blk.hasCompG = true → isMill3ArcForComp rec.pre rec.blk = false) ∧
  (rec.blk.hasM 6 = true → rec.pre.compMode = .offG40 ∧ rec.post.compMode = .offG40) ∧
  (isMill3EndBlock rec.blk = true → rec.post.compMode = .offG40) ∧
  (isMill3TapBlock rec.blk = true →
    rec.pre.smoothingActive = false ∧ rec.post.smoothingActive = false ∧
    rec.pre.compMode = .offG40 ∧ rec.post.compMode = .offG40)

/-- Invariant 9 (Mill3 — Stepped Tool-Assembly Holder Keep-Out Clearance):
    When `holderRad > 0 ∧ fluteLen > 0`, every motion and canned-cycle position guarantees that
    the cylindrical holder tier `[tipZ + fluteLen, +∞)` of radius `holderRad` clears every keep-out box. -/
def Mill3HolderSafe (cfg : Mill3Config) (rec : Mill3StepRecord) : Prop :=
  cfg.holderRad > 0 → cfg.fluteLen > 0 →
    let activeBoxes := cfg.activeKeepOuts rec.pre.stageIdx
    (isMill3StdMotion rec.pre rec.blk = true →
      holderClearsAllKeepOuts activeBoxes rec.post.curX rec.post.curY rec.post.curZ cfg.holderRad cfg.fluteLen) ∧
    (isMill3CannedStart rec.blk = true →
      let (tx, ty, tz) := mill3TargetXYZ rec.pre rec.post.absMode rec.blk
      holderClearsAllKeepOuts activeBoxes tx ty tz cfg.holderRad cfg.fluteLen) ∧
    (isMill3CannedCont rec.pre rec.blk = true →
      holderClearsAllKeepOuts activeBoxes rec.post.curX rec.post.curY rec.pre.cannedZ cfg.holderRad cfg.fluteLen)

/-- Invariant 10 (Mill3 — Per-Dialect Isolation, Siemens `TRANS` Cancellation & Tap-Before-Drill):
    1. Every block contains ZERO foreign-dialect commands for `cfg.dialect`.
    2. Siemens `TRANS` local datum shift is never left active at `M06` tool change or `M30`/`M02` program end.
    3. Every rigid tapping hole (`G84`/`G74`/`G284`/`G274`, modal tap continuation, `CYCLE84`, or
       `MCALL CYCLE84`) has a previously drilled matching hole within 0.5 mm (and sufficient depth). -/
def Mill3Pr26_31Safe (cfg : Mill3Config) (rec : Mill3StepRecord) : Prop :=
  let b := rec.blk
  let pre := rec.pre
  let post := rec.post
  let (tx, ty, tz) := mill3TargetXYZ pre post.absMode b
  DialectClean cfg.dialect b.gCodes b.gSubCodes b.h
    b.cycle800On b.cycle800Off b.traoriOn b.trafoof b.supa b.oo88On b.oo88Off ∧
  (b.hasM 6 = true → pre.transActive = false ∧ post.transActive = false) ∧
  (isMill3EndBlock b = true → pre.transActive = false ∧ post.transActive = false) ∧
  (isMill3IsoTapStart b = true → hasPriorDrilledHole pre.drilledHoles tx ty tz) ∧
  (isMill3CannedCont pre b = true → pre.cannedKind = .tap → hasPriorDrilledHole pre.drilledHoles tx ty pre.cannedZ) ∧
  ((!isMill3NonMotionBlock b && b.siemensTapCycle && !b.siemensMcallTap) = true →
    hasPriorDrilledHole pre.drilledHoles pre.curX pre.curY (b.siemensCycleDepth.getD pre.curZ)) ∧
  (pre.siemensMcallKind = .tap → isMill3SiemensMcallHole b = true →
    hasPriorDrilledHole pre.drilledHoles tx ty pre.siemensMcallZ)

/-! ### Executable 3-Axis Mill Safety Gatekeeper -/

/-- Guard: Per-dialect command isolation (forbids foreign controller dialect codes). -/
def guardMill3Dialect (cfg : Mill3Config) (b : Block) : Except SafetyViolation Unit :=
  match findForbiddenDialectCmd cfg.dialect b.gCodes b.gSubCodes b.h
          b.cycle800On b.cycle800Off b.traoriOn b.trafoof b.supa b.oo88On b.oo88Off with
  | some badCmd =>
    .error { lineNo := b.lineNo, kind := .dialectCommandForbidden badCmd,
             detail := s!"Command '{badCmd}' is forbidden in the configured Mill3 controller dialect." }
  | none => .ok ()

/-- Guard: Siemens `TRANS` local datum shift must be cancelled before `M06` or `M30`/`M02`. -/
def guardMill3Trans (st st' : Mill3State) (b : Block) : Except SafetyViolation Unit := do
  requireBool
    (!b.hasM 6 || (!st.transActive && !st'.transActive))
    { lineNo := b.lineNo, kind := .transActiveAtToolChangeOrEnd,
      detail := "Siemens TRANS local datum shift still active at tool change M06 (cancel with bare TRANS first)." }
  requireBool
    (!isMill3EndBlock b || (!st.transActive && !st'.transActive))
    { lineNo := b.lineNo, kind := .transActiveAtToolChangeOrEnd,
      detail := "Siemens TRANS local datum shift still active at program end M30/M02 (cancel with bare TRANS first)." }

/-- Guard: Tap-before-drill prerequisite across ISO `G84`/`G74`/`G284`/`G274`, modal tap continuations,
    and Siemens `CYCLE84` / `MCALL CYCLE84`. -/
def guardMill3TapBeforeDrill (st st' : Mill3State) (b : Block) : Except SafetyViolation Unit := do
  let (tx, ty, tz) := mill3TargetXYZ st st'.absMode b
  requireBool
    (!isMill3IsoTapStart b || hasPriorDrilledHoleB st.drilledHoles tx ty tz)
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill,
      detail := s!"Rigid tapping cycle at ({tx}um, {ty}um, Z={tz}um) has no matching prior drilled hole within 0.5mm." }
  requireBool
    (!(isMill3CannedCont st b && st.cannedKind == .tap) || hasPriorDrilledHoleB st.drilledHoles tx ty st.cannedZ)
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill,
      detail := s!"Modal tapping hole at ({tx}um, {ty}um, Z={st.cannedZ}um) has no matching prior drilled hole within 0.5mm." }
  requireBool
    (!(!isMill3NonMotionBlock b && b.siemensTapCycle && !b.siemensMcallTap) ||
      hasPriorDrilledHoleB st.drilledHoles st.curX st.curY (b.siemensCycleDepth.getD st.curZ))
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill,
      detail := s!"Siemens CYCLE84 tapping at ({st.curX}um, {st.curY}um) has no matching prior drilled hole within 0.5mm." }
  requireBool
    (!(st.siemensMcallKind == .tap && isMill3SiemensMcallHole b) ||
      hasPriorDrilledHoleB st.drilledHoles tx ty st.siemensMcallZ)
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill,
      detail := s!"Siemens MCALL CYCLE84 tapping hole at ({tx}um, {ty}um, Z={st.siemensMcallZ}um) has no matching prior drilled hole within 0.5mm." }

/-- Guard: Cutter compensation (`G40`/`G41`/`G42`) & rigid tapping / smoothing exclusion. -/
def guardMill3CompAndTap (st st' : Mill3State) (b : Block) : Except SafetyViolation Unit := do
  requireBool
    (!b.hasCompG || !isMill3ArcForComp st b)
    { lineNo := b.lineNo, kind := .compOnArc,
      detail := "Cutter compensation G40/G41/G42 cannot be activated or cancelled on a circular arc (G02/G03)." }
  requireBool
    (!b.hasM 6 || (st.compMode == .offG40 && st'.compMode == .offG40))
    { lineNo := b.lineNo, kind := .compActiveAtToolChangeOrEnd,
      detail := "Cutter compensation G41/G42 still active at tool change M06 (cancel with G40 first)." }
  requireBool
    (!isMill3EndBlock b || st'.compMode == .offG40)
    { lineNo := b.lineNo, kind := .compActiveAtToolChangeOrEnd,
      detail := "Cutter compensation G41/G42 still active at program end (cancel with G40 first)." }
  requireBool
    (!isMill3TapBlock b || (!st.smoothingActive && !st'.smoothingActive &&
      st.compMode == .offG40 && st'.compMode == .offG40))
    { lineNo := b.lineNo, kind := .tappingModalConflict,
      detail := "Rigid tapping (G84/G74/G284/G274) commanded while high-speed smoothing or G41/G42 cutter comp is active." }

/-- Guard: Exact pure-integer `G17` I/J arc consistency, degenerate near-zero-chord detection & swept-arc keep-out. -/
def guardMill3Arc (cfg : Mill3Config) (st st' : Mill3State) (b : Block) : Except SafetyViolation Unit := do
  if isMill3ArcIJ st b then
    let (nx, ny, nz) := mill3TargetXYZ st st'.absMode b
    let iOff := b.i.getD 0
    let jOff := b.j.getD 0
    requireBool
      (arcConsistentIntB st.curX st.curY nx ny iOff jOff arcConsistencyTol)
      { lineNo := b.lineNo, kind := .arcGeometryInconsistent,
        detail := s!"Arc G02/G03 geometry inconsistent: start ({st.curX},{st.curY}) -> end ({nx},{ny}) with I={iOff}, J={jOff} exceeds {arcConsistencyTol}um radial tolerance." }
    requireBool
      (!(nz == st.curZ) || !degenerateArcIntB st.curX st.curY nx ny iOff jOff)
      { lineNo := b.lineNo, kind := .degenerateFullCircleArc,
        detail := s!"Degenerate near-zero-chord non-helical G02/G03 arc ({st.curX},{st.curY}) -> ({nx},{ny}) with I={iOff}, J={jOff} risks unintended 360-deg full-circle gouge." }
    match findArcKeepOutCollision (cfg.activeKeepOuts st.stageIdx) st.curX st.curY st.curZ nx ny nz iOff jOff with
    | some boxName =>
      .error { lineNo := b.lineNo, kind := .arcIntoKeepOut boxName,
               detail := s!"Swept arc G02/G03 from ({st.curX}um,{st.curY}um,{st.curZ}um) to ({nx}um,{ny}um,{nz}um) intersects keep-out box '{boxName}'." }
    | none => pure ()

/-- Helper: check one position against stepped tool-holder keep-out boxes when `cond` holds. -/
def guardMill3HolderWhen (cond : Bool) (boxes : List KeepOutBox) (holderRad fluteLen : Micron) (lineNo : Nat)
    (tx ty tipZ : Micron) (ctx : String) : Except SafetyViolation Unit :=
  if cond then
    match findHolderKeepOutCollision boxes tx ty tipZ holderRad fluteLen with
    | some boxName =>
      .error { lineNo := lineNo, kind := .holderIntoKeepOut boxName,
               detail := s!"Tool holder (R={holderRad}um above flute_len={fluteLen}um) at {ctx} ({tx}um,{ty}um,{tipZ}um) clips keep-out box '{boxName}'." }
    | none => .ok ()
  else .ok ()

/-- Guard: Stepped tool-assembly cylindrical holder keep-out clearance (active when `holderRad > 0 && fluteLen > 0`). -/
def guardMill3Holder (cfg : Mill3Config) (st st' : Mill3State) (b : Block) : Except SafetyViolation Unit :=
  if decide (cfg.holderRad > 0) && decide (cfg.fluteLen > 0) then
    let activeBoxes := cfg.activeKeepOuts st.stageIdx
    let (tx, ty, tz) := mill3TargetXYZ st st'.absMode b
    guardMill3HolderWhen (isMill3StdMotion st b) activeBoxes cfg.holderRad cfg.fluteLen b.lineNo st'.curX st'.curY st'.curZ "motion" >>= fun _ =>
    guardMill3HolderWhen (isMill3CannedStart b) activeBoxes cfg.holderRad cfg.fluteLen b.lineNo tx ty tz "canned cycle" >>= fun _ =>
    guardMill3HolderWhen (isMill3CannedCont st b) activeBoxes cfg.holderRad cfg.fluteLen b.lineNo st'.curX st'.curY st.cannedZ "modal hole"
  else .ok ()

/-- Validate one 3-axis milling block against every safety rule sequentially. -/
def checkMill3Block (cfg : Mill3Config) (st : Mill3State) (b : Block) : Except SafetyViolation Mill3State := do
  -- 0a. Per-dialect isolation (runs before generic fail-closed so foreign-dialect codes get specific error)
  guardMill3Dialect cfg b
  -- 0b. Fail-closed gatekeeper: reject any unrecognized command, G/M code, or unverified macro
  match findDisallowedCommand allowedMill3G allowedMill3GSub allowedMill3M
          b.unknownCmds b.gCodes b.gSubCodes b.mCodes b.p with
  | some badCmd =>
    .error { lineNo := b.lineNo, kind := .unrecognizedCommand badCmd,
             detail := s!"Fail-closed gatekeeper rejected unrecognized/unverified mill3 command '{badCmd}'." }
  | none =>
  let st' := stepMill3 cfg st b
  -- 0c. Cutter comp, rigid tapping/smoothing exclusion, tap-before-drill, TRANS cancellation, arc & holder
  guardMill3CompAndTap st st' b
  guardMill3TapBeforeDrill st st' b
  guardMill3Trans st st' b
  guardMill3Arc cfg st st' b
  guardMill3Holder cfg st st' b
  -- 1. Tool change M06 safety: no leaked G68 rotation & Z must be at machine home
  requireBool
    (!b.hasM 6 || (!st.g68Active && !st'.g68Active))
    { lineNo := b.lineNo, kind := .g68LeakedAcrossToolChange,
      detail := "Coordinate rotation G68 active during tool change M06 (cancel with G69 before M06)." }
  requireBool
    (!b.hasM 6 || st.zAtHome)
    { lineNo := b.lineNo, kind := .toolChangeWithoutZHome,
      detail := "Tool change M06 commanded without preceding safe Z home retract (G91 G28 Z0 / G53 Z0)." }
  -- 2. Program end safety (M30 / M02): G68 cancelled, spindle stopped, canned cycle cancelled
  requireBool
    (!isMill3EndBlock b || !st'.g68Active)
    { lineNo := b.lineNo, kind := .g68ActiveAtProgramEnd,
      detail := "Active G68 coordinate rotation was not cancelled with G69 before program end." }
  requireBool
    (!isMill3EndBlock b || !st'.spindleOn)
    { lineNo := b.lineNo, kind := .spindleRunningAtProgramEnd,
      detail := "Spindle was not stopped with M05 before program end." }
  requireBool
    (!isMill3EndBlock b || !st'.inCannedCycle)
    { lineNo := b.lineNo, kind := .cannedCycleActiveAtEnd,
      detail := "Canned cycle G81/G82/G83/G84 was not cancelled with G80 before program end." }
  -- 3. Canned cycle start (G81/G82/G83/G84) & modal hole continuation checks
  let isCannedStart := isMill3CannedStart b
  let isCannedCont  := isMill3CannedCont st b
  let isAnyCanned   := isCannedStart || isCannedCont
  let (tx, ty, tz)  := mill3TargetXYZ st st'.absMode b
  requireBool
    (!isAnyCanned || st'.absMode)
    { lineNo := b.lineNo, kind := .motionInIncrementalG91,
      detail := "Canned cycle G81/G82/G83/G84 executed in incremental G91 mode (restore G90)." }
  requireBool
    (!isAnyCanned || st'.tlcActive)
    { lineNo := b.lineNo, kind := .cuttingWithoutToolLengthComp,
      detail := "Canned cycle G81/G82/G83/G84 executed without active G43 H.. tool length compensation." }
  requireBool
    (!isAnyCanned || st'.spindleOn)
    { lineNo := b.lineNo, kind := .cuttingWithSpindleStopped,
      detail := "Canned cycle G81/G82/G83/G84 executed while spindle is stopped." }
  requireBool
    (!isCannedStart || (cfg.bounds.containsB tx ty tz && cfg.bounds.containsB st'.curX st'.curY st'.curZ))
    { lineNo := b.lineNo, kind := .axisTravelExceeded,
      detail := s!"Canned cycle target ({tx}um, {ty}um, {tz}um) exceeds VMC axis travel limits." }
  requireBool
    (!isCannedCont || (cfg.bounds.containsB st'.curX st'.curY st.cannedZ && cfg.bounds.containsB st'.curX st'.curY st'.curZ))
    { lineNo := b.lineNo, kind := .axisTravelExceeded,
      detail := s!"Modal canned hole target ({st'.curX}um, {st'.curY}um, {st.cannedZ}um) exceeds VMC axis travel limits." }
  -- 4. Standard motion (G00 / G01 / G02 / G03, including combined G00 G43 H.. Z..)
  let isStd := isMill3StdMotion st b
  let isCut := isMill3CutMotion st b
  let isRap := isMill3RapidMotion st b
  requireBool
    (!isStd || st'.absMode)
    { lineNo := b.lineNo, kind := .motionInIncrementalG91,
      detail := "Motion executed in incremental G91 mode (restore G90 after G28)." }
  requireBool
    (!isStd || cfg.bounds.containsB st'.curX st'.curY st'.curZ)
    { lineNo := b.lineNo, kind := .axisTravelExceeded,
      detail := s!"Motion target ({st'.curX}um, {st'.curY}um, {st'.curZ}um) exceeds VMC axis travel limits." }
  requireBool
    (!isCut || st'.tlcActive)
    { lineNo := b.lineNo, kind := .cuttingWithoutToolLengthComp,
      detail := "Cutting move executed without active G43 H.. tool length compensation." }
  requireBool
    (!isCut || st'.spindleOn)
    { lineNo := b.lineNo, kind := .cuttingWithSpindleStopped,
      detail := "Cutting move executed while spindle is stopped." }
  -- 5. Swept-path 3D rapid G00 safety: vise floor, mid-flight clamp keep-out boxes, lateral clearance, plunge depth
  if isRap then
    requireBool
      (decide (st.curZ > cfg.viseJawTopZ) && decide (st'.curZ > cfg.viseJawTopZ))
      { lineNo := b.lineNo, kind := .rapidIntoViseFloor,
        detail := s!"Rapid G00 segment Z={st.curZ}->{st'.curZ}um enters vise/table keep-out floor (Z <= {cfg.viseJawTopZ}um)." }
    match findSegmentKeepOutCollision (cfg.activeKeepOuts st.stageIdx) st.curX st.curY st.curZ st'.curX st'.curY st'.curZ with
    | some boxName =>
      .error { lineNo := b.lineNo, kind := .rapidIntoKeepOut boxName,
               detail := s!"Rapid G00 3D segment ({st.curX}um, {st.curY}um, {st.curZ}um) -> ({st'.curX}um, {st'.curY}um, {st'.curZ}um) intersects keep-out box '{boxName}'." }
    | none =>
      let lateralMove := (st'.curX != st.curX) || (st'.curY != st.curY)
      let activeClrZ := cfg.activeClearanceZ st.stageIdx st.stageDeepestCutZ
      requireBool
        (!lateralMove || (decide (st.curZ ≥ activeClrZ) && decide (st'.curZ ≥ activeClrZ)))
        { lineNo := b.lineNo, kind := .rapidLateralBelowClearance,
          detail := s!"Lateral rapid G00 XY traverse below clearance plane Z={activeClrZ}um (Z={st.curZ}->{st'.curZ}um)." }
      requireBool
        (!decide (st'.curZ < st.curZ) || decide (st'.curZ ≥ st.deepestCutZ + cfg.plungeMarginZ))
        { lineNo := b.lineNo, kind := .rapidPlungeIntoStock,
          detail := s!"Rapid G00 plunges to Z={st'.curZ}um below cleared depth + margin ({st.deepestCutZ + cfg.plungeMarginZ}um)." }
      pure st'
  else
    pure st'

/-- Structural recursion checking every block of a 3-axis milling program. -/
def checkMill3Loop (cfg : Mill3Config) (st : Mill3State) (count : Nat) : List Block → CheckResult
  | [] =>
    if st.hasEnded then .accept count
    else .reject { lineNo := count, kind := .missingProgramEnd,
                   detail := "Mill3 program reached EOF without M30/M02 program end." }
  | b :: bs =>
    match checkMill3Block cfg st b with
    | .error v => .reject v
    | .ok st'  => checkMill3Loop cfg st' (count + 1) bs

/-- Top-level executable safety gatekeeper for 3-axis VMC G-code programs. -/
def checkMill3Program (cfg : Mill3Config) (prog : List Block) : CheckResult :=
  checkMill3Loop cfg (Mill3State.initial cfg) 0 prog

/-! ### Mill3 Soundness Lemmas & Machine-Checked Induction Theorems -/

private theorem guardMill3CompAndTap_sound {st st' : Mill3State} {b : Block}
    (hok : guardMill3CompAndTap st st' b = .ok ()) :
    Mill3CompAndTapSafe { lineNo := b.lineNo, pre := st, blk := b, post := st' } := by
  unfold guardMill3CompAndTap at hok
  obtain ⟨h1, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h2, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h3, hok⟩ := bind_requireBool_ok hok
  have h4 := (requireBool_eq_ok_iff _ _).mp hok
  dsimp only [Mill3CompAndTapSafe]
  refine ⟨?_, ?_, ?_, ?_⟩
  · intro hc
    simp only [hc, Bool.not_true, Bool.false_or, Bool.not_eq_true'] at h1
    exact h1
  · intro hm6
    simp only [hm6, Bool.not_true, Bool.false_or, Bool.and_eq_true, beq_iff_eq] at h2
    exact h2
  · intro hend
    simp only [hend, Bool.not_true, Bool.false_or, beq_iff_eq] at h3
    exact h3
  · intro htap
    simp only [htap, Bool.not_true, Bool.false_or, Bool.and_eq_true, Bool.not_eq_true', beq_iff_eq] at h4
    exact ⟨h4.1.1.1, h4.1.1.2, h4.1.2, h4.2⟩

private theorem guardMill3Arc_sound {cfg : Mill3Config} {st st' : Mill3State} {b : Block}
    (hok : guardMill3Arc cfg st st' b = .ok ()) :
    Mill3ArcSafe cfg { lineNo := b.lineNo, pre := st, blk := b, post := st' } := by
  dsimp only [Mill3ArcSafe]
  intro harc
  unfold guardMill3Arc at hok
  simp only [harc, ↓reduceIte] at hok
  obtain ⟨hcons, hok⟩ := bind_requireBool_ok hok
  obtain ⟨hdeg, hok⟩ := bind_requireBool_ok hok
  cases hko : findArcKeepOutCollision (cfg.activeKeepOuts st.stageIdx) st.curX st.curY st.curZ
                (mill3TargetXYZ st st'.absMode b).1 (mill3TargetXYZ st st'.absMode b).2.1
                (mill3TargetXYZ st st'.absMode b).2.2 (b.i.getD 0) (b.j.getD 0) with
  | some _ => rw [hko] at hok; cases hok
  | none =>
    refine ⟨arcConsistentIntB_eq_true_implies_consistent _ _ _ _ _ _ _ (by unfold arcConsistencyTol; omega) hcons,
            ?_, findArcKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ _ _ _ hko⟩
    intro hzeq
    have hzb : ((mill3TargetXYZ st st'.absMode b).2.2 == st.curZ) = true := beq_iff_eq.mpr hzeq
    simp only [hzb, Bool.not_true, Bool.false_or, Bool.not_eq_true'] at hdeg
    exact degenerateArcIntB_eq_false_implies_safe _ _ _ _ _ _ hdeg

private theorem guardMill3Pr26_31_sound {cfg : Mill3Config} {st st' : Mill3State} {b : Block}
    (hdial : guardMill3Dialect cfg b = .ok ())
    (htrans : guardMill3Trans st st' b = .ok ())
    (htap : guardMill3TapBeforeDrill st st' b = .ok ()) :
    Mill3Pr26_31Safe cfg { lineNo := b.lineNo, pre := st, blk := b, post := st' } := by
  dsimp only [Mill3Pr26_31Safe]
  have hd : DialectClean cfg.dialect b.gCodes b.gSubCodes b.h
      b.cycle800On b.cycle800Off b.traoriOn b.trafoof b.supa b.oo88On b.oo88Off := by
    unfold guardMill3Dialect at hdial
    cases hfc : findForbiddenDialectCmd cfg.dialect b.gCodes b.gSubCodes b.h
        b.cycle800On b.cycle800Off b.traoriOn b.trafoof b.supa b.oo88On b.oo88Off with
    | some _ => rw [hfc] at hdial; cases hdial
    | none => exact hfc
  unfold guardMill3Trans at htrans
  obtain ⟨htr1, htr2⟩ := bind_requireBool_ok htrans
  have htr2' := (requireBool_eq_ok_iff _ _).mp htr2
  unfold guardMill3TapBeforeDrill at htap
  dsimp only at htap
  obtain ⟨ht1, htap⟩ := bind_requireBool_ok htap
  obtain ⟨ht2, htap⟩ := bind_requireBool_ok htap
  obtain ⟨ht3, htap⟩ := bind_requireBool_ok htap
  have ht4 := (requireBool_eq_ok_iff _ _).mp htap
  refine ⟨hd, ?_, ?_, ?_, ?_, ?_, ?_⟩
  · intro hm6
    simp only [hm6, Bool.not_true, Bool.false_or, Bool.and_eq_true, Bool.not_eq_true'] at htr1
    exact htr1
  · intro hend
    simp only [hend, Bool.not_true, Bool.false_or, Bool.and_eq_true, Bool.not_eq_true'] at htr2'
    exact htr2'
  · intro hiso
    simp only [hiso, Bool.not_true, Bool.false_or] at ht1
    exact (hasPriorDrilledHoleB_eq_true_iff _ _ _ _).mp ht1
  · intro hcont hkind
    have hc : (isMill3CannedCont st b && (st.cannedKind == .tap)) = true := by simp [hcont, hkind]
    simp only [hc, Bool.not_true, Bool.false_or] at ht2
    exact (hasPriorDrilledHoleB_eq_true_iff _ _ _ _).mp ht2
  · intro hsiem
    simp only [hsiem, Bool.not_true, Bool.false_or] at ht3
    exact (hasPriorDrilledHoleB_eq_true_iff _ _ _ _).mp ht3
  · intro hkind hhole
    have hc : ((st.siemensMcallKind == .tap) && isMill3SiemensMcallHole b) = true := by simp [hkind, hhole]
    simp only [hc, Bool.not_true, Bool.false_or] at ht4
    exact (hasPriorDrilledHoleB_eq_true_iff _ _ _ _).mp ht4

private theorem guardMill3HolderWhen_sound {cond : Bool} {boxes : List KeepOutBox}
    {holderRad fluteLen : Micron} {lineNo : Nat}
    {tx ty tipZ : Micron} {ctx : String}
    (hok : guardMill3HolderWhen cond boxes holderRad fluteLen lineNo tx ty tipZ ctx = .ok ())
    (hc : cond = true) :
    holderClearsAllKeepOuts boxes tx ty tipZ holderRad fluteLen := by
  unfold guardMill3HolderWhen at hok
  simp only [hc, ↓reduceIte] at hok
  cases hko : findHolderKeepOutCollision boxes tx ty tipZ holderRad fluteLen with
  | some _ => rw [hko] at hok; cases hok
  | none => exact findHolderKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ hko

private theorem guardMill3Holder_sound {cfg : Mill3Config} {st st' : Mill3State} {b : Block}
    (hok : guardMill3Holder cfg st st' b = .ok ()) :
    Mill3HolderSafe cfg { lineNo := b.lineNo, pre := st, blk := b, post := st' } := by
  dsimp only [Mill3HolderSafe]
  intro hrad hflute
  unfold guardMill3Holder at hok
  have hact : (decide (cfg.holderRad > 0) && decide (cfg.fluteLen > 0)) = true := by
    simp [hrad, hflute]
  simp only [hact, ↓reduceIte] at hok
  obtain ⟨hs1, hok⟩ := bind_unit_ok hok
  obtain ⟨hs2, hs3⟩ := bind_unit_ok hok
  exact ⟨guardMill3HolderWhen_sound hs1, guardMill3HolderWhen_sound hs2, guardMill3HolderWhen_sound hs3⟩

private theorem checkMill3Block_extract {cfg : Mill3Config} {st st' : Mill3State} {b : Block}
    (hok : checkMill3Block cfg st b = .ok st') :
    st' = stepMill3 cfg st b ∧
    guardMill3Dialect cfg b = .ok () ∧
    findDisallowedCommand allowedMill3G allowedMill3GSub allowedMill3M
      b.unknownCmds b.gCodes b.gSubCodes b.mCodes b.p = none ∧
    guardMill3CompAndTap st st' b = .ok () ∧
    guardMill3TapBeforeDrill st st' b = .ok () ∧
    guardMill3Trans st st' b = .ok () ∧
    guardMill3Arc cfg st st' b = .ok () ∧
    guardMill3Holder cfg st st' b = .ok () ∧
    (!b.hasM 6 || (!st.g68Active && !st'.g68Active)) = true ∧
    (!b.hasM 6 || st.zAtHome) = true ∧
    (!isMill3EndBlock b || !st'.g68Active) = true ∧
    (!isMill3EndBlock b || !st'.spindleOn) = true ∧
    (!isMill3EndBlock b || !st'.inCannedCycle) = true ∧
    (!(isMill3CannedStart b || isMill3CannedCont st b) || st'.absMode) = true ∧
    (!(isMill3CannedStart b || isMill3CannedCont st b) || st'.tlcActive) = true ∧
    (!(isMill3CannedStart b || isMill3CannedCont st b) || st'.spindleOn) = true ∧
    (!isMill3CannedStart b ||
      (cfg.bounds.containsB (mill3TargetXYZ st st'.absMode b).1
         (mill3TargetXYZ st st'.absMode b).2.1
         (mill3TargetXYZ st st'.absMode b).2.2 &&
       cfg.bounds.containsB st'.curX st'.curY st'.curZ)) = true ∧
    (!isMill3CannedCont st b ||
      (cfg.bounds.containsB st'.curX st'.curY st.cannedZ &&
       cfg.bounds.containsB st'.curX st'.curY st'.curZ)) = true ∧
    (!isMill3StdMotion st b || st'.absMode) = true ∧
    (!isMill3StdMotion st b || cfg.bounds.containsB st'.curX st'.curY st'.curZ) = true ∧
    (!isMill3CutMotion st b || st'.tlcActive) = true ∧
    (!isMill3CutMotion st b || st'.spindleOn) = true ∧
    (isMill3RapidMotion st b = true →
      (decide (st.curZ > cfg.viseJawTopZ) && decide (st'.curZ > cfg.viseJawTopZ)) = true ∧
      findSegmentKeepOutCollision (cfg.activeKeepOuts st.stageIdx) st.curX st.curY st.curZ st'.curX st'.curY st'.curZ = none ∧
      (!((st'.curX != st.curX) || (st'.curY != st.curY)) ||
        (decide (st.curZ ≥ cfg.activeClearanceZ st.stageIdx st.stageDeepestCutZ) &&
         decide (st'.curZ ≥ cfg.activeClearanceZ st.stageIdx st.stageDeepestCutZ))) = true ∧
      (!decide (st'.curZ < st.curZ) || decide (st'.curZ ≥ st.deepestCutZ + cfg.plungeMarginZ)) = true) := by
  unfold checkMill3Block at hok
  obtain ⟨hdial, hok⟩ := bind_unit_ok hok
  cases hfc : findDisallowedCommand allowedMill3G allowedMill3GSub allowedMill3M
      b.unknownCmds b.gCodes b.gSubCodes b.mCodes b.p with
  | some _ => rw [hfc] at hok; cases hok
  | none =>
  rw [hfc] at hok
  dsimp only at hok
  obtain ⟨hct, hok⟩ := bind_unit_ok hok
  obtain ⟨htbd, hok⟩ := bind_unit_ok hok
  obtain ⟨htr, hok⟩ := bind_unit_ok hok
  obtain ⟨harc, hok⟩ := bind_unit_ok hok
  obtain ⟨hhld, hok⟩ := bind_unit_ok hok
  obtain ⟨h1, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h2, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h3, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h4, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h5, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h6, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h7, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h8, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h9, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h9b, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h10, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h11, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h12, hok⟩ := bind_requireBool_ok hok
  obtain ⟨h13, hok⟩ := bind_requireBool_ok hok
  by_cases hrap : isMill3RapidMotion st b = true
  · simp only [hrap, ↓reduceIte] at hok
    obtain ⟨hr1, hok⟩ := bind_requireBool_ok hok
    cases hko : findSegmentKeepOutCollision (cfg.activeKeepOuts st.stageIdx) st.curX st.curY st.curZ
                  (stepMill3 cfg st b).curX (stepMill3 cfg st b).curY (stepMill3 cfg st b).curZ with
    | some _ => rw [hko] at hok; cases hok
    | none =>
      rw [hko] at hok
      obtain ⟨hr2, hok⟩ := bind_requireBool_ok hok
      obtain ⟨hr3, hok⟩ := bind_requireBool_ok hok
      simp only [pure, Except.pure, Except.ok.injEq] at hok
      subst hok
      exact ⟨rfl, hdial, rfl, hct, htbd, htr, harc, hhld, h1, h2, h3, h4, h5, h6, h7, h8, h9, h9b, h10, h11, h12, h13,
        fun _ => ⟨hr1, hko, hr2, hr3⟩⟩
  · have hrapF : isMill3RapidMotion st b = false := Bool.eq_false_iff.mpr hrap
    simp only [hrapF, Bool.false_eq_true, ↓reduceIte, pure, Except.pure, Except.ok.injEq] at hok
    subst hok
    exact ⟨rfl, hdial, rfl, hct, htbd, htr, harc, hhld, h1, h2, h3, h4, h5, h6, h7, h8, h9, h9b, h10, h11, h12, h13,
      fun h => absurd h hrap⟩

private theorem checkMill3Block_step_sound {cfg : Mill3Config} {st st' : Mill3State} {b : Block}
    (hok : checkMill3Block cfg st b = .ok st') :
    let stepRec : Mill3StepRecord := { lineNo := b.lineNo, pre := st, blk := b, post := st' }
    Mill3SafeRapid cfg stepRec ∧
    Mill3NoG68LeakToolChange stepRec ∧
    Mill3NoG68AtProgramEnd stepRec ∧
    Mill3WithinTravel cfg stepRec ∧
    Mill3CuttingModalSafety stepRec ∧
    Mill3FailClosed stepRec ∧
    Mill3ArcSafe cfg stepRec ∧
    Mill3CompAndTapSafe stepRec ∧
    Mill3HolderSafe cfg stepRec ∧
    Mill3Pr26_31Safe cfg stepRec := by
  obtain ⟨_, hdial, hfc, hct, htbd, htr, harc, hhld, h1, h2, h3, h4, h5, h6, h7, h8, h9, h9b, h10, h11, h12, h13, hrap⟩ :=
    checkMill3Block_extract hok
  dsimp only
  refine ⟨?_, ?_, ?_, ?_, ?_, ?_, guardMill3Arc_sound harc, guardMill3CompAndTap_sound hct,
          guardMill3Holder_sound hhld, guardMill3Pr26_31_sound hdial htr htbd⟩
  · -- Mill3SafeRapid (full 3D swept-path clearance!)
    intro hr
    obtain ⟨hv, hko, hlat, hplunge⟩ := hrap hr
    simp only [Bool.and_eq_true, decide_eq_true_eq] at hv
    have hsegClr := findSegmentKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ _ hko
    have hendOut : outsideAllKeepOuts (cfg.activeKeepOuts st.stageIdx) st'.curX st'.curY st'.curZ :=
      fun box hb => (box.segmentClears_implies_endpoints_outside _ _ _ _ _ _ (hsegClr box hb)).2
    refine ⟨hv.2, segment_clears_z_gt_of_endpoints st.curZ st'.curZ cfg.viseJawTopZ hv.1 hv.2,
            hendOut, hsegClr, ?_, ?_⟩
    · intro hxy
      have hlatB : ((st'.curX != st.curX) || (st'.curY != st.curY)) = true := by
        rcases hxy with hx | hy
        · simp [bne_iff_ne, hx]
        · simp [bne_iff_ne, hy]
      simp only [hlatB, Bool.not_true, Bool.false_or, Bool.and_eq_true, decide_eq_true_eq] at hlat
      exact hlat
    · intro hlt
      have hd : decide (st'.curZ < st.curZ) = true := decide_eq_true hlt
      simp only [hd, Bool.not_true, Bool.false_or, decide_eq_true_eq] at hplunge
      exact hplunge
  · -- Mill3NoG68LeakToolChange
    intro hm6
    simp only [hm6, Bool.not_true, Bool.false_or, Bool.and_eq_true, Bool.not_eq_true'] at h1 h2
    exact ⟨h1.1, h1.2, h2⟩
  · -- Mill3NoG68AtProgramEnd
    intro hend
    simp only [hend, Bool.not_true, Bool.false_or, Bool.not_eq_true'] at h3 h4 h5
    exact ⟨h3, h4, h5⟩
  · -- Mill3WithinTravel
    refine ⟨?_, ?_, ?_⟩
    · intro hstd
      simp only [hstd, Bool.not_true, Bool.false_or] at h11
      exact (AxisBounds.containsB_eq_true_iff _ _ _ _).mp h11
    · intro hcstart
      simp only [hcstart, Bool.not_true, Bool.false_or, Bool.and_eq_true] at h9
      exact ⟨(AxisBounds.containsB_eq_true_iff _ _ _ _).mp h9.1,
             (AxisBounds.containsB_eq_true_iff _ _ _ _).mp h9.2⟩
    · intro hccont
      simp only [hccont, Bool.not_true, Bool.false_or, Bool.and_eq_true] at h9b
      exact ⟨(AxisBounds.containsB_eq_true_iff _ _ _ _).mp h9b.1,
             (AxisBounds.containsB_eq_true_iff _ _ _ _).mp h9b.2⟩
  · -- Mill3CuttingModalSafety
    intro hcutOrCanned
    rcases hcutOrCanned with hcut | hcstart | hccont
    · have hstd : isMill3StdMotion st b = true := by
        unfold isMill3CutMotion at hcut
        simp only [Bool.and_eq_true] at hcut
        exact hcut.1
      simp only [hstd, Bool.not_true, Bool.false_or] at h10
      simp only [hcut, Bool.not_true, Bool.false_or] at h12 h13
      exact ⟨h12, h13, h10⟩
    · simp only [hcstart, Bool.true_or, Bool.not_true, Bool.false_or] at h6 h7 h8
      exact ⟨h7, h8, h6⟩
    · simp only [hccont, Bool.or_true, Bool.not_true, Bool.false_or] at h6 h7 h8
      exact ⟨h7, h8, h6⟩
  · -- Mill3FailClosed
    exact (findDisallowedCommand_eq_none_iff _ _ _ _ _ _ _ _).mp hfc

/-- Inductive loop soundness for arbitrary-length 3-axis milling programs. -/
private theorem checkMill3Loop_sound (cfg : Mill3Config) (prog : List Block)
    (st : Mill3State) (count n : Nat)
    (hacc : checkMill3Loop cfg st count prog = .accept n) :
    (∀ rec ∈ execMill3Trace cfg st prog,
      Mill3SafeRapid cfg rec ∧
      Mill3NoG68LeakToolChange rec ∧
      Mill3NoG68AtProgramEnd rec ∧
      Mill3WithinTravel cfg rec ∧
      Mill3CuttingModalSafety rec ∧
      Mill3FailClosed rec ∧
      Mill3ArcSafe cfg rec ∧
      Mill3CompAndTapSafe rec ∧
      Mill3HolderSafe cfg rec ∧
      Mill3Pr26_31Safe cfg rec) ∧
    (execMill3State cfg st prog).hasEnded = true := by
  induction prog generalizing st count with
  | nil =>
    simp only [checkMill3Loop] at hacc
    split at hacc
    · rename_i hend
      exact ⟨(fun _ h => nomatch h), hend⟩
    · cases hacc
  | cons b bs ih =>
    simp only [checkMill3Loop] at hacc
    cases hchk : checkMill3Block cfg st b with
    | error _ => rw [hchk] at hacc; cases hacc
    | ok st' =>
      rw [hchk] at hacc
      have hst' := (checkMill3Block_extract hchk).1
      obtain ⟨hs1, hs2, hs3, hs4, hs5, hs6, hs7, hs8, hs9, hs10⟩ := checkMill3Block_step_sound hchk
      obtain ⟨hrest, hend⟩ := ih st' (count + 1) hacc
      subst hst'
      constructor
      · intro rec hmem
        simp only [execMill3Trace, List.mem_cons] at hmem
        rcases hmem with rfl | htail
        · exact ⟨hs1, hs2, hs3, hs4, hs5, hs6, hs7, hs8, hs9, hs10⟩
        · exact hrest rec htail
      · simpa [execMill3State] using hend

/-- **Master Soundness Theorem (Mill3)**:
    For EVERY 3-axis VMC configuration `cfg` and EVERY G-code program `prog` of arbitrary length,
    if `checkMill3Program cfg prog = .accept n`, then EVERY step in the full execution trace
    satisfies 3D swept-path rapid safety, zero G68 rotation leaks across tool changes or at
    program end, machine axis travel limits, cutting modal safety, fail-closed command/macro
    whitelisting, exact arc consistency / degenerate-chord rejection & swept-arc keep-out clearance,
    cutter-comp & rigid-tapping modal safety, stepped holder keep-out clearance, per-dialect
    isolation, Siemens `TRANS` cancellation, tap-before-drill prerequisite, AND clean termination. -/
theorem mill3_soundness_master (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    (∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog,
      Mill3SafeRapid cfg rec ∧
      Mill3NoG68LeakToolChange rec ∧
      Mill3NoG68AtProgramEnd rec ∧
      Mill3WithinTravel cfg rec ∧
      Mill3CuttingModalSafety rec ∧
      Mill3FailClosed rec ∧
      Mill3ArcSafe cfg rec ∧
      Mill3CompAndTapSafe rec ∧
      Mill3HolderSafe cfg rec ∧
      Mill3Pr26_31Safe cfg rec) ∧
    (execMill3State cfg (Mill3State.initial cfg) prog).hasEnded = true :=
  checkMill3Loop_sound cfg prog (Mill3State.initial cfg) 0 n h

/-- Soundness Theorem M1: No `G00` rapid 3D straight-line path ever pierces the vise floor
    or any clamp/fixture keep-out box mid-flight, traverses laterally below clearance, or
    plunges into uncut stock. -/
theorem mill3_soundness_rapid_safety (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3SafeRapid cfg rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).1

/-- Soundness Theorem M2: Coordinate rotation (`G68`) is NEVER leaked across a tool change (`M06`),
    and Z is always at machine home before `M06`. -/
theorem mill3_soundness_no_g68_leak_tool_change (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3NoG68LeakToolChange rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).2.1

/-- Soundness Theorem M3: Coordinate rotation (`G68`) is NEVER left active at program end (`M30`/`M02`). -/
theorem mill3_soundness_no_g68_at_program_end (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3NoG68AtProgramEnd rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).2.2.1

/-- Soundness Theorem M4: Every commanded 3-axis VMC move stays within machine travel limits. -/
theorem mill3_soundness_travel_bounds (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3WithinTravel cfg rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).2.2.2.1

/-- Soundness Theorem M5: Cutting moves (`G01`/`G02`/`G03`/`G84`) always execute with
    active `G43` tool-length compensation, running spindle, and `G90` absolute coordinates. -/
theorem mill3_soundness_cutting_modal_safety (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3CuttingModalSafety rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).2.2.2.2.1

/-- Soundness Theorem M6 (Fail-Closed Gatekeeper): No unrecognized motion, G/M code,
    subprogram call, or unverified macro is ever silently skipped in an accepted mill3 program. -/
theorem mill3_soundness_fail_closed (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3FailClosed rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).2.2.2.2.2.1

/-- Soundness Theorem M7 (Arc Consistency & Swept-Arc 3D Keep-Out Clearance):
    Every `G17` XY `I`/`J` arc in an accepted mill3 program satisfies exact radial consistency
    within 50 um AND clears every configured 3D keep-out box. -/
theorem mill3_soundness_arc_safety (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3ArcSafe cfg rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).2.2.2.2.2.2.1

/-- Soundness Theorem M8 (Cutter Comp & Rigid Tapping Modal Safety):
    Cutter comp (`G40`/`G41`/`G42`) never changes on an arc or leaks across `M06`/`M30`,
    and rigid tapping never runs while high-speed smoothing or cutter comp is active. -/
theorem mill3_soundness_comp_and_tap_safety (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3CompAndTapSafe rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).2.2.2.2.2.2.2.1

/-- Soundness Theorem M9 (Stepped Tool-Assembly Holder Keep-Out Clearance):
    Whenever `holderRad > 0` and `fluteLen > 0`, the cylindrical holder tier clears every
    configured 3D keep-out box across all motion and canned-cycle steps. -/
theorem mill3_soundness_holder_clearance (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog, Mill3HolderSafe cfg rec :=
  fun rec hmem => ((mill3_soundness_master cfg prog n h).1 rec hmem).2.2.2.2.2.2.2.2.1

/-- Soundness Theorem M10 (PR #26-#31 Live Guards — Per-Dialect Isolation, Siemens `TRANS`
    Cancellation, Tap-Before-Drill Prerequisite & Degenerate Near-Zero-Chord Arc Rejection):
    Every step of an accepted 3-axis program obeys dialect isolation, cancels Siemens `TRANS`
    before `M06`/`M30`/`M02`, drills before tapping, and avoids degenerate full-circle arcs. -/
theorem mill3_soundness_pr26_31_guards (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog,
      Mill3Pr26_31Safe cfg rec ∧ Mill3ArcSafe cfg rec :=
  fun rec hmem =>
    let hm := (mill3_soundness_master cfg prog n h).1 rec hmem
    ⟨hm.2.2.2.2.2.2.2.2.2, hm.2.2.2.2.2.2.1⟩

/-- Exact stage-index transition lemma for `stepMill3`: `stageIdx` advances by `+1` iff
    the block is an `M00` clamp-swap boundary (`isStageSwap = true`) and a next stage exists. -/
theorem stepMill3_stageIdx_eq (cfg : Mill3Config) (st : Mill3State) (b : Block) :
    (stepMill3 cfg st b).stageIdx =
      if (b.hasM 0 && b.isStageSwap && decide (st.stageIdx + 1 < cfg.stageKeepOuts.length)) then
        st.stageIdx + 1
      else st.stageIdx := by
  unfold stepMill3
  dsimp only
  cases h1 : isMill3EndBlock b
  · simp only [Bool.false_eq_true, ↓reduceIte]
    cases h2 : isMill3HomeBlock b
    · simp only [Bool.false_eq_true, ↓reduceIte]
      cases h3 : b.hasM 6
      · simp only [Bool.false_eq_true, ↓reduceIte]
        cases h4 : isMill3CannedStart b
        · simp only [Bool.false_eq_true, ↓reduceIte]
          cases h5 : isMill3CannedCont st b
          · simp only [Bool.false_eq_true, ↓reduceIte]
            cases h6 : isMill3StdMotion st b <;> simp
          · simp
        · simp
      · simp
    · simp
  · simp

private theorem execMill3Trace_stageIdx_prop (cfg : Mill3Config) (prog : List Block) (st : Mill3State)
    (hbnd : cfg.stageKeepOuts = [] ∨ st.stageIdx < cfg.stageKeepOuts.length) :
    ∀ rec ∈ execMill3Trace cfg st prog,
      rec.post.stageIdx =
        (if (rec.blk.hasM 0 && rec.blk.isStageSwap && decide (rec.pre.stageIdx + 1 < cfg.stageKeepOuts.length))
         then rec.pre.stageIdx + 1 else rec.pre.stageIdx) ∧
      rec.pre.stageIdx ≤ rec.post.stageIdx ∧
      (cfg.stageKeepOuts = [] ∨ rec.pre.stageIdx < cfg.stageKeepOuts.length) ∧
      (cfg.stageKeepOuts = [] ∨ rec.post.stageIdx < cfg.stageKeepOuts.length) := by
  induction prog generalizing st with
  | nil => intro _ hm; cases hm
  | cons b bs ih =>
    intro rec hmem
    have hstep : (stepMill3 cfg st b).stageIdx =
        (if (b.hasM 0 && b.isStageSwap && decide (st.stageIdx + 1 < cfg.stageKeepOuts.length))
         then st.stageIdx + 1 else st.stageIdx) := stepMill3_stageIdx_eq cfg st b
    have hmono : st.stageIdx ≤ (stepMill3 cfg st b).stageIdx := by
      rw [hstep]
      split <;> omega
    have hbnd' : cfg.stageKeepOuts = [] ∨ (stepMill3 cfg st b).stageIdx < cfg.stageKeepOuts.length := by
      rcases hbnd with hnil | hlt
      · exact Or.inl hnil
      · right
        rw [hstep]
        split
        · rename_i hcond
          simp only [Bool.and_eq_true, decide_eq_true_eq] at hcond
          exact hcond.2
        · exact hlt
    simp only [execMill3Trace, List.mem_cons] at hmem
    rcases hmem with rfl | htail
    · exact ⟨hstep, hmono, hbnd, hbnd'⟩
    · exact ih (stepMill3 cfg st b) hbnd' rec htail

/-- **Soundness Theorem M11 (`mill3_stage_index_monotonic`)**:
    In ANY 3-axis VMC trace starting from `Mill3State.initial cfg`, the workholding `stageIdx`
    is monotonically non-decreasing, advances by `+1` exclusively on `M00` clamp-swap boundaries,
    and remains strictly within bounds (`< cfg.stageKeepOuts.length`) whenever multi-stage keep-outs
    are configured. -/
theorem mill3_stage_index_monotonic (cfg : Mill3Config) (prog : List Block) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog,
      rec.post.stageIdx =
        (if (rec.blk.hasM 0 && rec.blk.isStageSwap && decide (rec.pre.stageIdx + 1 < cfg.stageKeepOuts.length))
         then rec.pre.stageIdx + 1 else rec.pre.stageIdx) ∧
      rec.pre.stageIdx ≤ rec.post.stageIdx ∧
      (cfg.stageKeepOuts = [] ∨ rec.pre.stageIdx < cfg.stageKeepOuts.length) ∧
      (cfg.stageKeepOuts = [] ∨ rec.post.stageIdx < cfg.stageKeepOuts.length) := by
  have hbnd0 : cfg.stageKeepOuts = [] ∨ (Mill3State.initial cfg).stageIdx < cfg.stageKeepOuts.length := by
    cases hst : cfg.stageKeepOuts with
    | nil => exact Or.inl rfl
    | cons _ _ =>
      right
      simp [Mill3State.initial]
  exact execMill3Trace_stageIdx_prop cfg prog (Mill3State.initial cfg) hbnd0

/-- **Soundness Theorem M12 (`mill3_soundness_multistage_keepouts`)**:
    For EVERY multi-stage 3-axis VMC configuration `cfg` and EVERY G-code program `prog`,
    whenever `checkMill3Program cfg prog = .accept n`:
    1. Every `G00` rapid segment clears EVERY active keep-out box in `cfg.activeKeepOuts rec.pre.stageIdx`
       at every intermediate point `t ∈ [0, 1]` and at both endpoints.
    2. Every `G17` I/J arc clears EVERY active keep-out box in `cfg.activeKeepOuts rec.pre.stageIdx`.
    3. When `holderRad > 0 ∧ fluteLen > 0`, the cylindrical tool holder clears EVERY active keep-out box
       in `cfg.activeKeepOuts rec.pre.stageIdx`.
    4. Stage transitions occur monotonically and exclusively at `M00` clamp-swap boundaries, staying
       strictly in-bounds for non-empty `cfg.stageKeepOuts`. -/
theorem mill3_soundness_multistage_keepouts (cfg : Mill3Config) (prog : List Block) (n : Nat)
    (h : checkMill3Program cfg prog = .accept n) :
    ∀ rec ∈ execMill3Trace cfg (Mill3State.initial cfg) prog,
      Mill3SafeRapid cfg rec ∧
      Mill3ArcSafe cfg rec ∧
      Mill3HolderSafe cfg rec ∧
      rec.pre.stageIdx ≤ rec.post.stageIdx ∧
      (cfg.stageKeepOuts = [] ∨ rec.pre.stageIdx < cfg.stageKeepOuts.length) := by
  intro rec hmem
  have hm := (mill3_soundness_master cfg prog n h).1 rec hmem
  have hst := mill3_stage_index_monotonic cfg prog rec hmem
  exact ⟨hm.1, hm.2.2.2.2.2.2.1, hm.2.2.2.2.2.2.2.2.1, hst.2.1, hst.2.2.1⟩

/-! ## 6. Non-Vacuity & Crash-Rejection Witness Theorems (Kernel-Verified) -/

/-- Witness safe lathe program (mirroring `drive_shaft_lathe.cnc` facing + turning). -/
def safeLatheWitness : List Block := [
  { lineNo := 1, gCodes := [21, 40, 99, 18] },
  { lineNo := 2, gCodes := [54] },
  { lineNo := 3, gCodes := [0], x := some 180000, z := some 50000 },
  { lineNo := 4, t := some 101 },
  { lineNo := 5, gCodes := [50], s := some 2500 },
  { lineNo := 6, gCodes := [96], mCodes := [3], s := some 180 },
  { lineNo := 7, gCodes := [0], x := some 49000, z := some 2000 },
  { lineNo := 8, gCodes := [1], x := some (-1000), f := some 220 },
  { lineNo := 9, gCodes := [0], x := some 180000, z := some 50000 },
  { lineNo := 10, mCodes := [5] },
  { lineNo := 11, mCodes := [30] }
]

theorem lathe_accepts_valid_witness :
    checkLatheProgram defaultLatheConfig safeLatheWitness = .accept 11 := by
  decide

/-- Crash witness: G96 CSS activated without prior G50 spindle clamp. -/
def unsafeLatheNoG50 : List Block := [
  { lineNo := 1, gCodes := [21, 40, 99, 18] },
  { lineNo := 2, gCodes := [96], mCodes := [3], s := some 180 },
  { lineNo := 3, mCodes := [5] },
  { lineNo := 4, mCodes := [30] }
]

theorem lathe_rejects_unclamped_g96 :
    ∃ v, checkLatheProgram defaultLatheConfig unsafeLatheNoG50 = .reject v ∧
         v.kind = .cssWithoutG50Clamp ∧ v.lineNo = 2 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash witness: Rapid G00 crashes into chuck jaw face (Z = -100 mm <= -95 mm). -/
def unsafeLatheChuckCrash : List Block := [
  { lineNo := 1, gCodes := [50], s := some 2500 },
  { lineNo := 2, gCodes := [96], mCodes := [3], s := some 180 },
  { lineNo := 3, gCodes := [0], x := some 49000, z := some (-100000) },
  { lineNo := 4, mCodes := [5] },
  { lineNo := 5, mCodes := [30] }
]

theorem lathe_rejects_chuck_crash :
    ∃ v, checkLatheProgram defaultLatheConfig unsafeLatheChuckCrash = .reject v ∧
         v.kind = .rapidIntoChuck ∧ v.lineNo = 3 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash witness: Turret index T0202 commanded inside unsafe envelope (X=30mm, Z=-20mm). -/
def unsafeLatheTurretIndex : List Block := [
  { lineNo := 1, gCodes := [0], x := some 49000, z := some 2000 },
  { lineNo := 2, gCodes := [1], x := some 30000, z := some (-20000), f := some 200 },
  { lineNo := 3, t := some 202 },
  { lineNo := 4, mCodes := [30] }
]

theorem lathe_rejects_unsafe_index :
    ∃ v, checkLatheProgram defaultLatheConfig unsafeLatheTurretIndex = .reject v ∧
         v.kind = .unsafeTurretIndex ∧ v.lineNo = 3 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Cleared-ID-Bore Safe Witness**: Centerline pilot drill (`G74 Z-52.`) -> ID bore (`X21.95 Z-48.`)
    -> inward retract (`X18.8`) -> ID groove rapid inside cleared bore (`X17.95 Z-40.`) is ACCEPTED! -/
def safeLatheIdGrooveClearedBoreWitness : List Block := [
  { lineNo := 1,  gCodes := [21, 40, 99, 18] },
  { lineNo := 2,  gCodes := [54] },
  { lineNo := 3,  gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 4,  t := some 404 },
  { lineNo := 5,  gCodes := [97], mCodes := [3], s := some 900 },
  { lineNo := 6,  gCodes := [0], x := some 0, z := some 2000 },
  { lineNo := 7,  gCodes := [74], z := some (-52000), q := some 6000, f := some 150 },
  { lineNo := 8,  gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 9,  t := some 505 },
  { lineNo := 10, gCodes := [50], s := some 2500 },
  { lineNo := 11, gCodes := [96], mCodes := [3], s := some 170 },
  { lineNo := 12, gCodes := [0], x := some 21950, z := some 2000 },
  { lineNo := 13, gCodes := [1], z := some (-48000), f := some 80 },
  { lineNo := 14, x := some 18800 },
  { lineNo := 15, gCodes := [0], z := some 2000 },
  { lineNo := 16, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 17, t := some 606 },
  { lineNo := 18, gCodes := [0], x := some 17950, z := some 2000 },
  { lineNo := 19, z := some (-40000) },
  { lineNo := 20, gCodes := [1], x := some 24400, f := some 60 },
  { lineNo := 21, gCodes := [0], x := some 17950 },
  { lineNo := 22, z := some 2000 },
  { lineNo := 23, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 24, mCodes := [5] },
  { lineNo := 25, mCodes := [30] }
]

theorem lathe_accepts_id_groove_rapid_inside_cleared_bore :
    checkLatheProgram defaultLatheConfig safeLatheIdGrooveClearedBoreWitness = .accept 25 := by
  decide

/-- **Cleared-ID-Bore Crash Witness 1 (Wider than Bore)**: Rapid axial plunge at `X = 21.95 mm`
    (`>= boreDia 21.95 mm`) into solid bore wall is REJECTED with `rapidPlungeIntoStock`! -/
def unsafeLatheRapidWiderThanClearedBore : List Block := [
  { lineNo := 1,  gCodes := [21, 40, 99, 18] },
  { lineNo := 2,  gCodes := [54] },
  { lineNo := 3,  gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 4,  t := some 404 },
  { lineNo := 5,  gCodes := [97], mCodes := [3], s := some 900 },
  { lineNo := 6,  gCodes := [0], x := some 0, z := some 2000 },
  { lineNo := 7,  gCodes := [74], z := some (-52000), q := some 6000, f := some 150 },
  { lineNo := 8,  gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 9,  t := some 505 },
  { lineNo := 10, gCodes := [50], s := some 2500 },
  { lineNo := 11, gCodes := [96], mCodes := [3], s := some 170 },
  { lineNo := 12, gCodes := [0], x := some 21950, z := some 2000 },
  { lineNo := 13, gCodes := [1], z := some (-48000), f := some 80 },
  { lineNo := 14, x := some 18800 },
  { lineNo := 15, gCodes := [0], z := some 2000 },
  { lineNo := 16, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 17, t := some 606 },
  { lineNo := 18, gCodes := [0], x := some 21950, z := some 2000 },
  { lineNo := 19, z := some (-40000) },
  { lineNo := 20, mCodes := [5] },
  { lineNo := 21, mCodes := [30] }
]

theorem lathe_rejects_rapid_wider_than_cleared_bore :
    ∃ v, checkLatheProgram defaultLatheConfig unsafeLatheRapidWiderThanClearedBore = .reject v ∧
         v.kind = .rapidPlungeIntoStock ∧ v.lineNo = 19 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Cleared-ID-Bore Crash Witness 2 (Deeper than Bore)**: Rapid axial plunge to `Z = -50.0 mm`
    (`< boreBotZ -48.0 mm`) hits uncut bore bottom and is REJECTED with `rapidPlungeIntoStock`! -/
def unsafeLatheRapidDeeperThanClearedBore : List Block := [
  { lineNo := 1,  gCodes := [21, 40, 99, 18] },
  { lineNo := 2,  gCodes := [54] },
  { lineNo := 3,  gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 4,  t := some 404 },
  { lineNo := 5,  gCodes := [97], mCodes := [3], s := some 900 },
  { lineNo := 6,  gCodes := [0], x := some 0, z := some 2000 },
  { lineNo := 7,  gCodes := [74], z := some (-52000), q := some 6000, f := some 150 },
  { lineNo := 8,  gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 9,  t := some 505 },
  { lineNo := 10, gCodes := [50], s := some 2500 },
  { lineNo := 11, gCodes := [96], mCodes := [3], s := some 170 },
  { lineNo := 12, gCodes := [0], x := some 21950, z := some 2000 },
  { lineNo := 13, gCodes := [1], z := some (-48000), f := some 80 },
  { lineNo := 14, x := some 18800 },
  { lineNo := 15, gCodes := [0], z := some 2000 },
  { lineNo := 16, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 17, t := some 606 },
  { lineNo := 18, gCodes := [0], x := some 17950, z := some 2000 },
  { lineNo := 19, z := some (-50000) },
  { lineNo := 20, mCodes := [5] },
  { lineNo := 21, mCodes := [30] }
]

theorem lathe_rejects_rapid_deeper_than_cleared_bore :
    ∃ v, checkLatheProgram defaultLatheConfig unsafeLatheRapidDeeperThanClearedBore = .reject v ∧
         v.kind = .rapidPlungeIntoStock ∧ v.lineNo = 19 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Cleared-ID-Bore Crash Witness 3 (OD Turn Never Treated as ID Bore)**: Even after a center
    pilot drill exists, an OD turning pass at `X = 35 mm` with OUTWARD retract (`X39. Z-38.`)
    NEVER adds to `clearedBores`, so a subsequent rapid plunge at `X = 30 mm` is REJECTED! -/
def unsafeLatheOdTurnNotIdBore : List Block := [
  { lineNo := 1,  gCodes := [21, 40, 99, 18] },
  { lineNo := 2,  gCodes := [54] },
  { lineNo := 3,  gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 4,  t := some 404 },
  { lineNo := 5,  gCodes := [97], mCodes := [3], s := some 900 },
  { lineNo := 6,  gCodes := [0], x := some 0, z := some 2000 },
  { lineNo := 7,  gCodes := [74], z := some (-52000), q := some 6000, f := some 150 },
  { lineNo := 8,  gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 9,  t := some 101 },
  { lineNo := 10, gCodes := [50], s := some 2500 },
  { lineNo := 11, gCodes := [96], mCodes := [3], s := some 180 },
  { lineNo := 12, gCodes := [0], x := some 35000, z := some 2000 },
  { lineNo := 13, gCodes := [1], z := some (-40000), f := some 250 },
  { lineNo := 14, x := some 39000, z := some (-38000) },
  { lineNo := 15, gCodes := [0], z := some 2000 },
  { lineNo := 16, gCodes := [0], x := some 30000, z := some 2000 },
  { lineNo := 17, z := some (-20000) },
  { lineNo := 18, mCodes := [5] },
  { lineNo := 19, mCodes := [30] }
]

theorem lathe_rejects_od_turn_not_treated_as_id_bore :
    ∃ v, checkLatheProgram defaultLatheConfig unsafeLatheOdTurnNotIdBore = .reject v ∧
         v.kind = .rapidPlungeIntoStock ∧ v.lineNo = 17 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Witness safe 3-axis mill program using G68 -> cut -> G69 -> M06 -> cut -> M30. -/
def safeMill3G68Witness : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [55] },
  { lineNo := 3, gCodes := [91, 28], z := some 0 },
  { lineNo := 4, gCodes := [90] },
  { lineNo := 5, mCodes := [6], t := some 1 },
  { lineNo := 6, gCodes := [43], h := some 1 },
  { lineNo := 7, mCodes := [3], s := some 8000 },
  { lineNo := 8, gCodes := [68], x := some 0, y := some 0, r := some 1500 },
  { lineNo := 9, gCodes := [0], z := some 35000 },
  { lineNo := 10, gCodes := [0], x := some 20000, y := some 10000 },
  { lineNo := 11, gCodes := [0], z := some 2000 },
  { lineNo := 12, gCodes := [1], z := some (-5000), f := some 500000 },
  { lineNo := 13, gCodes := [0], z := some 35000 },
  { lineNo := 14, gCodes := [69] },
  { lineNo := 15, gCodes := [91, 28], z := some 0 },
  { lineNo := 16, gCodes := [90] },
  { lineNo := 17, mCodes := [6], t := some 2 },
  { lineNo := 18, mCodes := [5] },
  { lineNo := 19, mCodes := [30] }
]

theorem mill3_accepts_valid_g68_witness :
    checkMill3Program defaultMill3Config safeMill3G68Witness = .accept 19 := by
  decide

/-- Crash witness: G68 coordinate rotation leaked across tool change M06. -/
def unsafeMill3G68ToolChange : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [68], x := some 0, y := some 0, r := some 1500 },
  { lineNo := 3, gCodes := [91, 28], z := some 0 },
  { lineNo := 4, gCodes := [90] },
  { lineNo := 5, mCodes := [6], t := some 2 },
  { lineNo := 6, mCodes := [30] }
]

theorem mill3_rejects_leaked_g68_tool_change :
    ∃ v, checkMill3Program defaultMill3Config unsafeMill3G68ToolChange = .reject v ∧
         v.kind = .g68LeakedAcrossToolChange ∧ v.lineNo = 5 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash witness: G68 coordinate rotation left active at M30 program end. -/
def unsafeMill3G68End : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [68], x := some 0, y := some 0, r := some 1500 },
  { lineNo := 3, mCodes := [30] }
]

theorem mill3_rejects_unclosed_g68_end :
    ∃ v, checkMill3Program defaultMill3Config unsafeMill3G68End = .reject v ∧
         v.kind = .g68ActiveAtProgramEnd ∧ v.lineNo = 3 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash witness: Rapid G00 enters a configured strap-clamp keep-out box. -/
def mill3StrapClampConfig : Mill3Config := {
  defaultMill3Config with
  keepOuts := [
    { name := "left_strap", xMin := -132000, xMax := -104000,
      yMin := -22000, yMax := 22000, zMin := 0, zMax := 16000 }
  ]
}

def unsafeMill3ClampCrash : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [0], z := some 35000 },
  { lineNo := 3, gCodes := [0], x := some (-118000), y := some 0 },
  { lineNo := 4, gCodes := [0], z := some 10000 },
  { lineNo := 5, mCodes := [30] }
]

theorem mill3_rejects_rapid_into_clamp :
    ∃ v, checkMill3Program mill3StrapClampConfig unsafeMill3ClampCrash = .reject v ∧
         v.kind = .rapidIntoKeepOut "left_strap" ∧ v.lineNo = 4 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Swept-Path Mid-Flight Crash Witness**:
    Start `(-150 mm, 0, 10 mm)` is OUTSIDE `left_strap` (`x ∈ [-132, -104]`) AND end
    `(-80 mm, 0, 10 mm)` is ALSO OUTSIDE `left_strap`! Both endpoints clear the clamp AND
    sit above `clearanceZ = 2 mm`, yet the 3D straight-line rapid slices straight through
    `left_strap` mid-flight — REJECTED by swept-path slab verification! -/
def unsafeMill3MidFlightClampSweep : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [0], z := some 35000 },
  { lineNo := 3, gCodes := [0], x := some (-150000), y := some 0 },
  { lineNo := 4, gCodes := [0], z := some 10000 },
  { lineNo := 5, gCodes := [0], x := some (-80000), y := some 0 },
  { lineNo := 6, mCodes := [30] }
]

theorem mill3_rejects_midflight_clamp_sweep :
    ∃ v, checkMill3Program mill3StrapClampConfig unsafeMill3MidFlightClampSweep = .reject v ∧
         v.kind = .rapidIntoKeepOut "left_strap" ∧ v.lineNo = 5 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Fail-Closed Gatekeeper Witness 1**: Unrecognized `G12` circular pocket macro is REJECTED. -/
def unsafeMill3UnknownG12 : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [12], x := some 10000 },
  { lineNo := 3, mCodes := [30] }
]

theorem mill3_rejects_unrecognized_gcode :
    ∃ v, checkMill3Program defaultMill3Config unsafeMill3UnknownG12 = .reject v ∧
         v.kind = .unrecognizedCommand "G12" ∧ v.lineNo = 2 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Fail-Closed Gatekeeper Witness 2**: Unverified custom macro `G65 P9999` is REJECTED. -/
def unsafeMill3UnknownMacro : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [65], p := some 9999 },
  { lineNo := 3, mCodes := [30] }
]

theorem mill3_rejects_unverified_macro_g65 :
    ∃ v, checkMill3Program defaultMill3Config unsafeMill3UnknownMacro = .reject v ∧
         v.kind = .unrecognizedCommand "G65 P9999" ∧ v.lineNo = 2 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Fail-Closed Gatekeeper Witness 3**: Unverified lathe subprogram call `M98 P1234` is REJECTED. -/
def unsafeLatheM98Subprogram : List Block := [
  { lineNo := 1, gCodes := [21, 40, 99, 18] },
  { lineNo := 2, mCodes := [98], p := some 1234 },
  { lineNo := 3, mCodes := [30] }
]

theorem lathe_rejects_unverified_subprogram_m98 :
    ∃ v, checkLatheProgram defaultLatheConfig unsafeLatheM98Subprogram = .reject v ∧
         v.kind = .unrecognizedCommand "M98" ∧ v.lineNo = 2 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Arc Consistency Witness**: Corrupted `G02` arc (`rStart = 10mm`, `rEnd = 15mm`) is REJECTED! -/
def crashMill3BadArc : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [91, 28], z := some 0 },
  { lineNo := 3, gCodes := [90] },
  { lineNo := 4, mCodes := [6], t := some 1 },
  { lineNo := 5, gCodes := [43], h := some 1 },
  { lineNo := 6, mCodes := [3], s := some 8000 },
  { lineNo := 7, gCodes := [0], x := some 10000, y := some 0 },
  { lineNo := 8, gCodes := [1], z := some (-2000), f := some 500000 },
  { lineNo := 9, gCodes := [2], x := some 0, y := some 15000, i := some (-10000), j := some 0 },
  { lineNo := 10, mCodes := [5] },
  { lineNo := 11, mCodes := [30] }
]

theorem mill3_rejects_inconsistent_arc :
    ∃ v, checkMill3Program defaultMill3Config crashMill3BadArc = .reject v ∧
         v.kind = .arcGeometryInconsistent ∧ v.lineNo = 9 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Swept-Arc 3D Keep-Out Witness**: Valid circular arc at clamp Z height (`Z = 5mm`) sweeping
    through `left_strap` (`x ∈ [-132, -104], y ∈ [-22, 22], z ∈ [0, 16]`) is REJECTED! -/
def crashMill3ArcIntoClamp : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [91, 28], z := some 0 },
  { lineNo := 3, gCodes := [90] },
  { lineNo := 4, mCodes := [6], t := some 1 },
  { lineNo := 5, gCodes := [43], h := some 1 },
  { lineNo := 6, mCodes := [3], s := some 8000 },
  { lineNo := 7, gCodes := [0], x := some (-90000), y := some 0 },
  { lineNo := 8, gCodes := [1], z := some 5000, f := some 500000 },
  { lineNo := 9, gCodes := [2], x := some (-130000), y := some 0, i := some (-20000), j := some 0 },
  { lineNo := 10, mCodes := [5] },
  { lineNo := 11, mCodes := [30] }
]

theorem mill3_rejects_arc_into_clamp :
    ∃ v, checkMill3Program mill3StrapClampConfig crashMill3ArcIntoClamp = .reject v ∧
         v.kind = .arcIntoKeepOut "left_strap" ∧ v.lineNo = 9 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Cutter Comp on Arc Witness**: Activating `G41` on a `G02` arc is REJECTED! -/
def crashMill3CompOnArc : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [91, 28], z := some 0 },
  { lineNo := 3, gCodes := [90] },
  { lineNo := 4, mCodes := [6], t := some 1 },
  { lineNo := 5, gCodes := [43], h := some 1 },
  { lineNo := 6, mCodes := [3], s := some 8000 },
  { lineNo := 7, gCodes := [0], x := some 10000, y := some 0 },
  { lineNo := 8, gCodes := [1], z := some (-2000), f := some 500000 },
  { lineNo := 9, gCodes := [2, 41], x := some 0, y := some 10000, i := some (-10000), j := some 0 },
  { lineNo := 10, mCodes := [5] },
  { lineNo := 11, mCodes := [30] }
]

theorem mill3_rejects_comp_on_arc :
    ∃ v, checkMill3Program defaultMill3Config crashMill3CompOnArc = .reject v ∧
         v.kind = .compOnArc ∧ v.lineNo = 9 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Cutter Comp Leak Witness**: Leaving `G41` active at `M30` is REJECTED! -/
def crashMill3CompLeakEnd : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [91, 28], z := some 0 },
  { lineNo := 3, gCodes := [90] },
  { lineNo := 4, mCodes := [6], t := some 1 },
  { lineNo := 5, gCodes := [43], h := some 1 },
  { lineNo := 6, mCodes := [3], s := some 8000 },
  { lineNo := 7, gCodes := [1, 41], x := some 10000, y := some 0, f := some 500000 },
  { lineNo := 8, mCodes := [5] },
  { lineNo := 9, mCodes := [30] }
]

theorem mill3_rejects_comp_active_at_end :
    ∃ v, checkMill3Program defaultMill3Config crashMill3CompLeakEnd = .reject v ∧
         v.kind = .compActiveAtToolChangeOrEnd ∧ v.lineNo = 9 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Rigid Tapping Modal Conflict Witness**: `G84` rigid tap while `G05.1 Q1` smoothing is active is REJECTED! -/
def crashMill3TapUnderSmoothing : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [91, 28], z := some 0 },
  { lineNo := 3, gCodes := [90] },
  { lineNo := 4, mCodes := [6], t := some 1 },
  { lineNo := 5, gCodes := [43], h := some 1 },
  { lineNo := 6, mCodes := [3], s := some 1000 },
  { lineNo := 7, gSubCodes := [(5, 1)], q := some 1 },
  { lineNo := 8, gCodes := [99, 84], x := some 10000, y := some 10000, z := some (-12000), r := some 2000, f := some 1000000 },
  { lineNo := 9, gCodes := [80] },
  { lineNo := 10, gSubCodes := [(5, 1)], q := some 0 },
  { lineNo := 11, mCodes := [5] },
  { lineNo := 12, mCodes := [30] }
]

theorem mill3_rejects_tap_under_smoothing :
    ∃ v, checkMill3Program defaultMill3Config crashMill3TapUnderSmoothing = .reject v ∧
         v.kind = .tappingModalConflict ∧ v.lineNo = 8 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Stepped Tool-Holder Keep-Out Witness**: Flutes at `(-95mm, 0, -5mm)` clear `left_strap`
    (`x ∈ [-132, -104], z ∈ [0, 16]`), but a Ø32mm holder (`R=16mm`) starting `15mm` above the tip
    (`z >= 10mm <= 16mm`) clips the clamp (`dist = 9mm <= 16mm`) — REJECTED! -/
def mill3HolderClampConfig : Mill3Config := {
  mill3StrapClampConfig with
  holderRad := 16000  -- Ø32mm holder (R = 16mm)
  fluteLen  := 15000  -- 15mm flute stickout
}

def crashMill3HolderClipsClamp : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [91, 28], z := some 0 },
  { lineNo := 3, gCodes := [90] },
  { lineNo := 4, mCodes := [6], t := some 1 },
  { lineNo := 5, gCodes := [43], h := some 1 },
  { lineNo := 6, mCodes := [3], s := some 8000 },
  { lineNo := 7, gCodes := [0], x := some (-95000), y := some 0, z := some 35000 },
  { lineNo := 8, gCodes := [1], z := some (-5000), f := some 400000 },
  { lineNo := 9, mCodes := [5] },
  { lineNo := 10, mCodes := [30] }
]

theorem mill3_rejects_holder_into_clamp :
    ∃ v, checkMill3Program mill3HolderClampConfig crashMill3HolderClipsClamp = .reject v ∧
         v.kind = .holderIntoKeepOut "left_strap" ∧ v.lineNo = 8 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Siemens 3-Axis Parity Witness**: `SUPA G00 Z0. D0` retracts Z to home and cancels TLC,
    followed by `T4 M6`, standalone `D1` TLC activation, and `G01` cutting — ACCEPTED! -/
def safeMill3SiemensWitness : List Block := [
  { lineNo := 1,  gCodes := [90, 17, 71, 40, 80] },
  { lineNo := 2,  gCodes := [0], z := some 0, d := some 0, supa := true },
  { lineNo := 3,  mCodes := [6], t := some 4 },
  { lineNo := 4,  d := some 1 },
  { lineNo := 5,  gCodes := [54] },
  { lineNo := 6,  mCodes := [3], s := some 8000 },
  { lineNo := 7,  gCodes := [0], x := some 10000, y := some 10000 },
  { lineNo := 8,  gCodes := [0], z := some 2000 },
  { lineNo := 9,  gCodes := [1], z := some (-5000), f := some 400000 },
  { lineNo := 10, gCodes := [0], z := some 35000 },
  { lineNo := 11, mCodes := [5] },
  { lineNo := 12, gCodes := [0], z := some 0, d := some 0, supa := true },
  { lineNo := 13, mCodes := [30] }
]

theorem mill3_accepts_siemens_supa_d1_witness :
    checkMill3Program defaultMill3Config safeMill3SiemensWitness = .accept 13 := by
  decide

/-- **Okuma 3-Axis Parity Witness**: `G30 P1` retracts Z to home, followed by `T1 M06`,
    `G00 G56 H01 Z35.` TLC activation, and `G01` cutting — ACCEPTED! -/
def safeMill3OkumaWitness : List Block := [
  { lineNo := 1,  gCodes := [90, 17, 21, 40, 80] },
  { lineNo := 2,  gCodes := [30], p := some 1 },
  { lineNo := 3,  mCodes := [6], t := some 1 },
  { lineNo := 4,  gCodes := [54] },
  { lineNo := 5,  mCodes := [3], s := some 8000 },
  { lineNo := 6,  gCodes := [0, 56], h := some 1, z := some 35000 },
  { lineNo := 7,  gCodes := [0], x := some 10000, y := some 10000 },
  { lineNo := 8,  gCodes := [0], z := some 2000 },
  { lineNo := 9,  gCodes := [1], z := some (-5000), f := some 400000 },
  { lineNo := 10, gCodes := [0], z := some 35000 },
  { lineNo := 11, mCodes := [5] },
  { lineNo := 12, gCodes := [30], p := some 1 },
  { lineNo := 13, mCodes := [30] }
]

theorem mill3_accepts_okuma_g30_g56_witness :
    checkMill3Program defaultMill3Config safeMill3OkumaWitness = .accept 13 := by
  decide

/-- **Helical Thread-Mill Safe Witness**: Tangential linear `G41` lead-in -> 360-deg helical
    `G03` interpolation (`I=-1.25mm, J=0, dZ=+1.5mm`) -> linear `G40` lead-out — ACCEPTED! -/
def safeMill3HelicalThreadMillWitness : List Block := [
  { lineNo := 1,  gCodes := [90, 17, 21, 40, 49, 80] },
  { lineNo := 2,  gCodes := [91, 28], z := some 0 },
  { lineNo := 3,  gCodes := [90] },
  { lineNo := 4,  mCodes := [6], t := some 7 },
  { lineNo := 5,  gCodes := [54] },
  { lineNo := 6,  mCodes := [3], s := some 4000 },
  { lineNo := 7,  gCodes := [0], x := some 0, y := some 0 },
  { lineNo := 8,  gCodes := [0, 43], h := some 7, z := some 35000 },
  { lineNo := 9,  gCodes := [0], z := some 2000 },
  { lineNo := 10, gCodes := [1], z := some (-9000), f := some 400000 },
  { lineNo := 11, gCodes := [1, 41], d := some 7, x := some 1250, y := some 0, f := some 250000 },
  { lineNo := 12, gCodes := [3], x := some 1250, y := some 0, z := some (-7500), i := some (-1250), j := some 0, f := some 200000 },
  { lineNo := 13, gCodes := [1, 40], x := some 0, y := some 0, f := some 300000 },
  { lineNo := 14, gCodes := [0], z := some 35000 },
  { lineNo := 15, mCodes := [5] },
  { lineNo := 16, gCodes := [91, 28], z := some 0 },
  { lineNo := 17, gCodes := [90] },
  { lineNo := 18, mCodes := [30] }
]

theorem mill3_accepts_helical_thread_mill_witness :
    checkMill3Program defaultMill3Config safeMill3HelicalThreadMillWitness = .accept 18 := by
  decide

/-- **Helical Thread-Mill Crash Witness**: Activating `G41` directly on the helical `G03`
    thread interpolation move instead of a tangential linear lead-in is REJECTED (`compOnArc`)! -/
def crashMill3HelicalThreadMillCompOnArc : List Block := [
  { lineNo := 1,  gCodes := [90, 17, 21, 40, 49, 80] },
  { lineNo := 2,  gCodes := [91, 28], z := some 0 },
  { lineNo := 3,  gCodes := [90] },
  { lineNo := 4,  mCodes := [6], t := some 7 },
  { lineNo := 5,  gCodes := [54] },
  { lineNo := 6,  mCodes := [3], s := some 4000 },
  { lineNo := 7,  gCodes := [0], x := some 0, y := some 0 },
  { lineNo := 8,  gCodes := [0, 43], h := some 7, z := some 35000 },
  { lineNo := 9,  gCodes := [0], z := some 2000 },
  { lineNo := 10, gCodes := [1], z := some (-9000), f := some 400000 },
  { lineNo := 11, gCodes := [1], x := some 1250, y := some 0, f := some 250000 },
  { lineNo := 12, gCodes := [3, 41], d := some 7, x := some 1250, y := some 0, z := some (-7500), i := some (-1250), j := some 0, f := some 200000 },
  { lineNo := 13, gCodes := [1, 40], x := some 0, y := some 0, f := some 300000 },
  { lineNo := 14, gCodes := [0], z := some 35000 },
  { lineNo := 15, mCodes := [5] },
  { lineNo := 16, gCodes := [91, 28], z := some 0 },
  { lineNo := 17, gCodes := [90] },
  { lineNo := 18, mCodes := [30] }
]

theorem mill3_rejects_helical_thread_mill_comp_on_arc :
    ∃ v, checkMill3Program defaultMill3Config crashMill3HelicalThreadMillCompOnArc = .reject v ∧
         v.kind = .compOnArc ∧ v.lineNo = 12 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Tap-Before-Drill Safe Witness (Mill3)**: Drill `G83` at `(20mm, 10mm, Z=-16mm)` -> tap `G84`
    at `(20mm, 10mm, Z=-11mm)` is ACCEPTED! -/
def safeMill3DrillThenTapWitness : List Block := [
  { lineNo := 1,  gCodes := [90, 17, 21, 40, 49, 80, 94] },
  { lineNo := 2,  gCodes := [91, 28], z := some 0 },
  { lineNo := 3,  gCodes := [90] },
  { lineNo := 4,  mCodes := [6], t := some 1 },
  { lineNo := 5,  gCodes := [0, 43], h := some 1, z := some 35000 },
  { lineNo := 6,  mCodes := [3], s := some 2500 },
  { lineNo := 7,  gCodes := [98, 83], x := some 20000, y := some 10000, z := some (-16000), r := some 2000, q := some 5000, f := some 400000 },
  { lineNo := 8,  gCodes := [80] },
  { lineNo := 9,  mCodes := [5] },
  { lineNo := 10, gCodes := [91, 28], z := some 0 },
  { lineNo := 11, gCodes := [90] },
  { lineNo := 12, mCodes := [6], t := some 2 },
  { lineNo := 13, gCodes := [0, 43], h := some 2, z := some 35000 },
  { lineNo := 14, mCodes := [3], s := some 600 },
  { lineNo := 15, gCodes := [99, 84], x := some 20000, y := some 10000, z := some (-11000), r := some 2000, f := some 750000 },
  { lineNo := 16, gCodes := [80] },
  { lineNo := 17, mCodes := [5] },
  { lineNo := 18, mCodes := [30] }
]

theorem mill3_accepts_drill_then_tap_witness :
    checkMill3Program defaultMill3Config safeMill3DrillThenTapWitness = .accept 18 := by
  decide

/-- **Tap-Before-Drill Crash Witness (Mill3)**: Tapping `G84` at `(20mm, 10mm)` without any prior
    drilling cycle is REJECTED with `tapWithoutPriorDrill`! -/
def crashMill3TapWithoutDrill : List Block := [
  { lineNo := 1, gCodes := [90, 17, 21, 40, 49, 80, 94] },
  { lineNo := 2, gCodes := [91, 28], z := some 0 },
  { lineNo := 3, gCodes := [90] },
  { lineNo := 4, mCodes := [6], t := some 2 },
  { lineNo := 5, gCodes := [0, 43], h := some 2, z := some 35000 },
  { lineNo := 6, mCodes := [3], s := some 600 },
  { lineNo := 7, gCodes := [99, 84], x := some 20000, y := some 10000, z := some (-11000), r := some 2000, f := some 750000 },
  { lineNo := 8, gCodes := [80] },
  { lineNo := 9, mCodes := [5] },
  { lineNo := 10, mCodes := [30] }
]

theorem mill3_rejects_tap_without_prior_drill :
    ∃ v, checkMill3Program defaultMill3Config crashMill3TapWithoutDrill = .reject v ∧
         v.kind = .tapWithoutPriorDrill ∧ v.lineNo = 7 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Per-Dialect Isolation Crash Witness (Mill3 Siemens)**: Fanuc `G52` on `siemens840d` is REJECTED! -/
def mill3SiemensConfig : Mill3Config := { defaultMill3Config with dialect := .siemens840d }

def crashMill3SiemensG52 : List Block := [
  { lineNo := 1, gCodes := [17, 40, 90, 71, 94] },
  { lineNo := 2, gCodes := [52], x := some 10000, y := some 5000, z := some 0 },
  { lineNo := 3, mCodes := [30] }
]

theorem mill3_rejects_siemens_g52_dialect_command :
    ∃ v, checkMill3Program mill3SiemensConfig crashMill3SiemensG52 = .reject v ∧
         v.kind = .dialectCommandForbidden "G52" ∧ v.lineNo = 2 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Siemens `TRANS` Leak Crash Witness (Mill3)**: Uncancelled `TRANS X10. Y5. Z0.` at `M30` is REJECTED! -/
def crashMill3TransActiveAtEnd : List Block := [
  { lineNo := 1, gCodes := [17, 40, 90, 71, 94] },
  { lineNo := 2, transOn := true, x := some 10000, y := some 5000, z := some 0 },
  { lineNo := 3, mCodes := [30] }
]

theorem mill3_rejects_trans_active_at_end :
    ∃ v, checkMill3Program mill3SiemensConfig crashMill3TransActiveAtEnd = .reject v ∧
         v.kind = .transActiveAtToolChangeOrEnd ∧ v.lineNo = 3 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Degenerate Near-Zero-Chord Full-Circle Arc Crash Witness (Mill3)**: Non-helical `G02` arc from
    `(10.000, 0)` to `(10.005, 0)` (5 um gap, `R = 10mm`) passes 50 um radial tolerance yet risks a
    full 360-deg controller sweep — REJECTED with `degenerateFullCircleArc`! -/
def crashMill3DegenerateArc : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [91, 28], z := some 0 },
  { lineNo := 3, gCodes := [90] },
  { lineNo := 4, mCodes := [6], t := some 1 },
  { lineNo := 5, gCodes := [43], h := some 1 },
  { lineNo := 6, mCodes := [3], s := some 8000 },
  { lineNo := 7, gCodes := [0], x := some 10000, y := some 0 },
  { lineNo := 8, gCodes := [1], z := some (-2000), f := some 500000 },
  { lineNo := 9, gCodes := [2], x := some 10005, y := some 0, i := some (-10000), j := some 0 },
  { lineNo := 10, mCodes := [5] },
  { lineNo := 11, mCodes := [30] }
]

theorem mill3_rejects_degenerate_full_circle_arc :
    ∃ v, checkMill3Program defaultMill3Config crashMill3DegenerateArc = .reject v ∧
         v.kind = .degenerateFullCircleArc ∧ v.lineNo = 9 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Multi-Setup Lathe Flip-Stop Crash Witness**: Switching `G54 -> G55` after Op 1 cutting
    WITHOUT an intervening `M00` operator pause is REJECTED with `missingSetupFlipStop`! -/
def crashLatheMissingFlipStop : List Block := [
  { lineNo := 1, gCodes := [21, 40, 99, 18] },
  { lineNo := 2, gCodes := [54] },
  { lineNo := 3, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 4, t := some 101 },
  { lineNo := 5, gCodes := [50], s := some 2500 },
  { lineNo := 6, gCodes := [96], mCodes := [3], s := some 180 },
  { lineNo := 7, gCodes := [0], x := some 49000, z := some 2000 },
  { lineNo := 8, gCodes := [1], x := some (-1000), f := some 220 },
  { lineNo := 9, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 10, mCodes := [5] },
  { lineNo := 11, gCodes := [55] },
  { lineNo := 12, mCodes := [30] }
]

theorem lathe_rejects_missing_setup_flip_stop :
    ∃ v, checkLatheProgram defaultLatheConfig crashLatheMissingFlipStop = .reject v ∧
         v.kind = .missingSetupFlipStop ∧ v.lineNo = 11 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Multi-Setup Lathe Flip-Stop Safe Witness**: `G54` cut -> `M00` -> `G55` cut -> `M30` is ACCEPTED! -/
def safeLatheTwoSetupFlipWitness : List Block := [
  { lineNo := 1, gCodes := [21, 40, 99, 18] },
  { lineNo := 2, gCodes := [54] },
  { lineNo := 3, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 4, t := some 101 },
  { lineNo := 5, gCodes := [50], s := some 2500 },
  { lineNo := 6, gCodes := [96], mCodes := [3], s := some 180 },
  { lineNo := 7, gCodes := [0], x := some 49000, z := some 2000 },
  { lineNo := 8, gCodes := [1], x := some (-1000), f := some 220 },
  { lineNo := 9, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 10, mCodes := [5] },
  { lineNo := 11, mCodes := [0] },
  { lineNo := 12, gCodes := [55] },
  { lineNo := 13, gCodes := [96], mCodes := [3], s := some 180 },
  { lineNo := 14, gCodes := [0], x := some 49000, z := some 2000 },
  { lineNo := 15, gCodes := [1], x := some (-1000), f := some 220 },
  { lineNo := 16, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 17, mCodes := [5] },
  { lineNo := 18, mCodes := [30] }
]

theorem lathe_accepts_two_setup_with_m00_flip_stop :
    checkLatheProgram defaultLatheConfig safeLatheTwoSetupFlipWitness = .accept 18 := by
  decide

/-- **Lathe Centerline Tap-Before-Drill Crash Witness**: `G84` centerline tapping without a prior
    drilled center pilot hole is REJECTED with `tapWithoutPriorDrill`! -/
def crashLatheTapWithoutPilot : List Block := [
  { lineNo := 1, gCodes := [21, 40, 99, 18] },
  { lineNo := 2, gCodes := [54] },
  { lineNo := 3, gCodes := [0], x := some 160000, z := some 50000 },
  { lineNo := 4, t := some 404 },
  { lineNo := 5, gCodes := [97], mCodes := [3], s := some 500 },
  { lineNo := 6, gCodes := [0], x := some 0, z := some 2000 },
  { lineNo := 7, gCodes := [84], z := some (-15000), f := some 1250 },
  { lineNo := 8, gCodes := [80] },
  { lineNo := 9, mCodes := [5] },
  { lineNo := 10, mCodes := [30] }
]

theorem lathe_rejects_tap_without_prior_drill :
    ∃ v, checkLatheProgram defaultLatheConfig crashLatheTapWithoutPilot = .reject v ∧
         v.kind = .tapWithoutPriorDrill ∧ v.lineNo = 7 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Two-stage workholding fixture config:
    - Stage 0 (`1A`): `stage1a_clamp` at `X ∈ [-100, -70]mm, Y ∈ [-20, 20]mm, Z ∈ [0, 18]mm`
    - Stage 1 (`1B`): `stage1b_clamp` at `X ∈ [-20, 20]mm, Y ∈ [-70, -50]mm, Z ∈ [0, 18]mm` -/
def mill3MultiStageConfig : Mill3Config := {
  defaultMill3Config with
  stageKeepOuts := [
    [ { name := "stage1a_clamp", xMin := -100000, xMax := -70000,
        yMin := -20000, yMax := 20000, zMin := 0, zMax := 18000 } ],
    [ { name := "stage1b_clamp", xMin := -20000, xMax := 20000,
        yMin := -70000, yMax := -50000, zMin := 0, zMax := 18000 } ]
  ]
}

/-- **Multi-Stage Safe Swap Witness**: Stage 0 cuts clear of `stage1a_clamp`, executes `M00`
    (`isStageSwap := true`), then Stage 1 rapids cleanly through the REMOVED `stage1a_clamp`
    zone `(-85mm, 0, 10mm)` while clearing the newly installed `stage1b_clamp` — ACCEPTED! -/
def safeMill3MultiStageSwapWitness : List Block := [
  { lineNo := 1,  gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2,  gCodes := [0], z := some 35000 },
  { lineNo := 3,  gCodes := [0], x := some 0, y := some 0 },
  { lineNo := 4,  gCodes := [0], z := some 10000 },
  { lineNo := 5,  gCodes := [0], z := some 35000 },
  { lineNo := 6,  mCodes := [0], isStageSwap := true },
  { lineNo := 7,  gCodes := [0], x := some (-85000), y := some 0 },
  { lineNo := 8,  gCodes := [0], z := some 10000 },
  { lineNo := 9,  gCodes := [0], z := some 35000 },
  { lineNo := 10, mCodes := [30] }
]

theorem mill3_accepts_multistage_swap_clears_removed_clamp_witness :
    checkMill3Program mill3MultiStageConfig safeMill3MultiStageSwapWitness = .accept 10 := by
  decide

/-- **Multi-Stage Crash Witness 1**: Stage 0 rapid descends into active `stage1a_clamp` — REJECTED! -/
def crashMill3Stage0Clamp : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [0], z := some 35000 },
  { lineNo := 3, gCodes := [0], x := some (-85000), y := some 0 },
  { lineNo := 4, gCodes := [0], z := some 10000 },
  { lineNo := 5, mCodes := [30] }
]

theorem mill3_rejects_stage0_rapid_into_stage0_clamp :
    ∃ v, checkMill3Program mill3MultiStageConfig crashMill3Stage0Clamp = .reject v ∧
         v.kind = .rapidIntoKeepOut "stage1a_clamp" ∧ v.lineNo = 4 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Multi-Stage Crash Witness 2**: After `M00` swap, Stage 1 rapid descends into newly installed
    `stage1b_clamp` at `(0mm, -60mm, 10mm)` — REJECTED! -/
def crashMill3Stage1Clamp : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [0], z := some 35000 },
  { lineNo := 3, mCodes := [0], isStageSwap := true },
  { lineNo := 4, gCodes := [0], x := some 0, y := some (-60000) },
  { lineNo := 5, gCodes := [0], z := some 10000 },
  { lineNo := 6, mCodes := [30] }
]

theorem mill3_rejects_stage1_rapid_into_stage1_clamp :
    ∃ v, checkMill3Program mill3MultiStageConfig crashMill3Stage1Clamp = .reject v ∧
         v.kind = .rapidIntoKeepOut "stage1b_clamp" ∧ v.lineNo = 5 := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- **Multi-Stage Non-Swap M00 Witness**: A non-swap `M00` (`isStageSwap := false`, e.g. datum
    confirmation pause) does NOT release Stage 0 clamps — rapid into `stage1a_clamp` is REJECTED! -/
def crashMill3NonSwapM00Stage0Clamp : List Block := [
  { lineNo := 1, gCodes := [21, 17, 40, 49, 80, 90, 94] },
  { lineNo := 2, gCodes := [0], z := some 35000 },
  { lineNo := 3, mCodes := [0], isStageSwap := false },
  { lineNo := 4, gCodes := [0], x := some (-85000), y := some 0 },
  { lineNo := 5, gCodes := [0], z := some 10000 },
  { lineNo := 6, mCodes := [30] }
]

theorem mill3_non_swap_m00_preserves_stage0_clamps :
    ∃ v, checkMill3Program mill3MultiStageConfig crashMill3NonSwapM00Stage0Clamp = .reject v ∧
         v.kind = .rapidIntoKeepOut "stage1a_clamp" ∧ v.lineNo = 5 := by
  refine ⟨_, rfl, rfl, rfl⟩

end ClearNCProofs.SafetyGate
