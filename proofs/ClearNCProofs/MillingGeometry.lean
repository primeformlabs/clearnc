/-
  ClearNC Formal Verification — Phase 3:
  2.5D Milling Pocket / Island Non-Gouging, Stepover Coverage,
  Helical Ramp Entry Safety, and Tool-Magazine / Station Pocket Uniqueness

  Pure Lean 4 (no Mathlib, zero `sorry`, zero custom `axiom`, zero `partial`,
  exact rational & integer arithmetic).

  Models and machine-checked proofs covering:
  1. 2.5D Pocket Wall & Island Non-Gouging (`src/gouge_verify.rs`, `src/geom2d.rs`,
     `src/compiler_mill3.rs`):
     - General inward unit-normal half-planes & convex polygonal pockets.
     - Axis-aligned rectangular pockets & floor depth allowance (`z_bottom + leave_floor`).
     - Circular boss islands (exact squared Euclidean triangle inequality, zero sqrts)
       and convex/rectangular separating-half-plane islands.
  2. Stepover Coverage (`src/compiler_mill3.rs::build_island_clipped_raster` & concentric rings):
     - Adjacent parallel/raster passes separated by `0 < s <= 2 * R` leave zero uncut slivers.
     - Uniform multi-pass raster grid covering `[y0, y1]` proved by induction on pass count.
     - Concentric circular offset ring radial coverage & corner-safe `s <= R` diagonal cusp bound.
  3. Helical Ramp Entry Safety (`src/compiler_mill3.rs::emit_helix_entry` & `helix_spot`):
     - Exact unit-circle `(c, s)` (`c^2 + s^2 = 1`) helical trajectory inside rectangular,
       circular, and general convex polygonal pockets never gouges walls or finishing allowance.
     - Entry starts strictly in air (`z_top + plunge_margin > z_top`) and descends monotonically
       with per-revolution Z step bounded by `max_pitch_per_turn`.
  4. Tool-Magazine / Station Pocket Uniqueness (`src/motion.rs::resolve_tool_slot_map`,
     `src/validator.rs` `CNC-T13` from `v0.18.7`/`v0.18.8`):
     - Total, computable 2-pass slot allocator with pigeonhole-verified free-slot finder.
     - Injectivity (zero magazine collision), explicit station preservation, completeness & bounds
       in `1..=maxPockets`, plus counterexample witnessing the single-pass `tooling_map` collision
       edge case in `src/motion.rs:311-322`.
-/

namespace ClearNCProofs.MillingGeometry

-- ============================================================================
-- ALGEBRAIC HELPERS OVER EXACT RATIONALS (`Rat`, ZERO MATHLIB)
-- ============================================================================

section RatAlgebra

theorem rat_mul_nonneg {a b : Rat} (ha : 0 ≤ a) (hb : 0 ≤ b) : 0 ≤ a * b := by
  have hlt := Rat.mul_nonneg ha hb
  exact hlt

theorem rat_mul_pos {a b : Rat} (ha : 0 < a) (hb : 0 < b) : 0 < a * b := by
  exact Rat.mul_pos ha hb

theorem rat_sq_nonneg (x : Rat) : 0 ≤ x * x := by
  by_cases h : 0 ≤ x
  · exact Rat.mul_nonneg h h
  · have hneg : 0 ≤ -x := by grind
    have hprod := Rat.mul_nonneg hneg hneg
    have heq : (-x) * (-x) = x * x := by grind
    rw [heq] at hprod
    exact hprod

theorem rat_sq_le_of_abs_le {a b : Rat} (h1 : -b ≤ a) (h2 : a ≤ b) :
    a * a ≤ b * b := by
  have hsub1 : 0 ≤ b - a := by grind
  have hsub2 : 0 ≤ b + a := by grind
  have hprod := Rat.mul_nonneg hsub1 hsub2
  have hid : (b - a) * (b + a) = b * b - a * a := by grind
  rw [hid] at hprod
  grind

theorem rat_abs_le_of_sq_le {a b : Rat} (hb : 0 ≤ b) (h : a * a ≤ b * b) :
    -b ≤ a ∧ a ≤ b := by
  constructor
  · by_cases hlt : a < -b
    · have hp1 : 0 < -b - a := by grind
      have hp2 : 0 < b - a := by grind
      have hpos := Rat.mul_pos hp1 hp2
      have hid : (-b - a) * (b - a) = a * a - b * b := by grind
      rw [hid] at hpos
      grind
    · grind
  · by_cases hlt : b < a
    · have hp1 : 0 < a - b := by grind
      have hp2 : 0 < a + b := by grind
      have hpos := Rat.mul_pos hp1 hp2
      have hid : (a - b) * (a + b) = a * a - b * b := by grind
      rw [hid] at hpos
      grind
    · grind

theorem rat_lt_of_sq_lt_nonneg {a b : Rat} (hb : 0 ≤ b) (h : a * a < b * b) :
    a < b := by
  by_cases hge : b ≤ a
  · have h1 : 0 ≤ a - b := by grind
    have h2 : 0 ≤ a + b := by grind
    have hnn := Rat.mul_nonneg h1 h2
    have hid : (a - b) * (a + b) = a * a - b * b := by grind
    rw [hid] at hnn
    grind
  · grind

/-- Exact 2D Cauchy-Schwarz inequality over `Rat`:
    `(u · v)^2 <= (u · u) * (v · v)`. -/
theorem cauchy_schwarz_2d (ux uy vx vy : Rat) :
    (ux * vx + uy * vy) * (ux * vx + uy * vy) ≤
      (ux * ux + uy * uy) * (vx * vx + vy * vy) := by
  have hlag :
      (ux * ux + uy * uy) * (vx * vx + vy * vy) -
        (ux * vx + uy * vy) * (ux * vx + uy * vy) =
      (ux * vy - uy * vx) * (ux * vy - uy * vx) := by
    grind
  have hnn := rat_sq_nonneg (ux * vy - uy * vx)
  grind

/-- Exact 2D dot-product upper bound: if `u·u <= d1^2` and `v·v <= d2^2` with `d1, d2 >= 0`,
    then `u · v <= d1 * d2`. -/
theorem dot_le_mul_of_sq_le {ux uy vx vy d1 d2 : Rat}
    (hd1 : 0 ≤ d1) (hd2 : 0 ≤ d2)
    (hu : ux * ux + uy * uy ≤ d1 * d1)
    (hv : vx * vx + vy * vy ≤ d2 * d2) :
    ux * vx + uy * vy ≤ d1 * d2 := by
  have hcs := cauchy_schwarz_2d ux uy vx vy
  have h1 : 0 ≤ ux * ux + uy * uy := by
    have := rat_sq_nonneg ux; have := rat_sq_nonneg uy; grind
  have h2 : 0 ≤ vx * vx + vy * vy := by
    have := rat_sq_nonneg vx; have := rat_sq_nonneg vy; grind
  have hstep1 : (ux * ux + uy * uy) * (vx * vx + vy * vy) ≤ (d1 * d1) * (vx * vx + vy * vy) := by
    have hdiff : (d1 * d1 - (ux * ux + uy * uy)) * (vx * vx + vy * vy) ≥ 0 :=
      Rat.mul_nonneg (by grind) h2
    grind
  have hstep2 : (d1 * d1) * (vx * vx + vy * vy) ≤ (d1 * d1) * (d2 * d2) := by
    have hdiff : (d1 * d1) * (d2 * d2 - (vx * vx + vy * vy)) ≥ 0 :=
      Rat.mul_nonneg (Rat.mul_nonneg hd1 hd1) (by grind)
    grind
  have hsq : (ux * vx + uy * vy) * (ux * vx + uy * vy) ≤ (d1 * d2) * (d1 * d2) := by
    have heq : (d1 * d1) * (d2 * d2) = (d1 * d2) * (d1 * d2) := by grind
    grind
  exact (rat_abs_le_of_sq_le (Rat.mul_nonneg hd1 hd2) hsq).2

/-- **Squared 2D Triangle Inequality (Upper Bound)**:
    If `|u|^2 <= d1^2` and `|v|^2 <= d2^2` (`d1, d2 >= 0`), then `|u + v|^2 <= (d1 + d2)^2`. -/
theorem triangle_sq_upper {ux uy vx vy d1 d2 : Rat}
    (hd1 : 0 ≤ d1) (hd2 : 0 ≤ d2)
    (hu : ux * ux + uy * uy ≤ d1 * d1)
    (hv : vx * vx + vy * vy ≤ d2 * d2) :
    (ux + vx) * (ux + vx) + (uy + vy) * (uy + vy) ≤ (d1 + d2) * (d1 + d2) := by
  have hdot := dot_le_mul_of_sq_le hd1 hd2 hu hv
  have hexp :
      (ux + vx) * (ux + vx) + (uy + vy) * (uy + vy) =
        (ux * ux + uy * uy) + 2 * (ux * vx + uy * vy) + (vx * vx + vy * vy) := by
    grind
  have hrhs : (d1 + d2) * (d1 + d2) = d1 * d1 + 2 * (d1 * d2) + d2 * d2 := by grind
  grind

/-- **Squared 2D Reverse Triangle Inequality (Lower Bound)**:
    If `|u + v|^2 >= (d1 + d2)^2` and `|u|^2 <= d1^2` (`d1, d2 >= 0`), then `|v|^2 >= d2^2`. -/
theorem triangle_sq_lower {ux uy vx vy d1 d2 : Rat}
    (hd1 : 0 ≤ d1) (hd2 : 0 ≤ d2)
    (hu : ux * ux + uy * uy ≤ d1 * d1)
    (hsum : (d1 + d2) * (d1 + d2) ≤ (ux + vx) * (ux + vx) + (uy + vy) * (uy + vy)) :
    d2 * d2 ≤ vx * vx + vy * vy := by
  by_cases hlt : vx * vx + vy * vy < d2 * d2
  · have hdot : ux * vx + uy * vy ≤ d1 * d2 :=
      dot_le_mul_of_sq_le hd1 hd2 hu (by grind)
    have hexp :
        (ux + vx) * (ux + vx) + (uy + vy) * (uy + vy) =
          (ux * ux + uy * uy) + 2 * (ux * vx + uy * vy) + (vx * vx + vy * vy) := by
      grind
    have hrhs : (d1 + d2) * (d1 + d2) = d1 * d1 + 2 * (d1 * d2) + d2 * d2 := by grind
    grind
  · grind

end RatAlgebra

-- ============================================================================
-- SECTION 1: 2.5D POCKET WALL & ISLAND NON-GOUGING
-- ============================================================================

section PocketAndIslandNonGouging

/-- Exact 2D point over `Rat` (supports exact microns, millimeter fractions, and unit normals). -/
structure Pt2 where
  x : Rat
  y : Rat
  deriving DecidableEq, Repr

/-- Squared Euclidean distance between two 2D points (exact, no square roots). -/
def distSq (p q : Pt2) : Rat :=
  (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y)

/-- Closed circular cutter disk of radius `R` centered at `center`. -/
def inDisk (center : Pt2) (R : Rat) (p : Pt2) : Prop :=
  distSq center p ≤ R * R

theorem distSq_comm (p q : Pt2) : distSq p q = distSq q p := by
  simp only [distSq]; grind

theorem distSq_self (p : Pt2) : distSq p p = 0 := by
  simp only [distSq]; grind

theorem distSq_nonneg (p q : Pt2) : 0 ≤ distSq p q := by
  simp only [distSq]
  have h1 := rat_sq_nonneg (p.x - q.x)
  have h2 := rat_sq_nonneg (p.y - q.y)
  grind

theorem center_inDisk (c : Pt2) {R : Rat} : inDisk c R c := by
  unfold inDisk
  rw [distSq_self]
  exact rat_sq_nonneg R

/-- Oriented 2D half-plane `nx * x + ny * y >= offset` with inward normal `(nx, ny)`. -/
structure HalfPlane where
  nx     : Rat
  ny     : Rat
  offset : Rat
  deriving DecidableEq, Repr

namespace HalfPlane

def IsUnitNormal (hp : HalfPlane) : Prop :=
  hp.nx * hp.nx + hp.ny * hp.ny = 1

/-- Signed inward distance from boundary line `nx * x + ny * y = offset` (positive inside). -/
def signedDist (hp : HalfPlane) (p : Pt2) : Rat :=
  hp.nx * p.x + hp.ny * p.y - hp.offset

end HalfPlane

/-- **Master Half-Plane Wall Non-Gouging Theorem**:
    For ANY wall half-plane with unit inward normal (`nx^2 + ny^2 = 1`), cutter radius `R >= 0`,
    and wall allowance `aw`: if the tool center satisfies `signedDist hp center >= R + aw`,
    then EVERY point `p` inside the cutter disk (`distSq center p <= R^2`) stays strictly
    inside the wall with at least `aw` clearance (`signedDist hp p >= aw`)! -/
theorem halfPlane_wall_non_gouging (hp : HalfPlane) (hunit : hp.IsUnitNormal)
    (center p : Pt2) (R aw : Rat) (hR : 0 ≤ R)
    (hcenter : R + aw ≤ hp.signedDist center)
    (hdisk : inDisk center R p) :
    aw ≤ hp.signedDist p := by
  unfold inDisk distSq at hdisk
  unfold HalfPlane.signedDist at hcenter ⊢
  unfold HalfPlane.IsUnitNormal at hunit
  have hdot : (center.x - p.x) * hp.nx + (center.y - p.y) * hp.ny ≤ R * 1 :=
    dot_le_mul_of_sq_le hR (by grind) hdisk (by grind)
  have hdiff :
      (hp.nx * center.x + hp.ny * center.y - hp.offset) -
        (hp.nx * p.x + hp.ny * p.y - hp.offset) =
      (center.x - p.x) * hp.nx + (center.y - p.y) * hp.ny := by
    grind
  grind

/-- A convex polygonal pocket defined as the intersection of inward unit-normal half-planes. -/
structure ConvexPocket where
  walls : List HalfPlane
  deriving DecidableEq, Repr

def ConvexPocket.Valid (P : ConvexPocket) : Prop :=
  ∀ hp ∈ P.walls, hp.IsUnitNormal

/-- A point lies inside `P` with at least `margin` clearance to every wall. -/
def ConvexPocket.insideWithMargin (P : ConvexPocket) (margin : Rat) (p : Pt2) : Prop :=
  ∀ hp ∈ P.walls, margin ≤ hp.signedDist p

/-- **Convex Polygonal Pocket Wall Non-Gouging Theorem**:
    Whenever the tool center satisfies the inset constraint (`>= R + aw` to every wall),
    EVERY point inside the cutter disk lies inside the pocket with at least `aw` wall clearance
    (exact formalization of `src/gouge_verify.rs:1186-1202`). -/
theorem convexPocket_wall_non_gouging (P : ConvexPocket) (hvalid : P.Valid)
    (center p : Pt2) (R aw : Rat) (hR : 0 ≤ R)
    (hcenter : P.insideWithMargin (R + aw) center)
    (hdisk : inDisk center R p) :
    P.insideWithMargin aw p := by
  intro hp hmem
  exact halfPlane_wall_non_gouging hp (hvalid hp hmem) center p R aw hR (hcenter hp hmem) hdisk

/-- Axis-aligned rectangular pocket `[xMin, xMax] × [yMin, yMax]`. -/
structure RectPocket where
  xMin : Rat
  xMax : Rat
  yMin : Rat
  yMax : Rat
  deriving DecidableEq, Repr

def RectPocket.toConvex (rect : RectPocket) : ConvexPocket :=
  { walls :=
      [ ⟨1,  0,  rect.xMin⟩,
        ⟨-1, 0, -rect.xMax⟩,
        ⟨0,  1,  rect.yMin⟩,
        ⟨0, -1, -rect.yMax⟩ ] }

theorem RectPocket.toConvex_valid (rect : RectPocket) : rect.toConvex.Valid := by
  intro hp hmem
  simp only [toConvex, List.mem_cons, List.not_mem_nil, or_false] at hmem
  rcases hmem with rfl | rfl | rfl | rfl <;> (unfold HalfPlane.IsUnitNormal; grind)

def RectPocket.insideWithMargin (rect : RectPocket) (margin : Rat) (p : Pt2) : Prop :=
  rect.xMin + margin ≤ p.x ∧ p.x ≤ rect.xMax - margin ∧
  rect.yMin + margin ≤ p.y ∧ p.y ≤ rect.yMax - margin

/-- **Rectangular Pocket Wall Non-Gouging Theorem**:
    If `center` lies inside the inset rectangle (`R + aw` from each of the 4 walls),
    EVERY point in the cutter disk stays inside the pocket with at least `aw` wall clearance. -/
theorem rectPocket_wall_non_gouging (rect : RectPocket)
    (center p : Pt2) (R aw : Rat) (hR : 0 ≤ R)
    (hcenter : rect.insideWithMargin (R + aw) center)
    (hdisk : inDisk center R p) :
    rect.insideWithMargin aw p := by
  have hconv : rect.toConvex.insideWithMargin (R + aw) center := by
    intro hp hmem
    simp only [RectPocket.toConvex, List.mem_cons, List.not_mem_nil, or_false] at hmem
    rcases hmem with rfl | rfl | rfl | rfl <;>
      (simp only [HalfPlane.signedDist]; grind [RectPocket.insideWithMargin])
  have hres := convexPocket_wall_non_gouging rect.toConvex (rect.toConvex_valid) center p R aw hR hconv hdisk
  have h1 := hres ⟨1, 0, rect.xMin⟩ (by simp [RectPocket.toConvex])
  have h2 := hres ⟨-1, 0, -rect.xMax⟩ (by simp [RectPocket.toConvex])
  have h3 := hres ⟨0, 1, rect.yMin⟩ (by simp [RectPocket.toConvex])
  have h4 := hres ⟨0, -1, -rect.yMax⟩ (by simp [RectPocket.toConvex])
  simp only [HalfPlane.signedDist] at h1 h2 h3 h4
  unfold RectPocket.insideWithMargin
  grind

/-- Circular island boss keep-out region `(center, radius)`. -/
structure CircularIsland where
  center : Pt2
  radius : Rat
  deriving DecidableEq, Repr

/-- **Circular Island Non-Gouging Theorem**:
    Whenever the tool center stays outside the outset island clearance
    (`distSq center island.center >= (R + island.radius + aw)^2`),
    NO point inside the cutter disk (`inDisk center R p`) can enter the island or violate
    finishing wall allowance `aw`: every cutter point satisfies
    `distSq island.center p >= (island.radius + aw)^2`
    (exact formalization of `src/gouge_verify.rs:1207-1215`!). -/
theorem circularIsland_non_gouging (isl : CircularIsland)
    (center p : Pt2) (R aw : Rat)
    (hR : 0 ≤ R) (hkeep : 0 ≤ isl.radius + aw)
    (hclear : (R + (isl.radius + aw)) * (R + (isl.radius + aw)) ≤ distSq center isl.center)
    (hdisk : inDisk center R p) :
    (isl.radius + aw) * (isl.radius + aw) ≤ distSq isl.center p := by
  unfold inDisk distSq at hdisk
  unfold distSq at hclear ⊢
  have hu : (p.x - center.x) * (p.x - center.x) + (p.y - center.y) * (p.y - center.y) ≤ R * R := by
    grind
  have hsum :
      (R + (isl.radius + aw)) * (R + (isl.radius + aw)) ≤
        ((p.x - center.x) + (isl.center.x - p.x)) * ((p.x - center.x) + (isl.center.x - p.x)) +
        ((p.y - center.y) + (isl.center.y - p.y)) * ((p.y - center.y) + (isl.center.y - p.y)) := by
    have hx : (p.x - center.x) + (isl.center.x - p.x) = isl.center.x - center.x := by grind
    have hy : (p.y - center.y) + (isl.center.y - p.y) = isl.center.y - center.y := by grind
    rw [hx, hy]
    grind
  exact triangle_sq_lower hR hkeep hu hsum

/-- **Convex / Polygonal Island Separating-Half-Plane Non-Gouging Theorem**:
    If `sep` is an outward unit-normal half-plane separating an island (`∀ q ∈ island, sep.signedDist q <= 0`)
    and the tool center satisfies `sep.signedDist center >= R + aw`, then EVERY point `p` in the
    cutter disk satisfies `sep.signedDist p >= aw` (strictly disjoint from the island with clearance `>= aw`). -/
theorem convexIsland_separating_non_gouging (sep : HalfPlane) (hunit : sep.IsUnitNormal)
    (islandPred : Pt2 → Prop)
    (hsep : ∀ q, islandPred q → sep.signedDist q ≤ 0)
    (center p : Pt2) (R aw : Rat) (hR : 0 ≤ R)
    (hcenter : R + aw ≤ sep.signedDist center)
    (hdisk : inDisk center R p) :
    aw ≤ sep.signedDist p ∧ (0 < aw → ¬ islandPred p) := by
  have hp := halfPlane_wall_non_gouging sep hunit center p R aw hR hcenter hdisk
  refine ⟨hp, ?_⟩
  intro haw hisl
  have hle := hsep p hisl
  grind

/-- **Pocket Floor Depth Non-Gouging Theorem** (`src/gouge_verify.rs:1161-1163`):
    If a flat cutter tip Z satisfies `zCut >= zBottom + leaveFloor` with `leaveFloor >= 0`,
    it never overcuts the declared pocket floor nor encroaches into the finishing floor allowance. -/
theorem pocket_floor_non_gouging (zCut zBottom leaveFloor : Rat)
    (hallow : 0 ≤ leaveFloor) (hcut : zBottom + leaveFloor ≤ zCut) :
    zBottom ≤ zCut ∧ zBottom + leaveFloor ≤ zCut := by
  grind

end PocketAndIslandNonGouging

-- ============================================================================
-- SECTION 2: STEPOVER COVERAGE (ZERO UNCUT SLIVERS)
-- ============================================================================

section StepoverCoverage

/-- **Parallel / Raster Adjacent-Pass Coverage Theorem**:
    For any two parallel raster passes at centerlines `y1 <= y2` with stepover
    `0 <= y2 - y1 <= 2 * R` (`R >= 0`), EVERY point `(x, y)` in the strip `y1 <= y <= y2`
    is covered by at least one of the two cutter disks (zero uncut sliver between passes!). -/
theorem raster_stepover_coverage (x y y1 y2 R : Rat)
    (hR : 0 ≤ R) (hy1 : y1 ≤ y) (hy2 : y ≤ y2) (hstep : y2 - y1 ≤ 2 * R) :
    inDisk ⟨x, y1⟩ R ⟨x, y⟩ ∨ inDisk ⟨x, y2⟩ R ⟨x, y⟩ := by
  unfold inDisk distSq
  by_cases hmid : y - y1 ≤ R
  · left
    have hsq := rat_sq_le_of_abs_le (a := y1 - y) (b := R) (by grind) (by grind)
    grind
  · right
    have hsq := rat_sq_le_of_abs_le (a := y2 - y) (b := R) (by grind) (by grind)
    grind

/-- **Uniform Multi-Pass Raster Grid Coverage Theorem**
    (models `src/compiler_mill3.rs::build_island_clipped_raster` lines 5418-5422):
    For `n >= 1` uniform intervals of stepover `s` spanning `[y0, y0 + n * s]` with `0 <= s <= 2 * R`,
    EVERY coordinate `y` in `[y0, y0 + n * s]` is covered by some pass `k <= n`! -/
theorem uniform_raster_grid_covers_band (n : Nat) (x y0 s R : Rat)
    (hR : 0 ≤ R) (hstep : s ≤ 2 * R) :
    ∀ y : Rat, y0 ≤ y → y ≤ y0 + (n : Rat) * s →
      ∃ k : Nat, k ≤ n ∧ inDisk ⟨x, y0 + (k : Rat) * s⟩ R ⟨x, y⟩ := by
  induction n with
  | zero =>
    intro y hy0 hy1
    have heq : y = y0 := by grind
    refine ⟨0, Nat.le_refl 0, ?_⟩
    rw [heq]
    have h0 : y0 + ((0 : Nat) : Rat) * s = y0 := by grind
    rw [h0]
    exact center_inDisk ⟨x, y0⟩
  | succ m ih =>
    intro y hy0 hy1
    have hsplit : y0 + ((m + 1 : Nat) : Rat) * s = y0 + (m : Rat) * s + s := by
      have hcast : ((m + 1 : Nat) : Rat) = (m : Rat) + 1 := by
        exact Rat.natCast_add m 1
      rw [hcast]
      grind
    by_cases hle : y ≤ y0 + (m : Rat) * s
    · obtain ⟨k, hk, hcov⟩ := ih y hy0 hle
      exact ⟨k, Nat.le_succ_of_le hk, hcov⟩
    · have hlow : y0 + (m : Rat) * s ≤ y := by grind
      have hhi : y ≤ y0 + (m : Rat) * s + s := by rw [← hsplit]; exact hy1
      have hcov := raster_stepover_coverage x y (y0 + (m : Rat) * s) (y0 + (m : Rat) * s + s) R hR hlow hhi (by grind)
      rcases hcov with h1 | h2
      · exact ⟨m, Nat.le_succ m, h1⟩
      · refine ⟨m + 1, Nat.le_refl (m + 1), ?_⟩
        rw [hsplit]
        exact h2

/-- **Concentric Offset Ring Radial Coverage Theorem**:
    For two concentric circular passes centered at `center` with radii `r1 <= r2` and
    stepover `r2 - r1 <= 2 * R`, EVERY point `p` along any unit ray `(c, s)` (`c^2 + s^2 = 1`)
    at radial distance `r1 <= rho <= r2` is covered by the cutter disk on either ring `r1` or ring `r2`! -/
theorem concentric_ring_stepover_coverage (center : Pt2) (c s r1 r2 rho R : Rat)
    (hunit : c * c + s * s = 1) (hR : 0 ≤ R)
    (hr1 : r1 ≤ rho) (hr2 : rho ≤ r2) (hstep : r2 - r1 ≤ 2 * R) :
    let p : Pt2 := ⟨center.x + rho * c, center.y + rho * s⟩
    let p1 : Pt2 := ⟨center.x + r1 * c, center.y + r1 * s⟩
    let p2 : Pt2 := ⟨center.x + r2 * c, center.y + r2 * s⟩
    inDisk p1 R p ∨ inDisk p2 R p := by
  intro p p1 p2
  unfold inDisk distSq
  have hd1 :
      (p1.x - p.x) * (p1.x - p.x) + (p1.y - p.y) * (p1.y - p.y) =
        (r1 - rho) * (r1 - rho) * (c * c + s * s) := by
    simp only [p, p1]; grind
  have hd2 :
      (p2.x - p.x) * (p2.x - p.x) + (p2.y - p.y) * (p2.y - p.y) =
        (r2 - rho) * (r2 - rho) * (c * c + s * s) := by
    simp only [p, p2]; grind
  rw [hd1, hd2, hunit]
  by_cases hmid : rho - r1 ≤ R
  · left
    have hsq := rat_sq_le_of_abs_le (a := r1 - rho) (b := R) (by grind) (by grind)
    grind
  · right
    have hsq := rat_sq_le_of_abs_le (a := r2 - rho) (b := R) (by grind) (by grind)
    grind

/-- **Corner-Safe Stepover (`s <= R`) Eliminates 90° Miter Corner Cusps**:
    At a 90° corner between concentric square rings separated by stepover `s`, the diagonal
    corner-to-corner distance squared is `2 * s^2`. Whenever `0 <= s <= R`, the midpoint
    distance squared `s^2 / 2 <= R^2 / 2 < R^2` (even the full diagonal `2 * s^2 <= 2 * R^2 <= 4 * R^2`),
    guaranteeing zero uncut corner cusp! -/
theorem corner_safe_stepover_no_cusp (s R : Rat) (hs : 0 ≤ s) (hR : 0 ≤ R) (hle : s ≤ R) :
    let cornerMidPt : Pt2 := ⟨s / 2, s / 2⟩
    inDisk ⟨0, 0⟩ R cornerMidPt ∧ inDisk ⟨s, s⟩ R cornerMidPt := by
  have hsq : s * s ≤ R * R := rat_sq_le_of_abs_le (by grind) hle
  have hR2 : 0 ≤ R * R := Rat.mul_nonneg hR hR
  unfold inDisk distSq
  constructor
  · have h2 : 2 * ((0 - s / 2) * (0 - s / 2) + (0 - s / 2) * (0 - s / 2)) = s * s := by grind
    grind
  · have h2 : 2 * ((s - s / 2) * (s - s / 2) + (s - s / 2) * (s - s / 2)) = s * s := by grind
    grind

end StepoverCoverage

-- ============================================================================
-- SECTION 3: HELICAL RAMP ENTRY SAFETY
-- ============================================================================

section HelicalRampEntry

/-- Helical ramp entry specification matching `src/compiler_mill3.rs::emit_helix_entry`. -/
structure HelixEntrySpec where
  center          : Pt2
  helixRadius     : Rat
  toolRadius      : Rat
  wallAllowance   : Rat
  zTop            : Rat
  plungeMargin    : Rat
  zTarget         : Rat
  turns           : Nat
  maxPitchPerTurn : Rat
  deriving DecidableEq, Repr

/-- Tool center on the helical path at unit-circle angle `(c, s)` (`c^2 + s^2 = 1`). -/
def HelixEntrySpec.toolCenterAt (h : HelixEntrySpec) (c s : Rat) : Pt2 :=
  ⟨h.center.x + h.helixRadius * c, h.center.y + h.helixRadius * s⟩

/-- Ramp start height strictly above `zTop` by `plungeMargin`
    (models `z_ramp_start = z_cur + 0.5mm` in `src/compiler_mill3.rs:7392`). -/
def HelixEntrySpec.zRampStart (h : HelixEntrySpec) : Rat :=
  h.zTop + h.plungeMargin

/-- Total helical descent distance `zRampStart - zTarget`. -/
def HelixEntrySpec.totalDz (h : HelixEntrySpec) : Rat :=
  h.zRampStart - h.zTarget

/-- Per-revolution axial step `totalDz / turns`. -/
def HelixEntrySpec.stepZ (h : HelixEntrySpec) : Rat :=
  h.totalDz / (h.turns : Rat)

/-- Axial Z coordinate after revolution `t` (`0 <= t <= turns`). -/
def HelixEntrySpec.zAtTurn (h : HelixEntrySpec) (t : Nat) : Rat :=
  h.zRampStart - (t : Rat) * h.stepZ

theorem HelixEntrySpec.toolCenterAt_distSq (h : HelixEntrySpec) (c s : Rat)
    (hunit : c * c + s * s = 1) :
    distSq h.center (h.toolCenterAt c s) = h.helixRadius * h.helixRadius := by
  unfold distSq toolCenterAt
  have heq :
      (h.center.x - (h.center.x + h.helixRadius * c)) *
        (h.center.x - (h.center.x + h.helixRadius * c)) +
      (h.center.y - (h.center.y + h.helixRadius * s)) *
        (h.center.y - (h.center.y + h.helixRadius * s)) =
      h.helixRadius * h.helixRadius * (c * c + s * s) := by
    grind
  rw [heq, hunit]
  grind

/-- **General Convex Pocket Helical Ramp Entry Non-Gouging Theorem**:
    If the helix center has clearance `>= r_h + R + a_w` to every inward unit-normal pocket wall,
    then at EVERY angle `(c, s)` on the helix circle (`c^2 + s^2 = 1`), EVERY point `p` inside
    the cutter disk stays strictly inside the pocket with at least `a_w` wall clearance! -/
theorem helix_entry_convex_pocket_non_gouging (P : ConvexPocket) (hvalid : P.Valid)
    (h : HelixEntrySpec) (hr : 0 ≤ h.helixRadius) (hR : 0 ≤ h.toolRadius)
    (hfit : P.insideWithMargin (h.helixRadius + h.toolRadius + h.wallAllowance) h.center)
    (c s : Rat) (hunit : c * c + s * s = 1)
    (p : Pt2) (hdisk : inDisk (h.toolCenterAt c s) h.toolRadius p) :
    P.insideWithMargin h.wallAllowance p := by
  -- First show `h.toolCenterAt c s` is inside `P` with margin `R + aw`
  have htc_in : P.insideWithMargin (h.toolRadius + h.wallAllowance) (h.toolCenterAt c s) := by
    apply convexPocket_wall_non_gouging P hvalid h.center (h.toolCenterAt c s)
      h.helixRadius (h.toolRadius + h.wallAllowance) hr
    · intro hp hmem
      have h0 := hfit hp hmem
      grind
    · unfold inDisk
      rw [h.toolCenterAt_distSq c s hunit]
      grind
  -- Then apply wall non-gouging to the cutter disk around `h.toolCenterAt c s`
  exact convexPocket_wall_non_gouging P hvalid (h.toolCenterAt c s) p
    h.toolRadius h.wallAllowance hR htc_in hdisk

/-- **Rectangular Pocket Helical Ramp Entry Non-Gouging Theorem**:
    If `r_h + R + a_w <= halfX` and `r_h + R + a_w <= halfY` for a rectangular pocket centered
    at `h.center`, then at EVERY angle `(c, s)` on the unit circle (`c^2 + s^2 = 1`), the entire
    cutter disk stays strictly inside the pocket with at least `a_w` clearance to all 4 walls! -/
theorem helix_entry_rect_pocket_non_gouging (h : HelixEntrySpec)
    (halfX halfY : Rat) (hr : 0 ≤ h.helixRadius) (hR : 0 ≤ h.toolRadius)
    (hfitX : h.helixRadius + h.toolRadius + h.wallAllowance ≤ halfX)
    (hfitY : h.helixRadius + h.toolRadius + h.wallAllowance ≤ halfY)
    (c s : Rat) (hunit : c * c + s * s = 1)
    (p : Pt2) (hdisk : inDisk (h.toolCenterAt c s) h.toolRadius p) :
    let rect : RectPocket :=
      ⟨h.center.x - halfX, h.center.x + halfX, h.center.y - halfY, h.center.y + halfY⟩
    rect.insideWithMargin h.wallAllowance p := by
  intro rect
  have htc_in : rect.insideWithMargin (h.toolRadius + h.wallAllowance) (h.toolCenterAt c s) := by
    apply rectPocket_wall_non_gouging rect h.center (h.toolCenterAt c s)
      h.helixRadius (h.toolRadius + h.wallAllowance) hr
    · unfold RectPocket.insideWithMargin
      simp only [rect]
      grind
    · unfold inDisk
      rw [h.toolCenterAt_distSq c s hunit]
      grind
  exact rectPocket_wall_non_gouging rect (h.toolCenterAt c s) p
    h.toolRadius h.wallAllowance hR htc_in hdisk

/-- **Circular Pocket Helical Ramp Entry Non-Gouging Theorem**:
    If `r_h + R + a_w <= pocketRadius` (with `r_h, R >= 0`), then at EVERY point `(c, s)` along
    the helix circle, EVERY point `p` in the cutter disk satisfies
    `distSq h.center p <= (pocketRadius - a_w)^2`! -/
theorem helix_entry_circular_pocket_non_gouging (h : HelixEntrySpec)
    (pocketRadius : Rat) (hr : 0 ≤ h.helixRadius) (hR : 0 ≤ h.toolRadius)
    (hfit : h.helixRadius + h.toolRadius + h.wallAllowance ≤ pocketRadius)
    (c s : Rat) (hunit : c * c + s * s = 1)
    (p : Pt2) (hdisk : inDisk (h.toolCenterAt c s) h.toolRadius p) :
    distSq h.center p ≤ (pocketRadius - h.wallAllowance) * (pocketRadius - h.wallAllowance) := by
  have hu :
      (h.toolCenterAt c s).x - h.center.x = h.helixRadius * c ∧
      (h.toolCenterAt c s).y - h.center.y = h.helixRadius * s := by
    simp only [HelixEntrySpec.toolCenterAt]
    grind
  have hu_sq :
      ((h.toolCenterAt c s).x - h.center.x) * ((h.toolCenterAt c s).x - h.center.x) +
      ((h.toolCenterAt c s).y - h.center.y) * ((h.toolCenterAt c s).y - h.center.y) ≤
      h.helixRadius * h.helixRadius := by
    rw [hu.1, hu.2]
    have heq :
        h.helixRadius * c * (h.helixRadius * c) + h.helixRadius * s * (h.helixRadius * s) =
          h.helixRadius * h.helixRadius * (c * c + s * s) := by
      grind
    rw [heq, hunit]
    grind
  have hv_sq :
      (p.x - (h.toolCenterAt c s).x) * (p.x - (h.toolCenterAt c s).x) +
      (p.y - (h.toolCenterAt c s).y) * (p.y - (h.toolCenterAt c s).y) ≤
      h.toolRadius * h.toolRadius := by
    unfold inDisk distSq at hdisk
    grind
  have htri := triangle_sq_upper hr hR hu_sq hv_sq
  have hsum_eq :
      (((h.toolCenterAt c s).x - h.center.x) + (p.x - (h.toolCenterAt c s).x)) *
        (((h.toolCenterAt c s).x - h.center.x) + (p.x - (h.toolCenterAt c s).x)) +
      (((h.toolCenterAt c s).y - h.center.y) + (p.y - (h.toolCenterAt c s).y)) *
        (((h.toolCenterAt c s).y - h.center.y) + (p.y - (h.toolCenterAt c s).y)) =
      distSq h.center p := by
    unfold distSq
    grind
  rw [hsum_eq] at htri
  have hbound :
      (h.helixRadius + h.toolRadius) * (h.helixRadius + h.toolRadius) ≤
        (pocketRadius - h.wallAllowance) * (pocketRadius - h.wallAllowance) :=
    rat_sq_le_of_abs_le (by grind) (by grind)
  grind

/-- **Helical Entry Starts Strictly in Air**:
    Whenever `plungeMargin > 0`, the helical ramp begins strictly above `zTop`. -/
theorem helix_entry_starts_in_air (h : HelixEntrySpec) (hm : 0 < h.plungeMargin) :
    h.zTop < h.zRampStart := by
  unfold HelixEntrySpec.zRampStart
  grind

/-- **Helical Ramp Pitch & Monotone Descent Safety Theorem**:
    When `turns >= 1`, `totalDz >= 0`, and `totalDz <= turns * maxPitchPerTurn`:
    1. Each revolution's axial step obeys `0 <= stepZ <= maxPitchPerTurn` (never violates ramp angle!).
    2. Turn heights descend monotonically (`t1 <= t2 -> zAtTurn t2 <= zAtTurn t1`).
    3. Entry starts at `zRampStart` (`t = 0`), reaches `zTarget` at `t = turns`, and NEVER overcuts
       below `zTarget` for any `t <= turns`. -/
theorem helix_pitch_monotone_and_bounded (h : HelixEntrySpec)
    (hturns : 0 < h.turns)
    (hdz : 0 ≤ h.totalDz)
    (hpitch : h.totalDz ≤ (h.turns : Rat) * h.maxPitchPerTurn) :
    (0 ≤ h.stepZ ∧ h.stepZ ≤ h.maxPitchPerTurn) ∧
    (h.zAtTurn 0 = h.zRampStart) ∧
    (h.zAtTurn h.turns = h.zTarget) ∧
    (∀ t1 t2 : Nat, t1 ≤ t2 → h.zAtTurn t2 ≤ h.zAtTurn t1) ∧
    (∀ t : Nat, t ≤ h.turns → h.zTarget ≤ h.zAtTurn t) := by
  have ht_pos : (0 : Rat) < (h.turns : Rat) := by
    have : (0 : Nat) < h.turns := hturns
    exact Rat.natCast_lt_natCast.mpr this
  have ht_ne : (h.turns : Rat) ≠ 0 := by grind
  have hstep_mul : (h.turns : Rat) * h.stepZ = h.totalDz := by
    unfold HelixEntrySpec.stepZ
    grind
  have hstep_nonneg : 0 ≤ h.stepZ := by
    by_cases hneg : h.stepZ < 0
    · have hprod : (h.turns : Rat) * (-h.stepZ) > 0 := Rat.mul_pos ht_pos (by grind)
      have hnegprod : (h.turns : Rat) * h.stepZ < 0 := by grind
      grind
    · grind
  have hstep_le : h.stepZ ≤ h.maxPitchPerTurn := by
    by_cases hgt : h.maxPitchPerTurn < h.stepZ
    · have hprod : (h.turns : Rat) * (h.stepZ - h.maxPitchPerTurn) > 0 :=
        Rat.mul_pos ht_pos (by grind)
      grind
    · grind
  refine ⟨⟨hstep_nonneg, hstep_le⟩, ?_, ?_, ?_, ?_⟩
  · unfold HelixEntrySpec.zAtTurn; grind
  · unfold HelixEntrySpec.zAtTurn
    unfold HelixEntrySpec.totalDz at hstep_mul
    grind
  · intro t1 t2 hle
    unfold HelixEntrySpec.zAtTurn
    have hcast : (t1 : Rat) ≤ (t2 : Rat) := Rat.natCast_le_natCast.mpr hle
    have hdiff := Rat.mul_nonneg (show 0 ≤ (t2 : Rat) - (t1 : Rat) by grind) hstep_nonneg
    grind
  · intro t hle
    have hmono : h.zAtTurn h.turns ≤ h.zAtTurn t := by
      unfold HelixEntrySpec.zAtTurn
      have hcast : (t : Rat) ≤ (h.turns : Rat) := Rat.natCast_le_natCast.mpr hle
      have hdiff := Rat.mul_nonneg (show 0 ≤ (h.turns : Rat) - (t : Rat) by grind) hstep_nonneg
      grind
    have hend : h.zAtTurn h.turns = h.zTarget := by
      unfold HelixEntrySpec.zAtTurn
      unfold HelixEntrySpec.totalDz at hstep_mul
      grind
    rw [hend] at hmono
    exact hmono

end HelicalRampEntry

-- ============================================================================
-- SECTION 4: TOOL-MAGAZINE / STATION POCKET UNIQUENESS (`resolve_tool_slot_map`)
-- ============================================================================

section ToolMagazineUniqueness

/-- Total, computable free-slot finder: returns the least `n >= start` not in `claimed`
    within `fuel` steps (proved by pigeonhole principle to succeed for `fuel = claimed.length + 1`). -/
def firstFreeAux (claimed : List Nat) (start : Nat) : Nat → Nat
  | 0 => start
  | fuel + 1 =>
    if start ∈ claimed then firstFreeAux claimed (start + 1) fuel else start

def firstFree (claimed : List Nat) (start : Nat) : Nat :=
  firstFreeAux claimed start (claimed.length + 1)

/-- Helper: filtering out an element that belongs to `l` strictly reduces `l.length`. -/
theorem length_filter_ne_lt {x : Nat} {l : List Nat} (hx : x ∈ l) :
    (l.filter (fun y => decide (y ≠ x))).length < l.length := by
  induction l with
  | nil => cases hx
  | cons a rest ih =>
    simp only [List.filter_cons, List.length_cons]
    by_cases hax : a = x
    · subst hax
      have hdec : decide (a ≠ a) = false := by simp
      rw [hdec]
      simp only [Bool.false_eq_true, ↓reduceIte]
      exact Nat.lt_succ_of_le (List.length_filter_le (fun y => decide (y ≠ a)) rest)
    · have hdec : decide (a ≠ x) = true := by simp [hax]
      rw [hdec]
      simp only [↓reduceIte, List.length_cons]
      rcases List.mem_cons.mp hx with rfl | hrest
      · exact absurd rfl hax
      · exact Nat.succ_lt_succ (ih hrest)

/-- **Finite Pigeonhole Principle for Nat Ranges**:
    If `count` consecutive integers `start, start+1, ..., start+count-1` all belong to `l`,
    then `count <= l.length`. -/
theorem pigeonhole_range_le_length (count : Nat) :
    ∀ (l : List Nat) (start : Nat),
      (∀ k, k < count → start + k ∈ l) → count ≤ l.length := by
  induction count with
  | zero => intro _ _ _; exact Nat.zero_le _
  | succ c ih =>
    intro l start hall
    have h0 : start ∈ l := by simpa using hall 0 (Nat.zero_lt_succ c)
    let l' := l.filter (fun y => decide (y ≠ start))
    have hall' : ∀ k, k < c → (start + 1) + k ∈ l' := by
      intro k hk
      have hmem : start + (k + 1) ∈ l := hall (k + 1) (Nat.succ_lt_succ hk)
      have heq : (start + 1) + k = start + (k + 1) := by omega
      rw [heq]
      exact List.mem_filter.mpr ⟨hmem, by simp⟩
    have hle : c ≤ l'.length := ih l' (start + 1) hall'
    have hlt : l'.length < l.length := length_filter_ne_lt h0
    omega

theorem firstFreeAux_ge (claimed : List Nat) (start fuel : Nat) :
    start ≤ firstFreeAux claimed start fuel := by
  induction fuel generalizing start with
  | zero => exact Nat.le_refl start
  | succ f ih =>
    unfold firstFreeAux
    split
    · have := ih (start + 1); omega
    · exact Nat.le_refl start

/-- If `firstFreeAux claimed start fuel ∈ claimed`, then every `start + k` for `k < fuel` is in `claimed`. -/
theorem firstFreeAux_mem_implies_all_mem (claimed : List Nat) (start fuel : Nat)
    (hmem : firstFreeAux claimed start fuel ∈ claimed) :
    ∀ k, k < fuel → start + k ∈ claimed := by
  induction fuel generalizing start with
  | zero => intro k hk; omega
  | succ f ih =>
    unfold firstFreeAux at hmem
    split at hmem
    · rename_i hs
      intro k hk
      cases k with
      | zero => simpa using hs
      | succ k' =>
        have h1 := ih (start + 1) hmem k' (Nat.lt_of_succ_lt_succ hk)
        have heq : start + (k' + 1) = (start + 1) + k' := by omega
        rw [heq]
        exact h1
    · rename_i hns
      exact absurd hmem hns

/-- **`firstFree` Always Finds an Unclaimed Slot (`>= start`)**: -/
theorem firstFree_not_mem (claimed : List Nat) (start : Nat) :
    firstFree claimed start ∉ claimed := by
  intro hmem
  have hall := firstFreeAux_mem_implies_all_mem claimed start (claimed.length + 1) hmem
  have hle := pigeonhole_range_le_length (claimed.length + 1) claimed start hall
  omega

theorem firstFree_ge (claimed : List Nat) (start : Nat) :
    start ≤ firstFree claimed start :=
  firstFreeAux_ge claimed start (claimed.length + 1)

/-- **`firstFree` Minimality**: Every integer strictly between `start` and `firstFreeAux` is in `claimed`. -/
theorem firstFreeAux_minimal (claimed : List Nat) (start fuel : Nat) :
    ∀ m, start ≤ m → m < firstFreeAux claimed start fuel → m ∈ claimed := by
  induction fuel generalizing start with
  | zero =>
    intro m h1 h2
    simp [firstFreeAux] at h2
    omega
  | succ f ih =>
    intro m h1 h2
    unfold firstFreeAux at h2
    split at h2
    · rename_i hs
      by_cases hm : m = start
      · subst hm; exact hs
      · exact ih (start + 1) m (by omega) h2
    · omega

/-- **Magazine Capacity Bound for `firstFree`**:
    Whenever `claimed.length < maxPockets`, `firstFree claimed 1` is strictly bounded in `1..=maxPockets`! -/
theorem firstFree_le_maxPockets (claimed : List Nat) (maxPockets : Nat)
    (hcap : claimed.length < maxPockets) :
    firstFree claimed 1 ≤ maxPockets := by
  unfold firstFree
  by_cases hgt : maxPockets < firstFreeAux claimed 1 (claimed.length + 1)
  · have hall : ∀ k, k < maxPockets → 1 + k ∈ claimed := by
      intro k hk
      exact firstFreeAux_minimal claimed 1 (claimed.length + 1) (1 + k) (by omega) (by omega)
    have hle := pigeonhole_range_le_length maxPockets claimed 1 hall
    omega
  · omega

-- ----------------------------------------------------------------------------
-- Exact 2-Pass ClearNC Tool-Slot Allocator (modeling `src/motion.rs::resolve_tool_slot_map`)
-- ----------------------------------------------------------------------------

/-- Pass 1: Collect all explicitly claimed station numbers from declared tools. -/
def collectExplicitClaimed (explicit : String → Option Nat) : List String → List Nat
  | [] => []
  | t :: rest =>
    match explicit t with
    | some s => s :: collectExplicitClaimed explicit rest
    | none   => collectExplicitClaimed explicit rest

/-- Pass 2: Assign slots in 1-based declaration order:
    - Explicit assignments (`explicit t = some s`) are preserved verbatim.
    - Unassigned tools try `preferred = idx` if unclaimed, else `firstFree claimed 1`.
    Returns `(assignedPairs, finalClaimed)`. -/
def assignPass2 (explicit : String → Option Nat) :
    List String → Nat → List Nat → List (String × Nat)
  | [], _, _ => []
  | t :: rest, idx, claimed =>
    match explicit t with
    | some s => (t, s) :: assignPass2 explicit rest (idx + 1) claimed
    | none =>
      let chosen := if idx ∉ claimed then idx else firstFree claimed 1
      (t, chosen) :: assignPass2 explicit rest (idx + 1) (chosen :: claimed)

/-- Canonical ClearNC 2-pass tool-magazine resolver matching `src/motion.rs::resolve_tool_slot_map`. -/
def resolveToolSlots (tools : List String) (explicit : String → Option Nat) : List (String × Nat) :=
  let claimed0 := collectExplicitClaimed explicit tools
  assignPass2 explicit tools 1 claimed0

/-- Validated explicit assignment precondition matching `src/validator.rs` `CNC-T13`:
    - Every explicit slot lies in `1..=maxPockets`.
    - Distinct declared tools never claim the same explicit station. -/
def ExplicitSlotsValid (tools : List String) (explicit : String → Option Nat) (maxPockets : Nat) : Prop :=
  (∀ t ∈ tools, ∀ s, explicit t = some s → 1 ≤ s ∧ s ≤ maxPockets) ∧
  (∀ t1 ∈ tools, ∀ t2 ∈ tools, ∀ s, explicit t1 = some s → explicit t2 = some s → t1 = t2)

theorem mem_collectExplicitClaimed {explicit : String → Option Nat} {tools : List String}
    {t : String} {s : Nat} (ht : t ∈ tools) (he : explicit t = some s) :
    s ∈ collectExplicitClaimed explicit tools := by
  induction tools with
  | nil => cases ht
  | cons a rest ih =>
    simp only [collectExplicitClaimed]
    rcases List.mem_cons.mp ht with rfl | hrest
    · rw [he]; exact List.mem_cons_self ..
    · cases explicit a with
      | none => exact ih hrest
      | some _ => exact List.mem_cons_of_mem _ (ih hrest)

theorem length_collectExplicitClaimed_le (explicit : String → Option Nat) (tools : List String) :
    (collectExplicitClaimed explicit tools).length ≤ tools.length := by
  induction tools with
  | nil => exact Nat.le_refl 0
  | cons a rest ih =>
    simp only [collectExplicitClaimed, List.length_cons]
    cases explicit a with
    | none => dsimp only; omega
    | some _ => dsimp only; simp only [List.length_cons]; omega

/-- Count of tools in `tools` with `explicit t = none`. -/
def countUnassigned (explicit : String → Option Nat) : List String → Nat
  | [] => 0
  | t :: rest =>
    match explicit t with
    | some _ => countUnassigned explicit rest
    | none   => 1 + countUnassigned explicit rest

theorem length_claimed_plus_unassigned (explicit : String → Option Nat) (tools : List String) :
    (collectExplicitClaimed explicit tools).length + countUnassigned explicit tools = tools.length := by
  induction tools with
  | nil => rfl
  | cons a rest ih =>
    simp only [collectExplicitClaimed, countUnassigned, List.length_cons]
    cases explicit a with
    | none => dsimp only; omega
    | some _ => dsimp only; simp only [List.length_cons]; omega

/-- Every tool in `tools` appears in `assignPass2` output, and if `explicit t = some s`,
    its assigned entry is `(t, s)`. -/
theorem assignPass2_mem_tools {explicit : String → Option Nat} {tools : List String}
    {idx : Nat} {claimed : List Nat} {t : String} {s : Nat}
    (hmem : (t, s) ∈ assignPass2 explicit tools idx claimed) :
    t ∈ tools := by
  induction tools generalizing idx claimed with
  | nil => simp [assignPass2] at hmem
  | cons a rest ih =>
    unfold assignPass2 at hmem
    cases h : explicit a with
    | some sa =>
      rw [h] at hmem
      rcases List.mem_cons.mp hmem with heq | hrest
      · injection heq with ht _; subst ht; exact List.mem_cons_self ..
      · exact List.mem_cons_of_mem _ (ih hrest)
    | none =>
      rw [h] at hmem
      rcases List.mem_cons.mp hmem with heq | hrest
      · injection heq with ht _; subst ht; exact List.mem_cons_self ..
      · exact List.mem_cons_of_mem _ (ih hrest)

/-- Every tool in `tools` receives at least one entry in `assignPass2`. -/
theorem assignPass2_exists {explicit : String → Option Nat} {tools : List String}
    (idx : Nat) (claimed : List Nat) {t : String} (ht : t ∈ tools) :
    ∃ s, (t, s) ∈ assignPass2 explicit tools idx claimed := by
  induction tools generalizing idx claimed with
  | nil => cases ht
  | cons a rest ih =>
    unfold assignPass2
    rcases List.mem_cons.mp ht with rfl | hrest
    · cases explicit t with
      | some sa => dsimp only; exact ⟨sa, List.mem_cons_self ..⟩
      | none => dsimp only; exact ⟨if idx ∉ claimed then idx else firstFree claimed 1, List.mem_cons_self ..⟩
    · cases explicit a with
      | some sa =>
        dsimp only
        obtain ⟨s, hs⟩ := ih (idx + 1) claimed hrest
        exact ⟨s, List.mem_cons_of_mem _ hs⟩
      | none =>
        dsimp only
        let chosen := if idx ∉ claimed then idx else firstFree claimed 1
        obtain ⟨s, hs⟩ := ih (idx + 1) (chosen :: claimed) hrest
        exact ⟨s, List.mem_cons_of_mem _ hs⟩

/-- **Explicit Preservation Lemma**: Any tool with `explicit t = some s` receives ONLY `s`. -/
theorem assignPass2_preserves_explicit {explicit : String → Option Nat} {tools : List String}
    {idx : Nat} {claimed : List Nat} {t : String} {s s' : Nat}
    (he : explicit t = some s)
    (hmem : (t, s') ∈ assignPass2 explicit tools idx claimed) :
    s' = s := by
  induction tools generalizing idx claimed with
  | nil => simp [assignPass2] at hmem
  | cons a rest ih =>
    unfold assignPass2 at hmem
    cases h : explicit a with
    | some sa =>
      rw [h] at hmem
      rcases List.mem_cons.mp hmem with heq | hrest
      · injection heq with ht hs
        subst ht; subst hs
        rw [h] at he; injection he
      · exact ih hrest
    | none =>
      rw [h] at hmem
      rcases List.mem_cons.mp hmem with heq | hrest
      · injection heq with ht _
        subst ht
        rw [h] at he; cases he
      · exact ih hrest

/-- Every newly auto-allocated slot in `assignPass2` is NOT in the initial `claimed` set. -/
theorem assignPass2_auto_not_in_claimed {explicit : String → Option Nat} {tools : List String}
    {idx : Nat} {claimed : List Nat} {t : String} {s : Nat}
    (hnone : explicit t = none)
    (hmem : (t, s) ∈ assignPass2 explicit tools idx claimed) :
    s ∉ claimed := by
  induction tools generalizing idx claimed with
  | nil => simp [assignPass2] at hmem
  | cons a rest ih =>
    unfold assignPass2 at hmem
    cases h : explicit a with
    | some sa =>
      rw [h] at hmem
      rcases List.mem_cons.mp hmem with heq | hrest
      · injection heq with ht _; subst ht; rw [h] at hnone; cases hnone
      · exact ih hrest
    | none =>
      rw [h] at hmem
      rcases List.mem_cons.mp hmem with heq | hrest
      · injection heq with ht hs
        subst ht; subst hs
        by_cases hidx : idx ∉ claimed
        · simp [hidx]
        · simp [hidx, firstFree_not_mem]
      · have hnot := ih hrest
        exact fun hc => hnot (List.mem_cons_of_mem _ hc)

/-- Core inductive injectivity of `assignPass2` given that all explicit slots of `tools` are already
    present in `claimed` and pairwise distinct on `tools`. -/
theorem assignPass2_injective {explicit : String → Option Nat} {tools : List String}
    {idx : Nat} {claimed : List Nat}
    (hclaimed : ∀ t ∈ tools, ∀ s, explicit t = some s → s ∈ claimed)
    (huniq_exp : ∀ t1 ∈ tools, ∀ t2 ∈ tools, ∀ s, explicit t1 = some s → explicit t2 = some s → t1 = t2)
    {t1 t2 : String} {s : Nat}
    (h1 : (t1, s) ∈ assignPass2 explicit tools idx claimed)
    (h2 : (t2, s) ∈ assignPass2 explicit tools idx claimed) :
    t1 = t2 := by
  induction tools generalizing idx claimed with
  | nil => simp [assignPass2] at h1
  | cons a rest ih =>
    have hcl_rest : ∀ t ∈ rest, ∀ u, explicit t = some u → u ∈ claimed :=
      fun t ht u hu => hclaimed t (List.mem_cons_of_mem _ ht) u hu
    have huniq_rest : ∀ u1 ∈ rest, ∀ u2 ∈ rest, ∀ u, explicit u1 = some u → explicit u2 = some u → u1 = u2 :=
      fun u1 hu1 u2 hu2 u e1 e2 =>
        huniq_exp u1 (List.mem_cons_of_mem _ hu1) u2 (List.mem_cons_of_mem _ hu2) u e1 e2
    unfold assignPass2 at h1 h2
    cases ha : explicit a with
    | some sa =>
      rw [ha] at h1 h2
      rcases List.mem_cons.mp h1 with heq1 | hr1 <;> rcases List.mem_cons.mp h2 with heq2 | hr2
      · injection heq1 with ht1 _; injection heq2 with ht2 _; rw [ht1, ht2]
      · injection heq1 with ht1 hs1; subst ht1; subst hs1
        have ht2_rest := assignPass2_mem_tools hr2
        cases ht2_exp : explicit t2 with
        | some s2 =>
          have hs2 := assignPass2_preserves_explicit ht2_exp hr2
          subst hs2
          exact huniq_exp t1 (List.mem_cons_self ..) t2 (List.mem_cons_of_mem _ ht2_rest) s ha ht2_exp
        | none =>
          have hnot := assignPass2_auto_not_in_claimed ht2_exp hr2
          exact absurd (hclaimed t1 (List.mem_cons_self ..) s ha) hnot
      · injection heq2 with ht2 hs2; subst ht2; subst hs2
        have ht1_rest := assignPass2_mem_tools hr1
        cases ht1_exp : explicit t1 with
        | some s1 =>
          have hs1 := assignPass2_preserves_explicit ht1_exp hr1
          subst hs1
          exact huniq_exp t1 (List.mem_cons_of_mem _ ht1_rest) t2 (List.mem_cons_self ..) s ht1_exp ha
        | none =>
          have hnot := assignPass2_auto_not_in_claimed ht1_exp hr1
          exact absurd (hclaimed t2 (List.mem_cons_self ..) s ha) hnot
      · exact ih hcl_rest huniq_rest hr1 hr2
    | none =>
      rw [ha] at h1 h2
      let chosen := if idx ∉ claimed then idx else firstFree claimed 1
      have hcl_next : ∀ t ∈ rest, ∀ u, explicit t = some u → u ∈ chosen :: claimed :=
        fun t ht u hu => List.mem_cons_of_mem _ (hcl_rest t ht u hu)
      have hchosen_not_claimed : chosen ∉ claimed := by
        simp only [chosen]
        by_cases hidx : idx ∉ claimed
        · simp [hidx]
        · simp [hidx, firstFree_not_mem]
      rcases List.mem_cons.mp h1 with heq1 | hr1 <;> rcases List.mem_cons.mp h2 with heq2 | hr2
      · injection heq1 with ht1 _; injection heq2 with ht2 _; rw [ht1, ht2]
      · injection heq1 with ht1 hs1; subst ht1; subst hs1
        have ht2_rest := assignPass2_mem_tools hr2
        cases ht2_exp : explicit t2 with
        | some s2 =>
          have hs2 := assignPass2_preserves_explicit ht2_exp hr2
          subst hs2
          exact absurd (hcl_rest t2 ht2_rest chosen ht2_exp) hchosen_not_claimed
        | none =>
          have hnot := assignPass2_auto_not_in_claimed ht2_exp hr2
          exact absurd (List.mem_cons_self ..) hnot
      · injection heq2 with ht2 hs2; subst ht2; subst hs2
        have ht1_rest := assignPass2_mem_tools hr1
        cases ht1_exp : explicit t1 with
        | some s1 =>
          have hs1 := assignPass2_preserves_explicit ht1_exp hr1
          subst hs1
          exact absurd (hcl_rest t1 ht1_rest chosen ht1_exp) hchosen_not_claimed
        | none =>
          have hnot := assignPass2_auto_not_in_claimed ht1_exp hr1
          exact absurd (List.mem_cons_self ..) hnot
      · exact ih hcl_next huniq_rest hr1 hr2

/-- Core inductive bounds lemma: every slot assigned by `assignPass2` lies in `1..=maxPockets`
    when `1 <= idx`, `idx + tools.length - 1 <= maxPockets`, and `claimed.length + unassigned <= maxPockets`. -/
theorem assignPass2_bounds {explicit : String → Option Nat} {tools : List String}
    {idx maxPockets : Nat} {claimed : List Nat}
    (hidx_pos : 1 ≤ idx)
    (hidx_hi : idx + tools.length ≤ maxPockets + 1)
    (hcap : claimed.length + countUnassigned explicit tools ≤ maxPockets)
    (hexp : ∀ t ∈ tools, ∀ s, explicit t = some s → 1 ≤ s ∧ s ≤ maxPockets)
    {t : String} {s : Nat}
    (hmem : (t, s) ∈ assignPass2 explicit tools idx claimed) :
    1 ≤ s ∧ s ≤ maxPockets := by
  induction tools generalizing idx claimed with
  | nil => simp [assignPass2] at hmem
  | cons a rest ih =>
    simp only [List.length_cons, countUnassigned] at hidx_hi hcap
    have hexp_rest : ∀ u ∈ rest, ∀ v, explicit u = some v → 1 ≤ v ∧ v ≤ maxPockets :=
      fun u hu v hv => hexp u (List.mem_cons_of_mem _ hu) v hv
    unfold assignPass2 at hmem
    cases ha : explicit a with
    | some sa =>
      simp only [ha] at hmem hcap
      rcases List.mem_cons.mp hmem with heq | hr
      · injection heq with ht hs; subst ht; subst hs
        exact hexp t (List.mem_cons_self ..) s ha
      · exact ih (by omega) (by omega) hcap hexp_rest hr
    | none =>
      simp only [ha] at hmem hcap
      rcases List.mem_cons.mp hmem with heq | hr
      · injection heq with ht hs; subst ht; subst hs
        split
        · exact ⟨hidx_pos, by omega⟩
        · exact ⟨firstFree_ge claimed 1, firstFree_le_maxPockets claimed maxPockets (by omega)⟩
      · have hcap' : ((if idx ∉ claimed then idx else firstFree claimed 1) :: claimed).length +
            countUnassigned explicit rest ≤ maxPockets := by
          simp only [List.length_cons]; omega
        exact ih (by omega) (by omega) hcap' hexp_rest hr

/-- **Theorem 1 (Magazine Injectivity — Zero Pocket Collision)**:
    For ANY tool list and validated explicit station assignments (`ExplicitSlotsValid`),
    two distinct tools NEVER receive the same magazine station/pocket number! -/
theorem resolveToolSlots_injective (tools : List String) (explicit : String → Option Nat)
    (maxPockets : Nat) (hvalid : ExplicitSlotsValid tools explicit maxPockets)
    {t1 t2 : String} {s : Nat}
    (h1 : (t1, s) ∈ resolveToolSlots tools explicit)
    (h2 : (t2, s) ∈ resolveToolSlots tools explicit) :
    t1 = t2 := by
  unfold resolveToolSlots at h1 h2
  exact assignPass2_injective
    (fun t ht u hu => mem_collectExplicitClaimed ht hu)
    hvalid.2 h1 h2

/-- **Theorem 2 (Explicit Station Preservation)**:
    Every tool `t ∈ tools` with an explicit station `explicit t = some s` keeps its exact
    assigned station `s` in `resolveToolSlots`. -/
theorem resolveToolSlots_preserves_explicit (tools : List String) (explicit : String → Option Nat)
    {t : String} {s : Nat} (ht : t ∈ tools) (he : explicit t = some s) :
    (t, s) ∈ resolveToolSlots tools explicit ∧
    (∀ s', (t, s') ∈ resolveToolSlots tools explicit → s' = s) := by
  unfold resolveToolSlots
  obtain ⟨s0, hs0⟩ := assignPass2_exists 1 (collectExplicitClaimed explicit tools) ht
  have heq := assignPass2_preserves_explicit he hs0
  subst heq
  exact ⟨hs0, fun s' hs' => assignPass2_preserves_explicit he hs'⟩

/-- **Theorem 3 (Completeness & Magazine Capacity Bounds)**:
    Whenever `tools.length <= maxPockets` and explicit slots satisfy `ExplicitSlotsValid`:
    1. Every tool `t ∈ tools` receives a station `s`, AND
    2. Every assigned station lies strictly within valid magazine bounds `1 <= s <= maxPockets`! -/
theorem resolveToolSlots_complete_and_bounded (tools : List String) (explicit : String → Option Nat)
    (maxPockets : Nat)
    (hcap : tools.length ≤ maxPockets)
    (hvalid : ExplicitSlotsValid tools explicit maxPockets) :
    (∀ t ∈ tools, ∃ s, (t, s) ∈ resolveToolSlots tools explicit ∧ 1 ≤ s ∧ s ≤ maxPockets) ∧
    (∀ t s, (t, s) ∈ resolveToolSlots tools explicit → 1 ≤ s ∧ s ≤ maxPockets) := by
  have hsum := length_claimed_plus_unassigned explicit tools
  have hbound : ∀ t s, (t, s) ∈ resolveToolSlots tools explicit → 1 ≤ s ∧ s ≤ maxPockets := by
    intro t s hmem
    unfold resolveToolSlots at hmem
    exact assignPass2_bounds (by omega) (by omega) (by omega) hvalid.1 hmem
  refine ⟨?_, hbound⟩
  intro t ht
  obtain ⟨s, hs⟩ := assignPass2_exists 1 (collectExplicitClaimed explicit tools) ht
  exact ⟨s, hs, hbound t s hs⟩

/-- **Formal Counterexample to `src/motion.rs:311-322` Single-Pass `tooling_map` Bug**:
    Models the actual single-pass loop in `src/motion.rs::resolve_tool_slot_map` Pass 1
    where `tool_declared_slots` and external `tooling_map` are merged without checking
    `!claimed.contains(slot)`. Proves two distinct tools (`"em10"` and `"drl8"`) collide on `T05`! -/
def buggySinglePassMerge (tools : List String)
    (declared external : String → Option Nat) : List (String × Nat) :=
  tools.filterMap fun t =>
    match declared t with
    | some s => some (t, s)
    | none   => (external t).map (fun s => (t, s))

theorem buggySinglePassMerge_collides_on_T05 :
    let tools := ["em10", "drl8"]
    let declared := fun t => if t == "drl8" then some 5 else none
    let external := fun t => if t == "em10" then some 5 else none
    let res := buggySinglePassMerge tools declared external
    ("em10", 5) ∈ res ∧ ("drl8", 5) ∈ res ∧ ("em10" ≠ "drl8") := by
  decide

end ToolMagazineUniqueness

-- ============================================================================
-- SECTION 5: CONCRETE KERNEL-VERIFIED SCENARIOS & NON-VACUITY WITNESSES
-- ============================================================================

section ConcreteWitnesses

/-- Concrete 40×30mm pocket (`[-20, 20] × [-15, 15]`) with Ø10mm cutter (`R = 5mm`),
    `0.5mm` wall allowance, and Ø8mm circular island at `(0, 0)` (`r_i = 4mm`). -/
def samplePocket : RectPocket := ⟨-20, 20, -15, 15⟩
def sampleIsland : CircularIsland := ⟨⟨0, 0⟩, 4⟩

/-- Tool center at `(12, 0)` clears BOTH the rectangular pocket walls (`R + aw = 5.5mm`)
    AND the circular island (`R + r_i + aw = 9.5mm`, since `12^2 = 144 >= 90.25 = 9.5^2`),
    so EVERY point `p` in the Ø10mm cutter disk avoids gouging both walls and island! -/
theorem witness_pocket_and_island_non_gouging (p : Pt2)
    (hdisk : inDisk ⟨12, 0⟩ 5 p) :
    samplePocket.insideWithMargin (1/2) p ∧
    (4 + (1/2 : Rat)) * (4 + (1/2 : Rat)) ≤ distSq sampleIsland.center p := by
  refine ⟨?_, ?_⟩
  · exact rectPocket_wall_non_gouging samplePocket ⟨12, 0⟩ p 5 (1/2) (by grind)
      (by unfold RectPocket.insideWithMargin samplePocket; grind) hdisk
  · exact circularIsland_non_gouging sampleIsland ⟨12, 0⟩ p 5 (1/2)
      (by grind) (by unfold sampleIsland; grind)
      (by unfold distSq sampleIsland; grind) hdisk

/-- Concrete 4-pass uniform raster grid (`R = 5mm`, `step_over = 5mm <= 2*R`) spanning `y ∈ [-10, 10]`:
    every point `(x, y)` in the band is covered by at least one pass (zero uncut slivers). -/
theorem witness_raster_4pass_full_coverage (x y : Rat) (h1 : -10 ≤ y) (h2 : y ≤ 10) :
    ∃ k : Nat, k ≤ 4 ∧ inDisk ⟨x, -10 + (k : Rat) * 5⟩ 5 ⟨x, y⟩ :=
  uniform_raster_grid_covers_band 4 x (-10) 5 5 (by grind) (by grind) y h1 (by grind)

/-- Concrete helical ramp entry (`r_h = 4mm, R = 5mm, a_w = 0.5mm`) inside a 40×30mm pocket
    at Pythagorean 3-4-5 helix angle `(4/5, 3/5)`: zero wall gouge, starts in air (`+0.5mm`),
    and 4 turns over `5.5mm` descent obeys `maxPitchPerTurn = 1.5mm`. -/
def sampleHelix : HelixEntrySpec :=
  { center := ⟨0, 0⟩
    helixRadius := 4
    toolRadius := 5
    wallAllowance := 1/2
    zTop := 0
    plungeMargin := 1/2
    zTarget := -5
    turns := 4
    maxPitchPerTurn := 3/2 }

theorem witness_helix_entry_safe (p : Pt2)
    (hdisk : inDisk (sampleHelix.toolCenterAt (4/5) (3/5)) 5 p) :
    samplePocket.insideWithMargin (1/2) p ∧
    sampleHelix.zTop < sampleHelix.zRampStart ∧
    sampleHelix.stepZ ≤ sampleHelix.maxPitchPerTurn := by
  have hwall := helix_entry_rect_pocket_non_gouging sampleHelix 20 15
    (by unfold sampleHelix; grind) (by unfold sampleHelix; grind)
    (by unfold sampleHelix; grind) (by unfold sampleHelix; grind)
    (4/5) (3/5) (by grind) p hdisk
  have hair := helix_entry_starts_in_air sampleHelix (by unfold sampleHelix; grind)
  have hpitch := helix_pitch_monotone_and_bounded sampleHelix
    (by unfold sampleHelix; decide)
    (by unfold HelixEntrySpec.totalDz HelixEntrySpec.zRampStart sampleHelix; grind)
    (by unfold HelixEntrySpec.totalDz HelixEntrySpec.zRampStart sampleHelix; grind)
  have hwall' : samplePocket.insideWithMargin (1/2) p := by
    unfold RectPocket.insideWithMargin samplePocket
    unfold RectPocket.insideWithMargin sampleHelix at hwall
    grind
  exact ⟨hwall', hair, hpitch.1.2⟩

/-- Concrete 5-tool ATC magazine allocation witness (matching `v0.18.7`/`v0.18.8` tool order):
    explicit `cutoff -> T05` and `probe -> T02`, plus 3 auto-allocated tools -> exact unique
    assignments `[("face_50", 1), ("rough_12", 3), ("finish_10", 4), ("probe", 2), ("cutoff", 5)]`. -/
theorem witness_5tool_magazine_allocation :
    let tools := ["face_50", "rough_12", "finish_10", "probe", "cutoff"]
    let explicit := fun t =>
      if t == "probe" then some 2
      else if t == "cutoff" then some 5
      else none
    resolveToolSlots tools explicit =
      [("face_50", 1), ("rough_12", 3), ("finish_10", 4), ("probe", 2), ("cutoff", 5)] := by
  decide

end ConcreteWitnesses

end ClearNCProofs.MillingGeometry
