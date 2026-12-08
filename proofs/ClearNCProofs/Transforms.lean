/-
  ClearNC Formal Verification — Pilot C:
  Multi-Setup Datum Locking & Coordinate / 5-Axis Transform Math

  Pure Lean 4 (no Mathlib, zero `sorry`, zero custom `axiom`, exact arithmetic).

  Models and machine-checked proofs covering:
  1. 2D Affine Transforms, Mirroring (`mirror_x`, `mirror_y`), Directed Contour
     Signed Area (Shoelace formula), Contour Reversal, and Climb-Milling
     Handedness Preservation (`src/expander.rs`, `src/compiler_mill3.rs`, `src/geom2d.rs`).
  2. Multi-Setup 6-DOF Rigid-Body Datum Locking & Lifecycle Trace Soundness
     (`src/validator.rs` guards `CNC-M10`..`CNC-M15`, `reclamp`, `locate_datum`).
  3. 3D / 5-Axis Orthonormal Work-Plane Transforms, SO(3) Composition &
     Handedness Preservation, G68.2 Z-X-Z Euler Equivalence, Exact Round-Trip
     Inversion, Safe Tool-Axis Retract Clearance, and Concrete Witnesses
     including all 10 ClearNC setup flip matrices (`src/compiler_mill5.rs`,
     `src/simulate_mill5.rs`, `src/motion.rs`) and rational tilted planes.
-/

namespace ClearNCProofs.Transforms

-- ============================================================================
-- SECTION 1: 2D AFFINE TRANSFORMS, MIRRORING & CLIMB-MILLING PRESERVATION
-- ============================================================================

section MirroringAndClimbMilling

/-- Exact integer 2D point (e.g., in microns or scaled coordinate units). -/
structure Pt2 where
  x : Int
  y : Int
  deriving DecidableEq, Repr

/-- Exact 2D affine transform matching `src/expander.rs::Transform2D`
    (planar matrix `[[a, b], [c, d]]` plus translation `(tx, ty)`). -/
structure Transform2D where
  a  : Int
  b  : Int
  tx : Int
  c  : Int
  d  : Int
  ty : Int
  deriving DecidableEq, Repr

namespace Transform2D

def id : Transform2D := ⟨1, 0, 0, 0, 1, 0⟩

/-- Reflection across the Y-axis (`x ↦ -x, y ↦ y`), matching `expander.rs::mirror_x`. -/
def mirrorX : Transform2D := ⟨-1, 0, 0, 0, 1, 0⟩

/-- Reflection across the X-axis (`x ↦ x, y ↦ -y`), matching `expander.rs::mirror_y`. -/
def mirrorY : Transform2D := ⟨1, 0, 0, 0, -1, 0⟩

/-- 180° planar rotation (`x ↦ -x, y ↦ -y`). -/
def rot180 : Transform2D := ⟨-1, 0, 0, 0, -1, 0⟩

/-- 90° counter-clockwise planar rotation (`x ↦ -y, y ↦ x`). -/
def rot90CCW : Transform2D := ⟨0, -1, 0, 1, 0, 0⟩

/-- 90° clockwise planar rotation (`x ↦ y, y ↦ -x`). -/
def rot90CW : Transform2D := ⟨0, 1, 0, -1, 0, 0⟩

/-- Pure translation (`grid` and `bolt_circle` variant offsets in `expander.rs`). -/
def translate (dx dy : Int) : Transform2D := ⟨1, 0, dx, 0, 1, dy⟩

/-- Exact determinant of the linear part (`a*d - b*c`). -/
def det (t : Transform2D) : Int :=
  t.a * t.d - t.b * t.c

/-- Reflection predicate matching `src/expander.rs::Transform2D::is_reflected`. -/
def isReflected (t : Transform2D) : Bool :=
  decide (t.det < 0)

/-- Apply affine transform to a 2D point, matching `Transform2D::apply_xy`. -/
def apply (t : Transform2D) (p : Pt2) : Pt2 :=
  ⟨t.a * p.x + t.b * p.y + t.tx, t.c * p.x + t.d * p.y + t.ty⟩

/-- Linear part of `t` without translation. -/
def applyLinear (t : Transform2D) (p : Pt2) : Pt2 :=
  ⟨t.a * p.x + t.b * p.y, t.c * p.x + t.d * p.y⟩

/-- Translation vector of `t`. -/
def transVec (t : Transform2D) : Pt2 :=
  ⟨t.tx, t.ty⟩

/-- Composition `t1 ∘ t2`, matching `src/expander.rs::Transform2D::compose`. -/
def compose (t1 t2 : Transform2D) : Transform2D :=
  { a  := t1.a * t2.a + t1.b * t2.c
    b  := t1.a * t2.b + t1.b * t2.d
    tx := t1.a * t2.tx + t1.b * t2.ty + t1.tx
    c  := t1.c * t2.a + t1.d * t2.c
    d  := t1.c * t2.b + t1.d * t2.d
    ty := t1.c * t2.tx + t1.d * t2.ty + t1.ty }

theorem apply_id (p : Pt2) : Transform2D.id.apply p = p := by
  cases p
  simp [Transform2D.id, Transform2D.apply]

theorem compose_apply (t1 t2 : Transform2D) (p : Pt2) :
    (t1.compose t2).apply p = t1.apply (t2.apply p) := by
  cases t1; cases t2; cases p
  simp only [compose, apply]
  congr 1 <;> grind

theorem compose_det (t1 t2 : Transform2D) :
    (t1.compose t2).det = t1.det * t2.det := by
  cases t1; cases t2
  simp only [compose, det]
  grind

theorem compose_assoc (t1 t2 t3 : Transform2D) :
    (t1.compose t2).compose t3 = t1.compose (t2.compose t3) := by
  cases t1; cases t2; cases t3
  simp only [compose]
  congr 1 <;> grind

theorem det_id : Transform2D.id.det = 1 := by decide
theorem det_mirrorX : Transform2D.mirrorX.det = -1 := by decide
theorem det_mirrorY : Transform2D.mirrorY.det = -1 := by decide
theorem det_rot180 : Transform2D.rot180.det = 1 := by decide
theorem det_rot90CCW : Transform2D.rot90CCW.det = 1 := by decide
theorem det_rot90CW : Transform2D.rot90CW.det = 1 := by decide
theorem det_translate (dx dy : Int) : (Transform2D.translate dx dy).det = 1 := by
  simp [translate, det]

theorem mirrorX_involutive : Transform2D.mirrorX.compose Transform2D.mirrorX = Transform2D.id := by
  decide

theorem mirrorY_involutive : Transform2D.mirrorY.compose Transform2D.mirrorY = Transform2D.id := by
  decide

theorem mirrorX_apply_involutive (p : Pt2) :
    Transform2D.mirrorX.apply (Transform2D.mirrorX.apply p) = p := by
  rw [← compose_apply, mirrorX_involutive, apply_id]

theorem mirrorY_apply_involutive (p : Pt2) :
    Transform2D.mirrorY.apply (Transform2D.mirrorY.apply p) = p := by
  rw [← compose_apply, mirrorY_involutive, apply_id]

/-- Double reflection (`mirror_x ∘ mirror_y`) is a 180° proper rotation (`det = +1`). -/
theorem double_mirror_eq_rot180 :
    Transform2D.mirrorX.compose Transform2D.mirrorY = Transform2D.rot180 := by
  decide

theorem double_mirror_comm :
    Transform2D.mirrorX.compose Transform2D.mirrorY =
    Transform2D.mirrorY.compose Transform2D.mirrorX := by
  decide

theorem double_mirror_not_reflected :
    (Transform2D.mirrorX.compose Transform2D.mirrorY).isReflected = false := by
  decide

/-- Reflection parity composes as XOR for all planar isometries (`det ∈ {1, -1}`). -/
theorem isReflected_compose_isometry (t1 t2 : Transform2D)
    (h1 : t1.det = 1 ∨ t1.det = -1) (h2 : t2.det = 1 ∨ t2.det = -1) :
    (t1.compose t2).isReflected = xor t1.isReflected t2.isReflected := by
  simp only [isReflected, compose_det]
  rcases h1 with h1 | h1 <;> rcases h2 with h2 | h2 <;> simp [h1, h2]

end Transform2D

/-- 2D cross product `p.x * q.y - q.x * p.y` (shoelace edge term). -/
def cross2 (p q : Pt2) : Int :=
  p.x * q.y - q.x * p.y

theorem cross2_antisymm (p q : Pt2) : cross2 q p = -cross2 p q := by
  simp only [cross2]; grind

theorem cross2_self (p : Pt2) : cross2 p p = 0 := by
  simp only [cross2]; grind

/-- Affine transform of a single shoelace edge term decomposes into `det * cross2`
    plus a telescoping translation boundary difference. -/
theorem cross2_transform (t : Transform2D) (p q : Pt2) :
    cross2 (t.apply p) (t.apply q) =
      t.det * cross2 p q
      + cross2 (t.applyLinear p) t.transVec
      - cross2 (t.applyLinear q) t.transVec := by
  cases t; cases p; cases q
  simp only [cross2, Transform2D.apply, Transform2D.det,
             Transform2D.applyLinear, Transform2D.transVec]
  grind

/-- Sum of `cross2` over consecutive directed edges of an open vertex chain. -/
def pathCrossSum : List Pt2 → Int
  | [] => 0
  | [_] => 0
  | p :: q :: rest => cross2 p q + pathCrossSum (q :: rest)

/-- Total last element of a non-empty chain `p :: rest` (avoids dependent proof terms). -/
def lastPt (p : Pt2) : List Pt2 → Pt2
  | [] => p
  | q :: qs => lastPt q qs

theorem lastPt_append_singleton (p x : Pt2) (l : List Pt2) :
    lastPt p (l ++ [x]) = x := by
  induction l generalizing p with
  | nil => rfl
  | cons q qs ih => exact ih q

/-- Exact twice-signed-area (`2 * A`) of a closed 2D polygon contour using the
    shoelace formula, matching `src/geom2d.rs::polygon_signed_area` and
    `src/compiler_mill3.rs::contour_polyline`.
    Positive (`> 0`) means CCW; negative (`< 0`) means CW. -/
def signedArea2 : List Pt2 → Int
  | [] => 0
  | [_] => 0
  | p :: rest => pathCrossSum (p :: rest ++ [p])

theorem signedArea2_cons_ne_nil (p : Pt2) (rest : List Pt2) (h : rest ≠ []) :
    signedArea2 (p :: rest) = pathCrossSum (p :: rest ++ [p]) := by
  cases rest with
  | nil => exact absurd rfl h
  | cons q qs => rfl

theorem pathCrossSum_append_cons (l1 : List Pt2) (x : Pt2) (l2 : List Pt2) :
    pathCrossSum (l1 ++ x :: l2) = pathCrossSum (l1 ++ [x]) + pathCrossSum (x :: l2) := by
  induction l1 with
  | nil => simp [pathCrossSum]
  | cons a rest ih =>
    cases rest with
    | nil =>
      cases l2 with
      | nil => simp [pathCrossSum]
      | cons b bs => simp [pathCrossSum]
    | cons b bs =>
      have h := ih
      simp only [List.cons_append, pathCrossSum] at h ⊢
      omega

theorem pathCrossSum_snoc (l : List Pt2) (x y : Pt2) :
    pathCrossSum (l ++ [x, y]) = pathCrossSum (l ++ [x]) + cross2 x y := by
  have h := pathCrossSum_append_cons l x [y]
  simpa [pathCrossSum] using h

/-- Reversing an open vertex chain negates its `pathCrossSum`. -/
theorem pathCrossSum_reverse (l : List Pt2) :
    pathCrossSum l.reverse = -pathCrossSum l := by
  induction l with
  | nil => simp [pathCrossSum]
  | cons a rest ih =>
    cases rest with
    | nil => simp [pathCrossSum]
    | cons b bs =>
      simp only [List.reverse_cons, List.append_assoc, List.cons_append, List.nil_append]
      have hsnoc := pathCrossSum_snoc bs.reverse b a
      have ih' : pathCrossSum (bs.reverse ++ [b]) = -pathCrossSum (b :: bs) := by
        simpa [List.reverse_cons] using ih
      rw [hsnoc, ih', cross2_antisymm a b]
      simp only [pathCrossSum]
      omega

/-- Helper: cyclic rotation of a non-empty closed polygon preserves `signedArea2`. -/
theorem signedArea2_rotate_one (p : Pt2) (rest : List Pt2) :
    signedArea2 (rest ++ [p]) = signedArea2 (p :: rest) := by
  cases rest with
  | nil => simp [signedArea2]
  | cons q qs =>
    have hne : qs ++ [p] ≠ [] := by simp
    rw [List.cons_append, signedArea2_cons_ne_nil q (qs ++ [p]) hne]
    change pathCrossSum (q :: (qs ++ [p]) ++ [q]) = pathCrossSum (p :: (q :: qs) ++ [p])
    have h1 : pathCrossSum (p :: (q :: qs) ++ [p]) =
        cross2 p q + pathCrossSum (q :: qs ++ [p]) := by
      simp [pathCrossSum]
    have h2 : pathCrossSum (q :: (qs ++ [p]) ++ [q]) =
        pathCrossSum (q :: qs ++ [p]) + cross2 p q := by
      have := pathCrossSum_snoc (q :: qs) p q
      simpa [List.cons_append, List.append_assoc] using this
    rw [h1, h2]
    omega

/-- Reversing a closed contour negates its signed area (flips CW ↔ CCW). -/
theorem signedArea2_reverse (pts : List Pt2) :
    signedArea2 pts.reverse = -signedArea2 pts := by
  cases pts with
  | nil => simp [signedArea2]
  | cons p rest =>
    cases rest with
    | nil => simp [signedArea2]
    | cons q qs =>
      have hrot := signedArea2_rotate_one p (q :: qs).reverse
      have hrev_eq : (p :: q :: qs).reverse = (q :: qs).reverse ++ [p] := by
        simp [List.reverse_cons]
      rw [hrev_eq, hrot]
      have hne : (q :: qs).reverse ≠ [] := by simp
      rw [signedArea2_cons_ne_nil p (q :: qs).reverse hne]
      change pathCrossSum (p :: (q :: qs).reverse ++ [p]) = -pathCrossSum (p :: (q :: qs) ++ [p])
      have hclosed : (p :: (q :: qs) ++ [p]).reverse = p :: (q :: qs).reverse ++ [p] := by
        simp [List.reverse_append, List.reverse_cons, List.append_assoc]
      rw [← hclosed, pathCrossSum_reverse]

/-- Telescoping identity for `pathCrossSum` under any 2D affine transform. -/
theorem pathCrossSum_map_transform (t : Transform2D) (p : Pt2) (rest : List Pt2) :
    pathCrossSum ((p :: rest).map t.apply) =
      t.det * pathCrossSum (p :: rest)
      + cross2 (t.applyLinear p) t.transVec
      - cross2 (t.applyLinear (lastPt p rest)) t.transVec := by
  induction rest generalizing p with
  | nil =>
    simp [pathCrossSum, lastPt]
  | cons q qs ih =>
    have ihq := ih q
    simp only [List.map_cons, pathCrossSum, lastPt] at ihq ⊢
    rw [ihq, cross2_transform t p q]
    grind

/-- **Master Affine Area Theorem**:
    For ANY 2D affine transform `t` (mirror, rotation, translation, grid, bolt circle,
    or arbitrary composition) and ANY closed contour `pts`, the signed area scales by
    exactly `t.det` (translation terms cancel identically around the closed loop). -/
theorem signedArea2_transform (t : Transform2D) (pts : List Pt2) :
    signedArea2 (pts.map t.apply) = t.det * signedArea2 pts := by
  cases pts with
  | nil => simp [signedArea2]
  | cons p rest =>
    cases rest with
    | nil => simp [signedArea2]
    | cons q qs =>
      simp only [List.map_cons, signedArea2]
      have hmap : t.apply p :: t.apply q :: qs.map t.apply ++ [t.apply p] =
          (p :: (q :: qs ++ [p])).map t.apply := by
        simp [List.map_append]
      rw [hmap, pathCrossSum_map_transform t p (q :: qs ++ [p])]
      have hlast : lastPt p (q :: qs ++ [p]) = p := by
        change lastPt p ((q :: qs) ++ [p]) = p
        exact lastPt_append_singleton p p (q :: qs)
      rw [hlast]
      grind

/-- Reflecting a contour with `mirror_x` negates its signed area (flips climb ↔ conventional). -/
theorem signedArea2_mirrorX (pts : List Pt2) :
    signedArea2 (pts.map Transform2D.mirrorX.apply) = -signedArea2 pts := by
  rw [signedArea2_transform, Transform2D.det_mirrorX]
  omega

/-- Reflecting a contour with `mirror_y` negates its signed area (flips climb ↔ conventional). -/
theorem signedArea2_mirrorY (pts : List Pt2) :
    signedArea2 (pts.map Transform2D.mirrorY.apply) = -signedArea2 pts := by
  rw [signedArea2_transform, Transform2D.det_mirrorY]
  omega

/-- `reverse ∘ mirror_x` strictly preserves signed area (climb-milling handedness). -/
theorem signedArea2_reverse_mirrorX (pts : List Pt2) :
    signedArea2 (pts.map Transform2D.mirrorX.apply).reverse = signedArea2 pts := by
  rw [signedArea2_reverse, signedArea2_mirrorX]
  omega

/-- `reverse ∘ mirror_y` strictly preserves signed area (climb-milling handedness). -/
theorem signedArea2_reverse_mirrorY (pts : List Pt2) :
    signedArea2 (pts.map Transform2D.mirrorY.apply).reverse = signedArea2 pts := by
  rw [signedArea2_reverse, signedArea2_mirrorY]
  omega

/-- `reverse ∘ mirror_x` is an exact involution on directed contours. -/
theorem reverse_mirrorX_involutive (pts : List Pt2) :
    ((pts.map Transform2D.mirrorX.apply).reverse.map Transform2D.mirrorX.apply).reverse = pts := by
  rw [List.map_reverse, List.reverse_reverse, List.map_map]
  have hcomp : Transform2D.mirrorX.apply ∘ Transform2D.mirrorX.apply = id := by
    funext p
    exact Transform2D.mirrorX_apply_involutive p
  rw [hcomp, List.map_id]

/-- `reverse ∘ mirror_y` is an exact involution on directed contours. -/
theorem reverse_mirrorY_involutive (pts : List Pt2) :
    ((pts.map Transform2D.mirrorY.apply).reverse.map Transform2D.mirrorY.apply).reverse = pts := by
  rw [List.map_reverse, List.reverse_reverse, List.map_map]
  have hcomp : Transform2D.mirrorY.apply ∘ Transform2D.mirrorY.apply = id := by
    funext p
    exact Transform2D.mirrorY_apply_involutive p
  rw [hcomp, List.map_id]

/-- Reversing a reflected contour visits the exact same set of reflected vertices. -/
theorem reverse_mirror_same_vertices (t : Transform2D) (pts : List Pt2) (p : Pt2) :
    p ∈ (pts.map t.apply).reverse ↔ p ∈ pts.map t.apply :=
  List.mem_reverse

/-- Directed edge list of a closed polygon contour. -/
def closedEdges : List Pt2 → List (Pt2 × Pt2)
  | [] => []
  | [_] => []
  | p :: rest => (p :: rest).zip (rest ++ [p])

/-- Every undirected edge `{u, v}` of a reversed contour is identical to the original
    contour's edge set: `(u, v)` is a directed edge of `pts.reverse` iff `(v, u)` is a
    directed edge of `pts`. -/
theorem closedEdges_reverse_swaps (pts : List Pt2) (u v : Pt2) :
    (u, v) ∈ closedEdges pts.reverse ↔ (v, u) ∈ closedEdges pts := by
  cases pts with
  | nil => simp [closedEdges]
  | cons p rest =>
    cases rest with
    | nil => simp [closedEdges]
    | cons q qs =>
      have hzip_swap : ∀ (a b : List Pt2), a.length = b.length →
          ((u, v) ∈ a.zip b ↔ (v, u) ∈ b.zip a) := by
        intro a b hlen
        induction a generalizing b with
        | nil =>
          cases b with
          | nil => simp
          | cons _ _ => simp at hlen
        | cons x xs ih =>
          cases b with
          | nil => simp at hlen
          | cons y ys =>
            simp only [List.length_cons, Nat.add_right_cancel_iff] at hlen
            simp only [List.zip_cons_cons, List.mem_cons, Prod.mk.injEq, ih ys hlen]
            grind
      have hrev : (p :: q :: qs).reverse = (q :: qs).reverse ++ [p] := by
        simp [List.reverse_cons]
      have hrev_ne : (q :: qs).reverse ≠ [] := by simp
      obtain ⟨r, rs, hrs⟩ : ∃ r rs, (q :: qs).reverse = r :: rs :=
        List.exists_cons_of_ne_nil hrev_ne
      have h1 : closedEdges (p :: q :: qs).reverse =
          ((r :: rs ++ [p]).zip (rs ++ [p, r])) := by
        rw [hrev, hrs]
        simp [closedEdges, List.append_assoc]
      have h2 : closedEdges (p :: q :: qs) =
          (p :: q :: qs).zip (q :: qs ++ [p]) := rfl
      rw [h1, h2]
      have hzip_rev : ∀ (a b : List Pt2), a.length = b.length →
          (a.zip b).reverse = a.reverse.zip b.reverse := by
        intro a b hlen
        induction a generalizing b with
        | nil =>
          cases b with
          | nil => rfl
          | cons _ _ => simp at hlen
        | cons x xs ih =>
          cases b with
          | nil => simp at hlen
          | cons y ys =>
            simp only [List.length_cons, Nat.add_right_cancel_iff] at hlen
            simp only [List.zip_cons_cons, List.reverse_cons, ih ys hlen]
            have hlen_rev : xs.reverse.length = ys.reverse.length := by simp [hlen]
            rw [List.zip_append hlen_rev]
            rfl
      have hzip_rev_eq :
          ((p :: q :: qs).zip (q :: qs ++ [p])).reverse =
            (p :: q :: qs).reverse.zip (q :: qs ++ [p]).reverse :=
        hzip_rev (p :: q :: qs) (q :: qs ++ [p]) (by simp)
      have hmem_rev : (v, u) ∈ (p :: q :: qs).zip (q :: qs ++ [p]) ↔
          (v, u) ∈ (r :: rs ++ [p]).zip (p :: r :: rs) := by
        rw [← List.mem_reverse, hzip_rev_eq, hrev, hrs]
        have hqrev : (q :: qs ++ [p]).reverse = p :: r :: rs := by
          have : (q :: qs ++ [p]).reverse = p :: (q :: qs).reverse := by
            simp [List.reverse_append]
          rw [this, hrs]
        rw [hqrev]
      rw [hmem_rev]
      have hlen_rs : (r :: rs).length = (rs ++ [p]).length := by simp
      have hlhs : (r :: rs ++ [p]).zip (rs ++ [p, r]) =
          ((r :: rs).zip (rs ++ [p])) ++ [(p, r)] := by
        have hsplit : (r :: rs ++ [p]) = (r :: rs) ++ [p] := by simp
        have hsplit2 : (rs ++ [p, r]) = (rs ++ [p]) ++ [r] := by simp [List.append_assoc]
        rw [hsplit, hsplit2, List.zip_append hlen_rs]
        simp
      have hrhs : (r :: rs ++ [p]).zip (p :: r :: rs) =
          (r, p) :: ((rs ++ [p]).zip (r :: rs)) := by
        simp [List.cons_append]
      rw [hlhs, hrhs, List.mem_append, List.mem_singleton, List.mem_cons, Prod.mk.injEq, Prod.mk.injEq]
      rw [hzip_swap (r :: rs) (rs ++ [p]) hlen_rs]
      grind

/-- Double reflection (`mirror_x ∘ mirror_y`, i.e. 180° rotation) preserves
    signed area / climb-milling orientation WITHOUT needing contour reversal. -/
theorem signedArea2_double_mirror (pts : List Pt2) :
    signedArea2 (pts.map (Transform2D.mirrorX.compose Transform2D.mirrorY).apply) = signedArea2 pts := by
  rw [signedArea2_transform, Transform2D.double_mirror_eq_rot180, Transform2D.det_rot180]
  omega

/-- Translations (`grid`, `bolt_circle` offsets) preserve signed area without reversal. -/
theorem signedArea2_translate (dx dy : Int) (pts : List Pt2) :
    signedArea2 (pts.map (Transform2D.translate dx dy).apply) = signedArea2 pts := by
  rw [signedArea2_transform, Transform2D.det_translate]
  omega

/-- Pure 90° rotations preserve signed area without reversal. -/
theorem signedArea2_rot90CCW (pts : List Pt2) :
    signedArea2 (pts.map Transform2D.rot90CCW.apply) = signedArea2 pts := by
  rw [signedArea2_transform, Transform2D.det_rot90CCW]
  omega

theorem signedArea2_rot90CW (pts : List Pt2) :
    signedArea2 (pts.map Transform2D.rot90CW.apply) = signedArea2 pts := by
  rw [signedArea2_transform, Transform2D.det_rot90CW]
  omega

/-- Cutting direction mode in ClearNC (`safety.cut_direction`). -/
inductive CutDir where
  | climb
  | conventional
  deriving DecidableEq, Repr

/-- Feature side (`inside` = pocket / internal bore; `outside` = boss / outer profile). -/
inductive CutSide where
  | inside
  | outside
  deriving DecidableEq, Repr

/-- Required traversal orientation matching `src/compiler_mill3.rs:5963,6386`:
    - Climb inside (pocket) = CCW (`true`)
    - Climb outside (boss/profile) = CW (`false`)
    - Conventional inside = CW (`false`)
    - Conventional outside = CCW (`true`) -/
def wantCCW (dir : CutDir) (side : CutSide) : Bool :=
  match dir, side with
  | .climb, .inside => true
  | .climb, .outside => false
  | .conventional, .inside => false
  | .conventional, .outside => true

/-- Placement rule matching `src/compiler_mill3.rs::place_path` (lines 5934-5969):
    given a local CCW contour, apply `t` and reverse iff `!t.isReflected ≠ wantCCW dir side`. -/
def placeContour (pts : List Pt2) (t : Transform2D) (side : CutSide) (dir : CutDir) : List Pt2 :=
  let tpts := pts.map t.apply
  let isCCW := !t.isReflected
  if isCCW != wantCCW dir side then tpts.reverse else tpts

/-- **Climb/Conventional Milling Handedness Soundness Theorem**:
    For ANY non-degenerate CCW local contour (`signedArea2 pts > 0`) and ANY 2D isometry `t`
    (any composition of `mirror_x`, `mirror_y`, rotations, `grid`, `bolt_circle`),
    `placeContour` produces the exact required signed-area orientation (`> 0` for CCW,
    `< 0` for CW) and preserves area magnitude. -/
theorem placeContour_preserves_cut_direction (pts : List Pt2) (t : Transform2D)
    (side : CutSide) (dir : CutDir)
    (hccw : signedArea2 pts > 0)
    (hiso : t.det = 1 ∨ t.det = -1) :
    (wantCCW dir side = true →
      signedArea2 (placeContour pts t side dir) = signedArea2 pts ∧
      signedArea2 (placeContour pts t side dir) > 0) ∧
    (wantCCW dir side = false →
      signedArea2 (placeContour pts t side dir) = -signedArea2 pts ∧
      signedArea2 (placeContour pts t side dir) < 0) := by
  unfold placeContour Transform2D.isReflected
  rcases hiso with hdet | hdet
  · constructor <;> intro hw <;>
      simp [hw, signedArea2_reverse, signedArea2_transform, hdet] <;> omega
  · constructor <;> intro hw <;>
      simp [hw, signedArea2_reverse, signedArea2_transform, hdet] <;> omega

/-- Exact arc + line segment representation matching `src/compiler_mill3.rs::PathSeg2D`. -/
inductive PathSeg2D where
  | line (to : Pt2)
  | arc (to : Pt2) (center : Pt2) (ccw : Bool)
  deriving DecidableEq, Repr

/-- Transform a segment under `t`, flipping arc `ccw` iff `t.isReflected` (`compiler_mill3.rs:5945-5954`). -/
def transformSeg (t : Transform2D) : PathSeg2D → PathSeg2D
  | .line to => .line (t.apply to)
  | .arc to center ccw =>
      .arc (t.apply to) (t.apply center) (if t.isReflected then !ccw else ccw)

/-- Reverse an arc's direction (`G02 ↔ G03`) while reversing its endpoints (`compiler_mill3.rs:4605-4611`). -/
def reverseSeg (newTo : Pt2) : PathSeg2D → PathSeg2D
  | .line _ => .line newTo
  | .arc _ center ccw => .arc newTo center (!ccw)

/-- For any reflected transform (`mirror_x`, `mirror_y`), mirroring flips an arc's `ccw` flag
    and path reversal flips it back — strictly preserving G02/G03 handedness! -/
theorem reverse_mirror_arc_preserves_ccw (t : Transform2D) (to center newTo : Pt2) (ccw : Bool)
    (href : t.isReflected = true) :
    reverseSeg newTo (transformSeg t (.arc to center ccw)) =
      .arc newTo (t.apply center) ccw := by
  simp [transformSeg, reverseSeg, href]

/-- Concrete non-vacuity witness: asymmetric CCW L-shaped pocket contour. -/
def sampleLContour : List Pt2 :=
  [⟨0, 0⟩, ⟨40, 0⟩, ⟨40, 10⟩, ⟨10, 10⟩, ⟨10, 30⟩, ⟨0, 30⟩]

theorem sampleLContour_is_ccw : signedArea2 sampleLContour = 1200 := by decide

theorem sampleLContour_mirrorX_climb_inside :
    signedArea2 (placeContour sampleLContour Transform2D.mirrorX .inside .climb) = 1200 ∧
    signedArea2 (placeContour sampleLContour Transform2D.mirrorX .outside .climb) = -1200 := by
  decide

end MirroringAndClimbMilling

-- ============================================================================
-- SECTION 2: MULTI-SETUP DATUM LOCKING (6-DOF RIGID-BODY CONSTRAINT SOUNDNESS)
-- ============================================================================

section MultiSetupDatumLocking

/-- Rigid-body 6-DOF constraint mask `(tx, ty, tz, rx, ry, rz)` for a clamped workpiece. -/
structure DOFMask where
  tx : Bool
  ty : Bool
  tz : Bool
  rx : Bool
  ry : Bool
  rz : Bool
  deriving DecidableEq, Repr

namespace DOFMask

def empty : DOFMask := ⟨false, false, false, false, false, false⟩

def union (a b : DOFMask) : DOFMask :=
  { tx := a.tx || b.tx
    ty := a.ty || b.ty
    tz := a.tz || b.tz
    rx := a.rx || b.rx
    ry := a.ry || b.ry
    rz := a.rz || b.rz }

/-- All 6 rigid-body degrees of freedom locked (required for general precision machining). -/
def all6Locked (m : DOFMask) : Bool :=
  m.tx && m.ty && m.tz && m.rx && m.ry && m.rz

/-- Planar X, Y, Z, and Z-rotation all locked. -/
def planarAndZLocked (m : DOFMask) : Bool :=
  m.tx && m.ty && m.tz && m.rz

/-- 5-DOF lock sufficient ONLY for strictly origin-centered axisymmetric features (`CNC-M14`). -/
def axisym5Locked (m : DOFMask) : Bool :=
  m.tx && m.ty && m.tz && m.rx && m.ry

theorem union_comm (a b : DOFMask) : a.union b = b.union a := by
  cases a; cases b; simp [union, Bool.or_comm]

theorem union_assoc (a b c : DOFMask) : (a.union b).union c = a.union (b.union c) := by
  cases a; cases b; cases c; simp [union, Bool.or_assoc]

theorem all6Locked_implies_planarAndZ (m : DOFMask) (h : m.all6Locked = true) :
    m.planarAndZLocked = true := by
  cases m; simp_all [all6Locked, planarAndZLocked]

theorem all6Locked_implies_axisym5 (m : DOFMask) (h : m.all6Locked = true) :
    m.axisym5Locked = true := by
  cases m; simp_all [all6Locked, axisym5Locked]

end DOFMask

/-- Workholding seating modes after setup entry or `reclamp`. -/
inductive WorkholdingSeat where
  | flatBedOrParallels     -- Seats bottom face flat: locks Z, Rx, Ry only (3 DOF)
  | toeClampsOnTable       -- Clamps onto table: locks Z, Rx, Ry only (3 DOF)
  | viseFixedJawOnly       -- Parallels + fixed jaw (no stop): locks Y, Z, Rx, Ry, Rz (5 DOF; X free)
  | viseFixedJawWithStop   -- Parallels + fixed jaw + end stop: locks all 6 DOF
  | softJawPocket          -- Contoured soft-jaw pocket: locks all 6 DOF
  | dowelPinSubplate       -- Two dowel pins on flat subplate: locks all 6 DOF
  deriving DecidableEq, Repr

/-- Exact rigid-body DOFs constrained physically by workholding seating alone. -/
def seatDOF : WorkholdingSeat → DOFMask
  | .flatBedOrParallels   => ⟨false, false, true,  true, true, false⟩
  | .toeClampsOnTable     => ⟨false, false, true,  true, true, false⟩
  | .viseFixedJawOnly     => ⟨false, true,  true,  true, true, true⟩
  | .viseFixedJawWithStop => ⟨true,  true,  true,  true, true, true⟩
  | .softJawPocket        => ⟨true,  true,  true,  true, true, true⟩
  | .dowelPinSubplate     => ⟨true,  true,  true,  true, true, true⟩

/-- XY datum pickup clauses in ClearNC (`src/compiler_mill3.rs:322-326`, `validator.rs`). -/
inductive XYLocateMode where
  | none
  | singleEdgeX       -- Single X edge touch: locks X only
  | singleEdgeY       -- Single Y edge touch: locks Y only
  | bore              -- Single bore center: locks X, Y (leaves Z-rotation unlocked!)
  | boss              -- Single boss center: locks X, Y (leaves Z-rotation unlocked!)
  | corner            -- Two orthogonal edges (X and Y): locks X, Y
  | viseStop          -- End stop / X edge: locks X (pairs with fixed jaw)
  | twoHoles          -- 2-bore span + midpoint + G68 angle: locks X, Y, Rz
  | twoBosses         -- 2-boss span + midpoint + G68 angle: locks X, Y, Rz
  | twoSlots          -- 2-slot span + midpoint + G68 angle (v0.18.10): locks X, Y, Rz
  | rectPocket        -- Rectangular pocket walls: locks X, Y
  | slotCenter        -- Slot center: locks X, Y
  deriving DecidableEq, Repr

/-- Z-rotation datum clauses in ClearNC (`src/compiler_mill3.rs:327-331,458-463`, `validator.rs:7311-7324`). -/
inductive RotLocateMode where
  | noneAxisymmetric  -- Explicitly leaves Rz unlocked (`CNC-M14` blocks non-axisymmetric cuts)
  | fixedJaw          -- Workpiece seated flat against fixed vise jaw (locks Y, Rz)
  | edgeTwoPointG68   -- 2-point edge angle probe + G68 rotation (locks Rz)
  | slotAngleG68      -- 2-point slot wall angle probe + G68 rotation (locks Rz)
  | twoBoresG68       -- 2-bore center-to-center angle + G68 rotation (locks Rz)
  | twoBossesG68      -- 2-boss center-to-center angle + G68 rotation (locks Rz)
  | dowelPins         -- Two subplate dowel pins (locks X, Y, Rz)
  | softJawPocket     -- Machined contoured soft-jaw pocket (locks X, Y, Rz)
  deriving DecidableEq, Repr

/-- Z datum pickup clauses in ClearNC (`src/compiler_mill3.rs:332-336`). -/
inductive ZLocateMode where
  | none
  | freshFacedTop
  | probedSurface
  | parallelsBed
  | jawStep
  deriving DecidableEq, Repr

structure LocateDatumSpec where
  xy  : XYLocateMode
  rot : RotLocateMode
  z   : ZLocateMode
  deriving DecidableEq, Repr

def xyLocateDOF : XYLocateMode → DOFMask
  | .none        => DOFMask.empty
  | .singleEdgeX => ⟨true,  false, false, false, false, false⟩
  | .singleEdgeY => ⟨false, true,  false, false, false, false⟩
  | .bore        => ⟨true,  true,  false, false, false, false⟩
  | .boss        => ⟨true,  true,  false, false, false, false⟩
  | .corner      => ⟨true,  true,  false, false, false, false⟩
  | .viseStop    => ⟨true,  false, false, false, false, false⟩
  | .twoHoles    => ⟨true,  true,  false, false, false, true⟩
  | .twoBosses   => ⟨true,  true,  false, false, false, true⟩
  | .twoSlots    => ⟨true,  true,  false, false, false, true⟩
  | .rectPocket  => ⟨true,  true,  false, false, false, false⟩
  | .slotCenter  => ⟨true,  true,  false, false, false, false⟩

def rotLocateDOF : RotLocateMode → DOFMask
  | .noneAxisymmetric => DOFMask.empty
  | .fixedJaw         => ⟨false, true,  false, false, false, true⟩
  | .edgeTwoPointG68  => ⟨false, false, false, false, false, true⟩
  | .slotAngleG68     => ⟨false, false, false, false, false, true⟩
  | .twoBoresG68      => ⟨false, false, false, false, false, true⟩
  | .twoBossesG68     => ⟨false, false, false, false, false, true⟩
  | .dowelPins        => ⟨true,  true,  false, false, false, true⟩
  | .softJawPocket    => ⟨true,  true,  false, false, false, true⟩

def zLocateDOF : ZLocateMode → DOFMask
  | .none          => DOFMask.empty
  | .freshFacedTop => ⟨false, false, true, false, false, false⟩
  | .probedSurface => ⟨false, false, true, false, false, false⟩
  | .parallelsBed  => ⟨false, false, true, false, false, false⟩
  | .jawStep       => ⟨false, false, true, false, false, false⟩

def locateDOF (spec : LocateDatumSpec) : DOFMask :=
  ((xyLocateDOF spec.xy).union (rotLocateDOF spec.rot)).union (zLocateDOF spec.z)

/-- **Under-Constraint Theorem 1 (`CNC-M14`)**:
    Probing a single bore (`xy = bore`, `rot = noneAxisymmetric`, `z = probedSurface`)
    on a flat bed / toe-clamped table locks 5 DOFs (`X, Y, Z, Rx, Ry`) but leaves
    Z-rotation (`rz`) UNLOCKED — insufficient for non-axisymmetric cuts! -/
theorem single_bore_leaves_rz_unlocked :
    let m := (seatDOF .flatBedOrParallels).union
               (locateDOF ⟨.bore, .noneAxisymmetric, .probedSurface⟩)
    m.rz = false ∧ m.all6Locked = false ∧ m.axisym5Locked = true := by
  decide

/-- **Under-Constraint Theorem 2**:
    Probing a single X-edge on a flat bed leaves BOTH `Y` and `Z-rotation` unlocked. -/
theorem single_edge_leaves_y_and_rz_unlocked :
    let m := (seatDOF .flatBedOrParallels).union
               (locateDOF ⟨.singleEdgeX, .noneAxisymmetric, .probedSurface⟩)
    m.ty = false ∧ m.rz = false ∧ m.all6Locked = false := by
  decide

/-- **6-DOF Completeness Theorems**: All standard ClearNC multi-setup datum chains
    fully lock X, Y, Z, Rx, Ry, and Z-rotation. -/
theorem two_bores_g68_locks_all6 :
    ((seatDOF .flatBedOrParallels).union
      (locateDOF ⟨.twoHoles, .twoBoresG68, .probedSurface⟩)).all6Locked = true := by
  decide

theorem two_slots_locks_all6 :
    ((seatDOF .flatBedOrParallels).union
      (locateDOF ⟨.twoSlots, .noneAxisymmetric, .probedSurface⟩)).all6Locked = true := by
  decide

theorem bore_plus_edge_two_point_g68_locks_all6 :
    ((seatDOF .flatBedOrParallels).union
      (locateDOF ⟨.bore, .edgeTwoPointG68, .probedSurface⟩)).all6Locked = true := by
  decide

theorem vise_stop_fixed_jaw_locks_all6 :
    ((seatDOF .flatBedOrParallels).union
      (locateDOF ⟨.viseStop, .fixedJaw, .parallelsBed⟩)).all6Locked = true := by
  decide

theorem corner_fixed_jaw_locks_all6 :
    ((seatDOF .flatBedOrParallels).union
      (locateDOF ⟨.corner, .fixedJaw, .freshFacedTop⟩)).all6Locked = true := by
  decide

theorem dowel_pins_locks_all6 :
    ((seatDOF .toeClampsOnTable).union
      (locateDOF ⟨.none, .dowelPins, .probedSurface⟩)).all6Locked = true := by
  decide

theorem soft_jaw_pocket_locks_all6 :
    ((seatDOF .flatBedOrParallels).union
      (locateDOF ⟨.none, .softJawPocket, .jawStep⟩)).all6Locked = true := by
  decide

-- ----------------------------------------------------------------------------
-- Multi-Setup Workholding & Datum Lifecycle State Machine
-- ----------------------------------------------------------------------------

/-- A published datum feature created by a machining operation (`datum_tag`). -/
structure DatumRecord where
  tag            : String
  createdSetup   : Nat
  alive          : Bool   -- false once machined away by facing or a destructive cut
  buriedUnderTab : Bool   -- true in Op 2 before carrier tab is decked (`CNC-M13`)
  deriving DecidableEq, Repr

/-- Multi-setup validator state tracking datum provenance, accessibility, and 6-DOF locks. -/
structure SetupState where
  setupIdx         : Nat
  features         : List DatumRecord
  dof              : DOFMask
  hasOverhangTab   : Bool
  deckedToZero     : Bool
  seenPrecisionCut : Bool
  deriving DecidableEq, Repr

/-- Look up whether `tag` is an active, accessible feature published by an *earlier* setup. -/
def hasValidEarlierDatum (s : SetupState) (tag : String) : Prop :=
  ∃ r ∈ s.features,
    r.tag = tag ∧
    r.createdSetup < s.setupIdx ∧
    r.alive = true ∧
    r.buriedUnderTab = false

/-- Look up whether `tag` exists and is alive from an earlier setup (for `reclamp` seats). -/
def hasAliveEarlierDatum (s : SetupState) (tag : String) : Prop :=
  ∃ r ∈ s.features,
    r.tag = tag ∧
    r.createdSetup < s.setupIdx ∧
    r.alive = true

/-- Mark a list of datum tags as machined away (`alive := false`). -/
def markDestroyed (destroyed : List String) (feats : List DatumRecord) : List DatumRecord :=
  feats.map fun r => if r.tag ∈ destroyed then { r with alive := false } else r

/-- Facing off the carrier tab uncovers buried bores, while destroying any shallow tags in `destroyed`. -/
def applyFaceMill (destroyed : List String) (feats : List DatumRecord) : List DatumRecord :=
  feats.map fun r =>
    { r with
      alive := if r.tag ∈ destroyed then false else r.alive
      buriedUnderTab := false }

/-- Operations in ClearNC's multi-setup machining lifecycle. -/
inductive SetupOp where
  | beginSetup (seat : WorkholdingSeat) (overhangTab : Bool) (buriedTags : List String)
  | faceMill (destroyedTags : List String)
  | reclamp (reseatOnFinishedWalls : Bool) (newSeat : WorkholdingSeat) (seatRefs : List String)
  | locateDatum (spec : LocateDatumSpec) (refs : List String) (usesFinishedWall : Bool)
  | precisionCut (axisymmetric : Bool) (publishedTags : List String) (destroyedTags : List String)
  deriving DecidableEq, Repr

/-- Valid single-step transition enforcing ClearNC's `CNC-M10`, `CNC-M12`, `CNC-M13`, `CNC-M14`
    plus strict post-reclamp 6-DOF locking and destroyed-feature protection. -/
inductive StepValid : SetupState → SetupOp → SetupState → Prop where
  | beginSetup (s : SetupState) (seat : WorkholdingSeat) (overhangTab : Bool) (buriedTags : List String) :
      StepValid s (.beginSetup seat overhangTab buriedTags)
        { setupIdx := s.setupIdx + 1
          features := s.features.map fun r =>
            if r.tag ∈ buriedTags then { r with buriedUnderTab := true } else r
          dof := seatDOF seat
          hasOverhangTab := overhangTab
          deckedToZero := false
          seenPrecisionCut := false }

  | faceMill (s : SetupState) (destroyedTags : List String) :
      StepValid s (.faceMill destroyedTags)
        { s with
          features := applyFaceMill destroyedTags s.features
          deckedToZero := true }

  | reclamp (s : SetupState) (reseatWalls : Bool) (newSeat : WorkholdingSeat) (seatRefs : List String)
      (hOverhang : reseatWalls = true → s.hasOverhangTab = true → s.deckedToZero = true)
      (hRefs : ∀ tag ∈ seatRefs, hasAliveEarlierDatum s tag) :
      StepValid s (.reclamp reseatWalls newSeat seatRefs)
        { s with
          dof := seatDOF newSeat
          seenPrecisionCut := false }

  | locateDatum (s : SetupState) (spec : LocateDatumSpec) (refs : List String) (usesWall : Bool)
      (hOrder : s.seenPrecisionCut = false)
      (hRefs : ∀ tag ∈ refs, hasValidEarlierDatum s tag)
      (hWall : usesWall = true → s.hasOverhangTab = true → s.deckedToZero = true) :
      StepValid s (.locateDatum spec refs usesWall)
        { s with dof := s.dof.union (locateDOF spec) }

  | precisionCut (s : SetupState) (axisym : Bool) (pubTags destroyedTags : List String)
      (hLock : if axisym then s.dof.axisym5Locked = true else s.dof.all6Locked = true) :
      StepValid s (.precisionCut axisym pubTags destroyedTags)
        { s with
          features :=
            markDestroyed destroyedTags s.features ++
            pubTags.map (fun t => ⟨t, s.setupIdx, true, false⟩)
          seenPrecisionCut := true }

/-- Multi-step valid execution trace from initial state `s0` to final state `sn`. -/
inductive TraceValid : SetupState → List SetupOp → SetupState → Prop where
  | nil (s : SetupState) : TraceValid s [] s
  | cons {s0 s1 s2 : SetupState} {op : SetupOp} {ops : List SetupOp} :
      StepValid s0 op s1 → TraceValid s1 ops s2 → TraceValid s0 (op :: ops) s2

/-- Helper: `TraceValid` splits cleanly at any intermediate point. -/
theorem trace_append_inv {s0 s2 : SetupState} {ops1 ops2 : List SetupOp}
    (h : TraceValid s0 (ops1 ++ ops2) s2) :
    ∃ s1, TraceValid s0 ops1 s1 ∧ TraceValid s1 ops2 s2 := by
  induction ops1 generalizing s0 with
  | nil => exact ⟨s0, .nil s0, h⟩
  | cons op rest ih =>
    cases h with
    | cons hstep hrest =>
      obtain ⟨s1, h1, h2⟩ := ih hrest
      exact ⟨s1, .cons hstep h1, h2⟩

/-- Operations that can supply additional rigid-body DOF locks. -/
def locksMoreDOFs : SetupOp → Bool
  | .locateDatum .. => true
  | .beginSetup seat .. => (seatDOF seat).all6Locked
  | .reclamp _ seat .. => (seatDOF seat).all6Locked
  | .faceMill .. => false
  | .precisionCut .. => false

theorem unlocked_persists_without_relocate {s0 s1 : SetupState} {ops : List SetupOp}
    (ht : TraceValid s0 ops s1)
    (hunlocked : s0.dof.all6Locked = false)
    (hnoloc : ∀ op ∈ ops, locksMoreDOFs op = false) :
    s1.dof.all6Locked = false := by
  induction ht with
  | nil => exact hunlocked
  | @cons sa sb sc op rest hstep _ ih =>
    have hop : locksMoreDOFs op = false := hnoloc op (List.mem_cons_self ..)
    have hrest : ∀ o ∈ rest, locksMoreDOFs o = false :=
      fun o ho => hnoloc o (List.mem_cons_of_mem _ ho)
    cases hstep with
    | beginSetup seat _ _ =>
      simp [locksMoreDOFs] at hop
      exact ih hop hrest
    | faceMill _ =>
      exact ih hunlocked hrest
    | reclamp _ seat _ _ _ =>
      simp [locksMoreDOFs] at hop
      exact ih hop hrest
    | locateDatum _ _ _ _ _ _ =>
      simp [locksMoreDOFs] at hop
    | precisionCut _ _ _ _ =>
      exact ih hunlocked hrest

/-- **Multi-Setup Post-Reclamp Locking Soundness Theorem**:
    After ANY `reclamp` onto a non-self-locating fixture (e.g. flat bed / parallels /
    toe clamps / vise without stop, where `(seatDOF newSeat).all6Locked = false`),
    NO non-axisymmetric cutting operation can execute in any valid trace unless an
    intervening `locateDatum` (or self-locating reseat) locks all 6 DOFs (`X, Y, Z, Rx, Ry, Rz`). -/
theorem reclamp_requires_datum_lock_before_cut
    {s0 sf : SetupState} {pre mid post : List SetupOp}
    {reseatWalls : Bool} {newSeat : WorkholdingSeat} {seatRefs : List String}
    {pubTags destroyedTags : List String}
    (ht : TraceValid s0 (pre ++ [.reclamp reseatWalls newSeat seatRefs] ++ mid ++
                         [.precisionCut false pubTags destroyedTags] ++ post) sf)
    (hseat : (seatDOF newSeat).all6Locked = false) :
    ∃ op ∈ mid, locksMoreDOFs op = true := by
  have hgroup :
      pre ++ [.reclamp reseatWalls newSeat seatRefs] ++ mid ++
        [.precisionCut false pubTags destroyedTags] ++ post =
      pre ++ (.reclamp reseatWalls newSeat seatRefs ::
        (mid ++ (.precisionCut false pubTags destroyedTags :: post))) := by
    simp [List.append_assoc]
  rw [hgroup] at ht
  obtain ⟨s_before, _, h1⟩ := trace_append_inv ht
  cases h1 with
  | cons hrec h2 =>
    cases hrec with
    | reclamp _ _ _ _ _ =>
      obtain ⟨s_cut, hmid, h3⟩ := trace_append_inv h2
      cases h3 with
      | cons hcut _ =>
        cases hcut with
        | precisionCut _ _ _ hlock =>
          simp at hlock
          cases hany : mid.any locksMoreDOFs with
          | true =>
            exact List.any_eq_true.mp hany
          | false =>
            have hall : ∀ op ∈ mid, locksMoreDOFs op = false := by
              intro op hop
              have hnot := List.any_eq_false.mp hany op hop
              cases hv : locksMoreDOFs op <;> simp_all
            have hfalse := unlocked_persists_without_relocate hmid hseat hall
            rw [hfalse] at hlock
            cases hlock

/-- Helper: `applyFaceMill` sets `alive = false` for any matching destroyed tag. -/
theorem applyFaceMill_sets_dead (destroyed : List String) (feats : List DatumRecord)
    (r : DatumRecord) (hr : r ∈ applyFaceMill destroyed feats) (htag : r.tag ∈ destroyed) :
    r.alive = false := by
  unfold applyFaceMill at hr
  obtain ⟨r0, _, hEq⟩ := List.mem_map.mp hr
  by_cases h0 : r0.tag ∈ destroyed
  · simp [h0] at hEq
    subst hEq; rfl
  · simp [h0] at hEq
    subst hEq
    exact absurd htag h0

/-- Operations that do not re-publish `tag`. -/
def tagNeverRepublished (tag : String) : SetupOp → Prop
  | .precisionCut _ pubTags _ => tag ∉ pubTags
  | _ => True

/-- Once every record for `tag` is dead (`alive = false`), it stays dead until re-published. -/
theorem dead_tag_stays_dead {s0 s1 : SetupState} {ops : List SetupOp} {tag : String}
    (ht : TraceValid s0 ops s1)
    (hdead : ∀ r ∈ s0.features, r.tag = tag → r.alive = false)
    (hnorepub : ∀ op ∈ ops, tagNeverRepublished tag op) :
    ∀ r ∈ s1.features, r.tag = tag → r.alive = false := by
  induction ht with
  | nil => exact hdead
  | @cons sa sb sc op rest hstep _ ih =>
    have hop := hnorepub op (List.mem_cons_self ..)
    have hrest : ∀ o ∈ rest, tagNeverRepublished tag o :=
      fun o ho => hnorepub o (List.mem_cons_of_mem _ ho)
    apply ih _ hrest
    intro r hr htag
    cases hstep with
    | beginSetup _ _ buried =>
      obtain ⟨r0, hr0, hEq⟩ := List.mem_map.mp hr
      by_cases hb : r0.tag ∈ buried
      · simp [hb] at hEq; subst hEq; exact hdead r0 hr0 htag
      · simp [hb] at hEq; subst hEq; exact hdead r0 hr0 htag
    | faceMill destroyed =>
      obtain ⟨r0, hr0, hEq⟩ := List.mem_map.mp hr
      by_cases hd : r0.tag ∈ destroyed
      · simp [hd] at hEq; subst hEq; rfl
      · simp [hd] at hEq; subst hEq; exact hdead r0 hr0 htag
    | reclamp _ _ _ _ _ =>
      exact hdead r hr htag
    | locateDatum _ _ _ _ _ _ =>
      exact hdead r hr htag
    | precisionCut _ pubTags destroyed _ =>
      simp only [List.mem_append, List.mem_map] at hr
      rcases hr with hleft | ⟨t, htmem, hEq⟩
      · obtain ⟨r0, hr0, hEq⟩ := List.mem_map.mp hleft
        by_cases hd : r0.tag ∈ destroyed
        · simp [hd] at hEq; subst hEq; rfl
        · simp [hd] at hEq; subst hEq; exact hdead r0 hr0 htag
      · simp [tagNeverRepublished] at hop
        subst hEq
        exact absurd (htag ▸ htmem) hop

/-- **Datum Reference Soundness Theorem (`CNC-M10` / `CNC-M12` / `CNC-M13`)**:
    In ANY valid trace, if `locateDatum` probes `tag`:
    1. `tag` cannot be probed before it was created in an earlier setup (`createdSetup < setupIdx`),
    2. `tag` cannot be probed if it has been machined away (`alive = true`),
    3. `tag` cannot be probed while buried beneath an un-decked carrier tab (`buriedUnderTab = false`),
    4. `locateDatum` cannot follow a precision cutting op without an intervening `reclamp`. -/
theorem trace_locate_datum_soundness
    {s0 sf : SetupState} {pre post : List SetupOp}
    {spec : LocateDatumSpec} {refs : List String} {usesWall : Bool}
    (ht : TraceValid s0 (pre ++ [.locateDatum spec refs usesWall] ++ post) sf) :
    ∃ s_loc,
      TraceValid s0 pre s_loc ∧
      s_loc.seenPrecisionCut = false ∧
      (∀ tag ∈ refs, hasValidEarlierDatum s_loc tag) ∧
      (usesWall = true → s_loc.hasOverhangTab = true → s_loc.deckedToZero = true) := by
  have hgroup :
      pre ++ [.locateDatum spec refs usesWall] ++ post =
      pre ++ (.locateDatum spec refs usesWall :: post) := by
    simp [List.append_assoc]
  rw [hgroup] at ht
  obtain ⟨s_loc, hpre, hrest⟩ := trace_append_inv ht
  cases hrest with
  | cons hstep _ =>
    cases hstep with
    | locateDatum _ _ _ hOrder hRefs hWall =>
      exact ⟨s_loc, hpre, hOrder, hRefs, hWall⟩

/-- **Destroyed-Datum Impossibility Theorem**:
    If a `faceMill` machines away a datum feature `tag` (and no later op re-creates it),
    NO subsequent `locateDatum` in ANY valid trace can probe `tag`! -/
theorem cannot_probe_machined_away_datum
    {s0 sf : SetupState} {pre mid post : List SetupOp}
    {destroyedTags refs : List String} {tag : String}
    {spec : LocateDatumSpec} {usesWall : Bool}
    (ht : TraceValid s0 (pre ++ [.faceMill destroyedTags] ++ mid ++
                         [.locateDatum spec refs usesWall] ++ post) sf)
    (hdest : tag ∈ destroyedTags)
    (href : tag ∈ refs)
    (hnorepub : ∀ op ∈ mid, tagNeverRepublished tag op) :
    False := by
  have hgroup :
      pre ++ [.faceMill destroyedTags] ++ mid ++ [.locateDatum spec refs usesWall] ++ post =
      pre ++ (.faceMill destroyedTags :: (mid ++ (.locateDatum spec refs usesWall :: post))) := by
    simp [List.append_assoc]
  rw [hgroup] at ht
  obtain ⟨s_fm, _, h1⟩ := trace_append_inv ht
  cases h1 with
  | cons hstep h2 =>
    cases hstep with
    | faceMill _ =>
      obtain ⟨s_loc, hmid, h3⟩ := trace_append_inv h2
      have hdead_after_fm : ∀ r ∈ applyFaceMill destroyedTags s_fm.features,
          r.tag = tag → r.alive = false := by
        intro r hr htag
        exact applyFaceMill_sets_dead destroyedTags s_fm.features r hr (htag ▸ hdest)
      have hdead_at_loc := dead_tag_stays_dead hmid hdead_after_fm hnorepub
      cases h3 with
      | cons hloc _ =>
        cases hloc with
        | locateDatum _ _ _ _ hRefs _ =>
          obtain ⟨r, hr, htag, _, halive, _⟩ := hRefs tag href
          have hfalse := hdead_at_loc r hr htag
          rw [hfalse] at halive
          cases halive

/-- **Setup-Order Monotonicity**: Every datum present in `s.features` when starting from an
    empty feature list was genuinely published by an earlier step in the trace. -/
theorem feature_provenance {s0 sf : SetupState} {ops : List SetupOp}
    (ht : TraceValid s0 ops sf)
    (hinv : ∀ r ∈ s0.features, r.createdSetup ≤ s0.setupIdx) :
    ∀ r ∈ sf.features, r.createdSetup ≤ sf.setupIdx := by
  induction ht with
  | nil => exact hinv
  | @cons sa sb sc op rest hstep _ ih =>
    apply ih
    intro r hr
    cases hstep with
    | beginSetup _ _ buried =>
      obtain ⟨r0, hr0, hEq⟩ := List.mem_map.mp hr
      by_cases hb : r0.tag ∈ buried
      · simp [hb] at hEq; subst hEq; have h0 := hinv r0 hr0; simp only []; omega
      · simp [hb] at hEq; subst hEq; have h0 := hinv r0 hr0; simp only []; omega
    | faceMill destroyed =>
      obtain ⟨r0, hr0, hEq⟩ := List.mem_map.mp hr
      by_cases hd : r0.tag ∈ destroyed
      · simp [hd] at hEq; subst hEq; exact hinv r0 hr0
      · simp [hd] at hEq; subst hEq; exact hinv r0 hr0
    | reclamp _ _ _ _ _ => exact hinv r hr
    | locateDatum _ _ _ _ _ _ => exact hinv r hr
    | precisionCut _ pubTags destroyed _ =>
      simp only [List.mem_append, List.mem_map] at hr
      rcases hr with hleft | ⟨t, _, hEq⟩
      · obtain ⟨r0, hr0, hEq⟩ := List.mem_map.mp hleft
        by_cases hd : r0.tag ∈ destroyed
        · simp [hd] at hEq; subst hEq; exact hinv r0 hr0
        · simp [hd] at hEq; subst hEq; exact hinv r0 hr0
      · subst hEq; exact Nat.le_refl _

/-- No `locateDatum` can succeed before any earlier setup has published a feature. -/
theorem cannot_probe_before_feature_exists
    {s0 : SetupState} {spec : LocateDatumSpec} {refs : List String} {usesWall : Bool}
    {s1 : SetupState} {tag : String}
    (hempty : s0.features = [])
    (htag : tag ∈ refs)
    (hstep : StepValid s0 (.locateDatum spec refs usesWall) s1) :
    False := by
  cases hstep with
  | locateDatum _ _ _ _ hRefs _ =>
    obtain ⟨r, hr, _⟩ := hRefs tag htag
    rw [hempty] at hr
    cases hr

/-- Operations that reset the setup's `seenPrecisionCut` barrier (new setup or `reclamp`). -/
def resetsPrecisionBarrier : SetupOp → Bool
  | .beginSetup .. => true
  | .reclamp .. => true
  | _ => false

theorem seenPrecisionCut_persists {s0 s1 : SetupState} {ops : List SetupOp}
    (ht : TraceValid s0 ops s1)
    (hseen : s0.seenPrecisionCut = true)
    (hnoreset : ∀ op ∈ ops, resetsPrecisionBarrier op = false) :
    s1.seenPrecisionCut = true := by
  induction ht with
  | nil => exact hseen
  | @cons sa sb sc op rest hstep _ ih =>
    have hop : resetsPrecisionBarrier op = false := hnoreset op (List.mem_cons_self ..)
    have hrest : ∀ o ∈ rest, resetsPrecisionBarrier o = false :=
      fun o ho => hnoreset o (List.mem_cons_of_mem _ ho)
    cases hstep with
    | beginSetup _ _ _ => simp [resetsPrecisionBarrier] at hop
    | faceMill _ => exact ih hseen hrest
    | reclamp _ _ _ _ _ => simp [resetsPrecisionBarrier] at hop
    | locateDatum _ _ _ _ _ _ => exact ih hseen hrest
    | precisionCut _ _ _ _ => exact ih rfl hrest

/-- **`CNC-M12` Ordering Theorem**: After any `precisionCut` in a setup, NO `locateDatum`
    can validly execute unless a `reclamp` or `beginSetup` occurred in between. -/
theorem cannot_locate_after_precision_without_reclamp
    {s0 sf : SetupState} {pre mid post : List SetupOp}
    {axisym : Bool} {pubTags destroyedTags refs : List String}
    {spec : LocateDatumSpec} {usesWall : Bool}
    (ht : TraceValid s0 (pre ++ [.precisionCut axisym pubTags destroyedTags] ++ mid ++
                         [.locateDatum spec refs usesWall] ++ post) sf) :
    ∃ op ∈ mid, resetsPrecisionBarrier op = true := by
  have hgroup :
      pre ++ [.precisionCut axisym pubTags destroyedTags] ++ mid ++
        [.locateDatum spec refs usesWall] ++ post =
      pre ++ (.precisionCut axisym pubTags destroyedTags ::
        (mid ++ (.locateDatum spec refs usesWall :: post))) := by
    simp [List.append_assoc]
  rw [hgroup] at ht
  obtain ⟨s_before, _, h1⟩ := trace_append_inv ht
  cases h1 with
  | cons hcut h2 =>
    cases hcut with
    | precisionCut _ _ _ _ =>
      obtain ⟨s_loc, hmid, h3⟩ := trace_append_inv h2
      cases h3 with
      | cons hloc _ =>
        cases hloc with
        | locateDatum _ _ _ hOrder _ _ =>
          cases hany : mid.any resetsPrecisionBarrier with
          | true => exact List.any_eq_true.mp hany
          | false =>
            have hall : ∀ op ∈ mid, resetsPrecisionBarrier op = false := by
              intro op hop
              have hnot := List.any_eq_false.mp hany op hop
              cases hv : resetsPrecisionBarrier op <;> simp_all
            have htrue := seenPrecisionCut_persists hmid rfl hall
            rw [htrue] at hOrder
            cases hOrder

/-- Concrete non-vacuity witness: a valid 2-setup ClearNC workflow
    (Op 1 vise with stop cuts & publishes `bore_a` + `bore_b` -> Op 2 flips onto flat bed with
    carrier tab -> `faceMill` decks tab -> `reclamp` onto parallels -> `locateDatum` probes
    2 bores with G68 rotation -> non-axisymmetric `precisionCut` executes cleanly). -/
def initialSetupState : SetupState :=
  { setupIdx := 0
    features := []
    dof := DOFMask.empty
    hasOverhangTab := false
    deckedToZero := false
    seenPrecisionCut := false }

def sampleTwoSetupTrace : List SetupOp :=
  [ .beginSetup .viseFixedJawWithStop false [],
    .precisionCut false ["bore_a", "bore_b"] [],
    .beginSetup .flatBedOrParallels true ["bore_a", "bore_b"],
    .faceMill [],
    .reclamp true .flatBedOrParallels ["bore_a", "bore_b"],
    .locateDatum ⟨.twoHoles, .twoBoresG68, .probedSurface⟩ ["bore_a", "bore_b"] true,
    .precisionCut false ["op2_pocket"] [] ]

theorem sampleTwoSetupTrace_valid :
    ∃ sf, TraceValid initialSetupState sampleTwoSetupTrace sf := by
  apply Exists.intro
  apply TraceValid.cons (StepValid.beginSetup ..)
  apply TraceValid.cons (StepValid.precisionCut _ _ _ _ (by decide))
  apply TraceValid.cons (StepValid.beginSetup ..)
  apply TraceValid.cons (StepValid.faceMill ..)
  apply TraceValid.cons
  · apply StepValid.reclamp
    · intro _ _; rfl
    · intro tag htag
      simp only [List.mem_cons, List.not_mem_nil, or_false] at htag
      rcases htag with rfl | rfl
      · exact ⟨⟨"bore_a", 1, true, false⟩, by simp [applyFaceMill, markDestroyed, initialSetupState], rfl, by decide, rfl⟩
      · exact ⟨⟨"bore_b", 1, true, false⟩, by simp [applyFaceMill, markDestroyed, initialSetupState], rfl, by decide, rfl⟩
  apply TraceValid.cons
  · apply StepValid.locateDatum
    · rfl
    · intro tag htag
      simp only [List.mem_cons, List.not_mem_nil, or_false] at htag
      rcases htag with rfl | rfl
      · exact ⟨⟨"bore_a", 1, true, false⟩, by simp [applyFaceMill, markDestroyed, initialSetupState], rfl, by decide, rfl, rfl⟩
      · exact ⟨⟨"bore_b", 1, true, false⟩, by simp [applyFaceMill, markDestroyed, initialSetupState], rfl, by decide, rfl, rfl⟩
    · intro _ _; rfl
  apply TraceValid.cons (StepValid.precisionCut _ _ _ _ (by decide))
  exact TraceValid.nil _

end MultiSetupDatumLocking

-- ============================================================================
-- SECTION 3: 3D / 5-AXIS TILTED WORK-PLANE & SAFE-RETRACT GEOMETRY
-- ============================================================================

section TiltedWorkPlaneAndRetract

/-- Minimal self-contained commutative ring typeclass (zero Mathlib dependency).
    Instantiated for both `Int` (all 10 ClearNC setup flips) and `Rat`
    (exact tilted 5-axis Pythagorean work-plane rotations). -/
class CommRing (α : Type) where
  zero : α
  one  : α
  add  : α → α → α
  neg  : α → α
  mul  : α → α → α
  add_assoc : ∀ a b c : α, add (add a b) c = add a (add b c)
  add_comm  : ∀ a b : α, add a b = add b a
  zero_add  : ∀ a : α, add zero a = a
  add_neg   : ∀ a : α, add a (neg a) = zero
  mul_assoc : ∀ a b c : α, mul (mul a b) c = mul a (mul b c)
  mul_comm  : ∀ a b : α, mul a b = mul b a
  one_mul   : ∀ a : α, mul one a = a
  left_distrib : ∀ a b c : α, mul a (add b c) = add (mul a b) (mul a c)

class OrderedCommRing (α : Type) extends CommRing α where
  lt : α → α → Prop
  le : α → α → Prop
  add_lt_add_left : ∀ a b c : α, lt a b → lt (add c a) (add c b)
  le_lt_trans : ∀ a b c : α, le a b → lt b c → lt a c

instance : CommRing Int where
  zero := 0
  one := 1
  add := (· + ·)
  neg := (- ·)
  mul := (· * ·)
  add_assoc := Int.add_assoc
  add_comm := Int.add_comm
  zero_add := Int.zero_add
  add_neg := Int.add_right_neg
  mul_assoc := Int.mul_assoc
  mul_comm := Int.mul_comm
  one_mul := Int.one_mul
  left_distrib := Int.mul_add

instance : OrderedCommRing Int where
  lt := (· < ·)
  le := (· ≤ ·)
  add_lt_add_left := fun _ _ _ h => Int.add_lt_add_left h _
  le_lt_trans := fun _ _ _ h1 h2 => Int.lt_of_le_of_lt h1 h2

instance : CommRing Rat where
  zero := 0
  one := 1
  add := (· + ·)
  neg := (- ·)
  mul := (· * ·)
  add_assoc := Rat.add_assoc
  add_comm := Rat.add_comm
  zero_add := Rat.zero_add
  add_neg := Rat.add_neg_cancel
  mul_assoc := Rat.mul_assoc
  mul_comm := Rat.mul_comm
  one_mul := Rat.one_mul
  left_distrib := Rat.mul_add

instance : OrderedCommRing Rat where
  lt := (· < ·)
  le := (· ≤ ·)
  add_lt_add_left := fun a b c h => by
    change c + a < c + b
    rw [Rat.add_comm c a, Rat.add_comm c b]
    exact Rat.add_lt_add_right.mpr h
  le_lt_trans := fun _ _ _ h1 h2 => by grind

section RingAlgebra

variable {α : Type} [R : CommRing α]

private def rsub (a b : α) : α := R.add a (R.neg b)

private theorem radd_zero (a : α) : R.add a R.zero = a := by
  rw [R.add_comm, R.zero_add]

private theorem rneg_add (a : α) : R.add (R.neg a) a = R.zero := by
  rw [R.add_comm, R.add_neg]

private theorem rmul_one (a : α) : R.mul a R.one = a := by
  rw [R.mul_comm, R.one_mul]

private theorem rright_distrib (a b c : α) :
    R.mul (R.add a b) c = R.add (R.mul a c) (R.mul b c) := by
  rw [R.mul_comm, R.left_distrib, R.mul_comm c a, R.mul_comm c b]

private theorem radd_left_cancel {a b c : α} (h : R.add a b = R.add a c) : b = c := by
  have h1 := congrArg (R.add (R.neg a)) h
  rw [← R.add_assoc, ← R.add_assoc, rneg_add, R.zero_add, R.zero_add] at h1
  exact h1

private theorem rzero_mul (a : α) : R.mul R.zero a = R.zero := by
  have h : R.add (R.mul R.zero a) (R.mul R.zero a) = R.add (R.mul R.zero a) R.zero := by
    rw [← rright_distrib, R.zero_add, radd_zero]
  exact radd_left_cancel h

private theorem rmul_zero (a : α) : R.mul a R.zero = R.zero := by
  rw [R.mul_comm, rzero_mul]

private theorem rneg_mul (a b : α) : R.mul (R.neg a) b = R.neg (R.mul a b) := by
  apply radd_left_cancel (a := R.mul a b)
  rw [← rright_distrib, R.add_neg, rzero_mul, R.add_neg]

private theorem rmul_neg (a b : α) : R.mul a (R.neg b) = R.neg (R.mul a b) := by
  rw [R.mul_comm, rneg_mul, R.mul_comm]

private theorem rneg_neg (a : α) : R.neg (R.neg a) = a := by
  apply radd_left_cancel (a := R.neg a)
  rw [R.add_neg, rneg_add]

private theorem rneg_zero : R.neg (R.zero : α) = R.zero := by
  apply radd_left_cancel (a := R.zero)
  rw [R.add_neg, R.zero_add]

private theorem radd_sub_cancel (a b : α) : rsub (R.add a b) a = b := by
  unfold rsub
  rw [R.add_comm a b, R.add_assoc, R.add_neg, radd_zero]

private theorem radd_sub_cancel_right (a b : α) : R.add a (rsub b a) = b := by
  unfold rsub
  rw [R.add_comm b (R.neg a), ← R.add_assoc, R.add_neg, R.zero_add]

private theorem radd4_swap (a b c d : α) :
    R.add (R.add a b) (R.add c d) = R.add (R.add a c) (R.add b d) := by
  rw [R.add_assoc a b (R.add c d), ← R.add_assoc b c d, R.add_comm b c,
      R.add_assoc c b d, ← R.add_assoc a c (R.add b d)]

private theorem radd6_swap (a1 b1 a2 b2 a3 b3 : α) :
    R.add (R.add (R.add a1 b1) (R.add a2 b2)) (R.add a3 b3) =
      R.add (R.add (R.add a1 a2) a3) (R.add (R.add b1 b2) b3) := by
  rw [radd4_swap a1 b1 a2 b2, radd4_swap (R.add a1 a2) (R.add b1 b2) a3 b3]

/-- 3D vector over any commutative ring `α`. -/
structure Vec3 (α : Type) where
  x : α
  y : α
  z : α
  deriving DecidableEq, Repr

namespace Vec3

def zero [CommRing α] : Vec3 α := ⟨R.zero, R.zero, R.zero⟩
def e1 [CommRing α] : Vec3 α := ⟨R.one, R.zero, R.zero⟩
def e2 [CommRing α] : Vec3 α := ⟨R.zero, R.one, R.zero⟩
def e3 [CommRing α] : Vec3 α := ⟨R.zero, R.zero, R.one⟩

def add [CommRing α] (a b : Vec3 α) : Vec3 α :=
  ⟨R.add a.x b.x, R.add a.y b.y, R.add a.z b.z⟩

def sub [CommRing α] (a b : Vec3 α) : Vec3 α :=
  ⟨rsub a.x b.x, rsub a.y b.y, rsub a.z b.z⟩

def smul [CommRing α] (s : α) (v : Vec3 α) : Vec3 α :=
  ⟨R.mul s v.x, R.mul s v.y, R.mul s v.z⟩

def dot [CommRing α] (a b : Vec3 α) : α :=
  R.add (R.add (R.mul a.x b.x) (R.mul a.y b.y)) (R.mul a.z b.z)

def cross [CommRing α] (a b : Vec3 α) : Vec3 α :=
  ⟨rsub (R.mul a.y b.z) (R.mul a.z b.y),
   rsub (R.mul a.z b.x) (R.mul a.x b.z),
   rsub (R.mul a.x b.y) (R.mul a.y b.x)⟩

theorem add_sub_cancel (a b : Vec3 α) : Vec3.sub (Vec3.add a b) a = b := by
  cases a; cases b
  simp only [Vec3.add, Vec3.sub, radd_sub_cancel]

theorem add_sub_cancel_right (a b : Vec3 α) : Vec3.add a (Vec3.sub b a) = b := by
  cases a; cases b
  simp only [Vec3.add, Vec3.sub, radd_sub_cancel_right]

theorem sub_add_eq (a b c : Vec3 α) :
    Vec3.sub (Vec3.add a b) c = Vec3.add (Vec3.sub a c) b := by
  cases a; cases b; cases c
  simp only [Vec3.add, Vec3.sub, rsub]
  congr 1
  · rw [R.add_assoc, R.add_comm _ (R.neg _), ← R.add_assoc]
  · rw [R.add_assoc, R.add_comm _ (R.neg _), ← R.add_assoc]
  · rw [R.add_assoc, R.add_comm _ (R.neg _), ← R.add_assoc]

theorem dot_comm (a b : Vec3 α) : Vec3.dot a b = Vec3.dot b a := by
  cases a with | mk ax ay az =>
  cases b with | mk bx by_ bz =>
  simp only [Vec3.dot]
  rw [R.mul_comm ax bx, R.mul_comm ay by_, R.mul_comm az bz]

theorem dot_add_left (a b c : Vec3 α) :
    Vec3.dot (Vec3.add a b) c = R.add (Vec3.dot a c) (Vec3.dot b c) := by
  cases a; cases b; cases c
  simp only [Vec3.dot, Vec3.add, rright_distrib]
  exact radd6_swap _ _ _ _ _ _

theorem dot_smul_left (s : α) (a b : Vec3 α) :
    Vec3.dot (Vec3.smul s a) b = R.mul s (Vec3.dot a b) := by
  cases a; cases b
  simp only [Vec3.dot, Vec3.smul, R.left_distrib, R.mul_assoc]

end Vec3

/-- 3×3 matrix stored by column basis vectors `(u, v, w)`, matching
    `src/compiler_mill5.rs::work_plane_basis` (`(u, v, w)` where `w` is the unit tool axis). -/
structure Mat3 (α : Type) where
  u : Vec3 α
  v : Vec3 α
  w : Vec3 α
  deriving DecidableEq, Repr

namespace Mat3

def id [CommRing α] : Mat3 α := ⟨Vec3.e1, Vec3.e2, Vec3.e3⟩

/-- Matrix-vector product `M * p = p.x * u + p.y * v + p.z * w`
    (exact linear part of `src/compiler_mill5.rs::transform_pt`). -/
def mulVec [CommRing α] (M : Mat3 α) (p : Vec3 α) : Vec3 α :=
  Vec3.add (Vec3.add (Vec3.smul p.x M.u) (Vec3.smul p.y M.v)) (Vec3.smul p.z M.w)

/-- Matrix-matrix multiplication `M1 * M2 = [M1*u2, M1*v2, M1*w2]`. -/
def mul [CommRing α] (M1 M2 : Mat3 α) : Mat3 α :=
  ⟨M1.mulVec M2.u, M1.mulVec M2.v, M1.mulVec M2.w⟩

/-- Transpose `M^T`: columns of `M^T` are the rows of `M`. -/
def transpose [CommRing α] (M : Mat3 α) : Mat3 α :=
  ⟨⟨M.u.x, M.v.x, M.w.x⟩,
   ⟨M.u.y, M.v.y, M.w.y⟩,
   ⟨M.u.z, M.v.z, M.w.z⟩⟩

/-- Determinant `det M = u · (v × w)` (signed volume / handedness). -/
def det [CommRing α] (M : Mat3 α) : α :=
  Vec3.dot M.u (Vec3.cross M.v M.w)

/-- Exact algebraic orthonormality (`M^T * M = I` and `M * M^T = I`). -/
def IsOrthonormal [CommRing α] (M : Mat3 α) : Prop :=
  M.transpose.mul M = Mat3.id ∧ M.mul M.transpose = Mat3.id

/-- Exact special orthogonal group `SO(3)`: orthonormal AND right-handed (`det = +1`, no mirror/flip). -/
def IsSO3 [CommRing α] (M : Mat3 α) : Prop :=
  M.IsOrthonormal ∧ M.det = R.one

theorem mulVec_id (p : Vec3 α) : (Mat3.id : Mat3 α).mulVec p = p := by
  cases p
  simp only [Mat3.id, Mat3.mulVec, Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
             rmul_one, rmul_zero, radd_zero, R.zero_add]

theorem mul_id_left (M : Mat3 α) : (Mat3.id : Mat3 α).mul M = M := by
  cases M
  simp only [Mat3.mul, mulVec_id]

theorem mul_id_right (M : Mat3 α) : M.mul (Mat3.id : Mat3 α) = M := by
  cases M with | mk u v w =>
  cases u; cases v; cases w
  simp only [Mat3.mul, Mat3.id, Mat3.mulVec, Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
             R.one_mul, rzero_mul, radd_zero, R.zero_add]

theorem transpose_transpose (M : Mat3 α) : M.transpose.transpose = M := by
  cases M with | mk u v w =>
  cases u; cases v; cases w
  rfl

theorem transpose_mulVec_eq_dots (M : Mat3 α) (g : Vec3 α) :
    M.transpose.mulVec g = ⟨Vec3.dot M.u g, Vec3.dot M.v g, Vec3.dot M.w g⟩ := by
  cases M with | mk u v w =>
  cases u with | mk ux uy uz =>
  cases v with | mk vx vy vz =>
  cases w with | mk wx wy wz =>
  cases g with | mk gx gy gz =>
  simp only [Mat3.transpose, Mat3.mulVec, Vec3.smul, Vec3.add, Vec3.dot]
  congr 1
  · rw [R.mul_comm gx ux, R.mul_comm gy uy, R.mul_comm gz uz]
  · rw [R.mul_comm gx vx, R.mul_comm gy vy, R.mul_comm gz vz]
  · rw [R.mul_comm gx wx, R.mul_comm gy wy, R.mul_comm gz wz]

/-- `M^T * M` has entries equal to pairwise dot products of columns `(u, v, w)`. -/
theorem transpose_mul_eq_gram (M : Mat3 α) :
    M.transpose.mul M =
      ⟨⟨Vec3.dot M.u M.u, Vec3.dot M.v M.u, Vec3.dot M.w M.u⟩,
       ⟨Vec3.dot M.u M.v, Vec3.dot M.v M.v, Vec3.dot M.w M.v⟩,
       ⟨Vec3.dot M.u M.w, Vec3.dot M.v M.w, Vec3.dot M.w M.w⟩⟩ := by
  simp only [Mat3.mul, transpose_mulVec_eq_dots]

theorem isOrthonormal_dots {M : Mat3 α} (h : M.IsOrthonormal) :
    Vec3.dot M.u M.u = R.one ∧ Vec3.dot M.v M.v = R.one ∧ Vec3.dot M.w M.w = R.one ∧
    Vec3.dot M.u M.v = R.zero ∧ Vec3.dot M.u M.w = R.zero ∧ Vec3.dot M.v M.w = R.zero := by
  have hgram := h.1
  rw [transpose_mul_eq_gram] at hgram
  simp only [Mat3.id, Vec3.e1, Vec3.e2, Vec3.e3, Mat3.mk.injEq, Vec3.mk.injEq] at hgram
  exact ⟨hgram.1.1, hgram.2.1.2.1, hgram.2.2.2.2, hgram.2.1.1, hgram.2.2.1, hgram.2.2.2.1⟩

/-- Linearity of `mulVec` over `Vec3.add` and `Vec3.smul`. -/
theorem mulVec_add (M : Mat3 α) (p q : Vec3 α) :
    M.mulVec (Vec3.add p q) = Vec3.add (M.mulVec p) (M.mulVec q) := by
  cases M with | mk u v w =>
  cases u; cases v; cases w; cases p; cases q
  simp only [Mat3.mulVec, Vec3.add, Vec3.smul, rright_distrib]
  congr 1 <;> exact radd6_swap _ _ _ _ _ _

theorem mulVec_smul (M : Mat3 α) (s : α) (p : Vec3 α) :
    M.mulVec (Vec3.smul s p) = Vec3.smul s (M.mulVec p) := by
  cases M with | mk u v w =>
  cases u; cases v; cases w; cases p
  simp only [Mat3.mulVec, Vec3.add, Vec3.smul, R.left_distrib, R.mul_assoc]

/-- Action of matrix product equals composition of linear maps: `(M1 * M2) * p = M1 * (M2 * p)`. -/
theorem mul_mulVec (M1 M2 : Mat3 α) (p : Vec3 α) :
    (M1.mul M2).mulVec p = M1.mulVec (M2.mulVec p) := by
  have hrhs : M1.mulVec (M2.mulVec p) =
      Vec3.add (Vec3.add (Vec3.smul p.x (M1.mulVec M2.u)) (Vec3.smul p.y (M1.mulVec M2.v)))
               (Vec3.smul p.z (M1.mulVec M2.w)) := by
    change M1.mulVec (Vec3.add (Vec3.add (Vec3.smul p.x M2.u) (Vec3.smul p.y M2.v))
                               (Vec3.smul p.z M2.w)) = _
    rw [mulVec_add, mulVec_add, mulVec_smul, mulVec_smul, mulVec_smul]
  rw [hrhs]
  rfl

theorem mul_assoc (M1 M2 M3 : Mat3 α) :
    (M1.mul M2).mul M3 = M1.mul (M2.mul M3) := by
  change Mat3.mk ((M1.mul M2).mulVec M3.u) ((M1.mul M2).mulVec M3.v) ((M1.mul M2).mulVec M3.w) =
         Mat3.mk (M1.mulVec (M2.mulVec M3.u)) (M1.mulVec (M2.mulVec M3.v)) (M1.mulVec (M2.mulVec M3.w))
  rw [mul_mulVec, mul_mulVec, mul_mulVec]

theorem dot_mulVec_transpose (M : Mat3 α) (a b : Vec3 α) :
    Vec3.dot a (M.mulVec b) = Vec3.dot (M.transpose.mulVec a) b := by
  rw [transpose_mulVec_eq_dots]
  have h1 : Vec3.dot a (M.mulVec b) = Vec3.dot (M.mulVec b) a := Vec3.dot_comm a (M.mulVec b)
  rw [h1]
  unfold Mat3.mulVec
  rw [Vec3.dot_add_left, Vec3.dot_add_left,
      Vec3.dot_smul_left, Vec3.dot_smul_left, Vec3.dot_smul_left]
  unfold Vec3.dot
  rw [R.mul_comm b.x _, R.mul_comm b.y _, R.mul_comm b.z _]

theorem transpose_mul (M1 M2 : Mat3 α) :
    (M1.mul M2).transpose = M2.transpose.mul M1.transpose := by
  have hentry : ∀ (A B : Mat3 α),
      (∀ i j : Vec3 α, Vec3.dot i (A.mulVec j) = Vec3.dot i (B.mulVec j)) → A = B := by
    intro A B h
    have hcol : ∀ j, A.mulVec j = B.mulVec j := by
      intro j
      have hx := h Vec3.e1 j
      have hy := h Vec3.e2 j
      have hz := h Vec3.e3 j
      cases hA : A.mulVec j; cases hB : B.mulVec j
      rw [hA, hB] at hx hy hz
      simp only [Vec3.dot, Vec3.e1, Vec3.e2, Vec3.e3, R.one_mul, rzero_mul,
                 radd_zero, R.zero_add] at hx hy hz
      rw [hx, hy, hz]
    have hu := hcol Vec3.e1
    have hv := hcol Vec3.e2
    have hw := hcol Vec3.e3
    cases A with | mk au av aw =>
    cases B with | mk bu bv bw =>
    cases au; cases av; cases aw; cases bu; cases bv; cases bw
    simp only [Mat3.mulVec, Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
               R.one_mul, rzero_mul, radd_zero, R.zero_add] at hu hv hw
    rw [hu, hv, hw]
  apply hentry
  intro i j
  rw [Vec3.dot_comm i ((M1.mul M2).transpose.mulVec j),
      ← dot_mulVec_transpose (M1.mul M2) j i, mul_mulVec,
      dot_mulVec_transpose M1, dot_mulVec_transpose M2, ← mul_mulVec,
      Vec3.dot_comm]

/-- **Orthonormality Preservation Under Composition**:
    Composing any two orthonormal 3D frames yields an orthonormal frame. -/
theorem isOrthonormal_mul {M1 M2 : Mat3 α}
    (h1 : M1.IsOrthonormal) (h2 : M2.IsOrthonormal) :
    (M1.mul M2).IsOrthonormal := by
  constructor
  · rw [transpose_mul, mul_assoc, ← mul_assoc M1.transpose M1 M2, h1.1, mul_id_left, h2.1]
  · rw [transpose_mul, mul_assoc, ← mul_assoc M2 M2.transpose M1.transpose, h2.2,
        mul_id_left, h1.2]

theorem isOrthonormal_transpose {M : Mat3 α} (h : M.IsOrthonormal) :
    M.transpose.IsOrthonormal := by
  exact ⟨by rw [transpose_transpose]; exact h.2, by rw [transpose_transpose]; exact h.1⟩

/-- Elementary rotation matrices matching `src/compiler_mill5.rs:32-44`
    (`Rx(A)`, `Ry(B)`, `Rz(C)` parameterized by exact `(c, s)` with `c² + s² = 1`). -/
def rotX (ca sa : α) : Mat3 α :=
  ⟨⟨R.one, R.zero, R.zero⟩,
   ⟨R.zero, ca, sa⟩,
   ⟨R.zero, R.neg sa, ca⟩⟩

def rotY (cb sb : α) : Mat3 α :=
  ⟨⟨cb, R.zero, R.neg sb⟩,
   ⟨R.zero, R.one, R.zero⟩,
   ⟨sb, R.zero, cb⟩⟩

def rotZ (cc sc : α) : Mat3 α :=
  ⟨⟨cc, sc, R.zero⟩,
   ⟨R.neg sc, cc, R.zero⟩,
   ⟨R.zero, R.zero, R.one⟩⟩

/-- ClearNC 5-axis work-plane basis `R = Rz(C) * Ry(B) * Rx(A)`,
    exact algebraic counterpart of `src/compiler_mill5.rs::work_plane_basis`. -/
def workPlaneBasis (ca sa cb sb cc sc : α) : Mat3 α :=
  (rotZ cc sc).mul ((rotY cb sb).mul (rotX ca sa))

/-- Exact `G68.2 I J K` Z-X-Z Euler basis `R = Rz(I) * Rx(J) * Rz(K)`,
    matching `src/compiler_mill5.rs::basis_from_euler_zxz`. -/
def eulerZXZBasis (ci si cj sj ck sk : α) : Mat3 α :=
  (rotZ ci si).mul ((rotX cj sj).mul (rotZ ck sk))

theorem rotX_isSO3 {ca sa : α} (h : R.add (R.mul ca ca) (R.mul sa sa) = R.one) :
    (rotX ca sa).IsSO3 := by
  have hcomm : R.add (R.mul sa sa) (R.mul ca ca) = R.one := by rw [R.add_comm]; exact h
  have h1 : R.add (R.mul ca sa) (R.neg (R.mul sa ca)) = R.zero := by
    rw [R.mul_comm sa ca, R.add_neg]
  have h2 : R.add (R.neg (R.mul sa ca)) (R.mul ca sa) = R.zero := by
    rw [R.mul_comm sa ca, rneg_add]
  have h3 : R.add (R.mul sa ca) (R.neg (R.mul ca sa)) = R.zero := by
    rw [R.mul_comm sa ca, R.add_neg]
  have h4 : R.add (R.neg (R.mul ca sa)) (R.mul sa ca) = R.zero := by
    rw [R.mul_comm sa ca, rneg_add]
  refine ⟨⟨?_, ?_⟩, ?_⟩
  · simp only [rotX, Mat3.transpose, Mat3.mul, Mat3.mulVec, Mat3.id,
               Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
               R.one_mul, rzero_mul, rmul_zero, radd_zero, R.zero_add,
               rneg_mul, rmul_neg, rneg_neg, rneg_zero, h, hcomm, h2, h4]
  · simp only [rotX, Mat3.transpose, Mat3.mul, Mat3.mulVec, Mat3.id,
               Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
               R.one_mul, rzero_mul, rmul_zero, radd_zero, R.zero_add,
               rneg_mul, rmul_neg, rneg_neg, rneg_zero, h, hcomm, h1, h3]
  · simp only [rotX, Mat3.det, Vec3.dot, Vec3.cross, rsub,
               R.one_mul, rzero_mul, radd_zero, rmul_neg, rneg_neg, h]

theorem rotY_isSO3 {cb sb : α} (h : R.add (R.mul cb cb) (R.mul sb sb) = R.one) :
    (rotY cb sb).IsSO3 := by
  have hcomm : R.add (R.mul sb sb) (R.mul cb cb) = R.one := by rw [R.add_comm]; exact h
  have h1 : R.add (R.mul cb sb) (R.neg (R.mul sb cb)) = R.zero := by
    rw [R.mul_comm sb cb, R.add_neg]
  have h2 : R.add (R.neg (R.mul cb sb)) (R.mul sb cb) = R.zero := by
    rw [R.mul_comm sb cb, rneg_add]
  have h3 : R.add (R.mul sb cb) (R.neg (R.mul cb sb)) = R.zero := by
    rw [R.mul_comm sb cb, R.add_neg]
  have h4 : R.add (R.neg (R.mul sb cb)) (R.mul cb sb) = R.zero := by
    rw [R.mul_comm sb cb, rneg_add]
  refine ⟨⟨?_, ?_⟩, ?_⟩
  · simp only [rotY, Mat3.transpose, Mat3.mul, Mat3.mulVec, Mat3.id,
               Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
               R.one_mul, rzero_mul, rmul_zero, radd_zero, R.zero_add,
               rneg_mul, rmul_neg, rneg_neg, rneg_zero, h, hcomm, h1, h3]
  · simp only [rotY, Mat3.transpose, Mat3.mul, Mat3.mulVec, Mat3.id,
               Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
               R.one_mul, rzero_mul, rmul_zero, radd_zero, R.zero_add,
               rneg_mul, rmul_neg, rneg_neg, rneg_zero, h, hcomm, h2, h4]
  · simp only [rotY, Mat3.det, Vec3.dot, Vec3.cross, rsub,
               R.one_mul, rzero_mul, rmul_zero, radd_zero, R.zero_add,
               rneg_mul, rmul_neg, rneg_neg, rneg_zero, h]

theorem rotZ_isSO3 {cc sc : α} (h : R.add (R.mul cc cc) (R.mul sc sc) = R.one) :
    (rotZ cc sc).IsSO3 := by
  have hcomm : R.add (R.mul sc sc) (R.mul cc cc) = R.one := by rw [R.add_comm]; exact h
  have h1 : R.add (R.mul cc sc) (R.neg (R.mul sc cc)) = R.zero := by
    rw [R.mul_comm sc cc, R.add_neg]
  have h2 : R.add (R.neg (R.mul cc sc)) (R.mul sc cc) = R.zero := by
    rw [R.mul_comm sc cc, rneg_add]
  have h3 : R.add (R.mul sc cc) (R.neg (R.mul cc sc)) = R.zero := by
    rw [R.mul_comm sc cc, R.add_neg]
  have h4 : R.add (R.neg (R.mul sc cc)) (R.mul cc sc) = R.zero := by
    rw [R.mul_comm sc cc, rneg_add]
  refine ⟨⟨?_, ?_⟩, ?_⟩
  · simp only [rotZ, Mat3.transpose, Mat3.mul, Mat3.mulVec, Mat3.id,
               Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
               R.one_mul, rzero_mul, rmul_zero, radd_zero, R.zero_add,
               rneg_mul, rmul_neg, rneg_neg, rneg_zero, h, hcomm, h2, h4]
  · simp only [rotZ, Mat3.transpose, Mat3.mul, Mat3.mulVec, Mat3.id,
               Vec3.e1, Vec3.e2, Vec3.e3, Vec3.smul, Vec3.add,
               R.one_mul, rzero_mul, rmul_zero, radd_zero, R.zero_add,
               rneg_mul, rmul_neg, rneg_neg, rneg_zero, h, hcomm, h1, h3]
  · simp only [rotZ, Mat3.det, Vec3.dot, Vec3.cross, rsub,
               rmul_one, rmul_zero, radd_zero, R.zero_add,
               rneg_neg, rneg_zero, h]

/-- **Exact G68.2 Z-X-Z Euler Equivalence for BC Planes** (`src/compiler_mill5.rs:57-58`):
    `Rz(C) * Ry(B) = Rz(C + 90°) * Rx(B) * Rz(-90°)`.
    Here `cos(C+90°) = -sin C`, `sin(C+90°) = cos C`, `cos(-90°) = 0`, `sin(-90°) = -1`. -/
theorem g68_2_bc_plane_equiv (cb sb cc sc : α) :
    (rotZ cc sc).mul (rotY cb sb) =
      eulerZXZBasis (R.neg sc) cc cb sb R.zero (R.neg R.one) := by
  simp only [rotZ, rotY, rotX, eulerZXZBasis, Mat3.mul, Mat3.mulVec, Vec3.smul, Vec3.add,
             R.one_mul, rmul_one, rzero_mul, rmul_zero, radd_zero, R.zero_add,
             rneg_mul, rmul_neg, rneg_neg, rneg_zero]

end Mat3

-- ----------------------------------------------------------------------------
-- Work-Plane Frame Transforms & Safe Tool-Axis Retract
-- ----------------------------------------------------------------------------

/-- A 3D work-plane frame `(origin, basis)` matching `src/compiler_mill5.rs::transform_pt`. -/
structure WorkPlaneFrame (α : Type) where
  origin : Vec3 α
  basis  : Mat3 α
  deriving DecidableEq, Repr

namespace WorkPlaneFrame

/-- Transform local work-plane coordinates `(lx, ly, lz)` into global workpiece coordinates:
    `origin + lx * u + ly * v + lz * w` (exact `src/compiler_mill5.rs:128-134`). -/
def localToGlobal (F : WorkPlaneFrame α) (p : Vec3 α) : Vec3 α :=
  Vec3.add F.origin (F.basis.mulVec p)

/-- Transform global workpiece coordinates back into local work-plane coordinates:
    `basis^T * (g - origin)`. -/
def globalToLocal (F : WorkPlaneFrame α) (g : Vec3 α) : Vec3 α :=
  F.basis.transpose.mulVec (Vec3.sub g F.origin)

/-- Compose two nested work-plane frames (`F1` applied after `F2`). -/
def compose (F1 F2 : WorkPlaneFrame α) : WorkPlaneFrame α :=
  ⟨F1.localToGlobal F2.origin, F1.basis.mul F2.basis⟩

/-- Signed clearance height of a global point `g` above the work plane along the tool axis `w`:
    `(g - origin) · w`. -/
def planeClearance (F : WorkPlaneFrame α) (g : Vec3 α) : α :=
  Vec3.dot (Vec3.sub g F.origin) F.basis.w

/-- Retract a global point `g` by distance `d` along the local tool axis `w`:
    `g + d * w` (matching `src/compiler_mill5.rs:281-285, 1075-1079`). -/
def retractAlongToolAxis (F : WorkPlaneFrame α) (g : Vec3 α) (d : α) : Vec3 α :=
  Vec3.add g (Vec3.smul d F.basis.w)

/-- **Exact Round-Trip Inversion (Local → Global → Local)** for any orthonormal work plane. -/
theorem globalToLocal_localToGlobal (F : WorkPlaneFrame α) (h : F.basis.IsOrthonormal) (p : Vec3 α) :
    F.globalToLocal (F.localToGlobal p) = p := by
  simp only [globalToLocal, localToGlobal, Vec3.add_sub_cancel, ← Mat3.mul_mulVec, h.1, Mat3.mulVec_id]

/-- **Exact Round-Trip Inversion (Global → Local → Global)** for any orthonormal work plane. -/
theorem localToGlobal_globalToLocal (F : WorkPlaneFrame α) (h : F.basis.IsOrthonormal) (g : Vec3 α) :
    F.localToGlobal (F.globalToLocal g) = g := by
  simp only [localToGlobal, globalToLocal, ← Mat3.mul_mulVec, h.2, Mat3.mulVec_id, Vec3.add_sub_cancel_right]

/-- Frame composition matches sequential coordinate transformation. -/
theorem compose_localToGlobal (F1 F2 : WorkPlaneFrame α) (p : Vec3 α) :
    (F1.compose F2).localToGlobal p = F1.localToGlobal (F2.localToGlobal p) := by
  simp only [compose, localToGlobal, Mat3.mul_mulVec, Mat3.mulVec_add]
  cases F1.origin; cases F1.basis.mulVec F2.origin; cases F1.basis.mulVec (F2.basis.mulVec p)
  simp only [Vec3.add, R.add_assoc]

/-- The signed clearance of any local point `(lx, ly, lz)` above the work plane is identically `lz`. -/
theorem planeClearance_localToGlobal (F : WorkPlaneFrame α) (h : F.basis.IsOrthonormal) (p : Vec3 α) :
    F.planeClearance (F.localToGlobal p) = p.z := by
  unfold planeClearance localToGlobal
  rw [Vec3.add_sub_cancel]
  have hd := Mat3.isOrthonormal_dots h
  simp only [Mat3.mulVec, Vec3.dot_add_left, Vec3.dot_smul_left]
  rw [hd.2.2.2.2.1, hd.2.2.2.2.2, hd.2.2.1, rmul_zero, rmul_zero, rmul_one, R.zero_add, R.zero_add]

/-- **Exact Retract Clearance Formula**:
    Retracting by distance `d` along the local tool axis `w` changes signed clearance
    above the work plane by identically `+d`, regardless of 5-axis tilt `(A, B, C)`. -/
theorem planeClearance_retract (F : WorkPlaneFrame α) (h : F.basis.IsOrthonormal)
    (g : Vec3 α) (d : α) :
    F.planeClearance (F.retractAlongToolAxis g d) = R.add (F.planeClearance g) d := by
  unfold planeClearance retractAlongToolAxis
  rw [Vec3.sub_add_eq, Vec3.dot_add_left, Vec3.dot_smul_left]
  have hd := Mat3.isOrthonormal_dots h
  rw [hd.2.2.1, rmul_one]

/-- **Zero Lateral Drift Theorem**:
    Retracting along `+d * w` produces ZERO lateral displacement along work-plane `u` or `v`
    (matching the pure `+tool_axis` retract invariant in `src/simulate_mill5.rs:1871`). -/
theorem retract_zero_lateral_drift (F : WorkPlaneFrame α) (h : F.basis.IsOrthonormal)
    (g : Vec3 α) (d : α) :
    Vec3.dot (Vec3.sub (F.retractAlongToolAxis g d) g) F.basis.u = R.zero ∧
    Vec3.dot (Vec3.sub (F.retractAlongToolAxis g d) g) F.basis.v = R.zero := by
  unfold retractAlongToolAxis
  rw [Vec3.add_sub_cancel, Vec3.dot_smul_left, Vec3.dot_smul_left]
  have hd := Mat3.isOrthonormal_dots h
  rw [Vec3.dot_comm F.basis.w F.basis.u, Vec3.dot_comm F.basis.w F.basis.v,
      hd.2.2.2.2.1, hd.2.2.2.2.2, rmul_zero]
  exact ⟨rfl, rfl⟩

end WorkPlaneFrame

end RingAlgebra

-- ----------------------------------------------------------------------------
-- Ordered Ring Safe-Retract Strict Clearance Theorems & Determinant Multiplicativity
-- ----------------------------------------------------------------------------

/-- **Strict Safe-Retract Theorem** (for any `OrderedCommRing α`, including `Int` and `Rat`):
    A positive retract distance `d > 0` along the local tool axis `w` STRICTLY INCREASES
    signed clearance above the work plane (can never plunge toward or into the part plane). -/
theorem retract_strictly_increases_clearance {α : Type} [O : OrderedCommRing α]
    (F : WorkPlaneFrame α) (h : F.basis.IsOrthonormal) (g : Vec3 α) (d : α)
    (hd : O.lt O.zero d) :
    O.lt (F.planeClearance g) (F.planeClearance (F.retractAlongToolAxis g d)) := by
  rw [WorkPlaneFrame.planeClearance_retract F h g d]
  have h1 := O.add_lt_add_left O.zero d (F.planeClearance g) hd
  rw [radd_zero] at h1
  exact h1

/-- If the tool is already at or above the work plane (`0 ≤ clearance`), any positive
    tool-axis retract keeps it strictly above the part plane (`0 < clearance`). -/
theorem retract_stays_above_part_plane {α : Type} [O : OrderedCommRing α]
    (F : WorkPlaneFrame α) (h : F.basis.IsOrthonormal) (g : Vec3 α) (d : α)
    (hclear : O.le O.zero (F.planeClearance g))
    (hd : O.lt O.zero d) :
    O.lt O.zero (F.planeClearance (F.retractAlongToolAxis g d)) :=
  O.le_lt_trans _ _ _ hclear (retract_strictly_increases_clearance F h g d hd)

/-- **3×3 Determinant Multiplicativity** over `Int` and `Rat`:
    `det (M1 * M2) = det M1 * det M2`. -/
theorem Mat3.det_mul_int (M1 M2 : Mat3 Int) :
    (M1.mul M2).det = M1.det * M2.det := by
  cases M1 with | mk u1 v1 w1 =>
  cases M2 with | mk u2 v2 w2 =>
  cases u1; cases v1; cases w1; cases u2; cases v2; cases w2
  simp only [Mat3.mul, Mat3.mulVec, Mat3.det, Vec3.dot, Vec3.cross, Vec3.add, Vec3.smul,
             rsub, CommRing.add, CommRing.mul, CommRing.neg]
  grind

theorem Mat3.det_mul_rat (M1 M2 : Mat3 Rat) :
    (M1.mul M2).det = M1.det * M2.det := by
  cases M1 with | mk u1 v1 w1 =>
  cases M2 with | mk u2 v2 w2 =>
  cases u1; cases v1; cases w1; cases u2; cases v2; cases w2
  simp only [Mat3.mul, Mat3.mulVec, Mat3.det, Vec3.dot, Vec3.cross, Vec3.add, Vec3.smul,
             rsub, CommRing.add, CommRing.mul, CommRing.neg]
  grind

/-- **SO(3) Closure Under Composition (Int & Rat)**:
    Composing any two right-handed orthonormal 3D transforms stays orthonormal AND
    strictly right-handed (`det = +1`, guaranteed no inadvertent mirror/flip). -/
theorem Mat3.isSO3_mul_int {M1 M2 : Mat3 Int} (h1 : M1.IsSO3) (h2 : M2.IsSO3) :
    (M1.mul M2).IsSO3 := by
  refine ⟨Mat3.isOrthonormal_mul h1.1 h2.1, ?_⟩
  rw [Mat3.det_mul_int, h1.2, h2.2]
  rfl

theorem Mat3.isSO3_mul_rat {M1 M2 : Mat3 Rat} (h1 : M1.IsSO3) (h2 : M2.IsSO3) :
    (M1.mul M2).IsSO3 := by
  refine ⟨Mat3.isOrthonormal_mul h1.1 h2.1, ?_⟩
  rw [Mat3.det_mul_rat, h1.2, h2.2]
  exact Rat.one_mul 1

/-- **Right-Hand Rule Theorem for `SO(3)` (`Int` & `Rat`)**:
    Every `SO(3)` work-plane basis satisfies `u × v = w` (tool axis `w` is strictly the
    right-handed normal to the local `(u, v)` machining plane). -/
theorem Mat3.isSO3_cross_uv_eq_w_int {M : Mat3 Int} (h : M.IsSO3) :
    Vec3.cross M.u M.v = M.w := by
  have htr : M.transpose.mulVec (Vec3.cross M.u M.v) = Vec3.e3 := by
    rw [Mat3.transpose_mulVec_eq_dots]
    have hdet : Vec3.dot M.w (Vec3.cross M.u M.v) = M.det := by
      cases M with | mk u v w =>
      cases u; cases v; cases w
      simp only [Mat3.det, Vec3.dot, Vec3.cross, rsub, CommRing.add, CommRing.mul, CommRing.neg]
      grind
    have hu0 : Vec3.dot M.u (Vec3.cross M.u M.v) = 0 := by
      cases M with | mk u v w =>
      cases u; cases v; cases w
      simp only [Vec3.dot, Vec3.cross, rsub, CommRing.add, CommRing.mul, CommRing.neg]
      grind
    have hv0 : Vec3.dot M.v (Vec3.cross M.u M.v) = 0 := by
      cases M with | mk u v w =>
      cases u; cases v; cases w
      simp only [Vec3.dot, Vec3.cross, rsub, CommRing.add, CommRing.mul, CommRing.neg]
      grind
    rw [hu0, hv0, hdet, h.2]
    rfl
  have hmul := congrArg M.mulVec htr
  rw [← Mat3.mul_mulVec, h.1.2, Mat3.mulVec_id] at hmul
  rw [hmul]
  cases M with | mk u v w =>
  cases u; cases v; cases w
  simp [Mat3.mulVec, Vec3.e3, Vec3.smul, Vec3.add, CommRing.zero, CommRing.one, CommRing.add, CommRing.mul]

theorem Mat3.isSO3_cross_uv_eq_w_rat {M : Mat3 Rat} (h : M.IsSO3) :
    Vec3.cross M.u M.v = M.w := by
  have htr : M.transpose.mulVec (Vec3.cross M.u M.v) = Vec3.e3 := by
    rw [Mat3.transpose_mulVec_eq_dots]
    have hdet : Vec3.dot M.w (Vec3.cross M.u M.v) = M.det := by
      cases M with | mk u v w =>
      cases u; cases v; cases w
      simp only [Mat3.det, Vec3.dot, Vec3.cross, rsub, CommRing.add, CommRing.mul, CommRing.neg]
      grind
    have hu0 : Vec3.dot M.u (Vec3.cross M.u M.v) = 0 := by
      cases M with | mk u v w =>
      cases u; cases v; cases w
      simp only [Vec3.dot, Vec3.cross, rsub, CommRing.add, CommRing.mul, CommRing.neg]
      grind
    have hv0 : Vec3.dot M.v (Vec3.cross M.u M.v) = 0 := by
      cases M with | mk u v w =>
      cases u; cases v; cases w
      simp only [Vec3.dot, Vec3.cross, rsub, CommRing.add, CommRing.mul, CommRing.neg]
      grind
    rw [hu0, hv0, hdet, h.2]
    rfl
  have hmul := congrArg M.mulVec htr
  rw [← Mat3.mul_mulVec, h.1.2, Mat3.mulVec_id] at hmul
  rw [hmul]
  cases M with | mk u v w =>
  cases u; cases v; cases w
  simp [Mat3.mulVec, Vec3.e3, Vec3.smul, Vec3.add, CommRing.zero, CommRing.one, CommRing.add, CommRing.mul]
  grind

/-- Composing two `SO(3)` work-plane frames preserves `SO(3)` (orthonormal & right-handed). -/
theorem WorkPlaneFrame.compose_isSO3_rat {F1 F2 : WorkPlaneFrame Rat}
    (h1 : F1.basis.IsSO3) (h2 : F2.basis.IsSO3) :
    (F1.compose F2).basis.IsSO3 :=
  Mat3.isSO3_mul_rat h1 h2

theorem WorkPlaneFrame.compose_isSO3_int {F1 F2 : WorkPlaneFrame Int}
    (h1 : F1.basis.IsSO3) (h2 : F2.basis.IsSO3) :
    (F1.compose F2).basis.IsSO3 :=
  Mat3.isSO3_mul_int h1 h2

/-- **ClearNC 5-Axis Work-Plane Basis Soundness (`work_plane_basis`)**:
    For ANY exact rational angles `(ca, sa), (cb, sb), (cc, sc)` on the unit circle,
    `R = Rz(C) * Ry(B) * Rx(A)` is an exact right-handed `SO(3)` rotation (`R^T R = I`,
    `R R^T = I`, `det R = 1`). -/
theorem workPlaneBasis_isSO3_rat {ca sa cb sb cc sc : Rat}
    (ha : ca * ca + sa * sa = 1)
    (hb : cb * cb + sb * sb = 1)
    (hc : cc * cc + sc * sc = 1) :
    (Mat3.workPlaneBasis ca sa cb sb cc sc).IsSO3 := by
  unfold Mat3.workPlaneBasis
  exact Mat3.isSO3_mul_rat (Mat3.rotZ_isSO3 hc)
    (Mat3.isSO3_mul_rat (Mat3.rotY_isSO3 hb) (Mat3.rotX_isSO3 ha))

-- ----------------------------------------------------------------------------
-- Concrete Non-Vacuity Witnesses: ClearNC's 10 Setup Flip Matrices (`src/motion.rs`)
-- & Exact Tilted Pythagorean 5-Axis Work-Plane (`Rat`)
-- ----------------------------------------------------------------------------

/-- All 10 canonical multi-setup flip modes from `src/motion.rs::flip_rotation_matrix`. -/
inductive SetupFlipMode where
  | none
  | flipFrontToBack
  | flipLeftToRight
  | standRightUp
  | standLeftUp
  | standFrontUp
  | standBackUp
  | turn90CW
  | turn90CCW
  | turn180
  deriving DecidableEq, Repr

/-- Exact column-vector `Mat3 Int` for all 10 ClearNC setup flip matrices
    (`src/motion.rs:507-531`, where column `j` is row-entry `[m[0][j], m[1][j], m[2][j]]`). -/
def flipMatrix : SetupFlipMode → Mat3 Int
  | .none            => ⟨⟨1, 0, 0⟩,  ⟨0, 1, 0⟩,  ⟨0, 0, 1⟩⟩
  | .flipFrontToBack => ⟨⟨1, 0, 0⟩,  ⟨0, -1, 0⟩, ⟨0, 0, -1⟩⟩
  | .flipLeftToRight => ⟨⟨-1, 0, 0⟩, ⟨0, 1, 0⟩,  ⟨0, 0, -1⟩⟩
  | .standRightUp    => ⟨⟨0, 0, -1⟩, ⟨0, 1, 0⟩,  ⟨1, 0, 0⟩⟩
  | .standLeftUp     => ⟨⟨0, 0, 1⟩,  ⟨0, 1, 0⟩,  ⟨-1, 0, 0⟩⟩
  | .standFrontUp    => ⟨⟨1, 0, 0⟩,  ⟨0, 0, 1⟩,  ⟨0, -1, 0⟩⟩
  | .standBackUp     => ⟨⟨1, 0, 0⟩,  ⟨0, 0, -1⟩, ⟨0, 1, 0⟩⟩
  | .turn90CW        => ⟨⟨0, 1, 0⟩,  ⟨-1, 0, 0⟩, ⟨0, 0, 1⟩⟩
  | .turn90CCW       => ⟨⟨0, -1, 0⟩, ⟨1, 0, 0⟩,  ⟨0, 0, 1⟩⟩
  | .turn180         => ⟨⟨-1, 0, 0⟩, ⟨0, -1, 0⟩, ⟨0, 0, 1⟩⟩

/-- **All 10 ClearNC multi-setup flip matrices are exact right-handed `SO(3)` rotations**
    (`R^T R = I`, `R R^T = I`, `det R = +1`). -/
theorem flipMatrix_isSO3 (f : SetupFlipMode) : (flipMatrix f).IsSO3 := by
  cases f <;> exact ⟨⟨by decide, by decide⟩, by decide⟩

/-- Any sequence of ClearNC multi-setup flips composes to an exact right-handed `SO(3)` rotation. -/
theorem flipMatrix_compose_isSO3 (f1 f2 : SetupFlipMode) :
    ((flipMatrix f1).mul (flipMatrix f2)).IsSO3 :=
  Mat3.isSO3_mul_int (flipMatrix_isSO3 f1) (flipMatrix_isSO3 f2)

/-- Concrete non-axis-aligned tilted 5-axis work plane over exact rationals `Rat`:
    Pythagorean angles `A = atan(3/4)` (`cos = 4/5, sin = 3/5`),
    `B = atan(5/12)` (`cos = 12/13, sin = 5/13`), `C = atan(8/15)` (`cos = 15/17, sin = 8/17`),
    at origin `(25, -10, 40)`. -/
def tiltedPlaneWitness : WorkPlaneFrame Rat :=
  { origin := ⟨25, -10, 40⟩
    basis  := Mat3.workPlaneBasis (4/5) (3/5) (12/13) (5/13) (15/17) (8/17) }

theorem tiltedPlaneWitness_isSO3 : tiltedPlaneWitness.basis.IsSO3 :=
  workPlaneBasis_isSO3_rat (by grind) (by grind) (by grind)

theorem tiltedPlaneWitness_retract_clears (g : Vec3 Rat) :
    tiltedPlaneWitness.planeClearance g <
      tiltedPlaneWitness.planeClearance (tiltedPlaneWitness.retractAlongToolAxis g 30) :=
  retract_strictly_increases_clearance tiltedPlaneWitness tiltedPlaneWitness_isSO3.1 g 30
    (show (0 : Rat) < 30 by grind)

end TiltedWorkPlaneAndRetract

end ClearNCProofs.Transforms
