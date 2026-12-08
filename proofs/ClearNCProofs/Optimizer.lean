/-
  ClearNC Tool-Change Batching Optimizer — Formal Specification & Machine-Checked Proofs
  ======================================================================================

  Pure Lean 4 (no Mathlib, zero `sorry`, zero custom `axiom`) formalization of ClearNC's
  barrier-segmented dependency-safe tool-change optimizer (`src/optimizer.rs`).

  Main Theorems Proved:
  1. Operation Conservation (Permutation):
     - `optimizeSetupOps_perm`, `optimizeSetup_perm`, `optimizeProgram_perm`
  2. Barrier & Work-Plane Preservation:
     - `optimizeSetupOps_filter_barriers` (exact barrier/strict sequence preserved)
     - `optimizeSetupOps_filter_hardBarriers` (exact hard-barrier sequence preserved)
     - `optimizeSetupOps_filter_strictSteps` (exact strict-step sequence preserved)
     - `barrier_exact_index` (every hard barrier & strict-step op stays at its exact original index!)
     - `no_crossing_barrier` (no op ever moves across a hard barrier or strict step)
     - `no_crossing_workPlane_change` (no op ever crosses a work-plane boundary)
  3. Dependency / Precedence Preservation:
     - `optimizeSetup_preserves_dep` (universal theorem for arbitrary `dep` predicate)
     - `mill3_hole_chain_preserved` (`spot_drill -> drill -> tap` etc. on shared XY)
     - `mill3_shared_contour_preserved` (`pocket -> rest_pocket -> profile_* -> edge_break`)
     - `mill3_rough_before_finish_preserved` (`level_rough/pocket -> surface_finish/sampled_surface`)
     - `mill3_pocket_before_floor_hole_preserved` (`pocket -> hole with z_top < 0`)
     - `lathe_od_sequence_preserved` (`turn_rough -> turn_finish -> od groove -> rear turn_rough`)
     - `lathe_id_sequence_preserved` (`center_drill -> drill -> bore_rough -> bore_finish -> tap`)
     - `lathe_shared_profile_preserved` (shared lathe profile order preserved)
     - `macro_instance_order_preserved` (intra-macro call order preserved)
  4. Tool-Change Efficiency & Monotonicity:
     - `scheduleRegion_toolChanges_le` (region monotonicity for any DAG & incoming tool)
     - `optimizeSetupOps_toolChanges_le` (global multi-chunk monotonicity for ANY DAG & barriers!)
     - `optimizeProgram_toolChanges_le` (whole-program monotonicity across all setups)
     - `scheduleRegion_independent_noReturn` (dependency-free greedy grouping never revisits a tool)
     - `scheduleRegion_independent_optimal` (exact global minimum over ALL permutations!)
  5. Strict Mode Identity:
     - `optimizeProgram_override_strict` (`override = some false` returns program unchanged)
     - `optimizeProgram_declared_strict` (`tool_order = strict` always respected, even with `some true`)
     - `optimizeSetupOps_all_strict_identity` (all-strict-step setup returned unchanged)
-/

namespace ClearNCProofs.Optimizer

-- ============================================================================
-- Section 1: Data Model (Mirroring `src/expander.rs` and `src/optimizer.rs`)
-- ============================================================================

/-- ClearNC machining flavors (`src/lib.rs`). -/
inductive Flavor where
  | mill3
  | lathe
  | mill5
  | millTurn
  deriving DecidableEq, Repr

/-- Tool-ordering policy (`tool_order: strict | batched`). -/
inductive ToolOrderPolicy where
  | strict
  | batched
  deriving DecidableEq, Repr

/-- Lathe operation side (`side: od | id`). -/
inductive Side where
  | od
  | id
  deriving DecidableEq, Repr

/-- ClearNC operation kinds modeled directly from `src/optimizer.rs`. -/
inductive OpKind where
  -- Hard barriers (`is_hard_barrier`, lines 150-165)
  | clampSwap
  | tailstock
  | datumPickup
  | reclamp
  | locateDatum
  | barStop
  | checkTool
  | face
  | faceMill
  | partOff
  | sampled5Axis
  -- Non-cutting auxiliary op
  | dwell
  -- Mill hole operations
  | spotDrill
  | drill
  | countersink
  | ream
  | bore
  | tap
  -- Mill 2.5D / 3D operations
  | pocket
  | restPocket
  | levelRough
  | surfaceFinish
  | sampledSurface
  | rawToolpath
  | profileInside
  | profileOutside
  | edgeBreak
  -- Lathe operations
  | turnRough
  | turnFinish
  | groove
  | thread
  | cornerBreak
  | centerDrill
  | boreRough
  | boreFinish
  -- Any other operation kind
  | other (name : String)
  deriving DecidableEq, Repr

/-- Quantized 2D hole coordinate in 0.01 mm units (`(px * 100.0).round() as i64`). -/
structure Point2D where
  x100 : Int
  y100 : Int
  deriving DecidableEq, Repr

/-- Quantized transformed line path endpoints in 0.01 mm units (`src/optimizer.rs` lines 292-304). -/
structure LinePathKey where
  x1 : Int
  y1 : Int
  x2 : Int
  y2 : Int
  deriving DecidableEq, Repr

/-- Flattened operation with extracted metadata (`FlatOp` + `OpMeta` in `src/optimizer.rs`). -/
structure FlatOp where
  kind : OpKind
  tool : Option String := none
  fromTool : Option String := none
  stepIndex : Nat := 0
  stepStrict : Bool := false
  workPlane : Option String := none
  transformLabel : String := ""
  macroTrace : List String := []
  holePts : List Point2D := []
  contours : List String := []
  profile : Option String := none
  side : Option Side := none
  linePathKey : Option LinePathKey := none
  /-- `z_top` in micrometers (1000 um = 1 mm; ClearNC checks `z_top < -1e-3 mm`, i.e. `< -1 um`). -/
  zTopMicrons : Option Int := none
  deriving DecidableEq, Repr

/-- A flattened setup with its safety `tool_order` override and operations. -/
structure Setup where
  safetyToolOrder : Option ToolOrderPolicy := none
  ops : List FlatOp
  deriving DecidableEq, Repr

/-- An expanded ClearNC program for tool-change optimization. -/
structure Program where
  flavor : Flavor
  toolOrder : Option ToolOrderPolicy := none
  setups : List Setup
  deriving DecidableEq, Repr

-- ============================================================================
-- Section 2: Exact Specification of ClearNC's Tool-Change Batching Optimizer
-- ============================================================================

/-- Non-cutting / auxiliary ops skipped by tool-change counting (`src/optimizer.rs` lines 133-138, 220-224). -/
def isNonToolOp (k : OpKind) : Bool :=
  match k with
  | .clampSwap | .tailstock | .dwell | .datumPickup
  | .reclamp | .locateDatum | .barStop | .checkTool => true
  | _ => false

/-- Effective tool loaded by an operation (matches `count_tool_changes` and active-tool tracking). -/
def effectiveTool (op : FlatOp) : Option String :=
  if isNonToolOp op.kind then none else op.tool

/-- Exact 12 hard barriers (`is_hard_barrier`, `src/optimizer.rs` lines 150-166). -/
def isHardBarrier (op : FlatOp) : Bool :=
  match op.kind with
  | .clampSwap | .tailstock | .dwell | .datumPickup | .reclamp | .locateDatum
  | .barStop | .checkTool | .face | .faceMill | .partOff | .sampled5Axis => true
  | _ => false

/-- Operations that cannot be reordered across boundaries: strict-step ops or hard barriers. -/
def isBarrierOrStrict (op : FlatOp) : Bool :=
  op.stepStrict || isHardBarrier op

/-- Helper: list overlap check (corresponds to `!a.is_disjoint(&b)`). -/
def sharesAny [DecidableEq α] (xs ys : List α) : Bool :=
  xs.any (fun x => ys.contains x)

/-- Lathe OD operation classifier (`src/optimizer.rs` lines 399-404). -/
def isLatheOdOp (op : FlatOp) : Bool :=
  match op.kind with
  | .turnRough | .turnFinish => true
  | .groove | .thread | .cornerBreak => op.side != some .id
  | _ => false

/-- Lathe ID / centerline axial operation classifier (`src/optimizer.rs` lines 410-419). -/
def isLatheIdOrAxialOp (op : FlatOp) : Bool :=
  match op.kind with
  | .centerDrill | .drill | .ream | .tap | .boreRough | .boreFinish => true
  | .groove | .thread | .cornerBreak => op.side == some .id
  | _ => false

/-- Flavors that enforce milling cross-step dependencies (`mill_3axis`, `mill_5axis`, `mill_turn`). -/
def isMillFlavor (flavor : Flavor) : Bool :=
  match flavor with
  | .mill3 | .mill5 | .millTurn => true
  | .lathe => false

/-- Flavors that enforce lathe OD/ID/profile dependencies (`lathe`, `mill_turn`). -/
def isLatheFlavor (flavor : Flavor) : Bool :=
  match flavor with
  | .lathe | .millTurn => true
  | .mill3 | .mill5 => false

/-- Exact dependency predicate (`has_dependency`, `src/optimizer.rs` lines 323-432). -/
def hasDependency (flavor : Flavor) (a b : FlatOp) : Bool :=
  -- Rule 1: Intra-instance macro / feature order
  let rule1 :=
    if a.stepIndex == b.stepIndex && a.transformLabel == b.transformLabel && a.macroTrace == b.macroTrace then
      !a.macroTrace.isEmpty ||
      sharesAny a.holePts b.holePts ||
      sharesAny a.contours b.contours ||
      isLatheFlavor flavor
    else
      false
  let millRules :=
    if isMillFlavor flavor then
      -- 2a. Shared hole XY coordinate
      sharesAny a.holePts b.holePts ||
      -- 2b. Shared named contour / boundary / islands
      sharesAny a.contours b.contours ||
      -- 2c. Shared transformed line path
      (match a.linePathKey, b.linePathKey with
       | some pa, some pb => pa == pb
       | _, _ => false) ||
      -- 2d. 3D roughing before 3D surface finishing / sampled_surface / raw_toolpath
      ((a.kind == .levelRough || a.kind == .pocket) &&
       (b.kind == .surfaceFinish || b.kind == .sampledSurface || b.kind == .rawToolpath)) ||
      -- 2e. Pocket / rest_pocket / level_rough before pocket-floor hole (`z_top < -1e-3 mm`)
      ((a.kind == .pocket || a.kind == .restPocket || a.kind == .levelRough) &&
       !b.holePts.isEmpty &&
       (match b.zTopMicrons with | some zt => decide (zt < -1) | none => false)) ||
      -- 2f. `rest_pocket` referencing `from_tool` must wait for earlier ops using `from_tool`
      (b.kind == .restPocket &&
       (match b.fromTool, a.tool with
        | some ft, some at_ => at_ == ft
        | _, _ => false))
    else
      false
  let latheRules :=
    if isLatheFlavor flavor then
      -- 3a. Shared lathe profile
      (match a.profile, b.profile with
       | some pa, some pb => pa == pb
       | _, _ => false) ||
      -- 3b. All external (OD) operations preserve program order
      (isLatheOdOp a && isLatheOdOp b) ||
      -- 3c. All internal (ID) & centerline axial operations preserve program order
      (isLatheIdOrAxialOp a && isLatheIdOrAxialOp b)
    else
      false
  rule1 || millRules || latheRules

/-- Tool-change counter (`count_tool_changes`, `src/optimizer.rs` lines 129-148). -/
def countToolChangesFrom (cur : Option String) : List FlatOp → Nat
  | [] => 0
  | op :: rest =>
    match effectiveTool op with
    | none => countToolChangesFrom cur rest
    | some t =>
      (if cur == some t then 0 else 1) + countToolChangesFrom (some t) rest

def countToolChanges (ops : List FlatOp) : Nat :=
  countToolChangesFrom none ops

/-- Active tool state after executing a sequence of operations. -/
def updateTool (cur : Option String) (op : FlatOp) : Option String :=
  match effectiveTool op with
  | none => cur
  | some t => some t

def endTool (cur : Option String) : List FlatOp → Option String
  | [] => cur
  | op :: rest => endTool (updateTool cur op) rest

/-- Program-wide tool-change count summed over all setups. -/
def programToolChanges (prog : Program) : Nat :=
  (prog.setups.map (fun s => countToolChanges s.ops)).sum

/-- Barrier-segmented chunk (`Chunk` in `src/optimizer.rs` lines 167-170). -/
inductive ChunkGen (α : Type) where
  | fixed (ops : List α)
  | optimizable (ops : List α)
  deriving DecidableEq, Repr

def ChunkGen.ops : ChunkGen α → List α
  | .fixed xs => xs
  | .optimizable xs => xs

/-- Prefix-span helper returning `(matching_prefix, remainder)` with `p ++ r = xs`. -/
def takeSpan (p : α → Bool) : List α → List α × List α
  | [] => ([], [])
  | x :: xs =>
    if p x then
      let (ys, rest) := takeSpan p xs
      (x :: ys, rest)
    else
      ([], x :: xs)

theorem takeSpan_append (p : α → Bool) (xs : List α) :
    (takeSpan p xs).1 ++ (takeSpan p xs).2 = xs := by
  induction xs with
  | nil => rfl
  | cons x xs ih =>
    simp only [takeSpan]
    split
    · simp [ih]
    · rfl

theorem takeSpan_snd_length_le (p : α → Bool) (xs : List α) :
    (takeSpan p xs).2.length ≤ xs.length := by
  have h := congrArg List.length (takeSpan_append p xs)
  simp only [List.length_append] at h
  omega

theorem takeSpan_fst_mem (p : α → Bool) (xs : List α) :
    ∀ y ∈ (takeSpan p xs).1, p y = true := by
  induction xs with
  | nil => simp [takeSpan]
  | cons x xs ih =>
    simp only [takeSpan]
    split
    · next hx =>
      intro y hy
      simp only [List.mem_cons] at hy
      rcases hy with rfl | hy
      · exact hx
      · exact ih y hy
    · simp

/-- Exact functional model of `split_at_barriers` (`src/optimizer.rs` lines 172-209).
    Splits at strict-order steps (grouped by `stepIndex`), hard barriers, and `workPlane` changes. -/
def splitAtBarriersGen (getOp : α → FlatOp) : List α → List (ChunkGen α)
  | [] => []
  | x :: xs =>
    let op := getOp x
    if op.stepStrict then
      let res := takeSpan (fun y => (getOp y).stepStrict && (getOp y).stepIndex == op.stepIndex) xs
      have : res.2.length < (x :: xs).length := by
        have h := takeSpan_snd_length_le (fun y => (getOp y).stepStrict && (getOp y).stepIndex == op.stepIndex) xs
        dsimp only [res]
        simp only [List.length_cons]
        omega
      .fixed (x :: res.1) :: splitAtBarriersGen getOp res.2
    else if isHardBarrier op then
      .fixed [x] :: splitAtBarriersGen getOp xs
    else
      let res := takeSpan (fun y => !isBarrierOrStrict (getOp y) && (getOp y).workPlane == op.workPlane) xs
      have : res.2.length < (x :: xs).length := by
        have h := takeSpan_snd_length_le (fun y => !isBarrierOrStrict (getOp y) && (getOp y).workPlane == op.workPlane) xs
        dsimp only [res]
        simp only [List.length_cons]
        omega
      .optimizable (x :: res.1) :: splitAtBarriersGen getOp res.2
termination_by xs => xs.length

/-- Attach sequential original indices `start, start+1, ...` to a list of ops. -/
def indexOps (start : Nat) : List FlatOp → List (Nat × FlatOp)
  | [] => []
  | op :: rest => (start, op) :: indexOps (start + 1) rest

/-- An indexed op `x` is ready among remaining unscheduled ops `rem` iff no remaining op
    with strictly smaller original index has a dependency edge to `x` (equivalent to `in_deg[x] == 0`). -/
def isReady (dep : FlatOp → FlatOp → Bool) (rem : List (Nat × FlatOp)) (x : Nat × FlatOp) : Bool :=
  rem.all (fun y => !(decide (y.1 < x.1) && dep y.2 x.2))

/-- Search `rem` in original index order for the earliest ready op matching tool `t`,
    returning `(chosen, remaining_without_chosen)`. -/
def pickMatchingLoop (dep : FlatOp → FlatOp → Bool) (t : String)
    (fullRem : List (Nat × FlatOp)) : List (Nat × FlatOp) → Option ((Nat × FlatOp) × List (Nat × FlatOp))
  | [] => none
  | y :: ys =>
    if isReady dep fullRem y && effectiveTool y.2 == some t then
      some (y, ys)
    else
      match pickMatchingLoop dep t fullRem ys with
      | none => none
      | some (u, rest) => some (u, y :: rest)

def pickMatching (dep : FlatOp → FlatOp → Bool) (t : String)
    (rem : List (Nat × FlatOp)) : Option ((Nat × FlatOp) × List (Nat × FlatOp)) :=
  pickMatchingLoop dep t rem rem

theorem pickMatchingLoop_spec (dep : FlatOp → FlatOp → Bool) (t : String)
    (fullRem xs : List (Nat × FlatOp)) (u : Nat × FlatOp) (rest : List (Nat × FlatOp))
    (h : pickMatchingLoop dep t fullRem xs = some (u, rest)) :
    isReady dep fullRem u = true ∧
    effectiveTool u.2 = some t ∧
    ∃ pre post, xs = pre ++ u :: post ∧ rest = pre ++ post := by
  induction xs generalizing rest with
  | nil => simp [pickMatchingLoop] at h
  | cons y ys ih =>
    simp only [pickMatchingLoop] at h
    split at h
    · next hy =>
      simp only [Option.some.injEq, Prod.mk.injEq] at h
      rcases h with ⟨rfl, rfl⟩
      simp only [Bool.and_eq_true, beq_iff_eq] at hy
      exact ⟨hy.1, hy.2, [], ys, rfl, rfl⟩
    · cases hrec : pickMatchingLoop dep t fullRem ys with
      | none => simp [hrec] at h
      | some p =>
        rcases p with ⟨u', rest'⟩
        simp only [hrec, Option.some.injEq, Prod.mk.injEq] at h
        rcases h with ⟨rfl, rfl⟩
        rcases ih rest' hrec with ⟨hready, htool, pre, post, hxs, hrest⟩
        exact ⟨hready, htool, y :: pre, post, by simp [hxs], by simp [hrest]⟩

theorem pickMatching_length (dep : FlatOp → FlatOp → Bool) (t : String)
    (rem : List (Nat × FlatOp)) (u : Nat × FlatOp) (rest : List (Nat × FlatOp))
    (h : pickMatching dep t rem = some (u, rest)) :
    rest.length + 1 = rem.length := by
  rcases pickMatchingLoop_spec dep t rem rem u rest h with ⟨_, _, pre, post, hrem, hrest⟩
  rw [hrem, hrest]
  simp only [List.length_append, List.length_cons]
  omega

/-- Exact deterministic greedy minimum-tool-change topological scheduler (`schedule_region`,
    `src/optimizer.rs` lines 428-495).
    Because `rem` is maintained in strictly increasing original index order:
    - If `cur = some t` and some ready op in `rem` uses tool `t`, pick the earliest such op.
    - Otherwise pick `rem.head`, which is ALWAYS ready (earliest unscheduled op has in-degree 0). -/
def scheduleLoop (dep : FlatOp → FlatOp → Bool) (cur : Option String) :
    List (Nat × FlatOp) → List (Nat × FlatOp)
  | [] => []
  | x :: xs =>
    match cur with
    | some t =>
      match hpick : pickMatching dep t (x :: xs) with
      | some (u, rest) =>
        have : rest.length < (x :: xs).length := by
          have := pickMatching_length dep t (x :: xs) u rest hpick
          omega
        u :: scheduleLoop dep (some t) rest
      | none =>
        x :: scheduleLoop dep (updateTool (some t) x.2) xs
    | none =>
      x :: scheduleLoop dep (updateTool none x.2) xs
termination_by rem => rem.length

/-- Schedule a single barrier-free region. -/
def scheduleRegion (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (region : List FlatOp) : List FlatOp :=
  (scheduleLoop dep cur (indexOps 0 region)).map Prod.snd

/-- Schedule barrier-segmented chunks sequentially, threading `current_tool` across chunks
    (`optimize_setup_ops`, `src/optimizer.rs` lines 211-240). -/
def optimizeChunksIndexed (dep : FlatOp → FlatOp → Bool) (cur : Option String) :
    List (ChunkGen (Nat × FlatOp)) → List (Nat × FlatOp)
  | [] => []
  | .fixed grp :: rest =>
    grp ++ optimizeChunksIndexed dep (endTool cur (grp.map Prod.snd)) rest
  | .optimizable reg :: rest =>
    let sched := scheduleLoop dep cur reg
    sched ++ optimizeChunksIndexed dep (endTool cur (sched.map Prod.snd)) rest

/-- Full indexed setup optimizer (preserves each op's original index `0 .. n-1`). -/
def optimizeSetupIndexed (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp) :
    List (Nat × FlatOp) :=
  optimizeChunksIndexed dep none (splitAtBarriersGen Prod.snd (indexOps 0 ops))

/-- Full setup optimizer (`optimize_setup_ops`). -/
def optimizeSetupOps (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp) : List FlatOp :=
  (optimizeSetupIndexed dep ops).map Prod.snd

/-- Setup batching policy resolution (`src/optimizer.rs` lines 45-64). -/
def setupIsBatched (progOrder : Option ToolOrderPolicy) (setupOrder : Option ToolOrderPolicy)
    (override : Option Bool) : Bool :=
  let progDefaultBatched := progOrder != some .strict
  let declaredBatched :=
    match setupOrder with
    | some .strict => false
    | some .batched => true
    | none => progDefaultBatched
  match override with
  | some false => false
  | some true | none => declaredBatched

/-- Optimize a single setup respecting `tool_order` policy and `len <= 1` short-circuit. -/
def optimizeSetup (flavor : Flavor) (progOrder : Option ToolOrderPolicy)
    (override : Option Bool) (s : Setup) : Setup :=
  if !setupIsBatched progOrder s.safetyToolOrder override || s.ops.length ≤ 1 then
    s
  else
    { s with ops := optimizeSetupOps (hasDependency flavor) s.ops }

/-- Optimize an entire program (`optimize_program`, `src/optimizer.rs` lines 40-104). -/
def optimizeProgram (prog : Program) (override : Option Bool) : Program :=
  { prog with setups := prog.setups.map (optimizeSetup prog.flavor prog.toolOrder override) }

-- ============================================================================
-- Section 3: Helper Lemmas on `indexOps`, `splitAtBarriersGen`, and `endTool`
-- ============================================================================

theorem indexOps_map_snd (start : Nat) (ops : List FlatOp) :
    (indexOps start ops).map Prod.snd = ops := by
  induction ops generalizing start with
  | nil => rfl
  | cons op rest ih => simp [indexOps, ih]

theorem indexOps_length (start : Nat) (ops : List FlatOp) :
    (indexOps start ops).length = ops.length := by
  induction ops generalizing start with
  | nil => rfl
  | cons op rest ih => simp [indexOps, ih]

theorem indexOps_mem_ge (start : Nat) (ops : List FlatOp) :
    ∀ x ∈ indexOps start ops, start ≤ x.1 := by
  induction ops generalizing start with
  | nil => simp [indexOps]
  | cons op rest ih =>
    intro x hx
    simp only [indexOps, List.mem_cons] at hx
    rcases hx with rfl | hx
    · exact Nat.le_refl _
    · exact Nat.le_of_lt (Nat.lt_of_lt_of_le (Nat.lt_succ_self start) (ih (start + 1) x hx))

theorem indexOps_pairwise_lt (start : Nat) (ops : List FlatOp) :
    (indexOps start ops).Pairwise (fun a b => a.1 < b.1) := by
  induction ops generalizing start with
  | nil => exact List.Pairwise.nil
  | cons op rest ih =>
    simp only [indexOps, List.pairwise_cons]
    refine ⟨?_, ih (start + 1)⟩
    intro b hb
    have hge := indexOps_mem_ge (start + 1) rest b hb
    omega

theorem indexOps_getElem (start : Nat) (ops : List FlatOp) (i : Nat) (hi : i < ops.length) :
    (indexOps start ops)[i]'(by rw [indexOps_length]; exact hi) = (start + i, ops[i]) := by
  induction ops generalizing start i with
  | nil => contradiction
  | cons op rest ih =>
    cases i with
    | zero => simp [indexOps]
    | succ k =>
      simp only [indexOps, List.getElem_cons_succ]
      rw [ih (start + 1) k (by simp at hi; exact hi)]
      exact Prod.ext (by omega) rfl

theorem indexOps_mem_getElem (ops : List FlatOp) (i : Nat) (hi : i < ops.length) :
    (i, ops[i]) ∈ indexOps 0 ops := by
  have h := indexOps_getElem 0 ops i hi
  simp only [Nat.zero_add] at h
  rw [← h]
  exact List.getElem_mem _

theorem mem_indexOps_iff (start : Nat) (ops : List FlatOp) (p : Nat × FlatOp) :
    p ∈ indexOps start ops ↔
      ∃ (hi : p.1 - start < ops.length), start ≤ p.1 ∧ ops[p.1 - start] = p.2 := by
  induction ops generalizing start with
  | nil => simp [indexOps]
  | cons op rest ih =>
    simp only [indexOps, List.mem_cons]
    constructor
    · intro h
      rcases h with rfl | h
      · exact ⟨by simp, Nat.le_refl _, by simp⟩
      · rcases (ih (start + 1)).mp h with ⟨hi, hle, heq⟩
        have hpos : p.1 - start = (p.1 - (start + 1)) + 1 := by omega
        refine ⟨by simp [hpos]; exact hi, by omega, ?_⟩
        simp [hpos, heq]
    · rintro ⟨hi, hle, heq⟩
      by_cases h0 : p.1 = start
      · left
        have : p.1 - start = 0 := by omega
        simp only [this, List.getElem_cons_zero] at heq
        cases p
        simp only at h0 heq
        subst h0 heq
        rfl
      · right
        apply (ih (start + 1)).mpr
        have hpos : p.1 - start = (p.1 - (start + 1)) + 1 := by omega
        simp only [hpos, List.length_cons, Nat.add_lt_add_iff_right] at hi
        simp only [hpos, List.getElem_cons_succ] at heq
        exact ⟨hi, by omega, heq⟩

theorem splitAtBarriersGen_flatten (getOp : α → FlatOp) (xs : List α) :
    (splitAtBarriersGen getOp xs).flatMap ChunkGen.ops = xs := by
  induction hlen : xs.length using Nat.strongRecOn generalizing xs with
  | ind n ih =>
    cases xs with
    | nil => simp [splitAtBarriersGen]
    | cons x xs' =>
      simp only [splitAtBarriersGen]
      split
      · simp only [List.flatMap_cons, ChunkGen.ops, List.cons_append]
        congr 1
        have hlt : (takeSpan (fun y => (getOp y).stepStrict && (getOp y).stepIndex == (getOp x).stepIndex) xs').2.length < n := by
          have := takeSpan_snd_length_le (fun y => (getOp y).stepStrict && (getOp y).stepIndex == (getOp x).stepIndex) xs'
          simp only [List.length_cons] at hlen
          omega
        rw [ih _ hlt _ rfl, takeSpan_append]
      · split
        · simp only [List.flatMap_cons, ChunkGen.ops, List.singleton_append]
          congr 1
          have hlt : xs'.length < n := by simp at hlen; omega
          exact ih _ hlt xs' rfl
        · simp only [List.flatMap_cons, ChunkGen.ops, List.cons_append]
          congr 1
          have hlt : (takeSpan (fun y => !isBarrierOrStrict (getOp y) && (getOp y).workPlane == (getOp x).workPlane) xs').2.length < n := by
            have := takeSpan_snd_length_le (fun y => !isBarrierOrStrict (getOp y) && (getOp y).workPlane == (getOp x).workPlane) xs'
            simp only [List.length_cons] at hlen
            omega
          rw [ih _ hlt _ rfl, takeSpan_append]

theorem splitAtBarriersGen_optimizable_no_barrier (getOp : α → FlatOp) (xs : List α) :
    ∀ c ∈ splitAtBarriersGen getOp xs,
      match c with
      | .optimizable reg =>
        (∀ y ∈ reg, isBarrierOrStrict (getOp y) = false) ∧
        (∀ y ∈ reg, ∀ z ∈ reg, (getOp y).workPlane = (getOp z).workPlane)
      | .fixed grp =>
        ∀ y ∈ grp, isBarrierOrStrict (getOp y) = true := by
  induction hlen : xs.length using Nat.strongRecOn generalizing xs with
  | ind n ih =>
    cases xs with
    | nil => simp [splitAtBarriersGen]
    | cons x xs' =>
      intro c hc
      simp only [splitAtBarriersGen] at hc
      split at hc
      · next hstrict =>
        simp only [List.mem_cons] at hc
        rcases hc with rfl | hc
        · intro y hy
          simp only [List.mem_cons] at hy
          rcases hy with rfl | hy
          · simp [isBarrierOrStrict, hstrict]
          · have hpy := takeSpan_fst_mem _ xs' y hy
            simp only [Bool.and_eq_true] at hpy
            simp [isBarrierOrStrict, hpy.1]
        · have hlt : (takeSpan (fun y => (getOp y).stepStrict && (getOp y).stepIndex == (getOp x).stepIndex) xs').2.length < n := by
            have := takeSpan_snd_length_le (fun y => (getOp y).stepStrict && (getOp y).stepIndex == (getOp x).stepIndex) xs'
            simp only [List.length_cons] at hlen
            omega
          exact ih _ hlt _ rfl c hc
      · next hnotstrict =>
        split at hc
        · next hbar =>
          simp only [List.mem_cons] at hc
          rcases hc with rfl | hc
          · intro y hy
            simp only [List.mem_singleton] at hy
            subst hy
            simp [isBarrierOrStrict, hbar]
          · have hlt : xs'.length < n := by simp at hlen; omega
            exact ih _ hlt xs' rfl c hc
        · next hnotbar =>
          simp only [List.mem_cons] at hc
          rcases hc with rfl | hc
          · have hxnb : isBarrierOrStrict (getOp x) = false := by
              simp [isBarrierOrStrict, hnotstrict, hnotbar]
            constructor
            · intro y hy
              simp only [List.mem_cons] at hy
              rcases hy with rfl | hy
              · exact hxnb
              · have hpy := takeSpan_fst_mem _ xs' y hy
                simp only [Bool.and_eq_true, Bool.not_eq_true'] at hpy
                exact hpy.1
            · intro y hy z hz
              have hwp : ∀ w ∈ x :: (takeSpan (fun y => !isBarrierOrStrict (getOp y) && (getOp y).workPlane == (getOp x).workPlane) xs').1,
                  (getOp w).workPlane = (getOp x).workPlane := by
                intro w hw
                simp only [List.mem_cons] at hw
                rcases hw with rfl | hw
                · rfl
                · have hpw := takeSpan_fst_mem _ xs' w hw
                  simp only [Bool.and_eq_true, beq_iff_eq] at hpw
                  exact hpw.2
              rw [hwp y hy, hwp z hz]
          · have hlt : (takeSpan (fun y => !isBarrierOrStrict (getOp y) && (getOp y).workPlane == (getOp x).workPlane) xs').2.length < n := by
              have := takeSpan_snd_length_le (fun y => !isBarrierOrStrict (getOp y) && (getOp y).workPlane == (getOp x).workPlane) xs'
              simp only [List.length_cons] at hlen
              omega
            exact ih _ hlt _ rfl c hc

theorem countToolChangesFrom_append (cur : Option String) (xs ys : List FlatOp) :
    countToolChangesFrom cur (xs ++ ys) =
      countToolChangesFrom cur xs + countToolChangesFrom (endTool cur xs) ys := by
  induction xs generalizing cur with
  | nil => simp [countToolChangesFrom, endTool]
  | cons op rest ih =>
    simp only [List.cons_append, countToolChangesFrom, endTool, updateTool]
    cases heff : effectiveTool op with
    | none => simp only [ih cur]
    | some t =>
      simp only [ih (some t)]
      omega

theorem endTool_append (cur : Option String) (xs ys : List FlatOp) :
    endTool cur (xs ++ ys) = endTool (endTool cur xs) ys := by
  induction xs generalizing cur with
  | nil => rfl
  | cons op rest ih => simp [endTool, ih]

/-- Soundness of the fallback branch: for any strictly index-sorted list `x :: xs`,
    the head `x` is ALWAYS ready (`in_deg = 0`), confirming exact fidelity to ClearNC's
    `ready.sort_unstable(); ready.remove(chosen_pos)`. -/
theorem head_isReady_of_pairwise_lt (dep : FlatOp → FlatOp → Bool)
    (x : Nat × FlatOp) (xs : List (Nat × FlatOp))
    (hpw : (x :: xs).Pairwise (fun a b => a.1 < b.1)) :
    isReady dep (x :: xs) x = true := by
  simp only [isReady, List.all_eq_true, Bool.not_eq_true', Bool.and_eq_false_iff,
    decide_eq_false_iff_not]
  intro y hy
  left
  simp only [List.mem_cons] at hy
  rcases hy with rfl | hy
  · omega
  · have hlt := (List.pairwise_cons.mp hpw).1 y hy
    omega

-- ============================================================================
-- Section 4: Operation Conservation (Exact Permutation Theorems)
-- ============================================================================

theorem scheduleLoop_perm (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (rem : List (Nat × FlatOp)) :
    List.Perm (scheduleLoop dep cur rem) rem := by
  induction hlen : rem.length using Nat.strongRecOn generalizing rem cur with
  | ind n ih =>
    cases rem with
    | nil => simp [scheduleLoop]
    | cons x xs =>
      cases cur with
      | none =>
        rw [scheduleLoop.eq_def]; dsimp only
        have hlt : xs.length < n := by simp at hlen; omega
        exact List.Perm.cons x (ih _ hlt _ xs rfl)
      | some t =>
        rw [scheduleLoop.eq_def]; dsimp only
        split
        · next u rest hpick =>
          have hrest_lt : rest.length < n := by
            have := pickMatching_length dep t (x :: xs) u rest hpick
            omega
          have hih := ih _ hrest_lt (some t) rest rfl
          rcases pickMatchingLoop_spec dep t (x :: xs) (x :: xs) u rest hpick with
            ⟨_, _, pre, post, hrem, hrest⟩
          have hperm_rem : List.Perm (u :: rest) (x :: xs) := by
            rw [hrem, hrest]
            exact List.perm_middle.symm
          exact (List.Perm.cons u hih).trans hperm_rem
        · have hlt : xs.length < n := by simp at hlen; omega
          exact List.Perm.cons x (ih _ hlt _ xs rfl)

theorem scheduleRegion_perm (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (reg : List FlatOp) :
    List.Perm (scheduleRegion dep cur reg) reg := by
  unfold scheduleRegion
  have h := (scheduleLoop_perm dep cur (indexOps 0 reg)).map Prod.snd
  rwa [indexOps_map_snd] at h

theorem optimizeChunksIndexed_perm (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (chunks : List (ChunkGen (Nat × FlatOp))) :
    List.Perm (optimizeChunksIndexed dep cur chunks) (chunks.flatMap ChunkGen.ops) := by
  induction chunks generalizing cur with
  | nil => simp [optimizeChunksIndexed]
  | cons c rest ih =>
    cases c with
    | fixed grp =>
      simp only [optimizeChunksIndexed, List.flatMap_cons, ChunkGen.ops]
      exact List.Perm.append_left grp (ih _)
    | optimizable reg =>
      simp only [optimizeChunksIndexed, List.flatMap_cons, ChunkGen.ops]
      exact List.Perm.append (scheduleLoop_perm dep cur reg) (ih _)

theorem optimizeSetupIndexed_perm (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp) :
    List.Perm (optimizeSetupIndexed dep ops) (indexOps 0 ops) := by
  unfold optimizeSetupIndexed
  have h := optimizeChunksIndexed_perm dep none (splitAtBarriersGen Prod.snd (indexOps 0 ops))
  rwa [splitAtBarriersGen_flatten] at h

/-- Theorem 1a: The setup optimizer outputs an exact permutation of the input operations. -/
theorem optimizeSetupOps_perm (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp) :
    List.Perm (optimizeSetupOps dep ops) ops := by
  unfold optimizeSetupOps
  have h := (optimizeSetupIndexed_perm dep ops).map Prod.snd
  rwa [indexOps_map_snd] at h

/-- Theorem 1b: `optimizeSetup` always preserves the exact multiset of operations. -/
theorem optimizeSetup_perm (flavor : Flavor) (progOrder : Option ToolOrderPolicy)
    (override : Option Bool) (s : Setup) :
    List.Perm (optimizeSetup flavor progOrder override s).ops s.ops := by
  unfold optimizeSetup
  split
  · exact List.Perm.refl _
  · exact optimizeSetupOps_perm _ _

/-- Theorem 1c: `optimizeProgram` preserves the number of setups and permutes every setup's ops. -/
theorem optimizeProgram_perm (prog : Program) (override : Option Bool) :
    (optimizeProgram prog override).setups.length = prog.setups.length ∧
    ∀ (i : Nat) (hi : i < prog.setups.length),
      List.Perm
        ((optimizeProgram prog override).setups[i]'(by simp [optimizeProgram]; exact hi)).ops
        prog.setups[i].ops := by
  refine ⟨by simp [optimizeProgram], ?_⟩
  intro i hi
  simp only [optimizeProgram, List.getElem_map]
  exact optimizeSetup_perm prog.flavor prog.toolOrder override prog.setups[i]

-- ============================================================================
-- Section 5: Barrier & Work-Plane Preservation Theorems
-- ============================================================================

private theorem filter_eq_nil_of_perm {α : Type} (p : α → Bool) {xs ys : List α}
    (hperm : List.Perm xs ys) (hnone : ∀ y ∈ ys, p y = false) :
    xs.filter p = [] := by
  rw [List.filter_eq_nil_iff]
  intro x hx
  have hxy := hperm.subset hx
  simp [hnone x hxy]

private theorem optimizeChunksIndexed_filter_pred
    (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (p : FlatOp → Bool)
    (chunks : List (ChunkGen (Nat × FlatOp)))
    (hopt : ∀ c ∈ chunks, match c with
      | .optimizable reg => ∀ y ∈ reg, p y.2 = false
      | .fixed _ => True) :
    ((optimizeChunksIndexed dep cur chunks).map Prod.snd).filter p =
    ((chunks.flatMap ChunkGen.ops).map Prod.snd).filter p := by
  induction chunks generalizing cur with
  | nil => simp [optimizeChunksIndexed]
  | cons c rest ih =>
    have hrest : ∀ c' ∈ rest, match c' with
        | .optimizable reg => ∀ y ∈ reg, p y.2 = false
        | .fixed _ => True := fun c' hc' => hopt c' (List.mem_cons_of_mem c hc')
    cases c with
    | fixed grp =>
      simp only [optimizeChunksIndexed, List.flatMap_cons, ChunkGen.ops,
        List.map_append, List.filter_append]
      rw [ih _ hrest]
    | optimizable reg =>
      simp only [optimizeChunksIndexed, List.flatMap_cons, ChunkGen.ops,
        List.map_append, List.filter_append]
      have hreg : ∀ y ∈ reg, p y.2 = false := hopt (.optimizable reg) (List.mem_cons_self ..)
      have hreg_snd : ∀ z ∈ reg.map Prod.snd, p z = false := by
        intro z hz
        rcases List.mem_map.mp hz with ⟨y, hy, rfl⟩
        exact hreg y hy
      have hperm := (scheduleLoop_perm dep cur reg).map Prod.snd
      rw [filter_eq_nil_of_perm p hperm hreg_snd,
          filter_eq_nil_of_perm p (List.Perm.refl _) hreg_snd]
      simp only [List.nil_append]
      exact ih _ hrest

/-- Theorem 2a: All barriers & strict-step ops stay in exact original order. -/
theorem optimizeSetupOps_filter_barriers (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp) :
    (optimizeSetupOps dep ops).filter isBarrierOrStrict = ops.filter isBarrierOrStrict := by
  unfold optimizeSetupOps optimizeSetupIndexed
  have hchunks := splitAtBarriersGen_optimizable_no_barrier Prod.snd (indexOps 0 ops)
  have h := optimizeChunksIndexed_filter_pred dep none isBarrierOrStrict
    (splitAtBarriersGen Prod.snd (indexOps 0 ops)) (by
      intro c hc
      have := hchunks c hc
      cases c with
      | fixed _ => trivial
      | optimizable reg => exact this.1)
  rw [splitAtBarriersGen_flatten, indexOps_map_snd] at h
  exact h

/-- Theorem 2b: All hard barriers (`clamp_swap`, `face_mill`, `reclamp`, `locate_datum`, `part_off`, etc.)
    stay in exact original order. -/
theorem optimizeSetupOps_filter_hardBarriers (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp) :
    (optimizeSetupOps dep ops).filter isHardBarrier = ops.filter isHardBarrier := by
  unfold optimizeSetupOps optimizeSetupIndexed
  have hchunks := splitAtBarriersGen_optimizable_no_barrier Prod.snd (indexOps 0 ops)
  have h := optimizeChunksIndexed_filter_pred dep none isHardBarrier
    (splitAtBarriersGen Prod.snd (indexOps 0 ops)) (by
      intro c hc
      have := hchunks c hc
      cases c with
      | fixed _ => trivial
      | optimizable reg =>
        intro y hy
        have hb := this.1 y hy
        simp only [isBarrierOrStrict, Bool.or_eq_false_iff] at hb
        exact hb.2)
  rw [splitAtBarriersGen_flatten, indexOps_map_snd] at h
  exact h

/-- Theorem 2c: All strict-order step ops stay in exact original order. -/
theorem optimizeSetupOps_filter_strictSteps (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp) :
    (optimizeSetupOps dep ops).filter (·.stepStrict) = ops.filter (·.stepStrict) := by
  unfold optimizeSetupOps optimizeSetupIndexed
  have hchunks := splitAtBarriersGen_optimizable_no_barrier Prod.snd (indexOps 0 ops)
  have h := optimizeChunksIndexed_filter_pred dep none (·.stepStrict)
    (splitAtBarriersGen Prod.snd (indexOps 0 ops)) (by
      intro c hc
      have := hchunks c hc
      cases c with
      | fixed _ => trivial
      | optimizable reg =>
        intro y hy
        have hb := this.1 y hy
        simp only [isBarrierOrStrict, Bool.or_eq_false_iff] at hb
        exact hb.1)
  rw [splitAtBarriersGen_flatten, indexOps_map_snd] at h
  exact h

/-- Precedence relation in an indexed schedule: index `i` appears strictly before index `j`. -/
def PrecedesIn (out : List (Nat × FlatOp)) (i j : Nat) : Prop :=
  ∃ pre mid post op_i op_j, out = pre ++ (i, op_i) :: mid ++ (j, op_j) :: post

theorem precedesIn_append_left (xs ys : List (Nat × FlatOp)) {i j : Nat}
    (h : PrecedesIn xs i j) : PrecedesIn (xs ++ ys) i j := by
  rcases h with ⟨pre, mid, post, op_i, op_j, rfl⟩
  exact ⟨pre, mid, post ++ ys, op_i, op_j, by simp [List.append_assoc]⟩

theorem precedesIn_append_right (xs ys : List (Nat × FlatOp)) {i j : Nat}
    (h : PrecedesIn ys i j) : PrecedesIn (xs ++ ys) i j := by
  rcases h with ⟨pre, mid, post, op_i, op_j, rfl⟩
  exact ⟨xs ++ pre, mid, post, op_i, op_j, by simp [List.append_assoc]⟩

theorem precedesIn_of_mem_append {xs ys : List (Nat × FlatOp)} {i j : Nat}
    {op_i op_j : FlatOp} (hi : (i, op_i) ∈ xs) (hj : (j, op_j) ∈ ys) :
    PrecedesIn (xs ++ ys) i j := by
  rcases List.append_of_mem hi with ⟨pre1, post1, rfl⟩
  rcases List.append_of_mem hj with ⟨pre2, post2, rfl⟩
  exact ⟨pre1, post1 ++ pre2, post2, op_i, op_j, by simp [List.append_assoc]⟩

theorem precedesIn_cons {u : Nat × FlatOp} {xs : List (Nat × FlatOp)} {i j : Nat}
    (h : PrecedesIn xs i j) : PrecedesIn (u :: xs) i j := by
  rcases h with ⟨pre, mid, post, op_i, op_j, rfl⟩
  exact ⟨u :: pre, mid, post, op_i, op_j, rfl⟩

/-- Every fixed-chunk op stays at its EXACT original index in the output! -/
private theorem optimizeChunksIndexed_getElem_fixed
    (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (chunks : List (ChunkGen (Nat × FlatOp)))
    (hopt : ∀ c ∈ chunks, match c with
      | .optimizable reg => ∀ y ∈ reg, isBarrierOrStrict y.2 = false
      | .fixed _ => True)
    (k : Nat) (hk : k < (chunks.flatMap ChunkGen.ops).length)
    (hbar : isBarrierOrStrict ((chunks.flatMap ChunkGen.ops)[k]).2 = true) :
    (optimizeChunksIndexed dep cur chunks)[k]'(by
      rw [(optimizeChunksIndexed_perm dep cur chunks).length_eq]; exact hk) =
    (chunks.flatMap ChunkGen.ops)[k] := by
  induction chunks generalizing cur k with
  | nil => simp at hk
  | cons c rest ih =>
    have hrest : ∀ c' ∈ rest, match c' with
        | .optimizable reg => ∀ y ∈ reg, isBarrierOrStrict y.2 = false
        | .fixed _ => True := fun c' hc' => hopt c' (List.mem_cons_of_mem c hc')
    cases c with
    | fixed grp =>
      simp only [optimizeChunksIndexed, List.flatMap_cons, ChunkGen.ops]
      by_cases hkg : k < grp.length
      · simp [List.getElem_append_left hkg]
      · have hk' : k - grp.length < (rest.flatMap ChunkGen.ops).length := by
          simp only [List.flatMap_cons, ChunkGen.ops, List.length_append] at hk
          omega
        have hbar' : isBarrierOrStrict ((rest.flatMap ChunkGen.ops)[k - grp.length]'hk').2 = true := by
          simp only [List.flatMap_cons, ChunkGen.ops] at hbar
          rwa [List.getElem_append_right (Nat.le_of_not_lt hkg)] at hbar
        rw [List.getElem_append_right (Nat.le_of_not_lt hkg),
            List.getElem_append_right (Nat.le_of_not_lt hkg)]
        exact ih _ hrest (k - grp.length) hk' hbar'
    | optimizable reg =>
      have hreg_nb : ∀ y ∈ reg, isBarrierOrStrict y.2 = false :=
        hopt (.optimizable reg) (List.mem_cons_self ..)
      have hlen_sched : (scheduleLoop dep cur reg).length = reg.length :=
        (scheduleLoop_perm dep cur reg).length_eq
      have hnotlt : ¬ k < reg.length := by
        intro hkr
        simp only [List.flatMap_cons, ChunkGen.ops] at hbar
        rw [List.getElem_append_left hkr] at hbar
        have hmem : reg[k]'hkr ∈ reg := List.getElem_mem _
        have hf := hreg_nb _ hmem
        rw [hf] at hbar
        contradiction
      have hge : reg.length ≤ k := Nat.le_of_not_lt hnotlt
      have hk' : k - reg.length < (rest.flatMap ChunkGen.ops).length := by
        simp only [List.flatMap_cons, ChunkGen.ops, List.length_append] at hk
        omega
      have hbar' : isBarrierOrStrict ((rest.flatMap ChunkGen.ops)[k - reg.length]'hk').2 = true := by
        simp only [List.flatMap_cons, ChunkGen.ops] at hbar
        rwa [List.getElem_append_right hge] at hbar
      simp only [optimizeChunksIndexed, List.flatMap_cons, ChunkGen.ops]
      rw [List.getElem_append_right (by rw [hlen_sched]; exact hge),
          List.getElem_append_right hge]
      simp only [hlen_sched]
      exact ih _ hrest (k - reg.length) hk' hbar'

/-- Theorem 2d: Every hard barrier and strict-step op remains at its EXACT original index `k`! -/
theorem barrier_exact_index (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp)
    (k : Nat) (hk : k < ops.length) (hbar : isBarrierOrStrict ops[k] = true) :
    (optimizeSetupOps dep ops)[k]'(by rw [(optimizeSetupOps_perm dep ops).length_eq]; exact hk) =
    ops[k] := by
  have hchunks := splitAtBarriersGen_optimizable_no_barrier Prod.snd (indexOps 0 ops)
  have hflat : (splitAtBarriersGen Prod.snd (indexOps 0 ops)).flatMap ChunkGen.ops = indexOps 0 ops :=
    splitAtBarriersGen_flatten Prod.snd (indexOps 0 ops)
  have hk_idx : k < ((splitAtBarriersGen Prod.snd (indexOps 0 ops)).flatMap ChunkGen.ops).length := by
    rw [hflat, indexOps_length]; exact hk
  have hbar_idx : isBarrierOrStrict (((splitAtBarriersGen Prod.snd (indexOps 0 ops)).flatMap ChunkGen.ops)[k]'hk_idx).2 = true := by
    have heq : (((splitAtBarriersGen Prod.snd (indexOps 0 ops)).flatMap ChunkGen.ops)[k]'hk_idx) = (0 + k, ops[k]) := by
      simp only [hflat]
      exact indexOps_getElem 0 ops k hk
    rw [heq]
    exact hbar
  have hres := optimizeChunksIndexed_getElem_fixed dep none (splitAtBarriersGen Prod.snd (indexOps 0 ops)) (by
    intro c hc
    have := hchunks c hc
    cases c with
    | fixed _ => trivial
    | optimizable reg => exact this.1) k hk_idx hbar_idx
  unfold optimizeSetupOps optimizeSetupIndexed
  simp only [List.getElem_map]
  rw [hres]
  have heq : (((splitAtBarriersGen Prod.snd (indexOps 0 ops)).flatMap ChunkGen.ops)[k]'hk_idx) = (0 + k, ops[k]) := by
    simp only [hflat]
    exact indexOps_getElem 0 ops k hk
  rw [heq]

/-- Helper: Pairwise `<` on a flattened list of chunks implies each chunk is pairwise `<`
    and earlier chunks have strictly smaller indices than later chunks. -/
private theorem pairwise_append_iff {α : Type} {R : α → α → Prop} {xs ys : List α} :
    (xs ++ ys).Pairwise R ↔ xs.Pairwise R ∧ ys.Pairwise R ∧ ∀ x ∈ xs, ∀ y ∈ ys, R x y :=
  List.pairwise_append

/-- No op ever moves across a chunk boundary: if `a` and `b` lie in different chunks
    (with `a`'s chunk before `b`'s chunk), or both lie in a `fixed` chunk with `a` before `b`,
    then `a` strictly precedes `b` in `optimizeChunksIndexed`. -/
private theorem optimizeChunksIndexed_preserves_cross_chunk
    (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (chunks : List (ChunkGen (Nat × FlatOp)))
    (hpw : (chunks.flatMap ChunkGen.ops).Pairwise (fun a b => a.1 < b.1))
    {i j : Nat} {op_i op_j : FlatOp}
    (hi : (i, op_i) ∈ chunks.flatMap ChunkGen.ops)
    (hj : (j, op_j) ∈ chunks.flatMap ChunkGen.ops)
    (hij : i < j)
    (hnot_same_opt : ∀ reg, ChunkGen.optimizable reg ∈ chunks →
      ¬((i, op_i) ∈ reg ∧ (j, op_j) ∈ reg)) :
    PrecedesIn (optimizeChunksIndexed dep cur chunks) i j := by
  induction chunks generalizing cur with
  | nil => simp at hi
  | cons c rest ih =>
    simp only [List.flatMap_cons] at hpw hi hj
    rw [List.pairwise_append] at hpw
    rcases hpw with ⟨hpw_c, hpw_rest, hcross⟩
    simp only [List.mem_append] at hi hj
    have hnot_rest : ∀ reg, ChunkGen.optimizable reg ∈ rest →
        ¬((i, op_i) ∈ reg ∧ (j, op_j) ∈ reg) :=
      fun reg hreg => hnot_same_opt reg (List.mem_cons_of_mem c hreg)
    rcases hi with hi_c | hi_r
    · rcases hj with hj_c | hj_r
      · -- Both in chunk `c`
        cases c with
        | fixed grp =>
          simp only [optimizeChunksIndexed]
          apply precedesIn_append_left
          -- In `fixed grp`, `hpw_c` gives `(i, op_i)` before `(j, op_j)` since `i < j`
          have hgrp_prec : ∀ l : List (Nat × FlatOp),
              l.Pairwise (fun a b => a.1 < b.1) →
              (i, op_i) ∈ l → (j, op_j) ∈ l → i < j → PrecedesIn l i j := by
            intro l hl hli hlj hlt
            induction l with
            | nil => simp at hli
            | cons a as ihl =>
              rw [List.pairwise_cons] at hl
              simp only [List.mem_cons] at hli hlj
              rcases hli with rfl | hli
              · rcases hlj with heq | hlj
                · cases heq; omega
                · rcases List.append_of_mem hlj with ⟨m, p, rfl⟩
                  exact ⟨[], m, p, op_i, op_j, rfl⟩
              · rcases hlj with rfl | hlj
                · have := hl.1 (i, op_i) hli
                  omega
                · exact precedesIn_cons (ihl hl.2 hli hlj)
          exact hgrp_prec grp hpw_c hi_c hj_c hij
        | optimizable reg =>
          exact absurd ⟨hi_c, hj_c⟩ (hnot_same_opt reg (List.mem_cons_self ..))
      · -- `i` in `c`, `j` in `rest`
        cases c with
        | fixed grp =>
          simp only [optimizeChunksIndexed]
          have hj_out : (j, op_j) ∈ optimizeChunksIndexed dep (endTool cur (grp.map Prod.snd)) rest :=
            (optimizeChunksIndexed_perm dep _ rest).mem_iff.mpr hj_r
          exact precedesIn_of_mem_append hi_c hj_out
        | optimizable reg =>
          simp only [optimizeChunksIndexed]
          have hi_out : (i, op_i) ∈ scheduleLoop dep cur reg :=
            (scheduleLoop_perm dep cur reg).mem_iff.mpr hi_c
          have hj_out : (j, op_j) ∈ optimizeChunksIndexed dep (endTool cur ((scheduleLoop dep cur reg).map Prod.snd)) rest :=
            (optimizeChunksIndexed_perm dep _ rest).mem_iff.mpr hj_r
          exact precedesIn_of_mem_append hi_out hj_out
    · rcases hj with hj_c | hj_r
      · -- Impossible: `j` in `c` and `i` in `rest` would mean `j < i`
        have := hcross (j, op_j) hj_c (i, op_i) hi_r
        omega
      · -- Both in `rest`
        cases c with
        | fixed grp =>
          simp only [optimizeChunksIndexed]
          exact precedesIn_append_right grp _ (ih _ hpw_rest hi_r hj_r hnot_rest)
        | optimizable reg =>
          simp only [optimizeChunksIndexed]
          exact precedesIn_append_right _ _ (ih _ hpw_rest hi_r hj_r hnot_rest)

/-- Helper: Any `k` between `i` and `j` (inclusive) in a chunked pairwise-sorted list must also lie
    in the same chunk `reg` if both `i` and `j` lie in `reg`. -/
private theorem between_mem_same_chunk
    (chunks : List (ChunkGen (Nat × FlatOp)))
    (hpw : (chunks.flatMap ChunkGen.ops).Pairwise (fun a b => a.1 < b.1))
    {c : ChunkGen (Nat × FlatOp)} (hc : c ∈ chunks)
    {i k j : Nat} {op_i op_k op_j : FlatOp}
    (hi : (i, op_i) ∈ c.ops) (hj : (j, op_j) ∈ c.ops)
    (hk : (k, op_k) ∈ chunks.flatMap ChunkGen.ops)
    (hik : i ≤ k) (hkj : k ≤ j) :
    (k, op_k) ∈ c.ops := by
  induction chunks with
  | nil => simp at hc
  | cons hd tl ih =>
    simp only [List.flatMap_cons] at hpw hk
    rw [List.pairwise_append] at hpw
    rcases hpw with ⟨hpw_hd, hpw_tl, hcross⟩
    simp only [List.mem_cons] at hc
    simp only [List.mem_append] at hk
    rcases hc with rfl | hc_tl
    · rcases hk with hk_hd | hk_tl
      · exact hk_hd
      · have := hcross (j, op_j) hj (k, op_k) hk_tl
        omega
    · rcases hk with hk_hd | hk_tl
      · have hi_tl : (i, op_i) ∈ tl.flatMap ChunkGen.ops :=
          List.mem_flatMap.mpr ⟨c, hc_tl, hi⟩
        have := hcross (k, op_k) hk_hd (i, op_i) hi_tl
        omega
      · exact ih hpw_tl hc_tl hk_tl

/-- Theorem 2e (No Barrier Crossing):
    For any `i < j < ops.length`, if `ops[i]` is a barrier/strict op, OR `ops[j]` is a barrier/strict op,
    OR ANY op `k` strictly between `i` and `j` is a barrier/strict op, then `i` strictly precedes `j`
    in the optimized output! -/
theorem no_crossing_barrier (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hbar : isBarrierOrStrict ops[i] = true ∨ isBarrierOrStrict ops[j] = true ∨
            ∃ (k : Nat) (hk : k < ops.length), i < k ∧ k < j ∧ isBarrierOrStrict ops[k] = true) :
    PrecedesIn (optimizeSetupIndexed dep ops) i j := by
  unfold optimizeSetupIndexed
  let chunks := splitAtBarriersGen Prod.snd (indexOps 0 ops)
  change PrecedesIn (optimizeChunksIndexed dep none chunks) i j
  have hflat : chunks.flatMap ChunkGen.ops = indexOps 0 ops :=
    splitAtBarriersGen_flatten Prod.snd (indexOps 0 ops)
  have hpw : (chunks.flatMap ChunkGen.ops).Pairwise (fun a b => a.1 < b.1) := by
    rw [hflat]; exact indexOps_pairwise_lt 0 ops
  have hmem_i : (i, ops[i]) ∈ chunks.flatMap ChunkGen.ops := by
    rw [hflat]; exact indexOps_mem_getElem ops i hi
  have hmem_j : (j, ops[j]) ∈ chunks.flatMap ChunkGen.ops := by
    rw [hflat]; exact indexOps_mem_getElem ops j hj
  apply optimizeChunksIndexed_preserves_cross_chunk dep none chunks hpw hmem_i hmem_j hij
  intro reg hreg ⟨hi_r, hj_r⟩
  have hnb := (splitAtBarriersGen_optimizable_no_barrier Prod.snd (indexOps 0 ops)
    (.optimizable reg) hreg).1
  rcases hbar with hbi | hbj | ⟨k, hk, hik, hkj, hbk⟩
  · have := hnb (i, ops[i]) hi_r; simp [hbi] at this
  · have := hnb (j, ops[j]) hj_r; simp [hbj] at this
  · have hmem_k : (k, ops[k]) ∈ chunks.flatMap ChunkGen.ops := by
      rw [hflat]; exact indexOps_mem_getElem ops k hk
    have hk_r : (k, ops[k]) ∈ reg :=
      between_mem_same_chunk chunks hpw (c := .optimizable reg) hreg hi_r hj_r hmem_k
        (Nat.le_of_lt hik) (Nat.le_of_lt hkj)
    have := hnb (k, ops[k]) hk_r
    simp [hbk] at this

/-- Corollary 2g: Every `.dwell` pause stays at its EXACT original index `k`. -/
theorem dwell_exact_index (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp)
    (k : Nat) (hk : k < ops.length) (hdwell : ops[k].kind = .dwell) :
    (optimizeSetupOps dep ops)[k]'(by rw [(optimizeSetupOps_perm dep ops).length_eq]; exact hk) =
    ops[k] :=
  barrier_exact_index dep ops k hk (by simp [isBarrierOrStrict, isHardBarrier, hdwell])

/-- Corollary 2h: No cutting operation can ever be hoisted across a `.dwell` pause. -/
theorem no_crossing_dwell (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp)
    (i k j : Nat) (hi : i < ops.length) (hk : k < ops.length) (hj : j < ops.length)
    (hik : i < k) (hkj : k < j) (hdwell : ops[k].kind = .dwell) :
    PrecedesIn (optimizeSetupIndexed dep ops) i j :=
  no_crossing_barrier dep ops i j hi hj (Nat.lt_trans hik hkj)
    (Or.inr (Or.inr ⟨k, hk, hik, hkj, by simp [isBarrierOrStrict, isHardBarrier, hdwell]⟩))

/-- Theorem 2f (No Work-Plane Crossing):
    No operation ever crosses a `workPlane` change boundary! -/
theorem no_crossing_workPlane_change (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hwp : ∃ (k : Nat) (hk : k + 1 < ops.length),
      i ≤ k ∧ k + 1 ≤ j ∧ ops[k].workPlane ≠ ops[k + 1].workPlane) :
    PrecedesIn (optimizeSetupIndexed dep ops) i j := by
  unfold optimizeSetupIndexed
  let chunks := splitAtBarriersGen Prod.snd (indexOps 0 ops)
  change PrecedesIn (optimizeChunksIndexed dep none chunks) i j
  have hflat : chunks.flatMap ChunkGen.ops = indexOps 0 ops :=
    splitAtBarriersGen_flatten Prod.snd (indexOps 0 ops)
  have hpw : (chunks.flatMap ChunkGen.ops).Pairwise (fun a b => a.1 < b.1) := by
    rw [hflat]; exact indexOps_pairwise_lt 0 ops
  have hmem_i : (i, ops[i]) ∈ chunks.flatMap ChunkGen.ops := by
    rw [hflat]; exact indexOps_mem_getElem ops i hi
  have hmem_j : (j, ops[j]) ∈ chunks.flatMap ChunkGen.ops := by
    rw [hflat]; exact indexOps_mem_getElem ops j hj
  apply optimizeChunksIndexed_preserves_cross_chunk dep none chunks hpw hmem_i hmem_j hij
  intro reg hreg ⟨hi_r, hj_r⟩
  rcases hwp with ⟨k, hk, hik, hkj, hneq⟩
  have hk0 : k < ops.length := by omega
  have hmem_k : (k, ops[k]) ∈ chunks.flatMap ChunkGen.ops := by
    rw [hflat]; exact indexOps_mem_getElem ops k hk0
  have hmem_k1 : (k + 1, ops[k + 1]) ∈ chunks.flatMap ChunkGen.ops := by
    rw [hflat]; exact indexOps_mem_getElem ops (k + 1) hk
  have hk_r : (k, ops[k]) ∈ reg :=
    between_mem_same_chunk chunks hpw (c := .optimizable reg) hreg hi_r hj_r hmem_k
      hik (by omega)
  have hk1_r : (k + 1, ops[k + 1]) ∈ reg :=
    between_mem_same_chunk chunks hpw (c := .optimizable reg) hreg hi_r hj_r hmem_k1
      (by omega) hkj
  have hsame := (splitAtBarriersGen_optimizable_no_barrier Prod.snd (indexOps 0 ops)
    (.optimizable reg) hreg).2 (k, ops[k]) hk_r (k + 1, ops[k + 1]) hk1_r
  exact hneq hsame

-- ============================================================================
-- Section 6: Dependency / Precedence Preservation Theorems
-- ============================================================================

private theorem pairwise_lt_sublist {xs ys : List (Nat × FlatOp)}
    (hsub : List.Sublist xs ys) (hpw : ys.Pairwise (fun a b => a.1 < b.1)) :
    xs.Pairwise (fun a b => a.1 < b.1) :=
  hpw.sublist hsub

private theorem mem_of_ne_of_erase {α : Type u} {pre post : List α} {u x : α}
    (hx : x ∈ pre ++ u :: post) (hne : x ≠ u) : x ∈ pre ++ post := by
  simp only [List.mem_append, List.mem_cons] at hx ⊢
  rcases hx with h | rfl | h
  · exact Or.inl h
  · exact absurd rfl hne
  · exact Or.inr h

/-- Inside any barrier-free region, `scheduleLoop` preserves EVERY dependency edge `i < j ∧ dep op_i op_j`. -/
theorem scheduleLoop_preserves_dep (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (rem : List (Nat × FlatOp)) (hpw : rem.Pairwise (fun a b => a.1 < b.1))
    {i j : Nat} {op_i op_j : FlatOp}
    (hi : (i, op_i) ∈ rem) (hj : (j, op_j) ∈ rem)
    (hij : i < j) (hdep : dep op_i op_j = true) :
    PrecedesIn (scheduleLoop dep cur rem) i j := by
  induction hlen : rem.length using Nat.strongRecOn generalizing rem cur with
  | ind n ih =>
    cases rem with
    | nil => simp at hi
    | cons x xs =>
      -- Helper: `(j, op_j)` cannot be ready while `(i, op_i) ∈ x :: xs`
      have hj_not_ready : isReady dep (x :: xs) (j, op_j) = false := by
        simp only [isReady, List.all_eq_false]
        exact ⟨(i, op_i), hi, by simp [hij, hdep]⟩
      -- Helper: `x` cannot equal `(j, op_j)` because `x` is the minimum index in `x :: xs`
      have hx_ne_j : x ≠ (j, op_j) := by
        intro hxj
        subst hxj
        have hlt_all := (List.pairwise_cons.mp hpw).1
        simp only [List.mem_cons] at hi
        rcases hi with heq | hi_xs
        · cases heq; omega
        · have := hlt_all (i, op_i) hi_xs
          omega
      have hj_xs : (j, op_j) ∈ xs := by
        simp only [List.mem_cons] at hj
        exact hj.resolve_left (Ne.symm hx_ne_j)
      have hpw_xs : xs.Pairwise (fun a b => a.1 < b.1) := (List.pairwise_cons.mp hpw).2
      have hxs_lt : xs.length < n := by simp at hlen; omega
      -- Handle the fallback branch (picking `x`)
      have hpick_head : ∀ cur', PrecedesIn (x :: scheduleLoop dep cur' xs) i j := by
        intro cur'
        by_cases hxi : x = (i, op_i)
        · subst hxi
          have hj_out : (j, op_j) ∈ scheduleLoop dep cur' xs :=
            (scheduleLoop_perm dep cur' xs).mem_iff.mpr hj_xs
          rcases List.append_of_mem hj_out with ⟨mid, post, heq⟩
          exact ⟨[], mid, post, op_i, op_j, by simp [heq]⟩
        · have hi_xs : (i, op_i) ∈ xs := by
            simp only [List.mem_cons] at hi
            exact hi.resolve_left (Ne.symm hxi)
          exact precedesIn_cons (ih _ hxs_lt cur' xs hpw_xs hi_xs hj_xs rfl)
      cases cur with
      | none =>
        rw [scheduleLoop.eq_def]; dsimp only
        exact hpick_head _
      | some t =>
        rw [scheduleLoop.eq_def]; dsimp only
        split
        · next u rest hpick =>
          rcases pickMatchingLoop_spec dep t (x :: xs) (x :: xs) u rest hpick with
            ⟨hready_u, _, pre, post, hrem_eq, hrest_eq⟩
          have hu_ne_j : u ≠ (j, op_j) := by
            intro huj; subst huj
            rw [hj_not_ready] at hready_u
            contradiction
          have hj_rest : (j, op_j) ∈ rest := by
            rw [hrest_eq]
            apply mem_of_ne_of_erase (u := u)
            · rw [← hrem_eq]; exact hj
            · exact Ne.symm hu_ne_j
          by_cases hui : u = (i, op_i)
          · subst hui
            have hj_out : (j, op_j) ∈ scheduleLoop dep (some t) rest :=
              (scheduleLoop_perm dep (some t) rest).mem_iff.mpr hj_rest
            rcases List.append_of_mem hj_out with ⟨mid, post', heq⟩
            exact ⟨[], mid, post', op_i, op_j, by simp [heq]⟩
          · have hi_rest : (i, op_i) ∈ rest := by
              rw [hrest_eq]
              apply mem_of_ne_of_erase (u := u)
              · rw [← hrem_eq]; exact hi
              · exact Ne.symm hui
            have hrest_sub : List.Sublist rest (x :: xs) := by
              rw [hrem_eq, hrest_eq]
              exact List.Sublist.append (List.Sublist.refl pre) (List.Sublist.cons u (List.Sublist.refl post))
            have hpw_rest : rest.Pairwise (fun a b => a.1 < b.1) :=
              pairwise_lt_sublist hrest_sub hpw
            have hrest_lt : rest.length < n := by
              have := pickMatching_length dep t (x :: xs) u rest hpick
              omega
            exact precedesIn_cons (ih _ hrest_lt (some t) rest hpw_rest hi_rest hj_rest rfl)
        · exact hpick_head _

/-- Theorem 3a (Universal Precedence / Dependency Preservation):
    For ANY dependency predicate `dep`, ANY setup `ops`, and ANY `i < j < ops.length`:
    if `dep ops[i] ops[j] = true`, then `ops[i]` strictly precedes `ops[j]` in the optimized schedule. -/
theorem optimizeSetup_preserves_dep (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hdep : dep ops[i] ops[j] = true) :
    PrecedesIn (optimizeSetupIndexed dep ops) i j := by
  unfold optimizeSetupIndexed
  let chunks := splitAtBarriersGen Prod.snd (indexOps 0 ops)
  change PrecedesIn (optimizeChunksIndexed dep none chunks) i j
  have hflat : chunks.flatMap ChunkGen.ops = indexOps 0 ops :=
    splitAtBarriersGen_flatten Prod.snd (indexOps 0 ops)
  have hpw : (chunks.flatMap ChunkGen.ops).Pairwise (fun a b => a.1 < b.1) := by
    rw [hflat]; exact indexOps_pairwise_lt 0 ops
  have hmem_i : (i, ops[i]) ∈ chunks.flatMap ChunkGen.ops := by
    rw [hflat]; exact indexOps_mem_getElem ops i hi
  have hmem_j : (j, ops[j]) ∈ chunks.flatMap ChunkGen.ops := by
    rw [hflat]; exact indexOps_mem_getElem ops j hj
  -- Prove by induction on `chunks`
  have hgo : ∀ (cur : Option String) (cs : List (ChunkGen (Nat × FlatOp))),
      (cs.flatMap ChunkGen.ops).Pairwise (fun a b => a.1 < b.1) →
      (i, ops[i]) ∈ cs.flatMap ChunkGen.ops →
      (j, ops[j]) ∈ cs.flatMap ChunkGen.ops →
      PrecedesIn (optimizeChunksIndexed dep cur cs) i j := by
    intro cur cs
    induction cs generalizing cur with
    | nil => intro _ h; simp at h
    | cons c rest ih =>
      intro hpw_cs hi_cs hj_cs
      simp only [List.flatMap_cons] at hpw_cs hi_cs hj_cs
      rw [List.pairwise_append] at hpw_cs
      rcases hpw_cs with ⟨hpw_c, hpw_rest, hcross⟩
      simp only [List.mem_append] at hi_cs hj_cs
      rcases hi_cs with hi_c | hi_r
      · rcases hj_cs with hj_c | hj_r
        · -- Both in `c`
          cases c with
          | fixed grp =>
            simp only [optimizeChunksIndexed]
            apply precedesIn_append_left
            have hgrp_prec : ∀ l : List (Nat × FlatOp),
                l.Pairwise (fun a b => a.1 < b.1) →
                (i, ops[i]) ∈ l → (j, ops[j]) ∈ l → PrecedesIn l i j := by
              intro l hl hli hlj
              induction l with
              | nil => simp at hli
              | cons a as ihl =>
                rw [List.pairwise_cons] at hl
                simp only [List.mem_cons] at hli hlj
                rcases hli with rfl | hli
                · rcases hlj with heq | hlj
                  · cases heq; omega
                  · rcases List.append_of_mem hlj with ⟨m, p, rfl⟩
                    exact ⟨[], m, p, ops[i], ops[j], rfl⟩
                · rcases hlj with rfl | hlj
                  · have := hl.1 (i, ops[i]) hli; omega
                  · exact precedesIn_cons (ihl hl.2 hli hlj)
            exact hgrp_prec grp hpw_c hi_c hj_c
          | optimizable reg =>
            simp only [optimizeChunksIndexed]
            apply precedesIn_append_left
            exact scheduleLoop_preserves_dep dep cur reg hpw_c hi_c hj_c hij hdep
        · -- `i` in `c`, `j` in `rest`
          cases c with
          | fixed grp =>
            simp only [optimizeChunksIndexed]
            have hj_out : (j, ops[j]) ∈ optimizeChunksIndexed dep (endTool cur (grp.map Prod.snd)) rest :=
              (optimizeChunksIndexed_perm dep _ rest).mem_iff.mpr hj_r
            exact precedesIn_of_mem_append hi_c hj_out
          | optimizable reg =>
            simp only [optimizeChunksIndexed]
            have hj_out : (j, ops[j]) ∈ optimizeChunksIndexed dep (endTool cur ((scheduleLoop dep cur reg).map Prod.snd)) rest :=
              (optimizeChunksIndexed_perm dep _ rest).mem_iff.mpr hj_r
            exact precedesIn_of_mem_append ((scheduleLoop_perm dep cur reg).mem_iff.mpr hi_c) hj_out
      · rcases hj_cs with hj_c | hj_r
        · have := hcross (j, ops[j]) hj_c (i, ops[i]) hi_r; omega
        · cases c with
          | fixed grp =>
            simp only [optimizeChunksIndexed]
            exact precedesIn_append_right grp _ (ih _ hpw_rest hi_r hj_r)
          | optimizable reg =>
            simp only [optimizeChunksIndexed]
            exact precedesIn_append_right _ _ (ih _ hpw_rest hi_r hj_r)
  exact hgo none chunks hpw hmem_i hmem_j

-- Concrete ClearNC Manufacturing Precedence Corollaries --

private theorem sharesAny_of_mem [DecidableEq α] {x : α} {xs ys : List α}
    (hx : x ∈ xs) (hy : x ∈ ys) : sharesAny xs ys = true := by
  unfold sharesAny
  rw [List.any_eq_true]
  exact ⟨x, hx, List.contains_iff_mem.mpr hy⟩

/-- Corollary 3b (All Milling Flavors: `mill3`, `mill5`, `millTurn`):
    Hole chains (`spot_drill -> drill -> countersink -> ream -> bore -> tap`) on any shared
    quantized XY point ALWAYS preserve exact machining order. -/
theorem mill_hole_chain_preserved (flavor : Flavor) (hmill : isMillFlavor flavor = true)
    (ops : List FlatOp) (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (pt : Point2D) (hpi : pt ∈ ops[i].holePts) (hpj : pt ∈ ops[j].holePts) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  have hsh := sharesAny_of_mem hpi hpj
  simp [hasDependency, hmill, hsh]

theorem mill3_hole_chain_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (pt : Point2D) (hpi : pt ∈ ops[i].holePts) (hpj : pt ∈ ops[j].holePts) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .mill3) ops) i j :=
  mill_hole_chain_preserved .mill3 rfl ops i j hi hj hij pt hpi hpj

theorem mill5_hole_chain_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (pt : Point2D) (hpi : pt ∈ ops[i].holePts) (hpj : pt ∈ ops[j].holePts) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .mill5) ops) i j :=
  mill_hole_chain_preserved .mill5 rfl ops i j hi hj hij pt hpi hpj

theorem millTurn_hole_chain_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (pt : Point2D) (hpi : pt ∈ ops[i].holePts) (hpj : pt ∈ ops[j].holePts) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .millTurn) ops) i j :=
  mill_hole_chain_preserved .millTurn rfl ops i j hi hj hij pt hpi hpj

/-- Corollary 3c: Shared contours/boundaries/islands (`pocket -> rest_pocket -> profile_* -> edge_break`)
    ALWAYS preserve exact machining order across `mill3`, `mill5`, and `millTurn`. -/
theorem mill_shared_contour_preserved (flavor : Flavor) (hmill : isMillFlavor flavor = true)
    (ops : List FlatOp) (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (c : String) (hci : c ∈ ops[i].contours) (hcj : c ∈ ops[j].contours) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  have hsh := sharesAny_of_mem hci hcj
  simp [hasDependency, hmill, hsh]

theorem mill3_shared_contour_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (c : String) (hci : c ∈ ops[i].contours) (hcj : c ∈ ops[j].contours) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .mill3) ops) i j :=
  mill_shared_contour_preserved .mill3 rfl ops i j hi hj hij c hci hcj

/-- Corollary 3d: 3D roughing (`level_rough` or `pocket`) ALWAYS precedes 3D finishing
    (`surface_finish`, `sampled_surface`, or `raw_toolpath`) across `mill3`, `mill5`, and `millTurn`. -/
theorem mill_rough_before_finish_preserved (flavor : Flavor) (hmill : isMillFlavor flavor = true)
    (ops : List FlatOp) (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hrough : ops[i].kind = .levelRough ∨ ops[i].kind = .pocket)
    (hfin : ops[j].kind = .surfaceFinish ∨ ops[j].kind = .sampledSurface ∨ ops[j].kind = .rawToolpath) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  rcases hrough with hr | hr <;> rcases hfin with hf | hf | hf <;> simp [hasDependency, hmill, hr, hf]

theorem mill3_rough_before_finish_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hrough : ops[i].kind = .levelRough ∨ ops[i].kind = .pocket)
    (hfin : ops[j].kind = .surfaceFinish ∨ ops[j].kind = .sampledSurface ∨ ops[j].kind = .rawToolpath) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .mill3) ops) i j :=
  mill_rough_before_finish_preserved .mill3 rfl ops i j hi hj hij hrough hfin

/-- Corollary 3e: Pocket/roughing ALWAYS precedes a pocket-floor hole (`z_top < -1e-3 mm`)
    across `mill3`, `mill5`, and `millTurn`. -/
theorem mill_pocket_before_floor_hole_preserved (flavor : Flavor) (hmill : isMillFlavor flavor = true)
    (ops : List FlatOp) (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hpkt : ops[i].kind = .pocket ∨ ops[i].kind = .restPocket ∨ ops[i].kind = .levelRough)
    (hpts : ops[j].holePts ≠ [])
    (zt : Int) (hzt : ops[j].zTopMicrons = some zt) (hneg : zt < -1) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  rcases hpkt with hp | hp | hp <;> simp [hasDependency, hmill, hp, hpts, hzt, hneg]

theorem mill3_pocket_before_floor_hole_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hpkt : ops[i].kind = .pocket ∨ ops[i].kind = .restPocket ∨ ops[i].kind = .levelRough)
    (hpts : ops[j].holePts ≠ [])
    (zt : Int) (hzt : ops[j].zTopMicrons = some zt) (hneg : zt < -1) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .mill3) ops) i j :=
  mill_pocket_before_floor_hole_preserved .mill3 rfl ops i j hi hj hij hpkt hpts zt hzt hneg

/-- Corollary 3e2: `rest_pocket` referencing `from_tool` ALWAYS waits for earlier ops using
    `from_tool`, even when contour/boundary names do not overlap! -/
theorem mill_rest_pocket_from_tool_preserved (flavor : Flavor) (hmill : isMillFlavor flavor = true)
    (ops : List FlatOp) (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (ft : String) (htool : ops[i].tool = some ft)
    (hrp : ops[j].kind = .restPocket) (hft : ops[j].fromTool = some ft) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  simp [hasDependency, hmill, htool, hrp, hft]

/-- Corollary 3f: Lathe OD sequence (`turn_rough -> turn_finish -> od groove -> rear turn_rough`)
    NEVER reorders any external turning/grooving/threading op on `lathe` OR `millTurn`. -/
theorem lathe_flavor_od_sequence_preserved (flavor : Flavor) (hlathe : isLatheFlavor flavor = true)
    (ops : List FlatOp) (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hodi : isLatheOdOp ops[i] = true) (hodj : isLatheOdOp ops[j] = true) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  simp [hasDependency, hlathe, hodi, hodj]

theorem lathe_od_sequence_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hodi : isLatheOdOp ops[i] = true) (hodj : isLatheOdOp ops[j] = true) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .lathe) ops) i j :=
  lathe_flavor_od_sequence_preserved .lathe rfl ops i j hi hj hij hodi hodj

theorem millTurn_od_sequence_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hodi : isLatheOdOp ops[i] = true) (hodj : isLatheOdOp ops[j] = true) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .millTurn) ops) i j :=
  lathe_flavor_od_sequence_preserved .millTurn rfl ops i j hi hj hij hodi hodj

/-- Corollary 3g: Lathe ID / axial sequence (`center_drill -> drill -> bore_rough -> bore_finish -> tap`)
    NEVER reorders any internal/centerline op on `lathe` OR `millTurn`. -/
theorem lathe_flavor_id_sequence_preserved (flavor : Flavor) (hlathe : isLatheFlavor flavor = true)
    (ops : List FlatOp) (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hidi : isLatheIdOrAxialOp ops[i] = true) (hidj : isLatheIdOrAxialOp ops[j] = true) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  simp [hasDependency, hlathe, hidi, hidj]

theorem lathe_id_sequence_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hidi : isLatheIdOrAxialOp ops[i] = true) (hidj : isLatheIdOrAxialOp ops[j] = true) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .lathe) ops) i j :=
  lathe_flavor_id_sequence_preserved .lathe rfl ops i j hi hj hij hidi hidj

theorem millTurn_id_sequence_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hidi : isLatheIdOrAxialOp ops[i] = true) (hidj : isLatheIdOrAxialOp ops[j] = true) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .millTurn) ops) i j :=
  lathe_flavor_id_sequence_preserved .millTurn rfl ops i j hi hj hij hidi hidj

/-- Corollary 3h: Lathe operations sharing a named profile strictly preserve order
    on `lathe` OR `millTurn`. -/
theorem lathe_flavor_shared_profile_preserved (flavor : Flavor) (hlathe : isLatheFlavor flavor = true)
    (ops : List FlatOp) (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (prof : String) (hpi : ops[i].profile = some prof) (hpj : ops[j].profile = some prof) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  simp [hasDependency, hlathe, hpi, hpj]

theorem lathe_shared_profile_preserved (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (prof : String) (hpi : ops[i].profile = some prof) (hpj : ops[j].profile = some prof) :
    PrecedesIn (optimizeSetupIndexed (hasDependency .lathe) ops) i j :=
  lathe_flavor_shared_profile_preserved .lathe rfl ops i j hi hj hij prof hpi hpj

/-- Corollary 3i: Operations expanded from the same non-empty macro call ALWAYS preserve order
    (across ALL ClearNC flavors). -/
theorem macro_instance_order_preserved (flavor : Flavor) (ops : List FlatOp)
    (i j : Nat) (hi : i < ops.length) (hj : j < ops.length) (hij : i < j)
    (hstep : ops[i].stepIndex = ops[j].stepIndex)
    (htf : ops[i].transformLabel = ops[j].transformLabel)
    (hmt : ops[i].macroTrace = ops[j].macroTrace)
    (hne : ops[i].macroTrace ≠ []) :
    PrecedesIn (optimizeSetupIndexed (hasDependency flavor) ops) i j := by
  apply optimizeSetup_preserves_dep _ ops i j hi hj hij
  have hne_j : ops[j].macroTrace ≠ [] := hmt ▸ hne
  simp [hasDependency, hstep, htf, hmt, hne_j]

-- ============================================================================
-- Section 7: Tool-Change Monotonicity & Dependency-Free Global Optimality
-- ============================================================================

/-- Extract the exact sublist of operations that trigger a tool change starting from `cur`. -/
def toolChangeOps (cur : Option String) : List FlatOp → List FlatOp
  | [] => []
  | op :: rest =>
    match effectiveTool op with
    | none => toolChangeOps cur rest
    | some t =>
      if cur == some t then
        toolChangeOps (some t) rest
      else
        op :: toolChangeOps (some t) rest

/-- Every op in `sub` uses a tool strictly different from the preceding active tool. -/
def Alternating (cur : Option String) : List FlatOp → Prop
  | [] => True
  | op :: rest =>
    ∃ t, effectiveTool op = some t ∧ cur ≠ some t ∧ Alternating (some t) rest

theorem toolChangeOps_length (cur : Option String) (xs : List FlatOp) :
    (toolChangeOps cur xs).length = countToolChangesFrom cur xs := by
  induction xs generalizing cur with
  | nil => rfl
  | cons op rest ih =>
    simp only [toolChangeOps, countToolChangesFrom]
    cases heff : effectiveTool op with
    | none => exact ih cur
    | some t =>
      by_cases hcur : cur == some t
      · simp [hcur, ih (some t)]
      · simp [hcur, ih (some t)]
        omega

theorem toolChangeOps_alternating (cur : Option String) (xs : List FlatOp) :
    Alternating cur (toolChangeOps cur xs) := by
  induction xs generalizing cur with
  | nil => trivial
  | cons op rest ih =>
    simp only [toolChangeOps]
    cases heff : effectiveTool op with
    | none => exact ih cur
    | some t =>
      by_cases hcur : cur == some t
      · simp only [hcur, ↓reduceIte]
        rw [beq_iff_eq.mp hcur]
        exact ih (some t)
      · simp only [hcur, Bool.false_eq_true, ↓reduceIte]
        have hne : cur ≠ some t := by
          intro heq; subst heq; simp at hcur
        exact ⟨t, heff, hne, ih (some t)⟩

theorem toolChangeOps_append (cur : Option String) (xs ys : List FlatOp) :
    toolChangeOps cur (xs ++ ys) =
      toolChangeOps cur xs ++ toolChangeOps (endTool cur xs) ys := by
  induction xs generalizing cur with
  | nil => simp [toolChangeOps, endTool]
  | cons op rest ih =>
    simp only [List.cons_append, toolChangeOps, endTool, updateTool]
    cases heff : effectiveTool op with
    | none => exact ih cur
    | some t =>
      by_cases hcur : cur == some t
      · simp [hcur, ih (some t)]
      · simp [hcur, ih (some t)]

theorem toolChangeOps_sublist_self (cur : Option String) (xs : List FlatOp) :
    List.Sublist (toolChangeOps cur xs) xs := by
  induction xs generalizing cur with
  | nil => exact List.Sublist.slnil
  | cons op rest ih =>
    simp only [toolChangeOps]
    cases heff : effectiveTool op with
    | none => exact List.Sublist.cons op (ih cur)
    | some t =>
      by_cases hcur : cur == some t
      · simp only [hcur, ↓reduceIte]
        exact List.Sublist.cons op (ih (some t))
      · simp only [hcur, Bool.false_eq_true, ↓reduceIte]
        exact List.Sublist.cons_cons op (ih (some t))

/-- Key Subsequence Witness Lemma:
    If `sub` is ANY alternating-tool subsequence of `xs` starting from `cur`,
    then `xs` must perform at least `sub.length` tool changes! -/
theorem alternating_sublist_le_countToolChanges (xs : List FlatOp) :
    ∀ (cur : Option String) (sub : List FlatOp),
      List.Sublist sub xs → Alternating cur sub →
      sub.length ≤ countToolChangesFrom cur xs := by
  induction xs with
  | nil =>
    intro cur sub hsub _
    cases hsub
    simp [countToolChangesFrom]
  | cons x xs ih =>
    intro cur sub hsub halt
    simp only [countToolChangesFrom]
    cases heffx : effectiveTool x with
    | none =>
      cases hsub with
      | cons _ hsub' =>
        exact ih cur sub hsub' halt
      | cons_cons _ hsub' =>
        rcases halt with ⟨t, htx, _, _⟩
        rw [heffx] at htx
        contradiction
    | some tx =>
      by_cases hcur : cur = some tx
      · subst hcur
        simp only [beq_self_eq_true, ↓reduceIte, Nat.zero_add]
        cases hsub with
        | cons _ hsub' =>
          exact ih (some tx) sub hsub' halt
        | cons_cons _ hsub' =>
          rcases halt with ⟨t, htx, hne, _⟩
          rw [heffx] at htx
          cases htx
          exact absurd rfl hne
      · have hcur_beq : (cur == some tx) = false := by
          cases h : (cur == some tx) with
          | false => rfl
          | true => exact absurd (beq_iff_eq.mp h) hcur
        simp only [hcur_beq, Bool.false_eq_true, ↓reduceIte]
        cases hsub with
        | cons_cons _ hsub' =>
          rcases halt with ⟨t, htx, _, halt'⟩
          rw [heffx] at htx
          cases htx
          have h := ih (some tx) _ hsub' halt'
          simp only [List.length_cons]
          omega
        | cons _ hsub' =>
          cases sub with
          | nil => simp
          | cons y sub' =>
            rcases halt with ⟨ty, hty, _, halt'⟩
            by_cases htyx : ty = tx
            · subst htyx
              have hsub'' : List.Sublist sub' xs :=
                (List.Sublist.cons y (List.Sublist.refl sub')).trans hsub'
              have h := ih (some ty) sub' hsub'' halt'
              simp only [List.length_cons]
              omega
            · have halt_new : Alternating (some tx) (y :: sub') :=
                ⟨ty, hty, fun heq => htyx (Option.some.inj heq).symm, halt'⟩
              have h := ih (some tx) (y :: sub') hsub' halt_new
              omega

/-- Core Structural Property of ClearNC's Greedy Scheduler:
    Every tool-change op emitted by `scheduleLoop` is a subsequence of the input region!
    Why: whenever a matching tool is picked, it causes 0 tool changes; whenever a tool change
    occurs, the scheduler picks the earliest unscheduled op (`rem.head`), preserving input order! -/
theorem scheduleLoop_toolChangeOps_sublist (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (rem : List (Nat × FlatOp)) :
    List.Sublist (toolChangeOps cur ((scheduleLoop dep cur rem).map Prod.snd))
      (rem.map Prod.snd) := by
  induction hlen : rem.length using Nat.strongRecOn generalizing rem cur with
  | ind n ih =>
    cases rem with
    | nil => simp [scheduleLoop, toolChangeOps]
    | cons x xs =>
      -- Helper for the fallback branch (picking head `x`)
      have hhead :
          List.Sublist
            (toolChangeOps cur (x.2 :: (scheduleLoop dep (updateTool cur x.2) xs).map Prod.snd))
            (x.2 :: xs.map Prod.snd) := by
        have hlt : xs.length < n := by simp at hlen; omega
        have hih := ih _ hlt (updateTool cur x.2) xs rfl
        simp only [toolChangeOps]
        cases heff : effectiveTool x.2 with
        | none =>
          simp only [updateTool, heff] at hih ⊢
          exact List.Sublist.cons x.2 hih
        | some t =>
          simp only [updateTool, heff] at hih ⊢
          by_cases hcur : cur == some t
          · simp only [hcur, ↓reduceIte]
            exact List.Sublist.cons x.2 hih
          · simp only [hcur, Bool.false_eq_true, ↓reduceIte]
            exact List.Sublist.cons_cons x.2 hih
      cases cur with
      | none =>
        rw [scheduleLoop.eq_def]; dsimp only
        simp only [List.map_cons]
        exact hhead
      | some t =>
        rw [scheduleLoop.eq_def]; dsimp only
        split
        · next u rest hpick =>
          rcases pickMatchingLoop_spec dep t (x :: xs) (x :: xs) u rest hpick with
            ⟨_, htool_u, pre, post, hrem_eq, hrest_eq⟩
          have hrest_lt : rest.length < n := by
            have := pickMatching_length dep t (x :: xs) u rest hpick
            omega
          have hih := ih _ hrest_lt (some t) rest rfl
          have hsub_rest : List.Sublist (rest.map Prod.snd) ((x :: xs).map Prod.snd) := by
            rw [hrem_eq, hrest_eq]
            simp only [List.map_append, List.map_cons]
            exact List.Sublist.append (List.Sublist.refl _)
              (List.Sublist.cons u.2 (List.Sublist.refl _))
          simp only [List.map_cons, toolChangeOps, htool_u, beq_self_eq_true, ↓reduceIte]
          exact hih.trans hsub_rest
        · simp only [List.map_cons]
          exact hhead

/-- Multi-chunk extension: across ALL fixed barriers and optimizable regions combined,
    the tool-change ops of `optimizeChunksIndexed` form a subsequence of the original input! -/
theorem optimizeChunksIndexed_toolChangeOps_sublist (dep : FlatOp → FlatOp → Bool)
    (cur : Option String) (chunks : List (ChunkGen (Nat × FlatOp))) :
    List.Sublist
      (toolChangeOps cur ((optimizeChunksIndexed dep cur chunks).map Prod.snd))
      ((chunks.flatMap ChunkGen.ops).map Prod.snd) := by
  induction chunks generalizing cur with
  | nil => simp [optimizeChunksIndexed, toolChangeOps]
  | cons c rest ih =>
    cases c with
    | fixed grp =>
      simp only [optimizeChunksIndexed, List.flatMap_cons, ChunkGen.ops, List.map_append,
        toolChangeOps_append]
      exact List.Sublist.append (toolChangeOps_sublist_self cur (grp.map Prod.snd)) (ih _)
    | optimizable reg =>
      simp only [optimizeChunksIndexed, List.flatMap_cons, ChunkGen.ops, List.map_append,
        toolChangeOps_append]
      exact List.Sublist.append (scheduleLoop_toolChangeOps_sublist dep cur reg) (ih _)

/-- Theorem 4a (Region-Level Tool-Change Monotonicity):
    Within any barrier-free region, for ANY DAG `dep` and ANY incoming tool `cur`,
    greedy batching NEVER increases tool changes! -/
theorem scheduleRegion_toolChanges_le (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (reg : List FlatOp) :
    countToolChangesFrom cur (scheduleRegion dep cur reg) ≤ countToolChangesFrom cur reg := by
  unfold scheduleRegion
  rw [← toolChangeOps_length]
  have hsub := scheduleLoop_toolChangeOps_sublist dep cur (indexOps 0 reg)
  rw [indexOps_map_snd] at hsub
  exact alternating_sublist_le_countToolChanges reg cur _ hsub (toolChangeOps_alternating cur _)

/-- Theorem 4b (Global Setup-Level Tool-Change Monotonicity):
    Across ALL barriers, strict steps, work planes, and arbitrary DAG dependencies,
    `optimizeSetupOps` NEVER increases tool changes relative to unbatched execution! -/
theorem optimizeSetupOps_toolChanges_le (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp) :
    countToolChanges (optimizeSetupOps dep ops) ≤ countToolChanges ops := by
  unfold countToolChanges optimizeSetupOps optimizeSetupIndexed
  rw [← toolChangeOps_length]
  have hsub := optimizeChunksIndexed_toolChangeOps_sublist dep none
    (splitAtBarriersGen Prod.snd (indexOps 0 ops))
  rw [splitAtBarriersGen_flatten, indexOps_map_snd] at hsub
  exact alternating_sublist_le_countToolChanges ops none _ hsub (toolChangeOps_alternating none _)

/-- Theorem 4c (Whole-Program Tool-Change Monotonicity):
    `optimizeProgram` NEVER increases total tool changes across the entire program! -/
theorem optimizeProgram_toolChanges_le (prog : Program) (override : Option Bool) :
    programToolChanges (optimizeProgram prog override) ≤ programToolChanges prog := by
  unfold programToolChanges optimizeProgram
  simp only [List.map_map]
  have hsum : ∀ (ss : List Setup),
      (ss.map (fun x => countToolChanges (optimizeSetup prog.flavor prog.toolOrder override x).ops)).sum ≤
      (ss.map (fun x => countToolChanges x.ops)).sum := by
    intro ss
    induction ss with
    | nil => simp
    | cons s rest ih =>
      simp only [List.map_cons, List.sum_cons]
      have hs : countToolChanges (optimizeSetup prog.flavor prog.toolOrder override s).ops ≤
          countToolChanges s.ops := by
        unfold optimizeSetup
        split
        · exact Nat.le_refl _
        · exact optimizeSetupOps_toolChanges_le _ _
      omega
  exact hsum prog.setups

-- Dependency-Free Same-Tool Contiguity & Global Optimality over ALL Permutations --

/-- Predicate: tool `t` never appears in `ops`. -/
def NoTool (t : String) (ops : List FlatOp) : Prop :=
  ∀ op ∈ ops, effectiveTool op ≠ some t

/-- Predicate: once the active tool switches away from a tool `t`, `t` never appears again
    (each tool forms at most one contiguous batch). -/
def ContiguousTools : Option String → List FlatOp → Prop
  | _, [] => True
  | cur, op :: rest =>
    match effectiveTool op with
    | none => ContiguousTools cur rest
    | some t =>
      (match cur with
       | some c => c ≠ t → NoTool c (op :: rest)
       | none => True) ∧
      ContiguousTools (some t) rest

private theorem isReady_noDep (rem : List (Nat × FlatOp)) (x : Nat × FlatOp) :
    isReady (fun _ _ => false) rem x = true := by
  simp [isReady]

private theorem pickMatchingLoop_none_noDep (t : String) (fullRem xs : List (Nat × FlatOp))
    (h : pickMatchingLoop (fun _ _ => false) t fullRem xs = none) :
    ∀ y ∈ xs, effectiveTool y.2 ≠ some t := by
  induction xs with
  | nil => simp
  | cons y ys ih =>
    simp only [pickMatchingLoop, isReady_noDep, Bool.true_and] at h
    split at h
    · contradiction
    · next hne =>
      cases hrec : pickMatchingLoop (fun _ _ => false) t fullRem ys with
      | some p => simp [hrec] at h
      | none =>
        intro z hz
        simp only [List.mem_cons] at hz
        rcases hz with rfl | hz
        · intro heq; simp [heq] at hne
        · exact ih hrec z hz

/-- Theorem 4d (Dependency-Free Same-Tool Grouping):
    In a dependency-free region (`dep = fun _ _ => false`), `scheduleLoop` drains every
    operation using the current tool before switching — so each tool runs in a single
    contiguous batch and is NEVER revisited! -/
theorem scheduleLoop_independent_contiguous (cur : Option String) (rem : List (Nat × FlatOp)) :
    ContiguousTools cur ((scheduleLoop (fun _ _ => false) cur rem).map Prod.snd) := by
  induction hlen : rem.length using Nat.strongRecOn generalizing rem cur with
  | ind n ih =>
    cases rem with
    | nil => simp [scheduleLoop, ContiguousTools]
    | cons x xs =>
      cases cur with
      | none =>
        rw [scheduleLoop.eq_def]; dsimp only
        have hlt : xs.length < n := by simp at hlen; omega
        simp only [List.map_cons, ContiguousTools]
        cases heff : effectiveTool x.2 with
        | none =>
          have := ih _ hlt none xs rfl
          simpa [updateTool, heff] using this
        | some t =>
          refine ⟨trivial, ?_⟩
          have := ih _ hlt (some t) xs rfl
          simpa [updateTool, heff] using this
      | some c =>
        rw [scheduleLoop.eq_def]; dsimp only
        split
        · next u rest hpick =>
          rcases pickMatchingLoop_spec (fun _ _ => false) c (x :: xs) (x :: xs) u rest hpick with
            ⟨_, htool_u, _, _, _, _⟩
          have hrest_lt : rest.length < n := by
            have := pickMatching_length (fun _ _ => false) c (x :: xs) u rest hpick
            omega
          simp only [List.map_cons, ContiguousTools, htool_u]
          exact ⟨fun hne => absurd rfl hne, ih _ hrest_lt (some c) rest rfl⟩
        · next hnone =>
          have hno_c : ∀ y ∈ x :: xs, effectiveTool y.2 ≠ some c :=
            pickMatchingLoop_none_noDep c (x :: xs) (x :: xs) hnone
          have hlt : xs.length < n := by simp at hlen; omega
          simp only [List.map_cons, ContiguousTools]
          cases heff : effectiveTool x.2 with
          | none =>
            have := ih _ hlt (some c) xs rfl
            simpa [updateTool, heff] using this
          | some t =>
            refine ⟨fun _ => ?_, ?_⟩
            · intro op hop
              simp only [List.mem_cons] at hop
              rcases hop with rfl | hop
              · exact hno_c x (List.mem_cons_self ..)
              · rcases List.mem_map.mp hop with ⟨y, hy, rfl⟩
                have hy_xs : y ∈ xs :=
                  (scheduleLoop_perm (fun _ _ => false) (updateTool (some c) x.2) xs).subset hy
                exact hno_c y (List.mem_cons_of_mem x hy_xs)
            · have := ih _ hlt (some t) xs rfl
              simpa [updateTool, heff] using this

/-- Every tool in `toolChangeOps cur ops` appears at most once when `ContiguousTools cur ops` holds,
    and the initial tool `c` (when `cur = some c`) never triggers a tool change. -/
private theorem toolChangeOps_tools_nodup (ops : List FlatOp) :
    ∀ cur, ContiguousTools cur ops →
      ((toolChangeOps cur ops).filterMap effectiveTool).Nodup ∧
      (∀ c, cur = some c → c ∉ (toolChangeOps cur ops).filterMap effectiveTool) := by
  induction ops with
  | nil =>
    intro cur _
    simp [toolChangeOps]
  | cons op rest ih =>
    intro cur hcont
    simp only [ContiguousTools] at hcont
    simp only [toolChangeOps]
    cases heff : effectiveTool op with
    | none =>
      simp only [heff] at hcont
      exact ih cur hcont
    | some t =>
      simp only [heff] at hcont
      rcases hcont with ⟨hswitch, hcont_rest⟩
      rcases ih (some t) hcont_rest with ⟨hnodup_rest, ht_notin_all⟩
      have ht_notin : t ∉ (toolChangeOps (some t) rest).filterMap effectiveTool :=
        ht_notin_all t rfl
      by_cases hcur : cur = some t
      · subst hcur
        simp only [beq_self_eq_true, ↓reduceIte]
        exact ⟨hnodup_rest, ht_notin_all⟩
      · have hcur_beq : (cur == some t) = false := by
          cases h : (cur == some t) with
          | false => rfl
          | true => exact absurd (beq_iff_eq.mp h) hcur
        simp only [hcur_beq, Bool.false_eq_true, ↓reduceIte, List.filterMap_cons, heff]
        refine ⟨List.nodup_cons.mpr ⟨ht_notin, hnodup_rest⟩, ?_⟩
        intro c hc hmem
        subst hc
        have hct : c ≠ t := fun h => hcur (congrArg some h)
        have hno_c : NoTool c (op :: rest) := hswitch hct
        simp only [List.mem_cons] at hmem
        rcases hmem with rfl | hmem'
        · exact hct rfl
        · rcases List.mem_filterMap.mp hmem' with ⟨z, hz, hez⟩
          have hz_rest := (toolChangeOps_sublist_self (some t) rest).subset hz
          exact hno_c z (List.mem_cons_of_mem op hz_rest) hez

/-- Pigeonhole lemma for `Nodup` lists: if `xs` has no duplicates and every element of `xs`
    belongs to `ys`, then `xs.length ≤ ys.length`. -/
private theorem nodup_length_le_of_subset [DecidableEq α] {xs ys : List α}
    (hnodup : xs.Nodup) (hsub : ∀ x ∈ xs, x ∈ ys) : xs.length ≤ ys.length := by
  induction xs generalizing ys with
  | nil => simp
  | cons x xs' ih =>
    rw [List.nodup_cons] at hnodup
    have hx_mem : x ∈ ys := hsub x (List.mem_cons_self ..)
    rcases List.append_of_mem hx_mem with ⟨pre, post, rfl⟩
    have hsub' : ∀ z ∈ xs', z ∈ pre ++ post := by
      intro z hz
      have hz_ys : z ∈ pre ++ x :: post := hsub z (List.mem_cons_of_mem x hz)
      have hzx : z ≠ x := fun heq => hnodup.1 (heq ▸ hz)
      exact mem_of_ne_of_erase hz_ys hzx
    have hle := ih hnodup.2 hsub'
    simp only [List.length_cons, List.length_append] at hle ⊢
    omega

theorem toolChangeOps_filterMap_length (cur : Option String) (ops : List FlatOp) :
    ((toolChangeOps cur ops).filterMap effectiveTool).length = countToolChangesFrom cur ops := by
  induction ops generalizing cur with
  | nil => rfl
  | cons op rest ih =>
    simp only [toolChangeOps, countToolChangesFrom]
    cases heff : effectiveTool op with
    | none => exact ih cur
    | some t =>
      by_cases hcur : cur == some t
      · simp [hcur, ih (some t)]
      · simp [hcur, heff, ih (some t)]
        omega

/-- Every tool present in `ops` (other than `cur` if `cur` is the initial tool) MUST appear
    in `(toolChangeOps cur ops).filterMap effectiveTool`! -/
theorem mem_toolChangeOps_of_mem (cur : Option String) (ops : List FlatOp) (t : String)
    (hcur : cur ≠ some t) (hmem : t ∈ ops.filterMap effectiveTool) :
    t ∈ (toolChangeOps cur ops).filterMap effectiveTool := by
  induction ops generalizing cur with
  | nil => simp at hmem
  | cons op rest ih =>
    simp only [List.filterMap_cons] at hmem
    simp only [toolChangeOps]
    cases heff : effectiveTool op with
    | none =>
      simp only [heff] at hmem
      exact ih cur hcur hmem
    | some tx =>
      simp only [heff, List.mem_cons] at hmem
      by_cases hct : cur == some tx
      · simp only [hct, ↓reduceIte]
        have hcur_eq : cur = some tx := beq_iff_eq.mp hct
        rcases hmem with rfl | hmem'
        · exact absurd hcur_eq hcur
        · exact ih (some tx) (by rwa [← hcur_eq]) hmem'
      · simp only [hct, Bool.false_eq_true, ↓reduceIte, List.filterMap_cons, heff, List.mem_cons]
        rcases hmem with rfl | hmem'
        · exact Or.inl rfl
        · by_cases htx : tx = t
          · exact Or.inl htx.symm
          · exact Or.inr (ih (some tx) (fun h => htx (Option.some.inj h)) hmem')

/-- Theorem 4e (Global Optimality for Dependency-Free Regions):
    When a barrier-free region has no dependencies (`dep = fun _ _ => false`),
    ClearNC's greedy batcher achieves the EXACT global minimum number of tool changes
    across ALL possible permutations of `reg`! -/
theorem scheduleRegion_independent_optimal (reg π : List FlatOp) (hperm : List.Perm π reg) :
    countToolChanges (scheduleRegion (fun _ _ => false) none reg) ≤ countToolChanges π := by
  unfold countToolChanges
  rw [← toolChangeOps_filterMap_length, ← toolChangeOps_filterMap_length]
  let out := scheduleRegion (fun _ _ => false) none reg
  change ((toolChangeOps none out).filterMap effectiveTool).length ≤ _
  have hcont : ContiguousTools none out :=
    scheduleLoop_independent_contiguous none (indexOps 0 reg)
  have hnodup : ((toolChangeOps none out).filterMap effectiveTool).Nodup :=
    (toolChangeOps_tools_nodup out none hcont).1
  apply nodup_length_le_of_subset hnodup
  intro t ht
  apply mem_toolChangeOps_of_mem none π t (by simp)
  rcases List.mem_filterMap.mp ht with ⟨op, hop, heff⟩
  have hop_out : op ∈ out := (toolChangeOps_sublist_self none out).subset hop
  have hop_reg : op ∈ reg := (scheduleRegion_perm (fun _ _ => false) none reg).subset hop_out
  have hop_pi : op ∈ π := hperm.symm.subset hop_reg
  exact List.mem_filterMap.mpr ⟨op, hop_pi, heff⟩

-- ============================================================================
-- Section 8: Strict Mode Identity Theorems
-- ============================================================================

/-- Theorem 5a: `override = some false` ALWAYS returns the exact input program unchanged. -/
theorem optimizeProgram_override_strict (prog : Program) :
    optimizeProgram prog (some false) = prog := by
  cases prog with
  | mk flavor toolOrder setups =>
    simp only [optimizeProgram, Program.mk.injEq, true_and]
    induction setups with
    | nil => rfl
    | cons s rest ih =>
      simp only [List.map_cons, optimizeSetup, setupIsBatched, Bool.not_false, Bool.true_or,
        ↓reduceIte, List.cons.injEq, true_and]
      exact ih

/-- Theorem 5b: Program-level `tool_order: strict` is ALWAYS respected — even when the caller/UI
    passes `override = some true` — whenever no setup explicitly opts into `batched`. -/
theorem optimizeProgram_declared_strict (prog : Program) (override : Option Bool)
    (hprog : prog.toolOrder = some .strict)
    (hsetups : ∀ s ∈ prog.setups, s.safetyToolOrder ≠ some .batched) :
    optimizeProgram prog override = prog := by
  cases prog with
  | mk flavor toolOrder setups =>
    simp only at hprog hsetups
    subst hprog
    simp only [optimizeProgram, Program.mk.injEq, true_and]
    induction setups with
    | nil => rfl
    | cons s rest ih =>
      have hs : s.safetyToolOrder ≠ some .batched := hsetups s (List.mem_cons_self ..)
      have hbatched : setupIsBatched (some .strict) s.safetyToolOrder override = false := by
        unfold setupIsBatched
        cases hso : s.safetyToolOrder with
        | none =>
          cases override with
          | none => rfl
          | some b => cases b <;> rfl
        | some p =>
          cases p with
          | strict =>
            cases override with
            | none => rfl
            | some b => cases b <;> rfl
          | batched => exact absurd hso hs
      simp only [List.map_cons, optimizeSetup, hbatched, Bool.not_false, Bool.true_or, ↓reduceIte,
        List.cons.injEq, true_and]
      exact ih (fun s' hs' => hsetups s' (List.mem_cons_of_mem s hs'))

/-- Theorem 5c: A setup where every operation is marked `(order: strict)` (or is a hard barrier)
    is returned bit-for-bit identically by `optimizeSetupOps`. -/
theorem optimizeSetupOps_all_barriers_identity (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp)
    (hall : ∀ op ∈ ops, isBarrierOrStrict op = true) :
    optimizeSetupOps dep ops = ops := by
  apply List.ext_getElem
  · exact (optimizeSetupOps_perm dep ops).length_eq
  · intro k hk1 hk2
    exact barrier_exact_index dep ops k hk2 (hall ops[k] (List.getElem_mem hk2))

/-- Corollary 5d: Every setup whose steps are all marked `(order: strict)` is returned unchanged. -/
theorem optimizeSetupOps_all_strict_identity (dep : FlatOp → FlatOp → Bool) (ops : List FlatOp)
    (hstrict : ∀ op ∈ ops, op.stepStrict = true) :
    optimizeSetupOps dep ops = ops :=
  optimizeSetupOps_all_barriers_identity dep ops (fun op hop => by
    simp [isBarrierOrStrict, hstrict op hop])

-- ============================================================================
-- Section 9: Kernel-Verified ClearNC Scenarios & Rust Edge-Case Witnesses
-- ============================================================================

namespace Examples

private def holePt (x y : Int) : Point2D := { x100 := x * 100, y100 := y * 100 }

private theorem splitAtBarriersGen_eval (getOp : α → FlatOp) (x : α) (xs : List α) :
    splitAtBarriersGen getOp (x :: xs) =
      let op := getOp x
      if op.stepStrict then
        let res := takeSpan (fun y => (getOp y).stepStrict && (getOp y).stepIndex == op.stepIndex) xs
        .fixed (x :: res.1) :: splitAtBarriersGen getOp res.2
      else if isHardBarrier op then
        .fixed [x] :: splitAtBarriersGen getOp xs
      else
        let res := takeSpan (fun y => !isBarrierOrStrict (getOp y) && (getOp y).workPlane == op.workPlane) xs
        .optimizable (x :: res.1) :: splitAtBarriersGen getOp res.2 := by
  rw [splitAtBarriersGen.eq_def]

private theorem scheduleLoop_eval_cons (dep : FlatOp → FlatOp → Bool) (cur : Option String)
    (x : Nat × FlatOp) (xs : List (Nat × FlatOp)) :
    scheduleLoop dep cur (x :: xs) =
      match cur with
      | some t =>
        match pickMatching dep t (x :: xs) with
        | some (u, rest) => u :: scheduleLoop dep (some t) rest
        | none => x :: scheduleLoop dep (updateTool (some t) x.2) xs
      | none => x :: scheduleLoop dep (updateTool none x.2) xs := by
  rw [scheduleLoop.eq_def]
  cases cur with
  | none => rfl
  | some t =>
    dsimp only
    cases pickMatching dep t (x :: xs) <;> rfl

private theorem scheduleLoop_eval_nil (dep : FlatOp → FlatOp → Bool) (cur : Option String) :
    scheduleLoop dep cur [] = [] := by
  rw [scheduleLoop.eq_def]

private theorem splitAtBarriersGen_eval_nil (getOp : α → FlatOp) :
    splitAtBarriersGen getOp [] = [] := by
  rw [splitAtBarriersGen.eq_def]

/-- Scenario 1 (mirrors `sensor_bracket_batches_tool_changes_preserving_hole_order_and_zero_collisions`):
    Two holes at `(10, 0)` and `(30, 0)`, each `spot_drill(t_spot) -> drill(t_drill) -> tap(t_tap)`.
    Unbatched: 6 tool changes (`t_spot, t_drill, t_tap, t_spot, t_drill, t_tap`).
    Batched: 3 tool changes (`t_spot, t_spot, t_drill, t_drill, t_tap, t_tap`), preserving both hole chains! -/
def sensorBracketOps : List FlatOp :=
  [ { kind := .spotDrill, tool := some "t_spot",  stepIndex := 0, holePts := [holePt 10 0] },
    { kind := .drill,     tool := some "t_drill", stepIndex := 0, holePts := [holePt 10 0] },
    { kind := .tap,       tool := some "t_tap",   stepIndex := 0, holePts := [holePt 10 0] },
    { kind := .spotDrill, tool := some "t_spot",  stepIndex := 1, holePts := [holePt 30 0] },
    { kind := .drill,     tool := some "t_drill", stepIndex := 1, holePts := [holePt 30 0] },
    { kind := .tap,       tool := some "t_tap",   stepIndex := 1, holePts := [holePt 30 0] } ]

theorem sensorBracket_batched_order :
    (optimizeSetupIndexed (hasDependency .mill3) sensorBracketOps).map Prod.fst =
      [0, 3, 1, 4, 2, 5] := by
  simp [optimizeSetupIndexed, sensorBracketOps, holePt, indexOps,
    splitAtBarriersGen_eval, splitAtBarriersGen_eval_nil,
    takeSpan, isBarrierOrStrict, isHardBarrier,
    optimizeChunksIndexed, scheduleLoop_eval_cons, scheduleLoop_eval_nil,
    pickMatching, pickMatchingLoop, isReady, hasDependency, isMillFlavor, isLatheFlavor, sharesAny,
    effectiveTool, isNonToolOp, updateTool]

theorem sensorBracket_toolChanges_reduced :
    countToolChanges sensorBracketOps = 6 ∧
    countToolChanges (optimizeSetupOps (hasDependency .mill3) sensorBracketOps) = 3 := by
  simp [optimizeSetupOps, optimizeSetupIndexed, sensorBracketOps, holePt, indexOps,
    splitAtBarriersGen_eval, splitAtBarriersGen_eval_nil,
    takeSpan, isBarrierOrStrict, isHardBarrier,
    optimizeChunksIndexed, scheduleLoop_eval_cons, scheduleLoop_eval_nil,
    pickMatching, pickMatchingLoop, isReady, hasDependency, isMillFlavor, isLatheFlavor, sharesAny,
    effectiveTool, isNonToolOp, updateTool, countToolChanges, countToolChangesFrom]

/-- Scenario 2 (mirrors `clamp_swap_plate_batches_pre_swap_holes_without_crossing_m00_barrier`):
    Pre-swap 2 holes `spot_drill -> drill`, hard barrier `clamp_swap`, post-swap outer `drill(t_outer)`.
    Unbatched: 5 tool changes; Batched: 3 tool changes (`t_spot, t_spot, t_drill, t_drill, [clamp_swap], t_outer`),
    and the post-swap hole stays strictly after index 4 (`clamp_swap`)! -/
def clampSwapOps : List FlatOp :=
  [ { kind := .spotDrill, tool := some "t_spot",  stepIndex := 0, holePts := [holePt 10 0] },
    { kind := .drill,     tool := some "t_drill", stepIndex := 0, holePts := [holePt 10 0] },
    { kind := .spotDrill, tool := some "t_spot",  stepIndex := 1, holePts := [holePt 20 0] },
    { kind := .drill,     tool := some "t_drill", stepIndex := 1, holePts := [holePt 20 0] },
    { kind := .clampSwap, tool := none,           stepIndex := 2 },
    { kind := .drill,     tool := some "t_outer", stepIndex := 3, holePts := [holePt 85 0] } ]

theorem clampSwap_toolChanges_and_barrier :
    countToolChanges clampSwapOps = 5 ∧
    countToolChanges (optimizeSetupOps (hasDependency .mill3) clampSwapOps) = 3 ∧
    (optimizeSetupIndexed (hasDependency .mill3) clampSwapOps).map Prod.fst =
      [0, 2, 1, 3, 4, 5] := by
  simp [optimizeSetupOps, optimizeSetupIndexed, clampSwapOps, holePt, indexOps,
    splitAtBarriersGen_eval, splitAtBarriersGen_eval_nil,
    takeSpan, isBarrierOrStrict, isHardBarrier,
    optimizeChunksIndexed, scheduleLoop_eval_cons, scheduleLoop_eval_nil,
    pickMatching, pickMatchingLoop, isReady, hasDependency, isMillFlavor, isLatheFlavor, sharesAny,
    effectiveTool, isNonToolOp, updateTool, endTool, countToolChanges, countToolChangesFrom]

/-- Scenario 3 (mirrors `lathe_batch_tools_never_reorders_od_turn_across_finish_or_relief_groove`):
    `S1: turn_rough(od_rough)` -> `S2: turn_finish(od_finish)` -> `S3: groove(od_groove, od)` ->
    `S4: turn_rough(od_rough)`. Optimizer MUST NOT hoist S4 ahead of S2 or S3! -/
def latheOdGuardOps : List FlatOp :=
  [ { kind := .turnRough,  tool := some "od_rough",  stepIndex := 0, profile := some "od_front" },
    { kind := .turnFinish, tool := some "od_finish", stepIndex := 1, profile := some "od_front" },
    { kind := .groove,     tool := some "od_groove", stepIndex := 2, side := some .od },
    { kind := .turnRough,  tool := some "od_rough",  stepIndex := 3, profile := some "od_rear" } ]

theorem latheOdGuard_exact_order :
    optimizeSetupOps (hasDependency .lathe) latheOdGuardOps = latheOdGuardOps ∧
    countToolChanges (optimizeSetupOps (hasDependency .lathe) latheOdGuardOps) = 4 := by
  simp [optimizeSetupOps, optimizeSetupIndexed, latheOdGuardOps, indexOps,
    splitAtBarriersGen_eval, splitAtBarriersGen_eval_nil,
    takeSpan, isBarrierOrStrict, isHardBarrier,
    optimizeChunksIndexed, scheduleLoop_eval_cons, scheduleLoop_eval_nil,
    pickMatching, pickMatchingLoop, isReady, hasDependency, isMillFlavor, isLatheFlavor, sharesAny,
    isLatheOdOp,
    effectiveTool, isNonToolOp, updateTool, countToolChanges, countToolChangesFrom]

/-- Scenario 4 (Phase 2 fix verification — `mill_5axis` & `mill_turn` cross-step hole chain):
    In `mill_5axis`, `mill_turn`, and `mill_3axis`, cross-step `spot_drill(t_spot)` -> `drill(t_drill)`
    at the SAME hole `(10, 0)` following an unrelated `drill(t_drill)` op is NEVER reordered! -/
def mill5HoleChainOps : List FlatOp :=
  [ { kind := .drill,     tool := some "t_drill", stepIndex := 0, holePts := [holePt 0 0] },
    { kind := .spotDrill, tool := some "t_spot",  stepIndex := 1, holePts := [holePt 10 0] },
    { kind := .drill,     tool := some "t_drill", stepIndex := 2, holePts := [holePt 10 0] } ]

theorem mill5_preserves_drill_after_spot_drill :
    (optimizeSetupIndexed (hasDependency .mill5) mill5HoleChainOps).map Prod.fst = [0, 1, 2] ∧
    (optimizeSetupIndexed (hasDependency .millTurn) mill5HoleChainOps).map Prod.fst = [0, 1, 2] ∧
    (optimizeSetupIndexed (hasDependency .mill3) mill5HoleChainOps).map Prod.fst = [0, 1, 2] := by
  simp [optimizeSetupIndexed, mill5HoleChainOps, holePt, indexOps,
    splitAtBarriersGen_eval, splitAtBarriersGen_eval_nil,
    takeSpan, isBarrierOrStrict, isHardBarrier,
    optimizeChunksIndexed, scheduleLoop_eval_cons, scheduleLoop_eval_nil,
    pickMatching, pickMatchingLoop, isReady, hasDependency, isMillFlavor, isLatheFlavor,
    sharesAny, isLatheOdOp, isLatheIdOrAxialOp,
    effectiveTool, isNonToolOp, updateTool]

/-- Scenario 5 (Phase 2 fix verification — `dwell` hard barrier):
    A `dwell` between two same-tool ops is a hard barrier (`isHardBarrier = true`),
    so cutting ops after `dwell` NEVER hoist before `dwell`! -/
def dwellBarrierOps : List FlatOp :=
  [ { kind := .drill, tool := some "t_drill", stepIndex := 0, holePts := [holePt 0 0] },
    { kind := .dwell, tool := none,           stepIndex := 1 },
    { kind := .drill, tool := some "t_drill", stepIndex := 2, holePts := [holePt 20 0] } ]

theorem dwell_blocks_hoisting :
    isNonToolOp .dwell = true ∧
    isHardBarrier { kind := .dwell } = true ∧
    (optimizeSetupIndexed (hasDependency .mill3) dwellBarrierOps).map Prod.fst =
      [0, 1, 2] := by
  simp [optimizeSetupIndexed, dwellBarrierOps, holePt, indexOps,
    splitAtBarriersGen_eval, splitAtBarriersGen_eval_nil,
    takeSpan, isBarrierOrStrict, isHardBarrier,
    optimizeChunksIndexed, scheduleLoop_eval_cons, scheduleLoop_eval_nil,
    pickMatching, pickMatchingLoop, isReady, hasDependency, isMillFlavor, isLatheFlavor,
    sharesAny, effectiveTool, isNonToolOp, updateTool, endTool]

/-- Scenario 6 (Phase 2 fix verification — Rule 2f `rest_pocket` `from_tool` across distinct boundaries):
    `pocket(em6, pocket_a)` -> `pocket(em12, outer_cav)` -> `rest_pocket(em6, sub_corner, from_tool: em12)`.
    Even with disjoint boundary names, `rest_pocket` waits for `em12` and is NEVER hoisted! -/
def restPocketFromToolOps : List FlatOp :=
  [ { kind := .pocket,     tool := some "em6",  stepIndex := 0, contours := ["pocket_a"] },
    { kind := .pocket,     tool := some "em12", stepIndex := 1, contours := ["outer_cav"] },
    { kind := .restPocket, tool := some "em6",  fromTool := some "em12", stepIndex := 2, contours := ["sub_corner"] } ]

theorem restPocket_fromTool_not_hoisted :
    (optimizeSetupIndexed (hasDependency .mill3) restPocketFromToolOps).map Prod.fst = [0, 1, 2] ∧
    (optimizeSetupIndexed (hasDependency .mill5) restPocketFromToolOps).map Prod.fst = [0, 1, 2] := by
  simp [optimizeSetupIndexed, restPocketFromToolOps, indexOps,
    splitAtBarriersGen_eval, splitAtBarriersGen_eval_nil,
    takeSpan, isBarrierOrStrict, isHardBarrier,
    optimizeChunksIndexed, scheduleLoop_eval_cons, scheduleLoop_eval_nil,
    pickMatching, pickMatchingLoop, isReady, hasDependency, isMillFlavor, isLatheFlavor,
    sharesAny, effectiveTool, isNonToolOp, updateTool]

/-- Scenario 7 (Phase 2 fix verification — `mill_turn` lathe OD guard):
    `mill_turn` enforces lathe OD sequence preservation identically to `lathe`. -/
theorem millTurn_odGuard_exact_order :
    optimizeSetupOps (hasDependency .millTurn) latheOdGuardOps = latheOdGuardOps := by
  simp [optimizeSetupOps, optimizeSetupIndexed, latheOdGuardOps, indexOps,
    splitAtBarriersGen_eval, splitAtBarriersGen_eval_nil,
    takeSpan, isBarrierOrStrict, isHardBarrier,
    optimizeChunksIndexed, scheduleLoop_eval_cons, scheduleLoop_eval_nil,
    pickMatching, pickMatchingLoop, isReady, hasDependency, isMillFlavor, isLatheFlavor,
    sharesAny, isLatheOdOp, effectiveTool, isNonToolOp, updateTool]

end Examples

end ClearNCProofs.Optimizer
