/-
  ClearNC Formal Verification — Companion Tool Setup Program Safety (`src/gcode_verify/tool_setup.rs`)
  =====================================================================================================
  Pure Lean 4 (no Mathlib, zero `sorry`, zero custom axioms, zero `partial`, zero `native_decide`).

  Formalizes and proves soundness of the pure-functional gatekeeper for all 10 hard Companion
  Tool Setup invariants across Fanuc/ISO, Haas NGC, Siemens SINUMERIK 840D, Okuma OSP, and
  Mazak Integrex Mill-Turn:
    1. Zero `G96` / `G961` Constant Surface Speed anywhere in the setup program.
    2. Zero workpiece `G00` rapids — only machine-home retracts (`SUPA`, `G53`, `G28`, `G30`,
       or Okuma safe-home retract) are permitted.
    3. Zero absolute `X`/`Y`/`Z` `G01` moves — only incremental `U`/`W`, Siemens `IC(...)`,
       or moves bracketed inside `G91..G90`.
    4. Spindle stopped (`M05`) before every `M00` pause, tool change/index, and `M30`/`M02` end.
    5. Feed mode interlock: `G98`/`G94` active before spindle-off `G01`; `G99`/`G95` active
       before spindle-on `G01`.
    6. Conservative RPM ceiling: every `S` and Siemens `LIMS=` value `<= min 1200 machineMaxRpm`.
    7. Balanced `G91`/`G90`: never leave modal `G91` active across safe-home retracts
       (except same-block `G91 G28`), `M00`, tool change, `M30`/`M02`, or EOF.
    8. Dialect syntax & valid program end: zero unknown commands, zero parenthetical comments
       or stray parentheses on Siemens `840D`, and terminating `M30` or `M02`.
    9. Tool slot parity: every referenced tool station/offset matches a resolved `ToolSetupSlot`.
   10. Zero `G28 W0.` on Mazak Integrex Mill-Turn (`W` is the sub-spindle axis).
-/

import ClearNCProofs.SafetyGate

namespace ClearNCProofs.ToolSetupSafety

open ClearNCProofs.SafetyGate

/-! ## 1. Tool Setup Configuration, Units & Dialect Helpers -/

/-- Conservative fixed spindle ceiling for Companion Tool Setup programs (1200 RPM). -/
def toolSetupMaxRpm : Rpm := 1200

/-- Supported CNC controller dialects for Companion Tool Setup verification. -/
inductive ToolSetupDialect where
  | isoGeneric
  | fanucIso
  | haasNgc
  | siemens840d
  | okumaOsp
  | mazakEia
  deriving Repr, DecidableEq

/-- Modal feedrate mode for Tool Setup `G01` interlock verification. -/
inductive FeedMode where
  | perMin  -- G98 / G94 (safe when spindle stopped)
  | perRev  -- G99 / G95 (required when spindle running)
  deriving Repr, DecidableEq

/-- Resolved production `ToolSlot` station and offset registers (`H` / `D`). -/
structure ToolSetupSlot where
  toolNumber : Nat
  hOffset    : Nat
  dOffset    : Nat
  deriving Repr, DecidableEq

/-- Configuration for verifying a Companion Tool Setup NC program. -/
structure ToolSetupConfig where
  dialect           : ToolSetupDialect := .isoGeneric
  isLatheLike       : Bool := false
  isMillTurn        : Bool := false
  machineMaxRpm     : Rpm := 4000
  stockDia          : Micron := 50000
  xTravel           : Micron := 0
  enforceSlotParity : Bool := true
  allowedSlots      : List ToolSetupSlot := []
  deriving Repr, DecidableEq

def ToolSetupConfig.isSiemens (cfg : ToolSetupConfig) : Bool :=
  cfg.dialect == .siemens840d

def ToolSetupConfig.isOkuma (cfg : ToolSetupConfig) : Bool :=
  cfg.dialect == .okumaOsp

def ToolSetupConfig.isMazakMillTurn (cfg : ToolSetupConfig) : Bool :=
  cfg.dialect == .mazakEia && cfg.isMillTurn

/-- Effective conservative RPM ceiling: `min 1200 machineMaxRpm` when `machineMaxRpm > 0`, else `1200`. -/
def ToolSetupConfig.effectiveMaxRpm (cfg : ToolSetupConfig) : Rpm :=
  let mr := if cfg.machineMaxRpm > 0 then cfg.machineMaxRpm else toolSetupMaxRpm
  min toolSetupMaxRpm mr

theorem effectiveMaxRpm_le_1200 (cfg : ToolSetupConfig) :
    cfg.effectiveMaxRpm ≤ toolSetupMaxRpm := by
  unfold ToolSetupConfig.effectiveMaxRpm
  exact Int.min_le_left _ _

theorem effectiveMaxRpm_le_machineMaxRpm (cfg : ToolSetupConfig)
    (hpos : cfg.machineMaxRpm > 0) :
    cfg.effectiveMaxRpm ≤ cfg.machineMaxRpm := by
  unfold ToolSetupConfig.effectiveMaxRpm
  dsimp only
  rw [if_pos hpos]
  exact Int.min_le_right _ _

/-- Okuma safe-home minimum X diameter (in microns), matching `is_valid_okuma_safe_home` in `tool_setup.rs`. -/
def ToolSetupConfig.okumaMinSafeX (cfg : ToolSetupConfig) : Micron :=
  let base := max (cfg.stockDia + 30000) 150000
  if cfg.xTravel > 0 then
    min base (max (cfg.xTravel - 10000) (cfg.stockDia + 10000))
  else
    base

/-! ## 2. Tool Setup Block AST & Tool-Word Decoding -/

/-- Parsed Tool Setup NC block in exact integer Micron / RPM units. -/
structure ToolSetupBlock where
  lineNo            : Nat
  gCodes            : List Int := []
  mCodes            : List Int := []
  x                 : Option Micron := none
  y                 : Option Micron := none
  z                 : Option Micron := none
  u                 : Option Micron := none
  w                 : Option Micron := none
  s                 : Option Rpm := none
  lims              : Option Rpm := none
  t                 : Option Int := none
  h                 : Option Int := none
  supa              : Bool := false
  siemensIcAxes     : Bool := false
  siemensAcAxes     : Bool := false
  hasParenComment   : Bool := false
  hasParenSyntaxErr : Bool := false
  unknownCmds       : List String := []
  deriving Repr, DecidableEq

def ToolSetupBlock.hasG (b : ToolSetupBlock) (g : Int) : Bool :=
  b.gCodes.contains g

def ToolSetupBlock.hasM (b : ToolSetupBlock) (m : Int) : Bool :=
  b.mCodes.contains m

def ToolSetupBlock.hasAxisWord (b : ToolSetupBlock) : Bool :=
  b.x.isSome || b.y.isSome || b.z.isSome || b.u.isSome || b.w.isSome

def ToolSetupBlock.hasAnyAxis (b : ToolSetupBlock) : Bool :=
  b.hasAxisWord || b.siemensIcAxes || b.siemensAcAxes

/-- Tool change / turret index detection matching `tool_setup.rs`:
    any `T` outside a `G65` probe macro, or `M06`, or Brother `G100`. -/
def ToolSetupBlock.isToolChange (b : ToolSetupBlock) : Bool :=
  (!b.hasG 65 && b.t.isSome) || b.hasM 6 || b.hasG 100

def ToolSetupBlock.isProgramEnd (b : ToolSetupBlock) : Bool :=
  b.hasM 30 || b.hasM 2

/-- Decode a lathe tool word into `(station, offset)`:
    - 6-digit `Tttxxoo` (`>= 10000`) -> `((t / 100) % 100, t % 100)`
    - 4-digit `Txxoo` (`>= 100`)     -> `(t / 100, t % 100)`
    - 1-2 digit `T<st>`              -> `(t, t)` -/
def decodeLatheToolWord (tRaw : Int) : Nat × Nat :=
  if tRaw ≤ 0 then (0, 0)
  else
    let t := tRaw.toNat
    if t ≥ 10000 then ((t / 100) % 100, t % 100)
    else if t ≥ 100 then (t / 100, t % 100)
    else (t, t)

/-- Decode `(station, offsetOpt)` for a tool call across ISO/Lathe/Siemens/Okuma/Brother/Probe dialects. -/
def decodeToolCall (isLatheLike isSiemens : Bool) (b : ToolSetupBlock)
    (tRaw : Int) : Nat × Option Nat :=
  let isMacro := b.hasG 65
  let directStation := !isLatheLike || isSiemens || b.hasM 6 || b.hasG 100 || isMacro
  if directStation then
    let st := if tRaw ≥ 0 then tRaw.toNat else 0
    let off := if isMacro then b.h.map (fun hv => if hv ≥ 0 then hv.toNat else 0) else none
    (st, off)
  else
    let (st, off) := decodeLatheToolWord tRaw
    (st, if off == 0 then none else some off)

/-- Mathematical predicate: tool call `tRaw` matches a resolved production `ToolSetupSlot`. -/
def SlotMatchesProp (slots : List ToolSetupSlot) (isLatheLike isSiemens : Bool)
    (b : ToolSetupBlock) (tRaw : Int) : Prop :=
  let (station, offsetOpt) := decodeToolCall isLatheLike isSiemens b tRaw
  tRaw > 0 ∧
  station ≠ 0 ∧
  match offsetOpt with
  | some off => ∃ sl ∈ slots, sl.toolNumber = station ∧ (sl.hOffset = off ∨ sl.dOffset = off)
  | none     => ∃ sl ∈ slots, sl.toolNumber = station

/-- Executable tool slot parity checker matching `tool_setup.rs`. -/
def slotMatchesB (slots : List ToolSetupSlot) (isLatheLike isSiemens : Bool)
    (b : ToolSetupBlock) (tRaw : Int) : Bool :=
  let (station, offsetOpt) := decodeToolCall isLatheLike isSiemens b tRaw
  if decide (tRaw ≤ 0) || (station == 0) then false
  else match offsetOpt with
    | some off => slots.any (fun sl => sl.toolNumber == station && (sl.hOffset == off || sl.dOffset == off))
    | none     => slots.any (fun sl => sl.toolNumber == station)

theorem slotMatchesB_eq_true_iff (slots : List ToolSetupSlot) (isLatheLike isSiemens : Bool)
    (b : ToolSetupBlock) (tRaw : Int) :
    slotMatchesB slots isLatheLike isSiemens b tRaw = true ↔
      SlotMatchesProp slots isLatheLike isSiemens b tRaw := by
  unfold slotMatchesB SlotMatchesProp
  cases hdec : decodeToolCall isLatheLike isSiemens b tRaw with
  | mk station offsetOpt =>
    dsimp only
    by_cases hneg : tRaw ≤ 0
    · have hcond : (decide (tRaw ≤ 0) || (station == 0)) = true := by simp [hneg]
      simp only [hcond, ↓reduceIte, Bool.false_eq_true, false_iff]
      intro ⟨hgt, _⟩
      omega
    · have hpos : tRaw > 0 := by omega
      have hdecF : decide (tRaw ≤ 0) = false := decide_eq_false hneg
      by_cases hst : station = 0
      · have hstB : (station == 0) = true := beq_iff_eq.mpr hst
        simp only [hdecF, Bool.false_or, hstB, ↓reduceIte, Bool.false_eq_true, false_iff]
        intro ⟨_, hne, _⟩
        exact hne hst
      · have hstB : (station == 0) = false := by
          cases hb : (station == 0) with
          | false => rfl
          | true => exact absurd (beq_iff_eq.mp hb) hst
        simp only [hdecF, Bool.false_or, hstB, ↓reduceIte]
        cases offsetOpt with
        | some off =>
          dsimp only
          simp only [Bool.false_eq_true, ↓reduceIte, List.any_eq_true, Bool.and_eq_true,
            Bool.or_eq_true, beq_iff_eq]
          constructor
          · intro h; exact ⟨hpos, hst, h⟩
          · intro ⟨_, _, h⟩; exact h
        | none =>
          dsimp only
          simp only [Bool.false_eq_true, ↓reduceIte, List.any_eq_true, beq_iff_eq]
          constructor
          · intro h; exact ⟨hpos, hst, h⟩
          · intro ⟨_, _, h⟩; exact h

/-! ## 3. Operational Semantics of the Tool Setup State Machine -/

/-- Controller modal state tracked across a Companion Tool Setup program. -/
structure ToolSetupState where
  spindleOn  : Bool := false
  feedMode   : Option FeedMode := none
  inG91      : Bool := false
  motionMode : Option Int := none
  sawM30     : Bool := false
  sawM02     : Bool := false
  deriving Repr, DecidableEq

def initToolSetupState : ToolSetupState := {}

/-- Per-block modal G-code fold result. -/
structure BlockGUpdate where
  motionMode         : Option Int
  lineExplicitMotion : Option Int
  inG91              : Bool
  lineHasG91         : Bool
  feedMode           : Option FeedMode
  deriving Repr, DecidableEq

/-- Apply all modal G-codes on a single block in order (`G00`..`G03`, `G90`/`G91`, `G94`/`G95`/`G98`/`G99`). -/
def applyGCodeList (isSiemens isOkuma isLatheLike : Bool)
    (acc : BlockGUpdate) : List Int → BlockGUpdate
  | [] => acc
  | g :: gs =>
    let acc' :=
      if g == 0 || g == 1 || g == 2 || g == 3 then
        { acc with motionMode := some g, lineExplicitMotion := some g }
      else if g == 90 then
        { acc with inG91 := false }
      else if g == 91 then
        { acc with inG91 := true, lineHasG91 := true }
      else if g == 94 then
        { acc with feedMode := some .perMin }
      else if g == 95 then
        { acc with feedMode := some .perRev }
      else if g == 98 && !isSiemens && !isOkuma && isLatheLike then
        { acc with feedMode := some .perMin }
      else if g == 99 && !isSiemens && !isOkuma && isLatheLike then
        { acc with feedMode := some .perRev }
      else acc
    applyGCodeList isSiemens isOkuma isLatheLike acc' gs

def computeBlockGUpdate (cfg : ToolSetupConfig) (st : ToolSetupState)
    (b : ToolSetupBlock) : BlockGUpdate :=
  applyGCodeList cfg.isSiemens cfg.isOkuma cfg.isLatheLike
    { motionMode := st.motionMode
      lineExplicitMotion := none
      inG91 := st.inG91
      lineHasG91 := false
      feedMode := st.feedMode }
    b.gCodes

def blockStartsSpindle (b : ToolSetupBlock) : Bool :=
  b.hasM 3 || b.hasM 4

def blockStopsSpindle (b : ToolSetupBlock) : Bool :=
  b.hasM 5

def spindleAfterStopOnBlock (st : ToolSetupState) (b : ToolSetupBlock) : Bool :=
  if blockStopsSpindle b && !blockStartsSpindle b then false else st.spindleOn

/-- Check whether a block is an Okuma OSP safe-home retract far clear of the bar stock. -/
def isValidOkumaSafeHome (cfg : ToolSetupConfig) (inG91 spindleAfterStop : Bool)
    (b : ToolSetupBlock) : Bool :=
  if !cfg.isOkuma || !cfg.isLatheLike then false
  else if inG91 || spindleAfterStop || b.u.isSome || b.w.isSome then false
  else match b.x, b.z with
    | some xv, some zv => decide (xv ≥ cfg.okumaMinSafeX) && decide (zv ≥ 100000)
    | _, _ => false

/-- Check whether a block is a permitted machine-home retract (`SUPA`, `G53`, `G28`, `G30`, or Okuma safe home). -/
def isSafeHomeRetract (cfg : ToolSetupConfig) (gu : BlockGUpdate)
    (spindleAfterStop : Bool) (b : ToolSetupBlock) : Bool :=
  let hasSupa := cfg.isSiemens && b.supa
  let isG53Motion := b.hasG 53 && (b.hasG 0 || b.hasAxisWord)
  let okumaHome := isValidOkumaSafeHome cfg gu.inG91 spindleAfterStop b
  hasSupa || isG53Motion || b.hasG 28 || b.hasG 30 || (gu.motionMode == some 0 && okumaHome)

/-- True iff the block executes a forbidden workpiece `G00` rapid (explicit or modal with axis). -/
def isWorkpieceG00Rapid (cfg : ToolSetupConfig) (gu : BlockGUpdate)
    (spindleAfterStop : Bool) (b : ToolSetupBlock) : Bool :=
  !isSafeHomeRetract cfg gu spindleAfterStop b &&
  (gu.lineExplicitMotion == some 0 || (gu.motionMode == some 0 && b.hasAnyAxis))

/-- True iff the block executes a `G01` linear feed move (outside machine-home retracts). -/
def isToolSetupG01Move (cfg : ToolSetupConfig) (gu : BlockGUpdate)
    (spindleAfterStop : Bool) (b : ToolSetupBlock) : Bool :=
  !isSafeHomeRetract cfg gu spindleAfterStop b &&
  (gu.lineExplicitMotion == some 1 || (gu.motionMode == some 1 && b.hasAnyAxis))

/-- Pure operational semantics advancing `ToolSetupState` by one block. -/
def stepToolSetup (cfg : ToolSetupConfig) (st : ToolSetupState)
    (b : ToolSetupBlock) : ToolSetupState :=
  let gu := computeBlockGUpdate cfg st b
  let spAfterStop := spindleAfterStopOnBlock st b
  let spEnd := if blockStartsSpindle b then true else spAfterStop
  { spindleOn  := spEnd
    feedMode   := gu.feedMode
    inG91      := gu.inG91
    motionMode := gu.motionMode
    sawM30     := st.sawM30 || b.hasM 30
    sawM02     := st.sawM02 || b.hasM 2 }

/-- Single step record in a Tool Setup execution trace. -/
structure ToolSetupStepRecord where
  lineNo : Nat
  pre    : ToolSetupState
  blk    : ToolSetupBlock
  post   : ToolSetupState
  deriving Repr, DecidableEq

/-- Full step-by-step execution trace of a Tool Setup program. -/
def execToolSetupTrace (cfg : ToolSetupConfig) (st : ToolSetupState) :
    List ToolSetupBlock → List ToolSetupStepRecord
  | [] => []
  | b :: bs =>
    let st' := stepToolSetup cfg st b
    { lineNo := b.lineNo, pre := st, blk := b, post := st' } :: execToolSetupTrace cfg st' bs

/-- Final controller state after executing a Tool Setup program. -/
def execToolSetupState (cfg : ToolSetupConfig) (st : ToolSetupState) :
    List ToolSetupBlock → ToolSetupState
  | [] => st
  | b :: bs => execToolSetupState cfg (stepToolSetup cfg st b) bs

/-! ## 4. Mathematical Safety Specifications for All 10 Invariants (`Prop`) -/

/-- Invariant 1: Zero `G96` / `G961` Constant Surface Speed anywhere in the setup program. -/
def Inv1_NoCssG96 (b : ToolSetupBlock) : Prop :=
  b.hasG 96 = false ∧ b.hasG 961 = false

/-- Invariant 2: Zero workpiece `G00` rapids — every `G00` motion must be a machine-home retract. -/
def Inv2_NoWorkpieceG00 (cfg : ToolSetupConfig) (r : ToolSetupStepRecord) : Prop :=
  let gu := computeBlockGUpdate cfg r.pre r.blk
  let spAfterStop := spindleAfterStopOnBlock r.pre r.blk
  (gu.lineExplicitMotion = some 0 ∨ (gu.motionMode = some 0 ∧ r.blk.hasAnyAxis = true)) →
    isSafeHomeRetract cfg gu spAfterStop r.blk = true

/-- Invariant 3: Zero absolute `X`/`Y`/`Z` `G01` moves — only incremental `U`/`W`,
    Siemens `IC(...)`, or moves inside modal `G91..G90`. -/
def Inv3_IncrementalOnlyG01 (cfg : ToolSetupConfig) (r : ToolSetupStepRecord) : Prop :=
  let gu := computeBlockGUpdate cfg r.pre r.blk
  let spAfterStop := spindleAfterStopOnBlock r.pre r.blk
  isToolSetupG01Move cfg gu spAfterStop r.blk = true →
  r.blk.hasAnyAxis = true →
    r.blk.siemensAcAxes = false ∧
    (gu.inG91 = false → r.blk.x = none ∧ r.blk.y = none ∧ r.blk.z = none)

/-- Invariant 4: Spindle stopped (`M05`) before every `M00`, tool change/index, and `M30`/`M02`. -/
def Inv4_SpindleStopped (r : ToolSetupStepRecord) : Prop :=
  let spAfterStop := spindleAfterStopOnBlock r.pre r.blk
  let starts := blockStartsSpindle r.blk
  (r.blk.hasM 0 = true → spAfterStop = false ∧ starts = false) ∧
  (r.blk.isToolChange = true → spAfterStop = false ∧ starts = false) ∧
  (r.blk.isProgramEnd = true → r.post.spindleOn = false)

/-- Invariant 5: Feed mode interlock (`G99`/`G95` when spindle ON, `G98`/`G94` when spindle OFF). -/
def Inv5_FeedModeInterlock (cfg : ToolSetupConfig) (r : ToolSetupStepRecord) : Prop :=
  let gu := computeBlockGUpdate cfg r.pre r.blk
  let spAfterStop := spindleAfterStopOnBlock r.pre r.blk
  let effSpindle := spAfterStop || blockStartsSpindle r.blk
  isToolSetupG01Move cfg gu spAfterStop r.blk = true →
  r.blk.hasAnyAxis = true →
    (effSpindle = true → gu.feedMode = some .perRev) ∧
    (effSpindle = false → gu.feedMode = some .perMin)

/-- Invariant 6: Conservative RPM ceiling (`<= 1200` and `<= machineMaxRpm` when positive) on `S` and `LIMS=`. -/
def Inv6_RpmCeiling (cfg : ToolSetupConfig) (b : ToolSetupBlock) : Prop :=
  (∀ sv, b.s = some sv →
    sv ≤ cfg.effectiveMaxRpm ∧
    sv ≤ toolSetupMaxRpm ∧
    (cfg.machineMaxRpm > 0 → sv ≤ cfg.machineMaxRpm)) ∧
  (∀ lv, b.lims = some lv →
    lv ≤ cfg.effectiveMaxRpm ∧
    lv ≤ toolSetupMaxRpm ∧
    (cfg.machineMaxRpm > 0 → lv ≤ cfg.machineMaxRpm))

/-- Invariant 7: Balanced `G91`/`G90` — modal `G91` is never left active across safe-home retracts
    (except same-block `G91 G28`), `M00`, tool changes, or program end (`M30`/`M02`). -/
def Inv7_BalancedG91 (cfg : ToolSetupConfig) (r : ToolSetupStepRecord) : Prop :=
  let gu := computeBlockGUpdate cfg r.pre r.blk
  let spAfterStop := spindleAfterStopOnBlock r.pre r.blk
  (isSafeHomeRetract cfg gu spAfterStop r.blk = true → gu.inG91 = true →
    r.blk.hasG 28 = true ∧ gu.lineHasG91 = true) ∧
  (r.blk.hasM 0 = true → gu.inG91 = false) ∧
  (r.blk.isToolChange = true → gu.inG91 = false) ∧
  (r.blk.isProgramEnd = true → gu.inG91 = false)

/-- Invariant 8 (per-step): Clean dialect syntax (zero unknown commands; zero parens on Siemens). -/
def Inv8_DialectSyntax (cfg : ToolSetupConfig) (b : ToolSetupBlock) : Prop :=
  b.unknownCmds = [] ∧
  (cfg.isSiemens = true → b.hasParenComment = false ∧ b.hasParenSyntaxErr = false)

/-- Invariant 9: Tool slot parity (when enabled, every `T` matches a resolved `ToolSetupSlot`). -/
def Inv9_ToolSlotParity (cfg : ToolSetupConfig) (b : ToolSetupBlock) : Prop :=
  cfg.enforceSlotParity = true →
    ∀ tRaw, b.t = some tRaw →
      SlotMatchesProp cfg.allowedSlots cfg.isLatheLike cfg.isSiemens b tRaw

/-- Invariant 10: Zero `G28 W0.` on Mazak Integrex Mill-Turn. -/
def Inv10_NoMazakG28W0 (cfg : ToolSetupConfig) (b : ToolSetupBlock) : Prop :=
  cfg.isMazakMillTurn = true → b.hasG 28 = true → b.w = none

/-- Combined per-step Tool Setup safety invariant (all 10 invariants). -/
def ToolSetupStepSafe (cfg : ToolSetupConfig) (r : ToolSetupStepRecord) : Prop :=
  Inv1_NoCssG96 r.blk ∧
  Inv2_NoWorkpieceG00 cfg r ∧
  Inv3_IncrementalOnlyG01 cfg r ∧
  Inv4_SpindleStopped r ∧
  Inv5_FeedModeInterlock cfg r ∧
  Inv6_RpmCeiling cfg r.blk ∧
  Inv7_BalancedG91 cfg r ∧
  Inv8_DialectSyntax cfg r.blk ∧
  Inv9_ToolSlotParity cfg r.blk ∧
  Inv10_NoMazakG28W0 cfg r.blk

/-- End-of-program Tool Setup safety invariants (Invariant 7 EOF + Invariant 8b program end). -/
def ToolSetupProgramEndSafe (st : ToolSetupState) : Prop :=
  (st.sawM30 = true ∨ st.sawM02 = true) ∧
  st.inG91 = false

/-! ## 5. Executable Pure-Functional Tool Setup Checker -/

inductive ToolSetupViolationKind where
  | siemensParentheses
  | unrecognizedCommand (cmd : String)
  | forbiddenG96Css
  | mazakG28W0
  | rpmExceedsCeiling
  | unbalancedG91
  | forbiddenG00Rapid
  | absoluteG01Move
  | feedModeSpindleOn
  | feedModeSpindleOff
  | spindleOnAtM00
  | spindleOnAtToolChange
  | toolSlotMismatch
  | spindleOnAtProgramEnd
  | missingProgramEnd
  deriving Repr, DecidableEq

structure ToolSetupViolation where
  lineNo : Nat
  kind   : ToolSetupViolationKind
  detail : String
  deriving Repr, DecidableEq

def emitIf (cond : Bool) (v : ToolSetupViolation) : List ToolSetupViolation :=
  if cond then [v] else []

/-- Pure-functional per-block checker mirroring `src/gcode_verify/tool_setup.rs`. -/
def checkToolSetupBlock (cfg : ToolSetupConfig) (st : ToolSetupState)
    (b : ToolSetupBlock) : ToolSetupState × List ToolSetupViolation :=
  let maxRpm := cfg.effectiveMaxRpm
  let gu := computeBlockGUpdate cfg st b
  let spAfterStop := spindleAfterStopOnBlock st b
  let startsSpindle := blockStartsSpindle b
  let effSpindle := spAfterStop || startsSpindle
  let safeHome := isSafeHomeRetract cfg gu spAfterStop b
  let isG00 := isWorkpieceG00Rapid cfg gu spAfterStop b
  let isG01 := isToolSetupG01Move cfg gu spAfterStop b
  let st' := stepToolSetup cfg st b

  -- Invariant 8a: Dialect syntax & fail-closed unknown commands
  let vUnknown :=
    match b.unknownCmds with
    | [] => []
    | bad :: _ =>
      [{ lineNo := b.lineNo, kind := .unrecognizedCommand bad
         detail := s!"Unrecognized or invalid NC token '{bad}' in Tool Setup block." }]
  let vSiemensParen :=
    emitIf (cfg.isSiemens && (b.hasParenComment || b.hasParenSyntaxErr))
      { lineNo := b.lineNo, kind := .siemensParentheses
        detail := "Parentheses '(' / ')' are forbidden in Siemens SINUMERIK Tool Setup programs; use ';' comments only." }

  -- Invariant 1: Zero G96 / G961 CSS
  let vG96 :=
    emitIf (b.hasG 96 || b.hasG 961)
      { lineNo := b.lineNo, kind := .forbiddenG96Css
        detail := "Constant surface speed (G96/G961) is forbidden in a Tool Setup program; use fixed RPM (G97) only." }

  -- Invariant 10: No G28 W0. on Mazak Integrex Mill-Turn
  let vMazakW :=
    emitIf (cfg.isMazakMillTurn && b.hasG 28 && b.w.isSome)
      { lineNo := b.lineNo, kind := .mazakG28W0
        detail := "G28 W0. is forbidden on Mazak Integrex Mill-Turn (W is the sub-spindle axis, not incremental Z)." }

  -- Invariant 6: Conservative RPM ceiling on S and LIMS=
  let vRpmS :=
    match b.s with
    | some sv =>
      emitIf (decide (sv > maxRpm))
        { lineNo := b.lineNo, kind := .rpmExceedsCeiling
          detail := s!"Programmed spindle speed S{sv} exceeds Tool Setup safety ceiling ({maxRpm} RPM)." }
    | none => []
  let vRpmLims :=
    match b.lims with
    | some lv =>
      emitIf (decide (lv > maxRpm))
        { lineNo := b.lineNo, kind := .rpmExceedsCeiling
          detail := s!"Programmed Siemens LIMS={lv} exceeds Tool Setup safety ceiling ({maxRpm} RPM)." }
    | none => []

  -- Invariant 7a: Balanced G91/G90 at safe-home retracts
  let vG91Home :=
    emitIf (safeHome && gu.inG91 && !(b.hasG 28 && gu.lineHasG91))
      { lineNo := b.lineNo, kind := .unbalancedG91
        detail := "Modal G91 is still active at safe-home retract; restore G90 before retracting to machine home." }

  -- Invariant 2: Zero workpiece G00 rapids
  let vG00 :=
    emitIf isG00
      { lineNo := b.lineNo, kind := .forbiddenG00Rapid
        detail := "Workpiece rapid move (G00) is forbidden in a Tool Setup program; only machine-home retracts are permitted." }

  -- Invariant 3: Zero absolute X/Y/Z G01 moves
  let hasAbsG01 :=
    isG01 && b.hasAnyAxis &&
    (b.siemensAcAxes || (!gu.inG91 && (b.x.isSome || b.y.isSome || b.z.isSome)))
  let vG01Abs :=
    emitIf hasAbsG01
      { lineNo := b.lineNo, kind := .absoluteG01Move
        detail := "Absolute X/Y/Z G01 move is forbidden in a Tool Setup program; use U/W, Siemens IC(..), or G91..G90." }

  -- Invariant 5: Feed mode interlock on G01 moves
  let vFeedOn :=
    emitIf (isG01 && b.hasAnyAxis && effSpindle && (gu.feedMode != some .perRev))
      { lineNo := b.lineNo, kind := .feedModeSpindleOn
        detail := "Spindle-on G01 move requires feed-per-revolution mode (G99/G95) to be active." }
  let vFeedOff :=
    emitIf (isG01 && b.hasAnyAxis && !effSpindle && (gu.feedMode != some .perMin))
      { lineNo := b.lineNo, kind := .feedModeSpindleOff
        detail := "Spindle-off G01 move requires feed-per-minute mode (G98/G94) to be active." }

  -- Invariant 4a & 7b: M00 operator pause
  let vM00Spindle :=
    emitIf (b.hasM 0 && (spAfterStop || startsSpindle))
      { lineNo := b.lineNo, kind := .spindleOnAtM00
        detail := "Spindle is still running at M00 operator pause; emit M05 before every M00." }
  let vM00G91 :=
    emitIf (b.hasM 0 && gu.inG91)
      { lineNo := b.lineNo, kind := .unbalancedG91
        detail := "Modal G91 is still active at M00 pause; restore G90 before M00." }

  -- Invariant 4b, 7c, and 9: Tool change / turret index
  let vTcSpindle :=
    emitIf (b.isToolChange && (spAfterStop || startsSpindle))
      { lineNo := b.lineNo, kind := .spindleOnAtToolChange
        detail := "Spindle is still running at tool change/index; emit M05 before indexing or changing tools." }
  let vTcG91 :=
    emitIf (b.isToolChange && gu.inG91)
      { lineNo := b.lineNo, kind := .unbalancedG91
        detail := "Modal G91 is still active at tool change; restore G90 before selecting the tool." }
  let vSlot :=
    if cfg.enforceSlotParity then
      match b.t with
      | some tRaw =>
        emitIf (!slotMatchesB cfg.allowedSlots cfg.isLatheLike cfg.isSiemens b tRaw)
          { lineNo := b.lineNo, kind := .toolSlotMismatch
            detail := s!"Tool call T{tRaw} does not match any resolved ToolSlot in the production program." }
      | none => []
    else []

  -- Invariant 4c & 7d: Program end (M30 / M02)
  let vEndSpindle :=
    emitIf (b.isProgramEnd && st'.spindleOn)
      { lineNo := b.lineNo, kind := .spindleOnAtProgramEnd
        detail := "Spindle is still running at program end (M30/M02); emit M05 before ending." }
  let vEndG91 :=
    emitIf (b.isProgramEnd && gu.inG91)
      { lineNo := b.lineNo, kind := .unbalancedG91
        detail := "Modal G91 is still active at program end (M30/M02); restore G90 before ending." }

  let vs :=
    vUnknown ++ vSiemensParen ++ vG96 ++ vMazakW ++ vRpmS ++ vRpmLims ++
    vG91Home ++ vG00 ++ vG01Abs ++ vFeedOn ++ vFeedOff ++
    vM00Spindle ++ vM00G91 ++ vTcSpindle ++ vTcG91 ++ vSlot ++
    vEndSpindle ++ vEndG91
  (st', vs)

def checkToolSetupBlocks (cfg : ToolSetupConfig) (st : ToolSetupState) :
    List ToolSetupBlock → ToolSetupState × List ToolSetupViolation
  | [] => (st, [])
  | b :: bs =>
    let (st1, vs1) := checkToolSetupBlock cfg st b
    let (st2, vs2) := checkToolSetupBlocks cfg st1 bs
    (st2, vs1 ++ vs2)

/-- Full pure-functional Tool Setup program verifier returning all detected violations. -/
def checkToolSetup (cfg : ToolSetupConfig) (prog : List ToolSetupBlock) :
    List ToolSetupViolation :=
  let (finalSt, blockVs) := checkToolSetupBlocks cfg initToolSetupState prog
  let eofLine := match prog.getLast? with | some b => b.lineNo | none => 1
  let vEofG91 :=
    emitIf finalSt.inG91
      { lineNo := eofLine, kind := .unbalancedG91
        detail := "Modal G91 was never cancelled with G90 before end of Tool Setup program." }
  let vEofEnd :=
    emitIf (!finalSt.sawM30 && !finalSt.sawM02)
      { lineNo := eofLine, kind := .missingProgramEnd
        detail := "Tool Setup program is missing a valid program end (M30 or M02)." }
  blockVs ++ vEofG91 ++ vEofEnd

/-! ## 6. Soundness Proofs (`checkToolSetup_sound` + 10 Per-Invariant Corollaries) -/

private theorem list_append_eq_nil {α : Type} (xs ys : List α) :
    xs ++ ys = [] ↔ xs = [] ∧ ys = [] := by
  cases xs with
  | nil => simp
  | cons _ _ => simp

private theorem emitIf_eq_nil_iff (cond : Bool) (v : ToolSetupViolation) :
    emitIf cond v = [] ↔ cond = false := by
  unfold emitIf
  cases cond <;> simp

private theorem option_isSome_false_eq_none {α : Type} {o : Option α}
    (h : o.isSome = false) : o = none := by
  cases o with
  | none => rfl
  | some _ => cases h

private theorem option_feedMode_bne_false {a b : Option FeedMode}
    (h : (a != b) = false) : a = b := by
  cases a with
  | none =>
    cases b with
    | none => rfl
    | some _ => cases h
  | some fa =>
    cases b with
    | none => cases h
    | some fb =>
      cases fa <;> cases fb <;> first | rfl | cases h

private theorem checkToolSetupBlock_sound (cfg : ToolSetupConfig)
    (st st' : ToolSetupState) (b : ToolSetupBlock)
    (h : checkToolSetupBlock cfg st b = (st', [])) :
    st' = stepToolSetup cfg st b ∧
    ToolSetupStepSafe cfg { lineNo := b.lineNo, pre := st, blk := b, post := st' } := by
  unfold checkToolSetupBlock at h
  dsimp only at h
  have hPair := Prod.mk.inj h
  have hSt : st' = stepToolSetup cfg st b := hPair.1.symm
  have hVs := hPair.2
  simp only [list_append_eq_nil, and_assoc] at hVs
  obtain ⟨hUnknown, hSiemP, hG96, hMazW, hRpmS, hRpmL, hG91H, hG00, hG01A, hFOn,
    hFOff, hM00Sp, hM00G91, hTcSp, hTcG91, hSlot, hEndSp, hEndG91⟩ := hVs
  refine ⟨hSt, ?_⟩
  subst hSt
  refine ⟨?_, ?_, ?_, ?_, ?_, ?_, ?_, ?_, ?_, ?_⟩
  · -- Inv1_NoCssG96
    rw [emitIf_eq_nil_iff, Bool.or_eq_false_iff] at hG96
    exact hG96
  · -- Inv2_NoWorkpieceG00
    rw [emitIf_eq_nil_iff] at hG00
    unfold Inv2_NoWorkpieceG00
    dsimp only
    intro hMot
    unfold isWorkpieceG00Rapid at hG00
    simp only [Bool.and_eq_false_iff, Bool.not_eq_false'] at hG00
    rcases hG00 with hHome | hNotMot
    · exact hHome
    · exfalso
      rcases hMot with hExp | ⟨hMod, hAx⟩
      · simp [hExp] at hNotMot
      · simp [hMod, hAx] at hNotMot
  · -- Inv3_IncrementalOnlyG01
    rw [emitIf_eq_nil_iff] at hG01A
    unfold Inv3_IncrementalOnlyG01
    dsimp only
    intro hg01 hax
    rw [hg01, hax] at hG01A
    simp only [Bool.true_and, Bool.or_eq_false_iff] at hG01A
    refine ⟨hG01A.1, fun hg91 => ?_⟩
    have hAbs := hG01A.2
    rw [hg91] at hAbs
    simp only [Bool.not_false, Bool.true_and, Bool.or_eq_false_iff] at hAbs
    have hx : b.x = none := option_isSome_false_eq_none hAbs.1.1
    have hy : b.y = none := option_isSome_false_eq_none hAbs.1.2
    have hz : b.z = none := option_isSome_false_eq_none hAbs.2
    exact ⟨hx, hy, hz⟩
  · -- Inv4_SpindleStopped
    rw [emitIf_eq_nil_iff] at hM00Sp hTcSp hEndSp
    unfold Inv4_SpindleStopped
    dsimp only
    refine ⟨fun hm0 => ?_, fun htc => ?_, fun hend => ?_⟩
    · rw [hm0] at hM00Sp
      simp only [Bool.true_and, Bool.or_eq_false_iff] at hM00Sp
      exact hM00Sp
    · rw [htc] at hTcSp
      simp only [Bool.true_and, Bool.or_eq_false_iff] at hTcSp
      exact hTcSp
    · rw [hend] at hEndSp
      simp only [Bool.true_and] at hEndSp
      exact hEndSp
  · -- Inv5_FeedModeInterlock
    rw [emitIf_eq_nil_iff] at hFOn hFOff
    unfold Inv5_FeedModeInterlock
    dsimp only
    intro hg01 hax
    refine ⟨fun heff => ?_, fun hneff => ?_⟩
    · rw [Bool.or_eq_true] at heff
      rcases heff with h1 | h2
      · rw [hg01, hax, h1] at hFOn
        simp only [Bool.true_or, Bool.true_and] at hFOn
        exact option_feedMode_bne_false hFOn
      · rw [hg01, hax, h2] at hFOn
        simp only [Bool.or_true, Bool.true_and] at hFOn
        exact option_feedMode_bne_false hFOn
    · rw [hg01, hax] at hFOff
      simp only [hneff, Bool.not_false, Bool.true_and] at hFOff
      exact option_feedMode_bne_false hFOff
  · -- Inv6_RpmCeiling
    unfold Inv6_RpmCeiling
    refine ⟨fun sv hsv => ?_, fun lv hlv => ?_⟩
    · rw [hsv] at hRpmS
      dsimp only at hRpmS
      rw [emitIf_eq_nil_iff, decide_eq_false_iff_not] at hRpmS
      unfold Rpm at *
      have hleEff : sv ≤ cfg.effectiveMaxRpm := by omega
      have h1200 := effectiveMaxRpm_le_1200 cfg
      exact ⟨hleEff, by unfold Rpm at *; omega, fun hpos => by
        have hmach := effectiveMaxRpm_le_machineMaxRpm cfg hpos
        unfold Rpm at *
        omega⟩
    · rw [hlv] at hRpmL
      dsimp only at hRpmL
      rw [emitIf_eq_nil_iff, decide_eq_false_iff_not] at hRpmL
      unfold Rpm at *
      have hleEff : lv ≤ cfg.effectiveMaxRpm := by omega
      have h1200 := effectiveMaxRpm_le_1200 cfg
      exact ⟨hleEff, by unfold Rpm at *; omega, fun hpos => by
        have hmach := effectiveMaxRpm_le_machineMaxRpm cfg hpos
        unfold Rpm at *
        omega⟩
  · -- Inv7_BalancedG91
    rw [emitIf_eq_nil_iff] at hG91H hM00G91 hTcG91 hEndG91
    unfold Inv7_BalancedG91
    dsimp only
    refine ⟨fun hhome hg91 => ?_, fun hm0 => ?_, fun htc => ?_, fun hend => ?_⟩
    · rw [hhome, hg91] at hG91H
      simp only [Bool.true_and, Bool.not_eq_false', Bool.and_eq_true] at hG91H
      exact hG91H
    · rw [hm0] at hM00G91
      simp only [Bool.true_and] at hM00G91
      exact hM00G91
    · rw [htc] at hTcG91
      simp only [Bool.true_and] at hTcG91
      exact hTcG91
    · rw [hend] at hEndG91
      simp only [Bool.true_and] at hEndG91
      exact hEndG91
  · -- Inv8_DialectSyntax
    unfold Inv8_DialectSyntax
    refine ⟨?_, fun hsiem => ?_⟩
    · cases huc : b.unknownCmds with
      | nil => rfl
      | cons _ _ => rw [huc] at hUnknown; cases hUnknown
    · rw [emitIf_eq_nil_iff] at hSiemP
      rw [hsiem] at hSiemP
      simp only [Bool.true_and, Bool.or_eq_false_iff] at hSiemP
      exact hSiemP
  · -- Inv9_ToolSlotParity
    unfold Inv9_ToolSlotParity
    intro henf tRaw ht
    rw [ht] at hSlot
    simp only [henf, ↓reduceIte] at hSlot
    rw [emitIf_eq_nil_iff, Bool.not_eq_false'] at hSlot
    exact (slotMatchesB_eq_true_iff cfg.allowedSlots cfg.isLatheLike cfg.isSiemens b tRaw).mp hSlot
  · -- Inv10_NoMazakG28W0
    rw [emitIf_eq_nil_iff] at hMazW
    unfold Inv10_NoMazakG28W0
    intro hmaz hg28
    rw [hmaz, hg28] at hMazW
    simp only [Bool.true_and] at hMazW
    exact option_isSome_false_eq_none hMazW

private theorem checkToolSetupBlocks_sound (cfg : ToolSetupConfig)
    (st finalSt : ToolSetupState) (prog : List ToolSetupBlock)
    (h : checkToolSetupBlocks cfg st prog = (finalSt, [])) :
    finalSt = execToolSetupState cfg st prog ∧
    ∀ r ∈ execToolSetupTrace cfg st prog, ToolSetupStepSafe cfg r := by
  induction prog generalizing st with
  | nil =>
    simp only [checkToolSetupBlocks, Prod.mk.injEq] at h
    exact ⟨h.1.symm, fun _ hm => nomatch hm⟩
  | cons b bs ih =>
    simp only [checkToolSetupBlocks] at h
    cases hblk : checkToolSetupBlock cfg st b with
    | mk st1 vs1 =>
      cases hrest : checkToolSetupBlocks cfg st1 bs with
      | mk st2 vs2 =>
        rw [hblk, hrest] at h
        dsimp only at h
        have hPair := Prod.mk.inj h
        have hFin : finalSt = st2 := hPair.1.symm
        have hNil := hPair.2
        rw [list_append_eq_nil] at hNil
        have hblkNil : checkToolSetupBlock cfg st b = (st1, []) := by
          rw [hblk, hNil.1]
        have hrestNil : checkToolSetupBlocks cfg st1 bs = (st2, []) := by
          rw [hrest, hNil.2]
        have ⟨hst1, hsafe⟩ := checkToolSetupBlock_sound cfg st st1 b hblkNil
        subst hFin
        have ⟨hst2, hrestSafe⟩ := ih st1 hrestNil
        subst hst1
        refine ⟨hst2, ?_⟩
        intro r hr
        simp only [execToolSetupTrace, List.mem_cons] at hr
        rcases hr with rfl | hmem
        · exact hsafe
        · exact hrestSafe r hmem

/-- **Master Soundness Theorem (`checkToolSetup_sound`)**:
    Whenever `checkToolSetup cfg prog = []` (empty violation list), EVERY step in the full
    controller execution trace satisfies ALL 10 Companion Tool Setup safety invariants AND
    the program ends cleanly with `M30`/`M02` and `G90` (never left in modal `G91`). -/
theorem checkToolSetup_sound (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    (∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, ToolSetupStepSafe cfg r) ∧
    ToolSetupProgramEndSafe (execToolSetupState cfg initToolSetupState prog) := by
  unfold checkToolSetup at h
  cases hblocks : checkToolSetupBlocks cfg initToolSetupState prog with
  | mk finalSt blockVs =>
    rw [hblocks] at h
    dsimp only at h
    rw [list_append_eq_nil] at h
    obtain ⟨hBlkPlusEofG91, hEofEnd⟩ := h
    rw [list_append_eq_nil] at hBlkPlusEofG91
    obtain ⟨hBlkNil, hEofG91⟩ := hBlkPlusEofG91
    rw [emitIf_eq_nil_iff] at hEofG91 hEofEnd
    have hBlocksExact : checkToolSetupBlocks cfg initToolSetupState prog = (finalSt, []) := by
      rw [hblocks, hBlkNil]
    have ⟨hFinEq, hTraceSafe⟩ := checkToolSetupBlocks_sound cfg initToolSetupState finalSt prog hBlocksExact
    rw [← hFinEq]
    refine ⟨hTraceSafe, ?_, hEofG91⟩
    simp only [Bool.and_eq_false_iff, Bool.not_eq_false'] at hEofEnd
    exact hEofEnd

/-! ## 7. Per-Invariant Soundness Corollaries (All 10 Hard Invariants) -/

theorem toolSetup_sound_no_css_g96 (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv1_NoCssG96 r.blk :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).1

theorem toolSetup_sound_no_workpiece_g00 (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv2_NoWorkpieceG00 cfg r :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.1

theorem toolSetup_sound_incremental_g01 (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv3_IncrementalOnlyG01 cfg r :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.2.1

theorem toolSetup_sound_spindle_stopped (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv4_SpindleStopped r :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.2.2.1

theorem toolSetup_sound_feed_mode_interlock (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv5_FeedModeInterlock cfg r :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.2.2.2.1

theorem toolSetup_sound_rpm_ceiling (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv6_RpmCeiling cfg r.blk :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.2.2.2.2.1

theorem toolSetup_sound_balanced_g91 (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv7_BalancedG91 cfg r :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.2.2.2.2.2.1

theorem toolSetup_sound_dialect_syntax (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv8_DialectSyntax cfg r.blk :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.2.2.2.2.2.2.1

theorem toolSetup_sound_tool_slot_parity (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv9_ToolSlotParity cfg r.blk :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.2.2.2.2.2.2.2.1

theorem toolSetup_sound_no_mazak_g28_w0 (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ∀ r ∈ execToolSetupTrace cfg initToolSetupState prog, Inv10_NoMazakG28W0 cfg r.blk :=
  fun r hr => ((checkToolSetup_sound cfg prog h).1 r hr).2.2.2.2.2.2.2.2.2

theorem toolSetup_sound_program_end (cfg : ToolSetupConfig) (prog : List ToolSetupBlock)
    (h : checkToolSetup cfg prog = []) :
    ToolSetupProgramEndSafe (execToolSetupState cfg initToolSetupState prog) :=
  (checkToolSetup_sound cfg prog h).2

/-! ## 8. Concrete Non-Vacuity & Crash-Rejection Witnesses (Kernel-Checked) -/

def witnessLatheSetupCfg : ToolSetupConfig :=
  { dialect := .fanucIso
    isLatheLike := true
    isMillTurn := false
    machineMaxRpm := 4000
    enforceSlotParity := true
    allowedSlots := [{ toolNumber := 1, hOffset := 1, dOffset := 1 }] }

def witnessValidLatheSetupProg : List ToolSetupBlock :=
  [ { lineNo := 1, gCodes := [90, 21, 40, 98] }
  , { lineNo := 2, gCodes := [91, 28], u := some 0, w := some 0 }
  , { lineNo := 3, gCodes := [90] }
  , { lineNo := 4, t := some 101 }
  , { lineNo := 5, gCodes := [97, 99], mCodes := [3], s := some 800 }
  , { lineNo := 6, gCodes := [1], u := some (-1000), w := some (-5000) }
  , { lineNo := 7, mCodes := [5] }
  , { lineNo := 8, mCodes := [0] }
  , { lineNo := 9, gCodes := [91, 28], u := some 0, w := some 0 }
  , { lineNo := 10, gCodes := [90] }
  , { lineNo := 11, mCodes := [30] }
  ]

/-- Kernel-checked acceptance witness for a compliant Fanuc lathe Tool Setup program. -/
theorem witness_valid_lathe_tool_setup_accepted :
    checkToolSetup witnessLatheSetupCfg witnessValidLatheSetupProg = [] := by
  decide

/-- Kernel-checked rejection witnesses covering G96, workpiece G00, absolute G01, RPM > 1200,
    feed-mode interlock mismatch, missing M05 before M00, unbalanced G91, and Mazak G28 W0. -/
theorem witness_tool_setup_rejections :
    ((checkToolSetup witnessLatheSetupCfg
      [{ lineNo := 1, gCodes := [96], s := some 200 }, { lineNo := 2, mCodes := [30] }]).map ToolSetupViolation.kind).contains .forbiddenG96Css = true ∧
    ((checkToolSetup witnessLatheSetupCfg
      [{ lineNo := 1, gCodes := [0], x := some 50000, z := some 2000 }, { lineNo := 2, mCodes := [30] }]).map ToolSetupViolation.kind).contains .forbiddenG00Rapid = true ∧
    ((checkToolSetup witnessLatheSetupCfg
      [{ lineNo := 1, gCodes := [98, 1], x := some 50000 }, { lineNo := 2, mCodes := [30] }]).map ToolSetupViolation.kind).contains .absoluteG01Move = true ∧
    ((checkToolSetup witnessLatheSetupCfg
      [{ lineNo := 1, gCodes := [97], mCodes := [3], s := some 1500 }, { lineNo := 2, mCodes := [5] }, { lineNo := 3, mCodes := [30] }]).map ToolSetupViolation.kind).contains .rpmExceedsCeiling = true ∧
    ((checkToolSetup witnessLatheSetupCfg
      [{ lineNo := 1, gCodes := [98, 97], mCodes := [3], s := some 800 }, { lineNo := 2, gCodes := [1], u := some (-1000) }, { lineNo := 3, mCodes := [5] }, { lineNo := 4, mCodes := [30] }]).map ToolSetupViolation.kind).contains .feedModeSpindleOn = true ∧
    ((checkToolSetup witnessLatheSetupCfg
      [{ lineNo := 1, gCodes := [97], mCodes := [3], s := some 800 }, { lineNo := 2, mCodes := [0] }, { lineNo := 3, mCodes := [5] }, { lineNo := 4, mCodes := [30] }]).map ToolSetupViolation.kind).contains .spindleOnAtM00 = true ∧
    ((checkToolSetup witnessLatheSetupCfg
      [{ lineNo := 1, gCodes := [91] }, { lineNo := 2, mCodes := [30] }]).map ToolSetupViolation.kind).contains .unbalancedG91 = true ∧
    ((checkToolSetup { dialect := .mazakEia, isLatheLike := true, isMillTurn := true, enforceSlotParity := false }
      [{ lineNo := 1, gCodes := [28], w := some 0 }, { lineNo := 2, mCodes := [30] }]).map ToolSetupViolation.kind).contains .mazakG28W0 = true := by
  decide

end ClearNCProofs.ToolSetupSafety
