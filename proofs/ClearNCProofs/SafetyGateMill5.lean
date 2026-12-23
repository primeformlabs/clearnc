/-
  ClearNC Formally Verified 5-Axis Milling Safety Gatekeeper ("Proof-Carrying G-Code")
  ====================================================================================
  Pure Lean 4 (no Mathlib, zero `sorry`, zero custom axioms, zero `partial`)
  formalization of 5-axis CNC milling modal safety across:
    - Fanuc / Mitsubishi ISO (`G68.2` + `G53.1` / `G69`, `G43.4` / `G49`, `G91 G28 Z0.`)
    - Haas NGC (`G254` / `G255` DWO, `G234` / `G49` TCPC, `G53 G00 Z0.`, `G53`/`G28`/`G52` DWO guard)
    - Siemens SINUMERIK 840D (`CYCLE800(...)` / `CYCLE800()`, `TRAORI` / `TRAFOOF`, `SUPA G00 Z0.`)
    - Okuma OSP-M (`CALL OO88`, `G169` / `G170`, `G30 P1`, `G56` / `G53`, `M02`)

  Exact integer arithmetic:
    - Linear coordinates: `Micron` (1 unit = 0.001 mm)
    - Rotary angles: `MilliDeg` (1 unit = 0.001 deg)

  Machine-checked soundness theorems (by induction over arbitrary-length programs):
    1. `mill5_soundness_rotary_index_safety`: Rotary re-orientation (`A`/`B`/`C`) and
       tilted-plane activation never occur below safe retract clearance unless in
       continuous TCPC/RTCP cutting (`G01`/`G02`/`G03`); Haas `G254` DWO forbids
       direct rotary commands.
    2. `mill5_soundness_clean_tool_change`: Tool change (`M06`) never happens while
       tilted work plane (`G68.2`/`G254`/`CYCLE800`/`OO88`), RTCP (`G43.4`/`G234`/`TRAORI`/`G169`),
       `G93` inverse-time feed, or canned cycles are active, and requires machine Z home.
    3. `mill5_soundness_clean_program_end`: Program end (`M30`/`M02`) never leaves
       TWP, RTCP, `G93`, canned cycles, or spindle active.
    4. `mill5_soundness_haas_dwo_safety`: Under Haas NGC, `G53`, `G28`, `G52`, and `G234`
       are NEVER commanded while `G254` DWO is active.
    5. `mill5_soundness_travel_bounds`: Every linear (`X`/`Y`/`Z`) and rotary (`A`/`B`/`C`)
       move stays within configured linear and rotary travel limits.
    6. `mill5_soundness_rapid_safety`: No `G00` rapid enters the vise/table floor or any
       3D keep-out box, nor traverses laterally below clearance.
    7. `mill5_soundness_cutting_modal_safety`: Every cut runs in `G90` absolute mode with
       active tool-length compensation, running spindle, and explicit `F` under `G93`.
-/

import ClearNCProofs.SafetyGate
import ClearNCProofs.FiveAxisKinematics

namespace ClearNCProofs.SafetyGateMill5

open ClearNCProofs.SafetyGate
open ClearNCProofs.FiveAxisKinematics

/-! ## 1. Exact Millidegree Units & Rotary Travel Limits -/

/-- Rotary angle unit: 1 MilliDeg = 0.001 deg. -/
abbrev MilliDeg := Int

/-- Machine rotary axis travel limits in millidegrees. -/
structure RotaryBounds where
  aMin : MilliDeg
  aMax : MilliDeg
  bMin : MilliDeg
  bMax : MilliDeg
  cMin : MilliDeg
  cMax : MilliDeg
  deriving Repr, DecidableEq

/-- Mathematical predicate: rotary angles `(a, b, c)` lie within machine rotary limits. -/
def RotaryBounds.contains (rb : RotaryBounds) (a b c : MilliDeg) : Prop :=
  rb.aMin ≤ a ∧ a ≤ rb.aMax ∧
  rb.bMin ≤ b ∧ b ≤ rb.bMax ∧
  rb.cMin ≤ c ∧ c ≤ rb.cMax

/-- Executable boolean check for rotary axis limits. -/
def RotaryBounds.containsB (rb : RotaryBounds) (a b c : MilliDeg) : Bool :=
  decide (rb.aMin ≤ a) && decide (a ≤ rb.aMax) &&
  decide (rb.bMin ≤ b) && decide (b ≤ rb.bMax) &&
  decide (rb.cMin ≤ c) && decide (c ≤ rb.cMax)

theorem RotaryBounds.containsB_eq_true_iff (rb : RotaryBounds) (a b c : MilliDeg) :
    rb.containsB a b c = true ↔ rb.contains a b c := by
  simp only [RotaryBounds.containsB, RotaryBounds.contains, Bool.and_eq_true,
             decide_eq_true_eq, and_assoc]

/-! ## 2. 5-Axis Controller Dialects & Block AST -/

/-- Supported 5-axis CNC controller dialect families. -/
inductive Mill5Dialect where
  | fanucIso     -- Fanuc 30i / Mitsubishi M80 (`G68.2`/`G69`, `G43.4`/`G49`, `G91 G28 Z0.`)
  | haasNgc      -- Haas UMC-750/500 NGC (`G254`/`G255`, `G234`/`G49`, `G53 G00 Z0.`)
  | siemens840d  -- Siemens SINUMERIK 840D (`CYCLE800`, `TRAORI`/`TRAFOOF`, `SUPA G00 Z0.`)
  | okumaOsp     -- Okuma OSP-M (`CALL OO88`, `G169`/`G170`, `G30 P1`, `M02`)
  deriving Repr, DecidableEq

def Mill5Dialect.toMill3Dialect : Mill5Dialect → Mill3Dialect
  | .fanucIso    => .fanucIso
  | .haasNgc     => .haasNgc
  | .siemens840d => .siemens840d
  | .okumaOsp    => .okumaOsp

/-- Mathematical predicate: a previously drilled 5-axis hole exists on the SAME work plane
    `(pa, pb, pc)` within 0.5 mm (500 um) of `(tx, ty)` and (when both depths < 0) reaches `tz + 500`. -/
def hasPriorMill5Hole
    (holes : List (Micron × Micron × Micron × MilliDeg × MilliDeg × MilliDeg))
    (tx ty tz : Micron) (pa pb pc : MilliDeg) : Prop :=
  ∃ h ∈ holes,
    absDiffInt h.1 tx ≤ 500 ∧
    absDiffInt h.2.1 ty ≤ 500 ∧
    ((h.2.2.1 < 0 ∧ tz < 0) → h.2.2.1 ≤ tz + 500) ∧
    h.2.2.2.1 = pa ∧ h.2.2.2.2.1 = pb ∧ h.2.2.2.2.2 = pc

/-- Executable pure-integer check for a prior drilled 5-axis hole on the same work plane. -/
def hasPriorMill5HoleB
    (holes : List (Micron × Micron × Micron × MilliDeg × MilliDeg × MilliDeg))
    (tx ty tz : Micron) (pa pb pc : MilliDeg) : Bool :=
  holes.any (fun h =>
    decide (absDiffInt h.1 tx ≤ 500) &&
    decide (absDiffInt h.2.1 ty ≤ 500) &&
    (!(decide (h.2.2.1 < 0) && decide (tz < 0)) || decide (h.2.2.1 ≤ tz + 500)) &&
    (h.2.2.2.1 == pa) && (h.2.2.2.2.1 == pb) && (h.2.2.2.2.2 == pc))

theorem hasPriorMill5HoleB_eq_true_iff
    (holes : List (Micron × Micron × Micron × MilliDeg × MilliDeg × MilliDeg))
    (tx ty tz : Micron) (pa pb pc : MilliDeg) :
    hasPriorMill5HoleB holes tx ty tz pa pb pc = true ↔
      hasPriorMill5Hole holes tx ty tz pa pb pc := by
  unfold hasPriorMill5HoleB hasPriorMill5Hole
  simp only [List.any_eq_true, Bool.and_eq_true, Bool.or_eq_true, Bool.not_eq_true',
             Bool.and_eq_false_iff, decide_eq_true_eq, decide_eq_false_iff_not, beq_iff_eq]
  constructor
  · intro ⟨h, hmem, ⟨⟨⟨⟨⟨hx, hy⟩, hdep⟩, ha⟩, hb⟩, hc⟩⟩
    refine ⟨h, hmem, hx, hy, ?_, ha, hb, hc⟩
    intro ⟨hn1, hn2⟩
    rcases hdep with (h1 | h2) | hle
    · exact absurd hn1 h1
    · exact absurd hn2 h2
    · exact hle
  · intro ⟨h, hmem, hx, hy, hdep, ha, hb, hc⟩
    refine ⟨h, hmem, ⟨⟨⟨⟨⟨hx, hy⟩, ?_⟩, ha⟩, hb⟩, hc⟩⟩
    by_cases hn1 : h.2.2.1 < 0
    · by_cases hn2 : tz < 0
      · exact Or.inr (hdep ⟨hn1, hn2⟩)
      · exact Or.inl (Or.inr hn2)
    · exact Or.inl (Or.inl hn1)

/-- Parsed 5-axis NC block in exact integer micron / millidegree units. -/
structure Mill5Block where
  lineNo            : Nat
  gCodes            : List Int := []
  gSubCodes         : List (Int × Int) := []  -- e.g. `(68, 2)` for G68.2, `(43, 4)` for G43.4
  mCodes            : List Int := []
  x                 : Option Micron := none
  y                 : Option Micron := none
  z                 : Option Micron := none
  i                 : Option Micron := none
  j                 : Option Micron := none
  k                 : Option Micron := none
  a                 : Option MilliDeg := none
  b                 : Option MilliDeg := none
  c                 : Option MilliDeg := none
  s                 : Option Rpm := none
  f                 : Option Int := none
  t                 : Option Int := none
  h                 : Option Int := none
  d                 : Option Int := none
  r                 : Option Micron := none
  p                 : Option Int := none
  q                 : Option Int := none
  e                 : Option Micron := none
  cycle800On        : Bool := false   -- Siemens `CYCLE800(...)` with transform args
  cycle800Off       : Bool := false   -- Siemens `CYCLE800()` cancel
  cycle832On        : Bool := false   -- Siemens `CYCLE832(...)` smoothing on
  cycle832Off       : Bool := false   -- Siemens `CYCLE832()` / `_OFF` smoothing off
  traoriOn          : Bool := false   -- Siemens `TRAORI` / `TRAORI(1)`
  trafoof           : Bool := false   -- Siemens `TRAFOOF`
  supa              : Bool := false   -- Siemens `SUPA` machine-coordinate move
  oo88On            : Bool := false   -- Okuma `CALL OO88 PX=...`
  oo88Off           : Bool := false   -- Okuma bare `CALL OO88` cancel
  siemensCycle      : Bool := false   -- Siemens `CYCLE81` / `CYCLE83` / `CYCLE84`
  siemensDrillCycle : Bool := false   -- Siemens `CYCLE81` / `CYCLE83` drilling
  siemensTapCycle   : Bool := false   -- Siemens `CYCLE84` rigid tapping
  siemensMcallDrill : Bool := false   -- Siemens `MCALL CYCLE81` / `MCALL CYCLE83`
  siemensMcallTap   : Bool := false   -- Siemens `MCALL CYCLE84`
  siemensMcallOff   : Bool := false   -- Siemens bare `MCALL` cancel
  siemensCycleDepth : Option Micron := none -- 4th comma arg (`DP`) of Siemens `CYCLE81/83/84`
  transOn           : Bool := false   -- Siemens `TRANS X.. Y.. Z..` local datum shift on
  transOff          : Bool := false   -- Siemens bare `TRANS` local datum shift off
  unknownCmds       : List String := []
  deriving Repr, DecidableEq

/-- Fail-closed whitelist of recognized 5-axis milling G-codes across Fanuc/Haas/Siemens/Okuma. -/
def allowedMill5G : List Int :=
  [0, 1, 2, 3, 4, 5, 10, 15, 17, 18, 19, 20, 21, 28, 30, 31, 40, 41, 42, 43, 49, 52, 53,
   54, 55, 56, 57, 58, 59, 64, 65, 68, 69, 71, 73, 74, 80, 81, 82, 83, 84, 90, 91, 93, 94,
   95, 98, 99, 130, 131, 169, 170, 187, 234, 254, 255, 274, 284]

def allowedMill5GSub : List (Int × Int) :=
  [(5, 1), (38, 2), (43, 4), (43, 5), (53, 1), (54, 1), (68, 2)]

/-- Fail-closed whitelist of recognized 5-axis milling M-codes (excludes `M98`/`M99` subprograms). -/
def allowedMill5M : List Int :=
  [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 19, 29, 30, 50, 51, 53, 73, 80, 83, 84, 88, 89,
   146, 147, 150, 151, 248, 249, 298, 299]

def Mill5Block.hasG (b : Mill5Block) (code : Int) : Bool :=
  b.gCodes.contains code

def Mill5Block.hasGSub (b : Mill5Block) (major minor : Int) : Bool :=
  b.gSubCodes.contains (major, minor)

def Mill5Block.hasM (b : Mill5Block) (code : Int) : Bool :=
  b.mCodes.contains code

def Mill5Block.isTwpOn (b : Mill5Block) : Bool :=
  b.hasGSub 68 2 || b.hasG 254 || b.cycle800On || b.oo88On

def Mill5Block.isTwpOff (b : Mill5Block) : Bool :=
  b.hasG 69 || b.hasG 255 || b.cycle800Off || b.oo88Off

def Mill5Block.isRtcpOn (b : Mill5Block) : Bool :=
  b.hasGSub 43 4 || b.hasGSub 43 5 || b.hasG 234 || b.traoriOn || b.hasG 169

def Mill5Block.isRtcpOff (b : Mill5Block) : Bool :=
  b.hasG 49 || b.trafoof || b.hasG 170

def Mill5Block.isMachineCoordMove (d : Mill5Dialect) (b : Mill5Block) : Bool :=
  b.hasG 28 || (d != .okumaOsp && b.hasG 53) || b.supa || (d == .okumaOsp && b.hasG 30)

def Mill5Block.isZHomeRetract (d : Mill5Dialect) (b : Mill5Block) : Bool :=
  (b.hasG 28 && b.z.isSome) ||
  (d != .okumaOsp && b.hasG 53 && b.z.isSome) ||
  (b.supa && b.z.isSome) ||
  (d == .okumaOsp && b.hasG 30)

def Mill5Block.isDrillCycle (b : Mill5Block) : Bool :=
  b.hasG 81 || b.hasG 82 || b.hasG 83 || b.hasG 73

def Mill5Block.isIsoTapCycle (b : Mill5Block) : Bool :=
  b.hasG 84 || b.hasG 74 || b.hasG 284 || b.hasG 274

def Mill5Block.isCannedCycle (b : Mill5Block) : Bool :=
  b.isDrillCycle || b.isIsoTapCycle

def Mill5Block.isTapCycle (b : Mill5Block) : Bool :=
  b.isIsoTapCycle || b.siemensTapCycle || b.siemensMcallTap

def Mill5Block.hasIJ (b : Mill5Block) : Bool :=
  b.i.isSome || b.j.isSome

def Mill5Block.hasCompG (b : Mill5Block) : Bool :=
  b.hasG 40 || b.hasG 41 || b.hasG 42

def Mill5Block.isProgramEnd (d : Mill5Dialect) (b : Mill5Block) : Bool :=
  b.hasM 30 || (d == .okumaOsp && b.hasM 2)

def Mill5Block.hasLinearAxis (b : Mill5Block) : Bool :=
  b.x.isSome || b.y.isSome || b.z.isSome

def Mill5Block.hasLateralAxis (b : Mill5Block) : Bool :=
  b.x.isSome || b.y.isSome

def Mill5Block.hasRotaryAxis (b : Mill5Block) : Bool :=
  b.a.isSome || b.b.isSome || b.c.isSome

def Mill5Block.isMotionBlock (d : Mill5Dialect) (b : Mill5Block) : Bool :=
  !b.isMachineCoordMove d && !b.isTwpOn && !b.isTwpOff &&
  !b.hasM 6 && !b.isProgramEnd d && !b.hasGSub 53 1 &&
  !b.transOn && !b.transOff && !b.siemensMcallDrill && !b.siemensMcallTap && !b.siemensMcallOff &&
  (b.hasLinearAxis || b.hasRotaryAxis || b.isCannedCycle || b.siemensCycle)

def Mill5Block.isSiemensMcallHole (d : Mill5Dialect) (b : Mill5Block) : Bool :=
  !b.isMachineCoordMove d && !b.isTwpOn && !b.isTwpOff &&
  !b.hasM 6 && !b.isProgramEnd d && !b.hasGSub 53 1 &&
  !b.transOn && !b.transOff && !b.siemensMcallDrill && !b.siemensMcallTap && !b.siemensMcallOff &&
  !b.isCannedCycle && (b.x.isSome || b.y.isSome)

/-! ## 3. 5-Axis Violation Diagnostics -/

inductive Mill5ViolationKind where
  | rotaryIndexWithoutRetract
  | rotaryLimitExceeded
  | linearTravelExceeded
  | twpActiveAtToolChange
  | rtcpActiveAtToolChange
  | g93ActiveAtToolChange
  | cannedCycleActiveAtToolChange
  | toolChangeWithoutZHome
  | twpActiveAtProgramEnd
  | rtcpActiveAtProgramEnd
  | g93ActiveAtProgramEnd
  | cannedCycleActiveAtEnd
  | spindleRunningAtProgramEnd
  | haasMachineMoveDuringDwo
  | haasRotaryDuringDwo
  | twpRtcpConflict
  | rapidIntoViseFloor
  | rapidIntoKeepOut (boxName : String)
  | rapidLateralBelowClearance
  | rtcpRapidBelowClearance
  | cuttingInIncrementalG91
  | cuttingWithoutTlc
  | cuttingWithSpindleStopped
  | g93MissingFeed
  | missingProgramEnd
  | unrecognizedCommand (cmd : String)
  | rotarySingularityJump
  | gimbalLockPoleWhip
  | rotaryInsideClearanceSphere
  | arcGeometryInconsistent
  | arcIntoKeepOut (boxName : String)
  | compOnArc
  | compActiveAtToolChangeOrEnd
  | tappingModalConflict
  | holderIntoKeepOut (boxName : String)
  | tapWithoutPriorDrill
  | dialectCommandForbidden (cmd : String)
  | forbiddenRotaryAxis (axis : String)
  | transActiveAtToolChangeOrEnd
  | degenerateFullCircleArc
  deriving Repr, DecidableEq

structure Mill5Violation where
  lineNo : Nat
  kind   : Mill5ViolationKind
  detail : String
  deriving Repr, DecidableEq

inductive Mill5CheckResult where
  | accept (blocksChecked : Nat)
  | reject (violation : Mill5Violation)
  deriving Repr, DecidableEq

/-! ## 4. 5-Axis Configuration, Modal State & Operational Semantics -/

structure Mill5Config where
  dialect       : Mill5Dialect := .fanucIso
  bounds        : AxisBounds :=
    { xMin := -2000000, xMax := 2000000
      yMin := -2000000, yMax := 2000000
      zMin := -1000000, zMax := 1000000 }
  rotBounds     : RotaryBounds :=
    { aMin := -120000, aMax := 120000
      bMin := -120000, bMax := 120000
      cMin := -360000, cMax := 360000 }
  retractZ      : Micron := 30000      -- 30.0 mm
  clearanceZ    : Micron := 2000       --  2.0 mm
  safeRotaryZ   : Micron := 15000      -- 15.0 mm (safe Z if not at machine Z home)
  plungeMarginZ          : Micron := 500        --  0.5 mm (helix entry lead-in margin)
  viseFloorZ             : Micron := -100000    -- -100.0 mm global table/vise floor
  keepOuts               : List KeepOutBox := []
  maxSimulRotaryStepMdeg : MilliDeg := 45000    -- 45.0 deg max single-block rotary jump in RTCP cut
  singularityPoleBandMdeg : MilliDeg := 5000    --  5.0 deg gimbal-lock pole cone around A=0,B=0
  maxPoleCStepMdeg       : MilliDeg := 15000    -- 15.0 deg max C-axis step inside pole cone
  clearanceSphereRad     : Micron := 0          -- > 0 enforces 3D clearance sphere on rotary re-orientations
  holderRad              : Micron := 0          -- Stepped tool-holder radius (um; 0 = disabled)
  fluteLen               : Micron := 0          -- Flute/neck clearance length below holder (um; 0 = disabled)
  allowA                 : Bool := true         -- Active rotary-axis mask: allow A words
  allowB                 : Bool := true         -- Active rotary-axis mask: allow B words
  allowC                 : Bool := true         -- Active rotary-axis mask: allow C words
  deriving Repr, DecidableEq

def defaultMill5Config : Mill5Config := {}

structure Mill5State where
  motion           : MotionMode := .none
  isAbsolute       : Bool := true
  planeMode        : PlaneMode := .g17XY
  compMode         : CompMode := .offG40
  smoothingActive  : Bool := false
  spindleOn        : Bool := false
  spindleRpm       : Rpm := 0
  tlcActive        : Bool := false
  twpActive        : Bool := false
  transActive      : Bool := false
  rtcpActive       : Bool := false
  g93Active        : Bool := false
  cannedActive     : Bool := false
  cannedKind       : CannedKind := .none
  cannedZ          : Micron := 0
  siemensMcallKind : CannedKind := .none
  siemensMcallZ    : Micron := 0
  zAtHome          : Bool := false
  workOffset       : WorkOffset := .none
  curX             : Micron := 0
  curY             : Micron := 0
  curZ             : Micron := 0
  curA             : MilliDeg := 0
  curB             : MilliDeg := 0
  curC             : MilliDeg := 0
  planeA           : MilliDeg := 0
  planeB           : MilliDeg := 0
  planeC           : MilliDeg := 0
  drilledHoles     : List (Micron × Micron × Micron × MilliDeg × MilliDeg × MilliDeg) := []
  programEnded     : Bool := false
  deriving Repr, DecidableEq

def initMill5State : Mill5State := {}

/-- Update modal motion mode from a 5-axis block. -/
def updateMill5Motion (cur : MotionMode) (b : Mill5Block) : MotionMode :=
  if b.hasG 80 then .cannedOff
  else if b.hasG 0 then .rapid
  else if b.hasG 1 then .linear
  else if b.hasG 2 then .arcCW
  else if b.hasG 3 then .arcCCW
  else cur

/-- Update work coordinate offset from a 5-axis block. -/
def updateMill5WorkOffset (cur : WorkOffset) (b : Mill5Block) : WorkOffset :=
  if b.hasG 54 then .g54
  else if b.hasG 55 then .g55
  else if b.hasG 56 then .g56
  else if b.hasG 57 then .g57
  else if b.hasG 58 then .g58
  else if b.hasG 59 then .g59
  else cur

/-- Independent single-block operational semantics for 5-axis milling controllers. -/
def stepMill5 (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) : Mill5State :=
  let d := cfg.dialect
  let nextAbs :=
    if b.hasG 90 then true
    else if b.hasG 91 then false
    else st.isAbsolute
  let nextPlane := (lastPlaneMode b.gCodes).getD st.planeMode
  let nextComp := (lastCompMode b.gCodes).getD st.compMode
  let nextSmooth := updateSmoothing st.smoothingActive b.gCodes b.gSubCodes b.p b.q b.e b.cycle832On b.cycle832Off
  let nextG93 :=
    if b.hasG 93 then true
    else if b.hasG 94 then false
    else st.g93Active
  let nextWO := updateMill5WorkOffset st.workOffset b
  let nextEnded := st.programEnded || b.isProgramEnd d

  -- Spindle updates (`M06` and Haas `M88`/`M89` stop spindle)
  let haasTscStop := d == .haasNgc && (b.hasM 88 || b.hasM 89)
  let (nextSpindleOn, nextRpm) :=
    if b.hasM 5 || b.hasM 6 || haasTscStop then
      (false, 0)
    else if b.hasM 3 || b.hasM 4 then
      (true, b.s.getD st.spindleRpm)
    else
      (st.spindleOn, b.s.getD st.spindleRpm)

  -- TWP updates (`G68.2`/`G254`/`CYCLE800(...)`/`OO88` on; `G69`/`G255`/`CYCLE800()`/`OO88` off)
  let nextTwp :=
    if b.isTwpOff then false
    else if b.isTwpOn then true
    else st.twpActive

  -- Siemens `TRANS` local datum shift updates
  let nextTrans :=
    if b.transOff then false
    else if b.transOn then true
    else st.transActive

  -- RTCP updates (`G43.4`/`G43.5`/`G234`/`TRAORI`/`G169` on; `G49`/`TRAFOOF`/`G170` off)
  let nextRtcp :=
    if b.isRtcpOff then false
    else if b.isRtcpOn then true
    else st.rtcpActive

  -- Tool-length compensation updates (`G43`/`G234`/`G43.4`/`D>0`/`G56` on; `G49`/`D0`/`M06`/Okuma `G53` off)
  let dActivatesTlc := match b.d with | some k => decide (k > 0) | none => false
  let dCancelsTlc := b.d == some 0
  let okumaTlcCancel := d == .okumaOsp && b.hasG 53
  let okumaTlcOn := d == .okumaOsp && b.hasG 56
  let isoG43On := b.hasG 43 && !b.hasGSub 43 4 && !b.hasGSub 43 5
  let nextTlc :=
    if b.hasM 6 || b.hasG 49 || b.hasG 170 || dCancelsTlc || okumaTlcCancel then false
    else if b.isRtcpOn || isoG43On || dActivatesTlc || okumaTlcOn then true
    else st.tlcActive

  -- Canned cycle & Siemens MCALL updates
  let nextCanned :=
    if b.hasG 80 || b.hasM 6 then false
    else if b.isCannedCycle then true
    else st.cannedActive
  let nextCannedKind :=
    if b.hasG 80 || b.hasM 6 then CannedKind.none
    else if b.isDrillCycle then CannedKind.drill
    else if b.isIsoTapCycle then CannedKind.tap
    else st.cannedKind
  let nextCannedZ :=
    if b.isCannedCycle then b.z.getD st.curZ else st.cannedZ
  let (nextMcallKind, nextMcallZ) :=
    if b.siemensMcallOff || b.hasM 6 || b.isProgramEnd d then
      (CannedKind.none, st.siemensMcallZ)
    else if b.siemensMcallDrill then
      (CannedKind.drill, b.siemensCycleDepth.getD st.curZ)
    else if b.siemensMcallTap then
      (CannedKind.tap, b.siemensCycleDepth.getD st.curZ)
    else
      (st.siemensMcallKind, st.siemensMcallZ)

  -- Motion mode
  let nextMotion :=
    if b.hasM 6 then .none
    else if b.isMachineCoordMove d then st.motion
    else updateMill5Motion st.motion b

  -- Position & Z-home state
  let isHome := b.isMachineCoordMove d
  let isZHome := b.isZHomeRetract d
  let (nextX, nextY, nextZ, nextA, nextB, nextC, nextZAtHome) :=
    if isHome then
      if isZHome then
        (st.curX, st.curY, cfg.retractZ, st.curA, st.curB, st.curC, true)
      else
        (st.curX, st.curY, st.curZ, st.curA, st.curB, st.curC, st.zAtHome)
    else if b.hasM 6 || b.isProgramEnd d || b.transOn || b.transOff ||
            b.siemensMcallDrill || b.siemensMcallTap || b.siemensMcallOff then
      (st.curX, st.curY, st.curZ, st.curA, st.curB, st.curC, st.zAtHome)
    else if b.isTwpOn then
      let na := b.a.getD st.curA
      let nb := b.b.getD st.curB
      let nc := b.c.getD st.curC
      (st.curX, st.curY, cfg.retractZ, na, nb, nc, st.zAtHome)
    else if b.isTwpOff then
      (st.curX, st.curY, st.curZ, st.curA, st.curB, st.curC, st.zAtHome)
    else if b.isCannedCycle || (st.cannedActive && !b.hasG 80 && b.hasLateralAxis) then
      let nx := b.x.getD st.curX
      let ny := b.y.getD st.curY
      let nz := b.r.getD st.curZ
      (nx, ny, nz, st.curA, st.curB, st.curC, false)
    else if b.siemensCycle then
      (st.curX, st.curY, st.curZ, st.curA, st.curB, st.curC, false)
    else if b.hasLinearAxis || b.hasRotaryAxis then
      let nx := b.x.getD st.curX
      let ny := b.y.getD st.curY
      let nz := b.z.getD st.curZ
      let na := b.a.getD st.curA
      let nb := b.b.getD st.curB
      let nc := b.c.getD st.curC
      let zHome' := if b.z.isSome then false else st.zAtHome
      (nx, ny, nz, na, nb, nc, zHome')
    else
      (st.curX, st.curY, st.curZ, st.curA, st.curB, st.curC, st.zAtHome)

  -- Active work-plane orientation key `(planeA, planeB, planeC)` across all 4 5-axis dialects
  let (nextPlaneA, nextPlaneB, nextPlaneC) :=
    if b.isTwpOff then (0, 0, 0)
    else if b.hasGSub 68 2 then (b.i.getD 0, b.j.getD 0, b.k.getD 0)
    else if b.cycle800On || b.oo88On then (b.a.getD st.curA, b.b.getD st.curB, b.c.getD st.curC)
    else if b.hasG 254 then (st.curA, st.curB, st.curC)
    else if !isHome && !b.hasM 6 && !b.isProgramEnd d && b.hasRotaryAxis then
      (b.a.getD st.curA, b.b.getD st.curB, b.c.getD st.curC)
    else (st.planeA, st.planeB, st.planeC)

  -- Record drilled holes keyed by active work plane `(st.planeA, st.planeB, st.planeC)`
  let nextDrilledHoles :=
    if !isHome && !b.isTwpOn && !b.isTwpOff && !b.hasM 6 && !b.isProgramEnd d && b.isDrillCycle then
      let hx := b.x.getD st.curX
      let hy := b.y.getD st.curY
      let hz := b.z.getD st.curZ
      st.drilledHoles ++ [(hx, hy, hz, st.planeA, st.planeB, st.planeC)]
    else if !isHome && !b.isTwpOn && !b.isTwpOff && !b.hasM 6 && !b.isProgramEnd d &&
            !b.isCannedCycle && st.cannedActive && !b.hasG 80 && b.hasLateralAxis &&
            st.cannedKind == .drill then
      let hx := b.x.getD st.curX
      let hy := b.y.getD st.curY
      st.drilledHoles ++ [(hx, hy, st.cannedZ, st.planeA, st.planeB, st.planeC)]
    else if !isHome && !b.isTwpOn && !b.isTwpOff && !b.hasM 6 && !b.isProgramEnd d &&
            b.siemensDrillCycle && !b.siemensMcallDrill then
      st.drilledHoles ++ [(st.curX, st.curY, b.siemensCycleDepth.getD st.curZ, st.planeA, st.planeB, st.planeC)]
    else if st.siemensMcallKind == .drill && b.isSiemensMcallHole d then
      let hx := b.x.getD st.curX
      let hy := b.y.getD st.curY
      st.drilledHoles ++ [(hx, hy, st.siemensMcallZ, st.planeA, st.planeB, st.planeC)]
    else
      st.drilledHoles

  { motion           := nextMotion
    isAbsolute       := nextAbs
    planeMode        := nextPlane
    compMode         := nextComp
    smoothingActive  := nextSmooth
    spindleOn        := nextSpindleOn
    spindleRpm       := nextRpm
    tlcActive        := nextTlc
    twpActive        := nextTwp
    transActive      := nextTrans
    rtcpActive       := nextRtcp
    g93Active        := nextG93
    cannedActive     := nextCanned
    cannedKind       := nextCannedKind
    cannedZ          := nextCannedZ
    siemensMcallKind := nextMcallKind
    siemensMcallZ    := nextMcallZ
    zAtHome          := nextZAtHome
    workOffset       := nextWO
    curX             := nextX
    curY             := nextY
    curZ             := nextZ
    curA             := nextA
    curB             := nextB
    curC             := nextC
    planeA           := nextPlaneA
    planeB           := nextPlaneB
    planeC           := nextPlaneC
    drilledHoles     := nextDrilledHoles
    programEnded     := nextEnded }

/-- Trace record for one executed 5-axis block. -/
structure Mill5StepRecord where
  block : Mill5Block
  pre   : Mill5State
  post  : Mill5State
  deriving Repr, DecidableEq

/-- Execute a 5-axis program from state `st` and collect all step records. -/
def execMill5Trace (cfg : Mill5Config) (st : Mill5State) : List Mill5Block → List Mill5StepRecord
  | [] => []
  | b :: bs =>
    let st' := stepMill5 cfg st b
    { block := b, pre := st, post := st' } :: execMill5Trace cfg st' bs

/-- Final controller state after executing a 5-axis program. -/
def execMill5State (cfg : Mill5Config) (st : Mill5State) : List Mill5Block → Mill5State
  | [] => st
  | b :: bs => execMill5State cfg (stepMill5 cfg st b) bs

/-! ## 5. Independent Mathematical Safety Specifications (`Prop`) -/

/-- Safe Z retract predicate for rotary indexing and TWP activation. -/
def Mill5SafeRetract (cfg : Mill5Config) (st : Mill5State) : Prop :=
  st.zAtHome = true ∨ st.curZ ≥ cfg.safeRotaryZ

/-- Specification 1: Rotary indexing & TWP activation safety. -/
def Mill5RotaryIndexSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  let b := r.block
  let pre := r.pre
  let nextMotion := updateMill5Motion pre.motion b
  let nextZ := b.z.getD pre.curZ
  let nextA := b.a.getD pre.curA
  let nextB := b.b.getD pre.curB
  let nextC := b.c.getD pre.curC
  (b.isTwpOn = true →
    Mill5SafeRetract cfg pre ∧
    pre.rtcpActive = false ∧
    cfg.rotBounds.contains nextA nextB nextC) ∧
  (b.isRtcpOn = true → pre.twpActive = false) ∧
  (b.isMotionBlock cfg.dialect = true → b.hasRotaryAxis = true →
    cfg.rotBounds.contains nextA nextB nextC ∧
    (pre.rtcpActive = false →
      Mill5SafeRetract cfg pre ∧
      (cfg.dialect = .haasNgc → pre.twpActive = false)) ∧
    (pre.rtcpActive = true → nextMotion = .rapid →
      Mill5SafeRetract cfg pre ∧ nextZ ≥ cfg.clearanceZ))

/-- Specification 2: Clean tool change (`M06`) — no leaked TWP, RTCP, G93, or canned cycle. -/
def Mill5ToolChangeClean (r : Mill5StepRecord) : Prop :=
  r.block.hasM 6 = true →
    r.pre.twpActive = false ∧
    r.pre.rtcpActive = false ∧
    r.pre.g93Active = false ∧
    r.pre.cannedActive = false ∧
    r.pre.zAtHome = true

/-- Specification 3: Clean program end (`M30`/`M02`). -/
def Mill5ProgramEndClean (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  r.block.isProgramEnd cfg.dialect = true →
    r.pre.twpActive = false ∧
    r.pre.rtcpActive = false ∧
    r.pre.g93Active = false ∧
    r.pre.cannedActive = false ∧
    r.pre.spindleOn = false

/-- Specification 4: Haas NGC `G254` DWO safety — `G53`, `G28`, `G52`, `G234` forbidden under DWO. -/
def Mill5HaasDwoSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  cfg.dialect = .haasNgc → r.pre.twpActive = true →
    r.block.hasG 53 = false ∧
    r.block.hasG 28 = false ∧
    r.block.hasG 52 = false ∧
    r.block.isRtcpOn = false

/-- Specification 5: Linear & rotary axis travel limits on every motion block. -/
def Mill5TravelBoundsSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  let b := r.block
  let pre := r.pre
  let nextX := b.x.getD pre.curX
  let nextY := b.y.getD pre.curY
  let nextZ := b.z.getD pre.curZ
  let nextA := b.a.getD pre.curA
  let nextB := b.b.getD pre.curB
  let nextC := b.c.getD pre.curC
  b.isMotionBlock cfg.dialect = true →
    cfg.bounds.contains nextX nextY nextZ ∧
    cfg.rotBounds.contains nextA nextB nextC

/-- Specification 6 (Swept-Path 3D Segment Clearance): Rapid (`G00`) 3D straight-line segment
    clears vise floor and every 3D keep-out box mid-flight (`∀ t ∈ [0, 1]`), and obeys lateral clearance. -/
def Mill5RapidSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  let b := r.block
  let pre := r.pre
  let nextMotion := updateMill5Motion pre.motion b
  let nextX := b.x.getD pre.curX
  let nextY := b.y.getD pre.curY
  let nextZ := b.z.getD pre.curZ
  b.isMotionBlock cfg.dialect = true →
  b.hasLinearAxis = true →
  b.isCannedCycle = false →
  b.siemensCycle = false →
  (pre.cannedActive && !b.hasG 80 && b.hasLateralAxis) = false →
  nextMotion = .rapid →
    (pre.twpActive = false →
      nextZ > cfg.viseFloorZ ∧
      (∀ t : Rat, 0 ≤ t → t ≤ 1 → (cfg.viseFloorZ : Rat) < segCoord pre.curZ nextZ t) ∧
      outsideAllKeepOuts cfg.keepOuts nextX nextY nextZ ∧
      segmentClearsAllKeepOuts cfg.keepOuts pre.curX pre.curY pre.curZ nextX nextY nextZ) ∧
    (b.hasLateralAxis = true → pre.zAtHome = false →
      pre.curZ ≥ cfg.clearanceZ - cfg.plungeMarginZ ∨ nextZ ≥ cfg.clearanceZ)

/-- Specification 7: Cutting modal safety (`G90`, active TLO/RTCP, spinning spindle, `G93` F word). -/
def Mill5CuttingModalSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  let b := r.block
  let pre := r.pre
  let nextMotion := updateMill5Motion pre.motion b
  let nextAbs := if b.hasG 90 then true else if b.hasG 91 then false else pre.isAbsolute
  let isContCut :=
    nextMotion = .linear ∨ nextMotion = .arcCW ∨ nextMotion = .arcCCW
  let isCutBlock :=
    b.isMotionBlock cfg.dialect = true ∧
    (b.isCannedCycle = true ∨ b.siemensCycle = true ∨
      (pre.cannedActive = true ∧ b.hasG 80 = false ∧ b.hasLateralAxis = true) ∨
      (isContCut ∧ (b.hasLinearAxis = true ∨ b.hasRotaryAxis = true)))
  isCutBlock →
    nextAbs = true ∧
    r.post.tlcActive = true ∧
    r.post.spindleOn = true ∧
    (pre.g93Active = true → isContCut → b.f.isSome = true)

/-- Specification 8 (Fail-Closed Gatekeeper): Every block contains ONLY explicitly verified
    5-axis G-codes, fractional G-subcodes, M-codes, and approved probe macros. -/
def Mill5FailClosed (r : Mill5StepRecord) : Prop :=
  BlockFailClosed allowedMill5G allowedMill5GSub allowedMill5M
    r.block.unknownCmds r.block.gCodes r.block.gSubCodes r.block.mCodes r.block.p

/-- Clearance-sphere safety predicate for a 5-axis rotary re-orientation state:
    when `clearanceSphereRad > 0`, either the tool is retracted to machine Z-home (`zAtHome = true`)
    OR the tool position `(curX, curY, curZ)` lies on or outside the part/fixture clearance sphere
    (`curX^2 + curY^2 + curZ^2 >= clearanceSphereRad^2`). -/
def Mill5ClearanceSphereClear (cfg : Mill5Config) (st : Mill5State) : Prop :=
  cfg.clearanceSphereRad > 0 →
    st.zAtHome = true ∨
    cfg.clearanceSphereRad * cfg.clearanceSphereRad ≤
      st.curX * st.curX + st.curY * st.curY + st.curZ * st.curZ

/-- Specification 9 (5-Axis Simultaneous Singularity & Clearance-Sphere Safety):
    1. Continuous RTCP cutting moves (`rtcpActive = true ∧ isContCut`) formally bound
       step-to-step rotary jumps `|ΔA|, |ΔB|, |ΔC| <= maxSimulRotaryStepMdeg` AND prevent
       gimbal-lock pole C-axis whip (`|ΔC| <= maxPoleCStepMdeg` inside `singularityPoleBandMdeg`).
    2. Rotary re-orientations (TWP activation, non-RTCP rotary indexing, and RTCP rapid
       re-orientations) stay clear of the configured part/fixture clearance sphere! -/
def Mill5SingularityAndSphereSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  let b := r.block
  let pre := r.pre
  let nextMotion := updateMill5Motion pre.motion b
  let isContCut := nextMotion = .linear ∨ nextMotion = .arcCW ∨ nextMotion = .arcCCW
  let nextA := b.a.getD pre.curA
  let nextB := b.b.getD pre.curB
  let nextC := b.c.getD pre.curC
  (b.isMotionBlock cfg.dialect = true → pre.rtcpActive = true → isContCut →
    RotaryStepSingularitySafe cfg.maxSimulRotaryStepMdeg cfg.singularityPoleBandMdeg cfg.maxPoleCStepMdeg
      ⟨pre.curA, pre.curB, pre.curC⟩ ⟨nextA, nextB, nextC⟩) ∧
  (b.isTwpOn = true → Mill5ClearanceSphereClear cfg pre) ∧
  (b.isMotionBlock cfg.dialect = true → b.hasRotaryAxis = true →
    (pre.rtcpActive = false ∨ nextMotion = .rapid) →
    Mill5ClearanceSphereClear cfg pre)

/-- Whether a 5-axis block is a `G17` XY circular/helical arc (`G02`/`G03`) with `I`/`J` offsets. -/
def isMill5ArcIJ (d : Mill5Dialect) (st : Mill5State) (b : Mill5Block) : Bool :=
  let mot := updateMill5Motion st.motion b
  let plane' := (lastPlaneMode b.gCodes).getD st.planeMode
  !b.isMachineCoordMove d && !b.isTwpOn && !b.isTwpOff &&
  !b.hasM 6 && !b.isProgramEnd d && !b.hasGSub 53 1 &&
  !b.isCannedCycle && !b.siemensCycle &&
  (mot == .arcCW || mot == .arcCCW) && plane' == .g17XY && b.hasIJ

/-- Whether a 5-axis block executes on a circular arc (`G02`/`G03`) where cutter comp activation/cancel is illegal. -/
def isMill5ArcForComp (st : Mill5State) (b : Mill5Block) : Bool :=
  let mot := updateMill5Motion st.motion b
  b.hasG 2 || b.hasG 3 || ((mot == .arcCW || mot == .arcCCW) && (b.hasLinearAxis || b.hasIJ))

/-- Specification 10 (5-Axis Arc Geometric Consistency, Degenerate-Chord Rejection & Swept-Arc Keep-Out):
    Every `G17` XY `I`/`J` arc satisfies exact radial consistency within 50 um, is NOT a degenerate
    non-helical near-zero-chord (`0 < chord <= 20 um`, `R >= 100 um`) sweep, and when `twpActive = false`
    (global WCS), clears every configured keep-out box. -/
def Mill5ArcSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  isMill5ArcIJ cfg.dialect r.pre r.block = true →
    let nextX := r.block.x.getD r.pre.curX
    let nextY := r.block.y.getD r.pre.curY
    let nextZ := r.block.z.getD r.pre.curZ
    let iOff := r.block.i.getD 0
    let jOff := r.block.j.getD 0
    ArcConsistentProp r.pre.curX r.pre.curY nextX nextY iOff jOff arcConsistencyTol ∧
    (nextZ = r.pre.curZ → DegenerateArcSafeProp r.pre.curX r.pre.curY nextX nextY iOff jOff) ∧
    (r.pre.twpActive = false →
      arcClearsAllKeepOuts cfg.keepOuts r.pre.curX r.pre.curY r.pre.curZ nextX nextY nextZ iOff jOff)

/-- Specification 11 (5-Axis Cutter Comp & Rigid Tapping / Smoothing Exclusion):
    1. Cutter comp (`G40`/`G41`/`G42`) never changes on a circular arc (`G02`/`G03`).
    2. Cutter comp is never left active at `M06` tool change or `M30`/`M02` program end.
    3. Rigid tapping (`G84`/`G74`/`G284`/`G274`/`CYCLE84`) never runs while high-speed
       smoothing (`G05`/`G05.1`/`G131`/`G187`/`CYCLE832`) or cutter comp is active. -/
def Mill5CompAndTapSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  (r.block.hasCompG = true → isMill5ArcForComp r.pre r.block = false) ∧
  (r.block.hasM 6 = true → r.pre.compMode = .offG40 ∧ r.post.compMode = .offG40) ∧
  (r.block.isProgramEnd cfg.dialect = true → r.pre.compMode = .offG40 ∧ r.post.compMode = .offG40) ∧
  (r.block.isTapCycle = true →
    r.pre.smoothingActive = false ∧ r.post.smoothingActive = false ∧
    r.pre.compMode = .offG40 ∧ r.post.compMode = .offG40)

/-- Specification 12 (5-Axis Stepped Tool-Assembly Holder Keep-Out Clearance):
    When `holderRad > 0 ∧ fluteLen > 0` and `!twpActive`, every linear/canned motion guarantees
    the cylindrical holder tier `[nextZ + fluteLen, +∞)` of radius `holderRad` clears every keep-out box. -/
def Mill5HolderSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  cfg.holderRad > 0 → cfg.fluteLen > 0 → r.pre.twpActive = false →
  r.block.isMotionBlock cfg.dialect = true →
  (r.block.hasLinearAxis = true ∨ r.block.isCannedCycle = true) →
    holderClearsAllKeepOuts cfg.keepOuts
      (r.block.x.getD r.pre.curX) (r.block.y.getD r.pre.curY) (r.block.z.getD r.pre.curZ)
      cfg.holderRad cfg.fluteLen

/-- Specification 13 (5-Axis PR #26-#31 Live Guards — Dialect Isolation, Active Rotary-Axis Mask,
    Siemens `TRANS` Cancellation & Work-Plane-Keyed Tap-Before-Drill Prerequisite):
    1. Every block contains ZERO foreign-dialect commands for `cfg.dialect`.
    2. Forbidden rotary axes (`!allowA`/`!allowB`/`!allowC`) are never commanded on raw axis words.
    3. Siemens `TRANS` local datum shift is never active at `M06` tool change or `M30`/`M02` program end.
    4. Every rigid tapping hole (`G84`/`G74`/`G284`/`G274`, modal tap continuation, `CYCLE84`, or
       `MCALL CYCLE84`) has a previously drilled matching hole on the SAME active work plane! -/
def Mill5Pr26_31Safe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  let b := r.block
  let pre := r.pre
  let post := r.post
  let tx := b.x.getD pre.curX
  let ty := b.y.getD pre.curY
  let tz := b.z.getD pre.curZ
  DialectClean cfg.dialect.toMill3Dialect b.gCodes b.gSubCodes b.h
    b.cycle800On b.cycle800Off b.traoriOn b.trafoof b.supa b.oo88On b.oo88Off ∧
  ((!b.cycle800On && !b.oo88On) = true →
    (cfg.allowA = false → b.a.isNone = true) ∧
    (cfg.allowB = false → b.b.isNone = true) ∧
    (cfg.allowC = false → b.c.isNone = true)) ∧
  (b.hasM 6 = true → pre.transActive = false ∧ post.transActive = false) ∧
  (b.isProgramEnd cfg.dialect = true → pre.transActive = false ∧ post.transActive = false) ∧
  (b.isMotionBlock cfg.dialect = true → b.isIsoTapCycle = true →
    hasPriorMill5Hole pre.drilledHoles tx ty tz pre.planeA pre.planeB pre.planeC) ∧
  (b.isMotionBlock cfg.dialect = true → b.isCannedCycle = false → pre.cannedActive = true →
    b.hasG 80 = false → b.hasLateralAxis = true → pre.cannedKind = .tap →
    hasPriorMill5Hole pre.drilledHoles tx ty pre.cannedZ pre.planeA pre.planeB pre.planeC) ∧
  (b.isMotionBlock cfg.dialect = true → b.siemensTapCycle = true → b.siemensMcallTap = false →
    hasPriorMill5Hole pre.drilledHoles pre.curX pre.curY (b.siemensCycleDepth.getD pre.curZ)
      pre.planeA pre.planeB pre.planeC) ∧
  (pre.siemensMcallKind = .tap → b.isSiemensMcallHole cfg.dialect = true →
    hasPriorMill5Hole pre.drilledHoles tx ty pre.siemensMcallZ pre.planeA pre.planeB pre.planeC)

/-- Combined per-step 5-axis safety invariant. -/
def Mill5StepSafe (cfg : Mill5Config) (r : Mill5StepRecord) : Prop :=
  Mill5RotaryIndexSafe cfg r ∧
  Mill5ToolChangeClean r ∧
  Mill5ProgramEndClean cfg r ∧
  Mill5HaasDwoSafe cfg r ∧
  Mill5TravelBoundsSafe cfg r ∧
  Mill5RapidSafe cfg r ∧
  Mill5CuttingModalSafe cfg r ∧
  Mill5FailClosed r ∧
  Mill5SingularityAndSphereSafe cfg r ∧
  Mill5ArcSafe cfg r ∧
  Mill5CompAndTapSafe cfg r ∧
  Mill5HolderSafe cfg r ∧
  Mill5Pr26_31Safe cfg r

/-! ## 6. Executable 5-Axis Safety Checker -/

/-- Guard helper for 5-axis safety checks. -/
def require5 (cond : Bool) (v : Mill5Violation) : Except Mill5Violation Unit :=
  if cond then .ok () else .error v

private theorem bind_require5_ok {α : Type} {c : Bool} {v : Mill5Violation}
    {k : Unit → Except Mill5Violation α} {res : α}
    (h : (require5 c v >>= k) = .ok res) :
    c = true ∧ k () = .ok res := by
  cases c with
  | false => simp [require5, Bind.bind, Except.bind] at h
  | true =>
    simp [require5, Bind.bind, Except.bind] at h
    exact ⟨rfl, h⟩

private theorem bind_unit5_ok {α : Type} {m : Except Mill5Violation Unit}
    {k : Unit → Except Mill5Violation α} {res : α}
    (h : (m >>= k) = .ok res) :
    m = .ok () ∧ k () = .ok res := by
  cases m with
  | error e => simp [Bind.bind, Except.bind] at h
  | ok u => cases u; simp [Bind.bind, Except.bind] at h; exact ⟨rfl, h⟩

def guardMill5HaasDwo (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if cfg.dialect == .haasNgc && st.twpActive then
    require5 (!b.hasG 53 && !b.hasG 28 && !b.hasG 52)
      { lineNo := b.lineNo, kind := .haasMachineMoveDuringDwo
        detail := "Haas NGC forbids G53/G28/G52 machine-coordinate moves while G254 DWO is active." }
    require5 (!b.isRtcpOn)
      { lineNo := b.lineNo, kind := .twpRtcpConflict
        detail := "Haas G234 TCPC cannot be activated while G254 DWO is still active (emit G255 first)." }

def guardMill5TwpOn (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let nextA := b.a.getD st.curA
  let nextB := b.b.getD st.curB
  let nextC := b.c.getD st.curC
  let safeRetractB := st.zAtHome || decide (st.curZ ≥ cfg.safeRotaryZ)
  if b.isTwpOn then
    require5 safeRetractB
      { lineNo := b.lineNo, kind := .rotaryIndexWithoutRetract
        detail := "Tilted work plane activated without safe Z retract clearance." }
    require5 (!st.rtcpActive)
      { lineNo := b.lineNo, kind := .twpRtcpConflict
        detail := "Tilted work plane cannot be activated while RTCP/TCPC is still active." }
    require5 (cfg.rotBounds.containsB nextA nextB nextC)
      { lineNo := b.lineNo, kind := .rotaryLimitExceeded
        detail := s!"Tilted work plane rotary angles (A={nextA}mdeg, B={nextB}mdeg, C={nextC}mdeg) exceed machine rotary limits." }

def guardMill5RtcpOn (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if b.isRtcpOn then
    require5 (!st.twpActive)
      { lineNo := b.lineNo, kind := .twpRtcpConflict
        detail := "5-axis RTCP/TCPC cannot be activated while a tilted work plane is still active." }

def guardMill5ToolChange (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if b.hasM 6 then
    require5 (!st.twpActive)
      { lineNo := b.lineNo, kind := .twpActiveAtToolChange
        detail := "Tool change M06 commanded while tilted work plane (G68.2/G254/CYCLE800/OO88) is still active." }
    require5 (!st.rtcpActive)
      { lineNo := b.lineNo, kind := .rtcpActiveAtToolChange
        detail := "Tool change M06 commanded while 5-axis RTCP/TCPC (G43.4/G234/TRAORI/G169) is still active." }
    require5 (!st.g93Active)
      { lineNo := b.lineNo, kind := .g93ActiveAtToolChange
        detail := "Tool change M06 commanded while G93 inverse-time feed is still active." }
    require5 (!st.cannedActive)
      { lineNo := b.lineNo, kind := .cannedCycleActiveAtToolChange
        detail := "Tool change M06 commanded while a canned cycle is still active (missing G80)." }
    require5 st.zAtHome
      { lineNo := b.lineNo, kind := .toolChangeWithoutZHome
        detail := "Tool change M06 commanded without prior machine Z-home retract." }

def guardMill5ProgramEnd (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if b.isProgramEnd cfg.dialect then
    require5 (!st.twpActive)
      { lineNo := b.lineNo, kind := .twpActiveAtProgramEnd
        detail := "Program ended while tilted work plane (G68.2/G254/CYCLE800/OO88) is still active." }
    require5 (!st.rtcpActive)
      { lineNo := b.lineNo, kind := .rtcpActiveAtProgramEnd
        detail := "Program ended while 5-axis RTCP/TCPC (G43.4/G234/TRAORI/G169) is still active." }
    require5 (!st.g93Active)
      { lineNo := b.lineNo, kind := .g93ActiveAtProgramEnd
        detail := "Program ended while G93 inverse-time feed is still active (missing G94)." }
    require5 (!st.cannedActive)
      { lineNo := b.lineNo, kind := .cannedCycleActiveAtEnd
        detail := "Program ended while a canned cycle is still active (missing G80)." }
    require5 (!st.spindleOn)
      { lineNo := b.lineNo, kind := .spindleRunningAtProgramEnd
        detail := "Program ended with spindle still running (missing M05)." }

def guardMill5Travel (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if b.isMotionBlock cfg.dialect then
    let nextX := b.x.getD st.curX
    let nextY := b.y.getD st.curY
    let nextZ := b.z.getD st.curZ
    let nextA := b.a.getD st.curA
    let nextB := b.b.getD st.curB
    let nextC := b.c.getD st.curC
    require5 (cfg.bounds.containsB nextX nextY nextZ)
      { lineNo := b.lineNo, kind := .linearTravelExceeded
        detail := s!"5-axis linear target (X={nextX}um, Y={nextY}um, Z={nextZ}um) exceeds machine travel bounds." }
    require5 (cfg.rotBounds.containsB nextA nextB nextC)
      { lineNo := b.lineNo, kind := .rotaryLimitExceeded
        detail := s!"5-axis rotary target (A={nextA}mdeg, B={nextB}mdeg, C={nextC}mdeg) exceeds machine rotary limits." }

def guardMill5RotaryMotion (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if b.isMotionBlock cfg.dialect && b.hasRotaryAxis then
    let nextMotion := updateMill5Motion st.motion b
    let nextZ := b.z.getD st.curZ
    let nextA := b.a.getD st.curA
    let nextB := b.b.getD st.curB
    let nextC := b.c.getD st.curC
    let safeRetractB := st.zAtHome || decide (st.curZ ≥ cfg.safeRotaryZ)
    if !st.rtcpActive then
      require5 safeRetractB
        { lineNo := b.lineNo, kind := .rotaryIndexWithoutRetract
          detail := s!"Rotary indexing (A={nextA}mdeg, B={nextB}mdeg, C={nextC}mdeg) below safe Z retract (curZ={st.curZ}um < safeRotaryZ={cfg.safeRotaryZ}um)." }
      if cfg.dialect == .haasNgc then
        require5 (!st.twpActive)
          { lineNo := b.lineNo, kind := .haasRotaryDuringDwo
            detail := "Direct rotary axis command forbidden while Haas G254 DWO is active (emit G255 first)." }
    else if nextMotion == .rapid then
      require5 safeRetractB
        { lineNo := b.lineNo, kind := .rotaryIndexWithoutRetract
          detail := "5-axis RTCP rapid rotary re-orientation must start from safe Z retract." }
      require5 (decide (nextZ ≥ cfg.clearanceZ))
        { lineNo := b.lineNo, kind := .rtcpRapidBelowClearance
          detail := s!"5-axis RTCP rapid approach Z={nextZ}um plunges below clearanceZ={cfg.clearanceZ}um." }

def guardMill5FailClosed (b : Mill5Block) : Except Mill5Violation Unit := do
  match findDisallowedCommand allowedMill5G allowedMill5GSub allowedMill5M
          b.unknownCmds b.gCodes b.gSubCodes b.mCodes b.p with
  | some badCmd =>
    throw { lineNo := b.lineNo, kind := .unrecognizedCommand badCmd
            detail := s!"Fail-closed gatekeeper rejected unrecognized/unverified 5-axis command '{badCmd}'." }
  | none => pure ()

def guardMill5Singularity (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let nextMotion := updateMill5Motion st.motion b
  let isContCutB :=
    nextMotion == .linear || nextMotion == .arcCW || nextMotion == .arcCCW
  if b.isMotionBlock cfg.dialect && st.rtcpActive && isContCutB then
    let nextA := b.a.getD st.curA
    let nextB := b.b.getD st.curB
    let nextC := b.c.getD st.curC
    let dA := intAbsDiff nextA st.curA
    let dB := intAbsDiff nextB st.curB
    let dC := intAbsDiff nextC st.curC
    require5
      (decide (dA ≤ cfg.maxSimulRotaryStepMdeg) &&
       decide (dB ≤ cfg.maxSimulRotaryStepMdeg) &&
       decide (dC ≤ cfg.maxSimulRotaryStepMdeg))
      { lineNo := b.lineNo, kind := .rotarySingularityJump
        detail := s!"Simultaneous 5-axis RTCP rotary step (dA={dA}mdeg, dB={dB}mdeg, dC={dC}mdeg) exceeds max step limit ({cfg.maxSimulRotaryStepMdeg}mdeg)." }
    let nearPole1 := decide (intAbsDiff st.curA 0 ≤ cfg.singularityPoleBandMdeg) &&
                     decide (intAbsDiff st.curB 0 ≤ cfg.singularityPoleBandMdeg)
    let nearPole2 := decide (intAbsDiff nextA 0 ≤ cfg.singularityPoleBandMdeg) &&
                     decide (intAbsDiff nextB 0 ≤ cfg.singularityPoleBandMdeg)
    require5 (!(nearPole1 || nearPole2) || decide (dC ≤ cfg.maxPoleCStepMdeg))
      { lineNo := b.lineNo, kind := .gimbalLockPoleWhip
        detail := s!"5-axis gimbal-lock pole whip detected near A/B=0 (dC={dC}mdeg > max pole C-step {cfg.maxPoleCStepMdeg}mdeg)." }

def guardMill5ClearanceSphere (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let nextMotion := updateMill5Motion st.motion b
  let isReorient :=
    b.isTwpOn || (b.isMotionBlock cfg.dialect && b.hasRotaryAxis && (!st.rtcpActive || nextMotion == .rapid))
  if isReorient && decide (cfg.clearanceSphereRad > 0) then
    let clearB := st.zAtHome || ClearanceSphere.isClearIntB 0 0 0 cfg.clearanceSphereRad st.curX st.curY st.curZ
    require5 clearB
      { lineNo := b.lineNo, kind := .rotaryInsideClearanceSphere
        detail := s!"5-axis rotary re-orientation at ({st.curX}um, {st.curY}um, {st.curZ}um) violates part/fixture clearance sphere (R={cfg.clearanceSphereRad}um)." }

def guardMill5RapidGlobal (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let nextMotion := updateMill5Motion st.motion b
  let isModalCannedCont := st.cannedActive && !b.hasG 80 && b.hasLateralAxis
  if b.isMotionBlock cfg.dialect && b.hasLinearAxis && !b.isCannedCycle &&
     !b.siemensCycle && !isModalCannedCont && nextMotion == .rapid && !st.twpActive then
    let nextX := b.x.getD st.curX
    let nextY := b.y.getD st.curY
    let nextZ := b.z.getD st.curZ
    require5 (decide (st.curZ > cfg.viseFloorZ) && decide (nextZ > cfg.viseFloorZ))
      { lineNo := b.lineNo, kind := .rapidIntoViseFloor
        detail := s!"Rapid G00 segment Z={st.curZ}->{nextZ}um enters vise/table floor (Z <= {cfg.viseFloorZ}um)." }
    match findSegmentKeepOutCollision cfg.keepOuts st.curX st.curY st.curZ nextX nextY nextZ with
    | some boxName =>
      throw { lineNo := b.lineNo, kind := .rapidIntoKeepOut boxName
              detail := s!"Rapid G00 3D segment ({st.curX}um, {st.curY}um, {st.curZ}um) -> ({nextX}um, {nextY}um, {nextZ}um) intersects keep-out box '{boxName}'." }
    | none => pure ()

def guardMill5RapidLateral (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let nextMotion := updateMill5Motion st.motion b
  let isModalCannedCont := st.cannedActive && !b.hasG 80 && b.hasLateralAxis
  if b.isMotionBlock cfg.dialect && b.hasLinearAxis && !b.isCannedCycle &&
     !b.siemensCycle && !isModalCannedCont && nextMotion == .rapid &&
     b.hasLateralAxis && !st.zAtHome then
    let nextZ := b.z.getD st.curZ
    require5 (decide (st.curZ ≥ cfg.clearanceZ - cfg.plungeMarginZ) || decide (nextZ ≥ cfg.clearanceZ))
      { lineNo := b.lineNo, kind := .rapidLateralBelowClearance
        detail := s!"Lateral rapid G00 at curZ={st.curZ}um -> nextZ={nextZ}um below clearance ({cfg.clearanceZ}um)." }

def guardMill5Cutting (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let nextMotion := updateMill5Motion st.motion b
  let nextAbs := if b.hasG 90 then true else if b.hasG 91 then false else st.isAbsolute
  let st' := stepMill5 cfg st b
  let isModalCannedCont := st.cannedActive && !b.hasG 80 && b.hasLateralAxis
  let isContCutB :=
    nextMotion == .linear || nextMotion == .arcCW || nextMotion == .arcCCW
  let isCutBlockB :=
    b.isMotionBlock cfg.dialect &&
    (b.isCannedCycle || b.siemensCycle || isModalCannedCont ||
      (isContCutB && (b.hasLinearAxis || b.hasRotaryAxis)))
  if isCutBlockB then
    require5 nextAbs
      { lineNo := b.lineNo, kind := .cuttingInIncrementalG91
        detail := "5-axis cutting move commanded in G91 incremental mode instead of G90 absolute." }
    require5 st'.tlcActive
      { lineNo := b.lineNo, kind := .cuttingWithoutTlc
        detail := "5-axis cutting move commanded without active tool-length compensation (G43/G43.4/G234/D1/G56)." }
    require5 st'.spindleOn
      { lineNo := b.lineNo, kind := .cuttingWithSpindleStopped
        detail := "5-axis cutting move commanded while spindle is stopped." }
    if st.g93Active && isContCutB then
      require5 b.f.isSome
        { lineNo := b.lineNo, kind := .g93MissingFeed
          detail := "G93 inverse-time feed cutting move is missing a required non-modal F word." }

def guardMill5Arc (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if isMill5ArcIJ cfg.dialect st b then
    let nextX := b.x.getD st.curX
    let nextY := b.y.getD st.curY
    let nextZ := b.z.getD st.curZ
    let iOff := b.i.getD 0
    let jOff := b.j.getD 0
    require5 (arcConsistentIntB st.curX st.curY nextX nextY iOff jOff arcConsistencyTol)
      { lineNo := b.lineNo, kind := .arcGeometryInconsistent
        detail := s!"5-axis G02/G03 arc geometry inconsistent: ({st.curX},{st.curY}) -> ({nextX},{nextY}) with I={iOff}, J={jOff} exceeds {arcConsistencyTol}um radial tolerance." }
    require5 (!(nextZ == st.curZ) || !degenerateArcIntB st.curX st.curY nextX nextY iOff jOff)
      { lineNo := b.lineNo, kind := .degenerateFullCircleArc
        detail := s!"5-axis degenerate near-zero-chord non-helical G02/G03 arc ({st.curX},{st.curY}) -> ({nextX},{nextY}) with I={iOff}, J={jOff} risks unintended 360-deg sweep." }
    if !st.twpActive then
      match findArcKeepOutCollision cfg.keepOuts st.curX st.curY st.curZ nextX nextY nextZ iOff jOff with
      | some boxName =>
        throw { lineNo := b.lineNo, kind := .arcIntoKeepOut boxName
                detail := s!"5-axis swept arc G02/G03 ({st.curX}um,{st.curY}um,{st.curZ}um) -> ({nextX}um,{nextY}um,{nextZ}um) intersects keep-out box '{boxName}'." }
      | none => pure ()

def guardMill5CompAndTap (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let st' := stepMill5 cfg st b
  require5 (!b.hasCompG || !isMill5ArcForComp st b)
    { lineNo := b.lineNo, kind := .compOnArc
      detail := "Cutter compensation G40/G41/G42 cannot be activated or cancelled on a circular arc (G02/G03)." }
  require5 (!b.hasM 6 || (st.compMode == .offG40 && st'.compMode == .offG40))
    { lineNo := b.lineNo, kind := .compActiveAtToolChangeOrEnd
      detail := "Cutter compensation G41/G42 still active at 5-axis tool change M06 (cancel with G40 first)." }
  require5 (!b.isProgramEnd cfg.dialect || (st.compMode == .offG40 && st'.compMode == .offG40))
    { lineNo := b.lineNo, kind := .compActiveAtToolChangeOrEnd
      detail := "Cutter compensation G41/G42 still active at 5-axis program end (cancel with G40 first)." }
  require5 (!b.isTapCycle || (!st.smoothingActive && !st'.smoothingActive &&
    st.compMode == .offG40 && st'.compMode == .offG40))
    { lineNo := b.lineNo, kind := .tappingModalConflict
      detail := "5-axis rigid tapping (G84/G74/G284/G274/CYCLE84) commanded while high-speed smoothing or G41/G42 cutter comp is active." }

def guardMill5Holder (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if decide (cfg.holderRad > 0) && decide (cfg.fluteLen > 0) && !st.twpActive &&
     b.isMotionBlock cfg.dialect && (b.hasLinearAxis || b.isCannedCycle) then
    let nextX := b.x.getD st.curX
    let nextY := b.y.getD st.curY
    let nextZ := b.z.getD st.curZ
    match findHolderKeepOutCollision cfg.keepOuts nextX nextY nextZ cfg.holderRad cfg.fluteLen with
    | some boxName =>
      throw { lineNo := b.lineNo, kind := .holderIntoKeepOut boxName
              detail := s!"5-axis tool holder (R={cfg.holderRad}um above flute_len={cfg.fluteLen}um) at ({nextX}um,{nextY}um,{nextZ}um) clips keep-out box '{boxName}'." }
    | none => pure ()

def guardMill5Dialect (cfg : Mill5Config) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  match findForbiddenDialectCmd cfg.dialect.toMill3Dialect b.gCodes b.gSubCodes b.h
          b.cycle800On b.cycle800Off b.traoriOn b.trafoof b.supa b.oo88On b.oo88Off with
  | some badCmd =>
    throw { lineNo := b.lineNo, kind := .dialectCommandForbidden badCmd
            detail := s!"5-axis command '{badCmd}' is forbidden in the configured controller dialect." }
  | none => pure ()

def guardMill5RotaryAxisMask (cfg : Mill5Config) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  if !b.cycle800On && !b.oo88On then
    require5 (cfg.allowA || b.a.isNone)
      { lineNo := b.lineNo, kind := .forbiddenRotaryAxis "A"
        detail := "Rotary axis word 'A' is forbidden by the configured 5-axis machine kinematic mask (--forbid-a)." }
    require5 (cfg.allowB || b.b.isNone)
      { lineNo := b.lineNo, kind := .forbiddenRotaryAxis "B"
        detail := "Rotary axis word 'B' is forbidden by the configured 5-axis machine kinematic mask (--forbid-b)." }
    require5 (cfg.allowC || b.c.isNone)
      { lineNo := b.lineNo, kind := .forbiddenRotaryAxis "C"
        detail := "Rotary axis word 'C' is forbidden by the configured 5-axis machine kinematic mask (--forbid-c)." }

def guardMill5Trans (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let st' := stepMill5 cfg st b
  require5 (!b.hasM 6 || (!st.transActive && !st'.transActive))
    { lineNo := b.lineNo, kind := .transActiveAtToolChangeOrEnd
      detail := "Siemens TRANS local datum shift still active at 5-axis tool change M06 (cancel with bare TRANS first)." }
  require5 (!b.isProgramEnd cfg.dialect || (!st.transActive && !st'.transActive))
    { lineNo := b.lineNo, kind := .transActiveAtToolChangeOrEnd
      detail := "Siemens TRANS local datum shift still active at 5-axis program end M30/M02 (cancel with bare TRANS first)." }

def guardMill5TapBeforeDrill (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Unit := do
  let tx := b.x.getD st.curX
  let ty := b.y.getD st.curY
  let tz := b.z.getD st.curZ
  require5 (!(b.isMotionBlock cfg.dialect && b.isIsoTapCycle) ||
    hasPriorMill5HoleB st.drilledHoles tx ty tz st.planeA st.planeB st.planeC)
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill
      detail := s!"5-axis rigid tapping cycle at ({tx}um,{ty}um,Z={tz}um) on plane ({st.planeA},{st.planeB},{st.planeC}) has no matching prior drilled hole on the same work plane." }
  require5 (!(b.isMotionBlock cfg.dialect && !b.isCannedCycle && st.cannedActive &&
              !b.hasG 80 && b.hasLateralAxis && st.cannedKind == .tap) ||
    hasPriorMill5HoleB st.drilledHoles tx ty st.cannedZ st.planeA st.planeB st.planeC)
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill
      detail := s!"5-axis modal tapping hole at ({tx}um,{ty}um,Z={st.cannedZ}um) on plane ({st.planeA},{st.planeB},{st.planeC}) has no matching prior drilled hole on the same work plane." }
  require5 (!(b.isMotionBlock cfg.dialect && b.siemensTapCycle && !b.siemensMcallTap) ||
    hasPriorMill5HoleB st.drilledHoles st.curX st.curY (b.siemensCycleDepth.getD st.curZ)
      st.planeA st.planeB st.planeC)
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill
      detail := s!"5-axis Siemens CYCLE84 tapping at ({st.curX}um,{st.curY}um) on plane ({st.planeA},{st.planeB},{st.planeC}) has no matching prior drilled hole on the same work plane." }
  require5 (!(st.siemensMcallKind == .tap && b.isSiemensMcallHole cfg.dialect) ||
    hasPriorMill5HoleB st.drilledHoles tx ty st.siemensMcallZ st.planeA st.planeB st.planeC)
    { lineNo := b.lineNo, kind := .tapWithoutPriorDrill
      detail := s!"5-axis Siemens MCALL CYCLE84 tapping at ({tx}um,{ty}um) on plane ({st.planeA},{st.planeB},{st.planeC}) has no matching prior drilled hole on the same work plane." }

/-- Check one 5-axis block against all safety invariants using sequential non-shadowed guards. -/
def checkMill5Block (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block) :
    Except Mill5Violation Mill5State := do
  guardMill5FailClosed b
  guardMill5Dialect cfg b
  guardMill5RotaryAxisMask cfg b
  guardMill5HaasDwo cfg st b
  guardMill5TwpOn cfg st b
  guardMill5RtcpOn st b
  guardMill5ToolChange st b
  guardMill5ProgramEnd cfg st b
  guardMill5Trans cfg st b
  guardMill5Travel cfg st b
  guardMill5RotaryMotion cfg st b
  guardMill5Singularity cfg st b
  guardMill5ClearanceSphere cfg st b
  guardMill5RapidGlobal cfg st b
  guardMill5RapidLateral cfg st b
  guardMill5Cutting cfg st b
  guardMill5Arc cfg st b
  guardMill5CompAndTap cfg st b
  guardMill5TapBeforeDrill cfg st b
  guardMill5Holder cfg st b
  pure (stepMill5 cfg st b)

def checkMill5Blocks (cfg : Mill5Config) (st : Mill5State) :
    List Mill5Block → Except Mill5Violation Mill5State
  | [] => .ok st
  | b :: bs => do
    let st' ← checkMill5Block cfg st b
    checkMill5Blocks cfg st' bs

def checkMill5Program (cfg : Mill5Config) (prog : List Mill5Block) : Mill5CheckResult :=
  match checkMill5Blocks cfg initMill5State prog with
  | .error v => .reject v
  | .ok finalSt =>
    if !finalSt.programEnded then
      .reject { lineNo := match prog.getLast? with | some b => b.lineNo | none => 1
                kind := .missingProgramEnd
                detail := "5-axis program does not contain a terminating M30 (or Okuma M02) block." }
    else
      .accept prog.length

/-! ## 7. Machine-Checked Soundness Proofs -/

private theorem require5_eq_ok {c : Bool} {v : Mill5Violation}
    (h : require5 c v = .ok ()) : c = true := by
  cases c with
  | false => simp [require5] at h
  | true => rfl

private theorem guardMill5HaasDwo_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5HaasDwo cfg st b = .ok ()) :
    Mill5HaasDwoSafe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  dsimp only [Mill5HaasDwoSafe]
  intro hd htwp
  unfold guardMill5HaasDwo at hok
  have hc : (cfg.dialect == .haasNgc && st.twpActive) = true := by simp [hd, htwp]
  simp only [hc, ↓reduceIte] at hok
  have ⟨hg1, hok1⟩ := bind_require5_ok hok
  have hg2 := require5_eq_ok hok1
  simp only [Bool.and_eq_true, Bool.not_eq_true'] at hg1 hg2
  exact ⟨hg1.1.1, hg1.1.2, hg1.2, hg2⟩

private theorem guardMill5TwpOn_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5TwpOn cfg st b = .ok ()) :
    b.isTwpOn = true →
      Mill5SafeRetract cfg st ∧ st.rtcpActive = false ∧
      cfg.rotBounds.contains (b.a.getD st.curA) (b.b.getD st.curB) (b.c.getD st.curC) := by
  intro htw
  unfold guardMill5TwpOn at hok
  simp only [htw, ↓reduceIte] at hok
  have ⟨hg1, h1⟩ := bind_require5_ok hok
  have ⟨hg2, h2⟩ := bind_require5_ok h1
  have hg3 := require5_eq_ok h2
  simp only [Bool.or_eq_true, decide_eq_true_eq, Bool.not_eq_true'] at hg1 hg2
  exact ⟨hg1, hg2, (RotaryBounds.containsB_eq_true_iff _ _ _ _).mp hg3⟩

private theorem guardMill5RtcpOn_sound (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5RtcpOn st b = .ok ()) :
    b.isRtcpOn = true → st.twpActive = false := by
  intro hrt
  unfold guardMill5RtcpOn at hok
  simp only [hrt, ↓reduceIte] at hok
  have hg1 := require5_eq_ok hok
  simp only [Bool.not_eq_true'] at hg1
  exact hg1

private theorem guardMill5ToolChange_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5ToolChange st b = .ok ()) :
    Mill5ToolChangeClean { block := b, pre := st, post := stepMill5 cfg st b } := by
  intro hm6
  unfold guardMill5ToolChange at hok
  simp only [hm6, ↓reduceIte] at hok
  have ⟨hg1, h1⟩ := bind_require5_ok hok
  have ⟨hg2, h2⟩ := bind_require5_ok h1
  have ⟨hg3, h3⟩ := bind_require5_ok h2
  have ⟨hg4, h4⟩ := bind_require5_ok h3
  have hg5 := require5_eq_ok h4
  simp only [Bool.not_eq_true'] at hg1 hg2 hg3 hg4
  exact ⟨hg1, hg2, hg3, hg4, hg5⟩

private theorem guardMill5ProgramEnd_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5ProgramEnd cfg st b = .ok ()) :
    Mill5ProgramEndClean cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  intro hend
  unfold guardMill5ProgramEnd at hok
  simp only [hend, ↓reduceIte] at hok
  have ⟨hg1, h1⟩ := bind_require5_ok hok
  have ⟨hg2, h2⟩ := bind_require5_ok h1
  have ⟨hg3, h3⟩ := bind_require5_ok h2
  have ⟨hg4, h4⟩ := bind_require5_ok h3
  have hg5 := require5_eq_ok h4
  simp only [Bool.not_eq_true'] at hg1 hg2 hg3 hg4 hg5
  exact ⟨hg1, hg2, hg3, hg4, hg5⟩

private theorem guardMill5Travel_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5Travel cfg st b = .ok ()) :
    Mill5TravelBoundsSafe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  intro hmot
  unfold guardMill5Travel at hok
  simp only [hmot, ↓reduceIte] at hok
  have ⟨hg1, h1⟩ := bind_require5_ok hok
  have hg2 := require5_eq_ok h1
  exact ⟨(AxisBounds.containsB_eq_true_iff _ _ _ _).mp hg1,
         (RotaryBounds.containsB_eq_true_iff _ _ _ _).mp hg2⟩

private theorem guardMill5RotaryMotion_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5RotaryMotion cfg st b = .ok ()) :
    b.isMotionBlock cfg.dialect = true → b.hasRotaryAxis = true →
      (st.rtcpActive = false →
        Mill5SafeRetract cfg st ∧ (cfg.dialect = .haasNgc → st.twpActive = false)) ∧
      (st.rtcpActive = true → updateMill5Motion st.motion b = .rapid →
        Mill5SafeRetract cfg st ∧ b.z.getD st.curZ ≥ cfg.clearanceZ) := by
  intro hmot hrot
  unfold guardMill5RotaryMotion at hok
  have hc : (b.isMotionBlock cfg.dialect && b.hasRotaryAxis) = true := by simp [hmot, hrot]
  simp only [hc, ↓reduceIte] at hok
  constructor
  · intro hrtF
    have hnt : (!st.rtcpActive) = true := by simp [hrtF]
    simp only [hnt, ↓reduceIte] at hok
    have ⟨hg1, h1⟩ := bind_require5_ok hok
    simp only [Bool.or_eq_true, decide_eq_true_eq] at hg1
    refine ⟨hg1, fun hd => ?_⟩
    have hdB : (cfg.dialect == .haasNgc) = true := by simp [hd]
    simp only [hdB, ↓reduceIte] at h1
    have hg2 := require5_eq_ok h1
    simp only [Bool.not_eq_true'] at hg2
    exact hg2
  · intro hrtT hrap
    have hnt : (!st.rtcpActive) = false := by simp [hrtT]
    have hrapB : (updateMill5Motion st.motion b == .rapid) = true := by simp [hrap]
    simp only [hnt, Bool.false_eq_true, ↓reduceIte, hrapB] at hok
    have ⟨hg1, h1⟩ := bind_require5_ok hok
    have hg2 := require5_eq_ok h1
    simp only [Bool.or_eq_true, decide_eq_true_eq] at hg1 hg2
    exact ⟨hg1, hg2⟩

private theorem guardMill5FailClosed_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5FailClosed b = .ok ()) :
    Mill5FailClosed { block := b, pre := st, post := stepMill5 cfg st b } := by
  unfold guardMill5FailClosed at hok
  cases hfc : findDisallowedCommand allowedMill5G allowedMill5GSub allowedMill5M
      b.unknownCmds b.gCodes b.gSubCodes b.mCodes b.p with
  | some _ => rw [hfc] at hok; simp [throw] at hok
  | none => exact (findDisallowedCommand_eq_none_iff _ _ _ _ _ _ _ _).mp hfc

private theorem guardMill5SingularityAndSphere_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hSing : guardMill5Singularity cfg st b = .ok ())
    (hSph : guardMill5ClearanceSphere cfg st b = .ok ()) :
    Mill5SingularityAndSphereSafe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  dsimp only [Mill5SingularityAndSphereSafe]
  refine ⟨?_, ?_, ?_⟩
  · intro hmot hrt hcont
    unfold guardMill5Singularity at hSing
    dsimp only at hSing
    have hc : (b.isMotionBlock cfg.dialect && st.rtcpActive &&
               ((updateMill5Motion st.motion b == .linear) ||
                (updateMill5Motion st.motion b == .arcCW) ||
                (updateMill5Motion st.motion b == .arcCCW))) = true := by
      rcases hcont with hm | hm | hm <;> simp [hmot, hrt, hm]
    simp only [hc, ↓reduceIte] at hSing
    have ⟨h1, r1⟩ := bind_require5_ok hSing
    have h2 := require5_eq_ok r1
    have hcomb : checkRotaryStepSingularityB cfg.maxSimulRotaryStepMdeg cfg.singularityPoleBandMdeg
        cfg.maxPoleCStepMdeg ⟨st.curA, st.curB, st.curC⟩
        ⟨b.a.getD st.curA, b.b.getD st.curB, b.c.getD st.curC⟩ = true := by
      unfold checkRotaryStepSingularityB
      dsimp only
      simp only [Bool.and_eq_true] at h1
      simp only [Bool.and_eq_true]
      exact ⟨⟨⟨h1.1.1, h1.1.2⟩, h1.2⟩, h2⟩
    exact (checkRotaryStepSingularityB_iff _ _ _ _ _).mp hcomb
  · intro htwp hrad
    unfold guardMill5ClearanceSphere at hSph
    dsimp only at hSph
    have hc : ((b.isTwpOn || (b.isMotionBlock cfg.dialect && b.hasRotaryAxis &&
                (!st.rtcpActive || (updateMill5Motion st.motion b == .rapid)))) &&
               decide (cfg.clearanceSphereRad > 0)) = true := by
      simp [htwp, hrad]
    simp only [hc, ↓reduceIte] at hSph
    have hclr := require5_eq_ok hSph
    simp only [Bool.or_eq_true, ClearanceSphere.isClearIntB, decide_eq_true_eq] at hclr
    rcases hclr with hz | hsq
    · exact Or.inl hz
    · right
      simp only [Int.sub_zero] at hsq
      exact hsq
  · intro hmot hrot hmode hrad
    unfold guardMill5ClearanceSphere at hSph
    dsimp only at hSph
    have hmodeB : (!st.rtcpActive || (updateMill5Motion st.motion b == .rapid)) = true := by
      rcases hmode with hrF | hrap
      · simp [hrF]
      · simp [hrap]
    have hc : ((b.isTwpOn || (b.isMotionBlock cfg.dialect && b.hasRotaryAxis &&
                (!st.rtcpActive || (updateMill5Motion st.motion b == .rapid)))) &&
               decide (cfg.clearanceSphereRad > 0)) = true := by
      simp [hmot, hrot, hmodeB, hrad]
    simp only [hc, ↓reduceIte] at hSph
    have hclr := require5_eq_ok hSph
    simp only [Bool.or_eq_true, ClearanceSphere.isClearIntB, decide_eq_true_eq] at hclr
    rcases hclr with hz | hsq
    · exact Or.inl hz
    · right
      simp only [Int.sub_zero] at hsq
      exact hsq

private theorem guardMill5Rapid_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hG : guardMill5RapidGlobal cfg st b = .ok ())
    (hL : guardMill5RapidLateral cfg st b = .ok ()) :
    Mill5RapidSafe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  dsimp only [Mill5RapidSafe]
  intro hmot hlin hnc hns hmcc hrap
  constructor
  · intro htwpF
    unfold guardMill5RapidGlobal at hG
    dsimp only at hG
    have hc :
        (b.isMotionBlock cfg.dialect && b.hasLinearAxis && !b.isCannedCycle &&
         !b.siemensCycle && !(st.cannedActive && !b.hasG 80 && b.hasLateralAxis) &&
         (updateMill5Motion st.motion b == .rapid) && !st.twpActive) = true := by
      simp [hmot, hlin, hnc, hns, hmcc, hrap, htwpF]
    simp only [hc, ↓reduceIte] at hG
    have ⟨hFloor, hGa⟩ := bind_require5_ok hG
    simp only [Bool.and_eq_true, decide_eq_true_eq] at hFloor
    cases hko : findSegmentKeepOutCollision cfg.keepOuts st.curX st.curY st.curZ
                  (b.x.getD st.curX) (b.y.getD st.curY) (b.z.getD st.curZ) with
    | some nm =>
      rw [hko] at hGa
      simp [throw] at hGa
    | none =>
      have hseg := findSegmentKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ _ hko
      have hend : outsideAllKeepOuts cfg.keepOuts (b.x.getD st.curX) (b.y.getD st.curY) (b.z.getD st.curZ) :=
        fun box hb => (box.segmentClears_implies_endpoints_outside _ _ _ _ _ _ (hseg box hb)).2
      exact ⟨hFloor.2, segment_clears_z_gt_of_endpoints st.curZ (b.z.getD st.curZ) cfg.viseFloorZ hFloor.1 hFloor.2,
             hend, hseg⟩
  · intro hlat hzF
    unfold guardMill5RapidLateral at hL
    dsimp only at hL
    have hc :
        (b.isMotionBlock cfg.dialect && b.hasLinearAxis && !b.isCannedCycle &&
         !b.siemensCycle && !(st.cannedActive && !b.hasG 80 && b.hasLateralAxis) &&
         (updateMill5Motion st.motion b == .rapid) && b.hasLateralAxis && !st.zAtHome) = true := by
      rw [hmcc]; simp [hmot, hlin, hnc, hns, hrap, hlat, hzF]
    simp only [hc, ↓reduceIte] at hL
    have hClr := require5_eq_ok hL
    simp only [Bool.or_eq_true, decide_eq_true_eq] at hClr
    exact hClr

private theorem guardMill5Cutting_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5Cutting cfg st b = .ok ()) :
    Mill5CuttingModalSafe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  dsimp only [Mill5CuttingModalSafe]
  intro hcut
  unfold guardMill5Cutting at hok
  dsimp only at hok
  have hcb :
      (b.isMotionBlock cfg.dialect &&
       (b.isCannedCycle || b.siemensCycle || (st.cannedActive && !b.hasG 80 && b.hasLateralAxis) ||
        (((updateMill5Motion st.motion b == .linear) ||
          (updateMill5Motion st.motion b == .arcCW) ||
          (updateMill5Motion st.motion b == .arcCCW)) &&
         (b.hasLinearAxis || b.hasRotaryAxis)))) = true := by
    rcases hcut with ⟨hmot, h1 | h2 | ⟨h3a, h3b, h3c⟩ | ⟨h4a, h4b⟩⟩
    · simp [hmot, h1]
    · simp [hmot, h2]
    · simp [hmot, h3a, h3b, h3c]
    · rcases h4a with hm | hm | hm <;> rcases h4b with ha | ha <;> simp [hmot, hm, ha]
  simp only [hcb, ↓reduceIte] at hok
  have ⟨hAbs, h1⟩ := bind_require5_ok hok
  have ⟨hTlc, h2⟩ := bind_require5_ok h1
  have ⟨hSp, h3⟩ := bind_require5_ok h2
  refine ⟨hAbs, hTlc, hSp, fun hg93 hcont => ?_⟩
  have h93c :
      (st.g93Active &&
       ((updateMill5Motion st.motion b == .linear) ||
        (updateMill5Motion st.motion b == .arcCW) ||
        (updateMill5Motion st.motion b == .arcCCW))) = true := by
    rcases hcont with hm | hm | hm <;> simp [hg93, hm]
  simp only [h93c, ↓reduceIte] at h3
  exact require5_eq_ok h3

private theorem guardMill5Arc_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5Arc cfg st b = .ok ()) :
    Mill5ArcSafe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  dsimp only [Mill5ArcSafe]
  intro harc
  unfold guardMill5Arc at hok
  simp only [harc, ↓reduceIte] at hok
  have ⟨hcons, hrest0⟩ := bind_require5_ok hok
  have ⟨hdeg, hrest⟩ := bind_require5_ok hrest0
  refine ⟨arcConsistentIntB_eq_true_implies_consistent _ _ _ _ _ _ _ (by unfold arcConsistencyTol; omega) hcons, ?_, ?_⟩
  · intro hzeq
    have hzb : (b.z.getD st.curZ == st.curZ) = true := beq_iff_eq.mpr hzeq
    simp only [hzb, Bool.not_true, Bool.false_or, Bool.not_eq_true'] at hdeg
    exact degenerateArcIntB_eq_false_implies_safe _ _ _ _ _ _ hdeg
  · intro htwpF
    have hnt : (!st.twpActive) = true := by simp [htwpF]
    simp only [hnt, ↓reduceIte] at hrest
    cases hko : findArcKeepOutCollision cfg.keepOuts st.curX st.curY st.curZ
                  (b.x.getD st.curX) (b.y.getD st.curY) (b.z.getD st.curZ) (b.i.getD 0) (b.j.getD 0) with
    | some _ => rw [hko] at hrest; simp [throw] at hrest
    | none => exact findArcKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ _ _ _ hko

private theorem guardMill5CompAndTap_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5CompAndTap cfg st b = .ok ()) :
    Mill5CompAndTapSafe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  unfold guardMill5CompAndTap at hok
  dsimp only at hok
  have ⟨h1, r1⟩ := bind_require5_ok hok
  have ⟨h2, r2⟩ := bind_require5_ok r1
  have ⟨h3, r3⟩ := bind_require5_ok r2
  have h4 := require5_eq_ok r3
  dsimp only [Mill5CompAndTapSafe]
  refine ⟨?_, ?_, ?_, ?_⟩
  · intro hc
    simp only [hc, Bool.not_true, Bool.false_or, Bool.not_eq_true'] at h1
    exact h1
  · intro hm6
    simp only [hm6, Bool.not_true, Bool.false_or, Bool.and_eq_true, beq_iff_eq] at h2
    exact h2
  · intro hend
    simp only [hend, Bool.not_true, Bool.false_or, Bool.and_eq_true, beq_iff_eq] at h3
    exact h3
  · intro htap
    simp only [htap, Bool.not_true, Bool.false_or, Bool.and_eq_true, Bool.not_eq_true', beq_iff_eq] at h4
    exact ⟨h4.1.1.1, h4.1.1.2, h4.1.2, h4.2⟩

private theorem guardMill5Holder_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hok : guardMill5Holder cfg st b = .ok ()) :
    Mill5HolderSafe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  dsimp only [Mill5HolderSafe]
  intro hrad hflute htwpF hmot hlinOrCan
  unfold guardMill5Holder at hok
  have hlc : (b.hasLinearAxis || b.isCannedCycle) = true := by
    rcases hlinOrCan with h | h <;> simp [h]
  have hc : (decide (cfg.holderRad > 0) && decide (cfg.fluteLen > 0) && !st.twpActive &&
             b.isMotionBlock cfg.dialect && (b.hasLinearAxis || b.isCannedCycle)) = true := by
    simp [hrad, hflute, htwpF, hmot, hlc]
  simp only [hc, ↓reduceIte] at hok
  cases hko : findHolderKeepOutCollision cfg.keepOuts
                (b.x.getD st.curX) (b.y.getD st.curY) (b.z.getD st.curZ) cfg.holderRad cfg.fluteLen with
  | some _ => rw [hko] at hok; simp [throw] at hok
  | none => exact findHolderKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ hko

private theorem guardMill5Pr26_31_sound (cfg : Mill5Config) (st : Mill5State) (b : Mill5Block)
    (hdial : guardMill5Dialect cfg b = .ok ())
    (hmask : guardMill5RotaryAxisMask cfg b = .ok ())
    (htrans : guardMill5Trans cfg st b = .ok ())
    (htap : guardMill5TapBeforeDrill cfg st b = .ok ()) :
    Mill5Pr26_31Safe cfg { block := b, pre := st, post := stepMill5 cfg st b } := by
  dsimp only [Mill5Pr26_31Safe]
  have hd : DialectClean cfg.dialect.toMill3Dialect b.gCodes b.gSubCodes b.h
      b.cycle800On b.cycle800Off b.traoriOn b.trafoof b.supa b.oo88On b.oo88Off := by
    unfold guardMill5Dialect at hdial
    cases hfc : findForbiddenDialectCmd cfg.dialect.toMill3Dialect b.gCodes b.gSubCodes b.h
        b.cycle800On b.cycle800Off b.traoriOn b.trafoof b.supa b.oo88On b.oo88Off with
    | some _ => rw [hfc] at hdial; simp [throw] at hdial
    | none => exact hfc
  unfold guardMill5Trans at htrans
  dsimp only at htrans
  have ⟨htr1, htr2⟩ := bind_require5_ok htrans
  have htr2' := require5_eq_ok htr2
  unfold guardMill5TapBeforeDrill at htap
  dsimp only at htap
  have ⟨ht1, r1⟩ := bind_require5_ok htap
  have ⟨ht2, r2⟩ := bind_require5_ok r1
  have ⟨ht3, r3⟩ := bind_require5_ok r2
  have ht4 := require5_eq_ok r3
  refine ⟨hd, ?_, ?_, ?_, ?_, ?_, ?_, ?_⟩
  · intro hraw
    unfold guardMill5RotaryAxisMask at hmask
    simp only [hraw, ↓reduceIte] at hmask
    have ⟨ha, m1⟩ := bind_require5_ok hmask
    have ⟨hb, m2⟩ := bind_require5_ok m1
    have hc := require5_eq_ok m2
    refine ⟨?_, ?_, ?_⟩
    · intro hfa; simp [hfa] at ha; simp [ha]
    · intro hfb; simp [hfb] at hb; simp [hb]
    · intro hfc; simp [hfc] at hc; simp [hc]
  · intro hm6
    simp only [hm6, Bool.not_true, Bool.false_or, Bool.and_eq_true, Bool.not_eq_true'] at htr1
    exact htr1
  · intro hend
    simp only [hend, Bool.not_true, Bool.false_or, Bool.and_eq_true, Bool.not_eq_true'] at htr2'
    exact htr2'
  · intro hmot hiso
    have hc : (b.isMotionBlock cfg.dialect && b.isIsoTapCycle) = true := by simp [hmot, hiso]
    simp only [hc, Bool.not_true, Bool.false_or] at ht1
    exact (hasPriorMill5HoleB_eq_true_iff _ _ _ _ _ _ _).mp ht1
  · intro hmot hnc hca hng80 hlat hkind
    have hc : (b.isMotionBlock cfg.dialect && !b.isCannedCycle && st.cannedActive &&
               !b.hasG 80 && b.hasLateralAxis && (st.cannedKind == .tap)) = true := by
      simp [hmot, hnc, hca, hng80, hlat, hkind]
    simp only [hc, Bool.not_true, Bool.false_or] at ht2
    exact (hasPriorMill5HoleB_eq_true_iff _ _ _ _ _ _ _).mp ht2
  · intro hmot hst hnm
    have hc : (b.isMotionBlock cfg.dialect && b.siemensTapCycle && !b.siemensMcallTap) = true := by
      simp [hmot, hst, hnm]
    simp only [hc, Bool.not_true, Bool.false_or] at ht3
    exact (hasPriorMill5HoleB_eq_true_iff _ _ _ _ _ _ _).mp ht3
  · intro hkind hhole
    have hc : ((st.siemensMcallKind == .tap) && b.isSiemensMcallHole cfg.dialect) = true := by
      simp [hkind, hhole]
    simp only [hc, Bool.not_true, Bool.false_or] at ht4
    exact (hasPriorMill5HoleB_eq_true_iff _ _ _ _ _ _ _).mp ht4

private theorem checkMill5Block_sound (cfg : Mill5Config) (st st' : Mill5State) (b : Mill5Block)
    (hok : checkMill5Block cfg st b = .ok st') :
    st' = stepMill5 cfg st b ∧ Mill5StepSafe cfg { block := b, pre := st, post := st' } := by
  unfold checkMill5Block at hok
  have ⟨h0, r0⟩ := bind_unit5_ok hok
  have ⟨h0d, r0d⟩ := bind_unit5_ok r0
  have ⟨h0m, r0m⟩ := bind_unit5_ok r0d
  have ⟨h1, r1⟩ := bind_unit5_ok r0m
  have ⟨h2, r2⟩ := bind_unit5_ok r1
  have ⟨h3, r3⟩ := bind_unit5_ok r2
  have ⟨h4, r4⟩ := bind_unit5_ok r3
  have ⟨h5, r5⟩ := bind_unit5_ok r4
  have ⟨h5t, r5t⟩ := bind_unit5_ok r5
  have ⟨h6, r6⟩ := bind_unit5_ok r5t
  have ⟨h7, r7⟩ := bind_unit5_ok r6
  have ⟨h7a, r7a⟩ := bind_unit5_ok r7
  have ⟨h7b, r7b⟩ := bind_unit5_ok r7a
  have ⟨h8, r8⟩ := bind_unit5_ok r7b
  have ⟨h9, r9⟩ := bind_unit5_ok r8
  have ⟨h10, r10⟩ := bind_unit5_ok r9
  have ⟨h11, r11⟩ := bind_unit5_ok r10
  have ⟨h12, r12⟩ := bind_unit5_ok r11
  have ⟨h12t, r12t⟩ := bind_unit5_ok r12
  have ⟨h13, r13⟩ := bind_unit5_ok r12t
  simp only [Pure.pure, Except.pure, Except.ok.injEq] at r13
  subst r13
  have hTrav := guardMill5Travel_sound cfg st b h6
  have hRotM := guardMill5RotaryMotion_sound cfg st b h7
  refine ⟨rfl, ?_,
    guardMill5ToolChange_sound cfg st b h4,
    guardMill5ProgramEnd_sound cfg st b h5,
    guardMill5HaasDwo_sound cfg st b h1,
    hTrav,
    guardMill5Rapid_sound cfg st b h8 h9,
    guardMill5Cutting_sound cfg st b h10,
    guardMill5FailClosed_sound cfg st b h0,
    guardMill5SingularityAndSphere_sound cfg st b h7a h7b,
    guardMill5Arc_sound cfg st b h11,
    guardMill5CompAndTap_sound cfg st b h12,
    guardMill5Holder_sound cfg st b h13,
    guardMill5Pr26_31_sound cfg st b h0d h0m h5t h12t⟩
  exact ⟨guardMill5TwpOn_sound cfg st b h2,
         guardMill5RtcpOn_sound st b h3,
         fun hmot hrot => ⟨(hTrav hmot).2, (hRotM hmot hrot).1, (hRotM hmot hrot).2⟩⟩

/-- Inductive trace soundness: every block accepted by `checkMill5Blocks` satisfies `Mill5StepSafe`. -/
theorem checkMill5Blocks_sound (cfg : Mill5Config) (st finalSt : Mill5State) (prog : List Mill5Block)
    (hok : checkMill5Blocks cfg st prog = .ok finalSt) :
    finalSt = execMill5State cfg st prog ∧
    ∀ r ∈ execMill5Trace cfg st prog, Mill5StepSafe cfg r := by
  induction prog generalizing st with
  | nil =>
    simp only [checkMill5Blocks, Except.ok.injEq] at hok
    subst hok
    exact ⟨rfl, fun _ h => nomatch h⟩
  | cons b bs ih =>
    simp only [checkMill5Blocks, Bind.bind, Except.bind] at hok
    cases hstep : checkMill5Block cfg st b with
    | error v => rw [hstep] at hok; cases hok
    | ok st1 =>
      rw [hstep] at hok
      have ⟨hst1, hsafe⟩ := checkMill5Block_sound cfg st st1 b hstep
      have ⟨hfin, hrest⟩ := ih st1 hok
      subst hst1
      refine ⟨hfin, ?_⟩
      intro r hr
      simp only [execMill5Trace, List.mem_cons] at hr
      rcases hr with rfl | hmem
      · exact hsafe
      · exact hrest r hmem

/-- Master Soundness Theorem for 5-Axis Milling:
    If `checkMill5Program cfg prog = .accept n`, then EVERY step in the full execution trace
    satisfies all 7 formal 5-axis safety invariants AND the program terminates cleanly. -/
theorem mill5_soundness_master (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    (∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5StepSafe cfg r) ∧
    (execMill5State cfg initMill5State prog).programEnded = true := by
  unfold checkMill5Program at hacc
  cases hchk : checkMill5Blocks cfg initMill5State prog with
  | error v => rw [hchk] at hacc; cases hacc
  | ok finalSt =>
    rw [hchk] at hacc
    dsimp only at hacc
    by_cases hend : finalSt.programEnded = true
    · have ⟨hfin, hall⟩ := checkMill5Blocks_sound cfg initMill5State finalSt prog hchk
      rw [← hfin]
      exact ⟨hall, hend⟩
    · have hnot : (!finalSt.programEnded) = true := by
        cases h : finalSt.programEnded <;> simp_all
      simp only [hnot, ↓reduceIte] at hacc
      cases hacc

/-- Corollary 1: Rotary indexing & TWP activation safety across all steps. -/
theorem mill5_soundness_rotary_index_safety (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5RotaryIndexSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).1

/-- Corollary 2: Tool change (`M06`) never occurs under active TWP, RTCP, `G93`, or canned cycle. -/
theorem mill5_soundness_clean_tool_change (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5ToolChangeClean r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.1

/-- Corollary 3: Program end (`M30`/`M02`) never leaves TWP, RTCP, `G93`, canned cycle, or spindle active. -/
theorem mill5_soundness_clean_program_end (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5ProgramEndClean cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.1

/-- Corollary 4: Haas NGC `G254` DWO never allows `G53`, `G28`, `G52`, or `G234`. -/
theorem mill5_soundness_haas_dwo_safety (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5HaasDwoSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.1

/-- Corollary 5: Every linear & rotary move stays within configured machine travel limits. -/
theorem mill5_soundness_travel_bounds (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5TravelBoundsSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.1

/-- Corollary 6: Every rapid (`G00`) avoids vise floor, keep-out boxes, and low lateral clearance. -/
theorem mill5_soundness_rapid_safety (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5RapidSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.1

/-- Corollary 7: Every cutting move runs in `G90` with active TLC/RTCP, spinning spindle, and `G93` F word. -/
theorem mill5_soundness_cutting_modal_safety (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5CuttingModalSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.2.1

/-- Corollary 8 (Fail-Closed Gatekeeper): No unrecognized command, G/M code, or unverified macro
    is ever silently skipped in an accepted 5-axis program. -/
theorem mill5_soundness_fail_closed (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5FailClosed r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.2.2.1

/-- Corollary 9 (5-Axis Singularity & Clearance-Sphere Soundness): Every simultaneous RTCP cut
    obeys step-to-step rotary jump & pole-whip bounds, and every rotary re-orientation clears
    the configured part/fixture clearance sphere. -/
theorem mill5_soundness_singularity_and_clearance_sphere (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5SingularityAndSphereSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.2.2.2.1

/-- Corollary 10 (5-Axis Arc Consistency & Swept-Arc 3D Keep-Out Clearance):
    Every `G17` XY `I`/`J` arc satisfies exact radial consistency within 50 um, and when
    `twpActive = false`, clears every configured 3D keep-out box. -/
theorem mill5_soundness_arc_safety (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5ArcSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.2.2.2.2.1

/-- Corollary 11 (5-Axis Cutter Comp & Rigid Tapping Modal Safety):
    Cutter comp never changes on circular arcs or leaks across `M06`/`M30`, and rigid tapping
    (`G84`/`G74`/`G284`/`G274`/`CYCLE84`) never runs while smoothing or cutter comp is active. -/
theorem mill5_soundness_comp_and_tap_safety (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5CompAndTapSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.2.2.2.2.2.1

/-- Corollary 12 (5-Axis Stepped Tool-Holder Keep-Out Clearance):
    When `holderRad > 0 ∧ fluteLen > 0` and `!twpActive`, the cylindrical holder tier clears
    every configured 3D keep-out box. -/
theorem mill5_soundness_holder_clearance (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5HolderSafe cfg r :=
  fun r hr => ((mill5_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.2.2.2.2.2.2.1

/-- Corollary 13 (5-Axis PR #26-#31 Live Guards — Per-Dialect Isolation, Rotary-Axis Mask,
    Siemens `TRANS` Cancellation, Plane-Keyed Tap-Before-Drill & Degenerate Arc Rejection):
    Every step of an accepted 5-axis program satisfies dialect isolation, rotary-axis masking,
    `TRANS` cancellation at `M06`/`M30`/`M02`, same-plane tap-before-drill, and degenerate arc safety. -/
theorem mill5_soundness_pr26_31_guards (cfg : Mill5Config) (prog : List Mill5Block) (n : Nat)
    (hacc : checkMill5Program cfg prog = .accept n) :
    ∀ r ∈ execMill5Trace cfg initMill5State prog, Mill5Pr26_31Safe cfg r ∧ Mill5ArcSafe cfg r :=
  fun r hr =>
    let hs := (mill5_soundness_master cfg prog n hacc).1 r hr
    ⟨hs.2.2.2.2.2.2.2.2.2.2.2.2, hs.2.2.2.2.2.2.2.2.2.1⟩

/-! ## 8. Kernel-Verified Non-Vacuity & Crash-Rejection Witnesses -/

/-- Witness 1: Safe Fanuc 5-axis 3+2 (`G68.2`/`G69`) + simultaneous RTCP (`G43.4` + `G93`) cycle. -/
def sampleSafeFanucMill5 : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [69] }
  , { lineNo := 3, gCodes := [91, 28], z := some 0 }
  , { lineNo := 4, gCodes := [90] }
  , { lineNo := 5, mCodes := [6], t := some 1 }
  , { lineNo := 6, mCodes := [3], s := some 10000 }
  , { lineNo := 7, gCodes := [91, 28], z := some 0 }
  , { lineNo := 8, gCodes := [90] }
  , { lineNo := 9, gSubCodes := [(68, 2)], x := some 0, y := some (-46000), z := some (-26000) }
  , { lineNo := 10, gSubCodes := [(53, 1)] }
  , { lineNo := 11, gCodes := [0], x := some 0, y := some 0 }
  , { lineNo := 12, gCodes := [43], h := some 1, z := some 30000 }
  , { lineNo := 13, gCodes := [1], z := some (-5000), f := some 600000 }
  , { lineNo := 14, gCodes := [0], z := some 30000 }
  , { lineNo := 15, gCodes := [91, 28], z := some 0 }
  , { lineNo := 16, gCodes := [90] }
  , { lineNo := 17, gCodes := [69] }
  , { lineNo := 18, gCodes := [0], a := some 0, b := some 0, c := some 0 }
  , { lineNo := 19, gCodes := [49] }
  , { lineNo := 20, gSubCodes := [(43, 4)], h := some 1 }
  , { lineNo := 21, gCodes := [93] }
  , { lineNo := 22, gCodes := [0], x := some 0, y := some (-52000), z := some 18000, a := some 35000, c := some 0 }
  , { lineNo := 23, gCodes := [1], x := some 22000, y := some (-38100), z := some (-2500), c := some 30000, f := some 39500 }
  , { lineNo := 24, gCodes := [0], y := some (-61208), z := some 22576 }
  , { lineNo := 25, gCodes := [94] }
  , { lineNo := 26, gCodes := [49] }
  , { lineNo := 27, gCodes := [91, 28], z := some 0 }
  , { lineNo := 28, gCodes := [90] }
  , { lineNo := 29, gCodes := [0], a := some 0, b := some 0, c := some 0 }
  , { lineNo := 30, mCodes := [5] }
  , { lineNo := 31, mCodes := [30] }
  ]

theorem sampleSafeFanucMill5_accepted :
    checkMill5Program defaultMill5Config sampleSafeFanucMill5 = .accept 31 := by
  decide

/-- Witness 2: Safe Haas NGC 5-axis DWO (`G254`/`G255`) + TCPC (`G234`/`G49`) cycle. -/
def haasMill5Config : Mill5Config := { defaultMill5Config with dialect := .haasNgc }

def sampleSafeHaasMill5 : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [255] }
  , { lineNo := 3, gCodes := [53, 0], z := some 0 }
  , { lineNo := 4, mCodes := [6], t := some 1 }
  , { lineNo := 5, mCodes := [3], s := some 10000 }
  , { lineNo := 6, gCodes := [53, 0], z := some 0 }
  , { lineNo := 7, gCodes := [0, 90, 54], b := some 90000, c := some (-90000) }
  , { lineNo := 8, gCodes := [254] }
  , { lineNo := 9, gCodes := [0], x := some 26000, y := some 0 }
  , { lineNo := 10, gCodes := [43], h := some 1, z := some 76000 }
  , { lineNo := 11, gCodes := [1], z := some 42000, f := some 1000000 }
  , { lineNo := 12, gCodes := [0], z := some 76000 }
  , { lineNo := 13, gCodes := [49] }
  , { lineNo := 14, gCodes := [255] }
  , { lineNo := 15, gCodes := [53, 0], z := some 0 }
  , { lineNo := 16, gCodes := [0], b := some 0, c := some 0 }
  , { lineNo := 17, mCodes := [5] }
  , { lineNo := 18, mCodes := [30] }
  ]

theorem sampleSafeHaasMill5_accepted :
    checkMill5Program haasMill5Config sampleSafeHaasMill5 = .accept 18 := by
  decide

/-- Witness 3: Safe Siemens 840D (`CYCLE800` + `TRAORI`/`TRAFOOF` + `SUPA`) cycle. -/
def siemensMill5Config : Mill5Config := { defaultMill5Config with dialect := .siemens840d }

def sampleSafeSiemensMill5 : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 40, 90, 71, 94, 54] }
  , { lineNo := 2, trafoof := true }
  , { lineNo := 3, cycle800Off := true }
  , { lineNo := 4, supa := true, gCodes := [0], z := some 0, d := some 0 }
  , { lineNo := 5, mCodes := [6], t := some 1 }
  , { lineNo := 6, d := some 1 }
  , { lineNo := 7, mCodes := [3], s := some 10000 }
  , { lineNo := 8, supa := true, gCodes := [0], z := some 0 }
  , { lineNo := 9, cycle800On := true, a := some 90000, b := some 0, c := some 0 }
  , { lineNo := 10, gCodes := [0], x := some 0, y := some 0, z := some 30000 }
  , { lineNo := 11, gCodes := [1], z := some (-5000), f := some 800000 }
  , { lineNo := 12, gCodes := [0], z := some 30000 }
  , { lineNo := 13, supa := true, gCodes := [0], z := some 0 }
  , { lineNo := 14, cycle800Off := true }
  , { lineNo := 15, mCodes := [5] }
  , { lineNo := 16, mCodes := [30] }
  ]

theorem sampleSafeSiemensMill5_accepted :
    checkMill5Program siemensMill5Config sampleSafeSiemensMill5 = .accept 16 := by
  decide

/-- Crash Witness 1: Rotary indexing at cut depth (`Z=-5mm`) MUST be rejected! -/
def crashRotaryIndexAtCutDepth : List Mill5Block :=
  [ { lineNo := 1, gCodes := [91, 28], z := some 0 }
  , { lineNo := 2, gCodes := [90] }
  , { lineNo := 3, mCodes := [6], t := some 1 }
  , { lineNo := 4, mCodes := [3], s := some 8000 }
  , { lineNo := 5, gCodes := [0, 43], h := some 1, z := some 30000 }
  , { lineNo := 6, gCodes := [1], z := some (-5000), f := some 500000 }
  , { lineNo := 7, gCodes := [0], a := some 90000, c := some 90000 } -- CRASH! Rotary index at Z=-5mm
  , { lineNo := 8, mCodes := [5] }
  , { lineNo := 9, mCodes := [30] }
  ]

theorem crashRotaryIndexAtCutDepth_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashRotaryIndexAtCutDepth = .reject v ∧
         v.lineNo = 7 ∧ v.kind = .rotaryIndexWithoutRetract := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 2: Tool change `M06` while `G68.2` TWP is active MUST be rejected! -/
def crashM06UnderG682 : List Mill5Block :=
  [ { lineNo := 1, gCodes := [91, 28], z := some 0 }
  , { lineNo := 2, gCodes := [90] }
  , { lineNo := 3, gSubCodes := [(68, 2)], x := some 0, y := some 0, z := some 0 }
  , { lineNo := 4, mCodes := [6], t := some 2 } -- CRASH! M06 without G69
  , { lineNo := 5, mCodes := [30] }
  ]

theorem crashM06UnderG682_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashM06UnderG682 = .reject v ∧
         v.lineNo = 4 ∧ v.kind = .twpActiveAtToolChange := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 3: Haas `G53` machine-coordinate move while `G254` DWO is active MUST be rejected! -/
def crashHaasG53DuringG254 : List Mill5Block :=
  [ { lineNo := 1, gCodes := [53, 0], z := some 0 }
  , { lineNo := 2, gCodes := [254] }
  , { lineNo := 3, gCodes := [53, 0], z := some 0 } -- CRASH! G53 forbidden under Haas G254 DWO
  , { lineNo := 4, gCodes := [255] }
  , { lineNo := 5, mCodes := [30] }
  ]

theorem crashHaasG53DuringG254_rejected :
    ∃ v, checkMill5Program haasMill5Config crashHaasG53DuringG254 = .reject v ∧
         v.lineNo = 3 ∧ v.kind = .haasMachineMoveDuringDwo := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 4: Program end `M30` while Siemens `TRAORI` RTCP is active MUST be rejected! -/
def crashM30UnderTraori : List Mill5Block :=
  [ { lineNo := 1, supa := true, gCodes := [0], z := some 0, d := some 0 }
  , { lineNo := 2, mCodes := [6], t := some 1 }
  , { lineNo := 3, traoriOn := true }
  , { lineNo := 4, mCodes := [30] } -- CRASH! M30 without TRAFOOF
  ]

theorem crashM30UnderTraori_rejected :
    ∃ v, checkMill5Program siemensMill5Config crashM30UnderTraori = .reject v ∧
         v.lineNo = 4 ∧ v.kind = .rtcpActiveAtProgramEnd := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 5: Rotary overtravel (`A=150deg > 120deg`) MUST be rejected! -/
def crashRotaryOvertravel : List Mill5Block :=
  [ { lineNo := 1, gCodes := [91, 28], z := some 0 }
  , { lineNo := 2, gCodes := [90] }
  , { lineNo := 3, gCodes := [0], a := some 150000 } -- CRASH! A=150deg exceeds 120deg limit
  , { lineNo := 4, mCodes := [30] }
  ]

theorem crashRotaryOvertravel_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashRotaryOvertravel = .reject v ∧
         v.lineNo = 3 ∧ v.kind = .rotaryLimitExceeded := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 6: Simultaneous RTCP 180° C-axis table whip (`C: 0° -> 180°`) MUST be rejected! -/
def crashSimultaneous180Whip : List Mill5Block :=
  [ { lineNo := 1, gCodes := [91, 28], z := some 0 }
  , { lineNo := 2, gCodes := [90] }
  , { lineNo := 3, mCodes := [6], t := some 1 }
  , { lineNo := 4, mCodes := [3], s := some 10000 }
  , { lineNo := 5, gSubCodes := [(43, 4)], h := some 1 }
  , { lineNo := 6, gCodes := [0], x := some 0, y := some (-40000), z := some 20000, a := some 35000, c := some 0 }
  , { lineNo := 7, gCodes := [1], x := some 0, y := some 40000, z := some (-2000), a := some 35000, c := some 180000, f := some 900000 }
  , { lineNo := 8, gCodes := [49] }
  , { lineNo := 9, mCodes := [5] }
  , { lineNo := 10, mCodes := [30] }
  ]

theorem crashSimultaneous180Whip_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashSimultaneous180Whip = .reject v ∧
         v.lineNo = 7 ∧ v.kind = .rotarySingularityJump := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 7: Near-pole gimbal-lock C-axis whip (`A = 1°, C: 0° -> 30°`) MUST be rejected! -/
def crashGimbalLockPoleWhip : List Mill5Block :=
  [ { lineNo := 1, gCodes := [91, 28], z := some 0 }
  , { lineNo := 2, gCodes := [90] }
  , { lineNo := 3, mCodes := [6], t := some 1 }
  , { lineNo := 4, mCodes := [3], s := some 10000 }
  , { lineNo := 5, gSubCodes := [(43, 4)], h := some 1 }
  , { lineNo := 6, gCodes := [0], x := some 0, y := some 0, z := some 20000, a := some 1000, c := some 0 }
  , { lineNo := 7, gCodes := [1], x := some 5000, y := some 0, z := some (-2000), a := some 1000, c := some 30000, f := some 900000 }
  , { lineNo := 8, gCodes := [49] }
  , { lineNo := 9, mCodes := [5] }
  , { lineNo := 10, mCodes := [30] }
  ]

theorem crashGimbalLockPoleWhip_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashGimbalLockPoleWhip = .reject v ∧
         v.lineNo = 7 ∧ v.kind = .gimbalLockPoleWhip := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 8: Rotary indexing inside 135mm part/fixture clearance sphere (at Z=30mm, not Z-home) MUST be rejected! -/
def sphereMill5Config : Mill5Config := { defaultMill5Config with clearanceSphereRad := 135000 }

def crashRotaryInsideClearanceSphere : List Mill5Block :=
  [ { lineNo := 1, gCodes := [91, 28], z := some 0 }
  , { lineNo := 2, gCodes := [90] }
  , { lineNo := 3, mCodes := [6], t := some 1 }
  , { lineNo := 4, mCodes := [3], s := some 10000 }
  , { lineNo := 5, gCodes := [0, 43], h := some 1, z := some 30000 }
  , { lineNo := 6, gCodes := [0], a := some 90000, c := some 90000 } -- CRASH! R=30mm < 135mm clearance sphere!
  , { lineNo := 7, mCodes := [5] }
  , { lineNo := 8, mCodes := [30] }
  ]

theorem crashRotaryInsideClearanceSphere_rejected :
    ∃ v, checkMill5Program sphereMill5Config crashRotaryInsideClearanceSphere = .reject v ∧
         v.lineNo = 6 ∧ v.kind = .rotaryInsideClearanceSphere := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 9: Corrupted 5-axis `G02` arc (`rStart = 10mm`, `rEnd = 15mm`) MUST be rejected! -/
def crashMill5BadArc : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [91, 28], z := some 0 }
  , { lineNo := 3, gCodes := [90] }
  , { lineNo := 4, mCodes := [6], t := some 1 }
  , { lineNo := 5, mCodes := [3], s := some 10000 }
  , { lineNo := 6, gCodes := [0, 43], h := some 1, x := some 10000, y := some 0, z := some 30000 }
  , { lineNo := 7, gCodes := [1], z := some (-2000), f := some 600000 }
  , { lineNo := 8, gCodes := [2], x := some 0, y := some 15000, i := some (-10000), j := some 0 }
  , { lineNo := 9, mCodes := [5] }
  , { lineNo := 10, mCodes := [30] }
  ]

theorem crashMill5BadArc_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashMill5BadArc = .reject v ∧
         v.lineNo = 8 ∧ v.kind = .arcGeometryInconsistent := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 10: 5-axis swept arc into keep-out box MUST be rejected! -/
def clampMill5Config : Mill5Config :=
  { defaultMill5Config with
    keepOuts := [
      { name := "fixture_clamp", xMin := -132000, xMax := -104000,
        yMin := -22000, yMax := 22000, zMin := 0, zMax := 16000 }
    ] }

def crashMill5ArcIntoClamp : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [91, 28], z := some 0 }
  , { lineNo := 3, gCodes := [90] }
  , { lineNo := 4, mCodes := [6], t := some 1 }
  , { lineNo := 5, mCodes := [3], s := some 10000 }
  , { lineNo := 6, gCodes := [0, 43], h := some 1, x := some (-90000), y := some 0, z := some 30000 }
  , { lineNo := 7, gCodes := [1], z := some 5000, f := some 600000 }
  , { lineNo := 8, gCodes := [2], x := some (-130000), y := some 0, i := some (-20000), j := some 0 }
  , { lineNo := 9, mCodes := [5] }
  , { lineNo := 10, mCodes := [30] }
  ]

theorem crashMill5ArcIntoClamp_rejected :
    ∃ v, checkMill5Program clampMill5Config crashMill5ArcIntoClamp = .reject v ∧
         v.lineNo = 8 ∧ v.kind = .arcIntoKeepOut "fixture_clamp" := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 11: Cutter comp `G41` activated on `G03` arc MUST be rejected! -/
def crashMill5CompOnArc : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [91, 28], z := some 0 }
  , { lineNo := 3, gCodes := [90] }
  , { lineNo := 4, mCodes := [6], t := some 1 }
  , { lineNo := 5, mCodes := [3], s := some 10000 }
  , { lineNo := 6, gCodes := [0, 43], h := some 1, x := some 10000, y := some 0, z := some 30000 }
  , { lineNo := 7, gCodes := [1], z := some (-2000), f := some 600000 }
  , { lineNo := 8, gCodes := [3, 41], x := some 0, y := some 10000, i := some (-10000), j := some 0 }
  , { lineNo := 9, mCodes := [5] }
  , { lineNo := 10, mCodes := [30] }
  ]

theorem crashMill5CompOnArc_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashMill5CompOnArc = .reject v ∧
         v.lineNo = 8 ∧ v.kind = .compOnArc := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 12: Siemens `CYCLE84` rigid tap while `CYCLE832` smoothing is active MUST be rejected! -/
def crashSiemensTapUnderCycle832 : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 40, 90, 71, 94, 54] }
  , { lineNo := 2, supa := true, gCodes := [0], z := some 0, d := some 0 }
  , { lineNo := 3, mCodes := [6], t := some 1 }
  , { lineNo := 4, d := some 1 }
  , { lineNo := 5, mCodes := [3], s := some 1000 }
  , { lineNo := 6, cycle832On := true }
  , { lineNo := 7, siemensCycle := true, siemensTapCycle := true }
  , { lineNo := 8, cycle832Off := true }
  , { lineNo := 9, mCodes := [5] }
  , { lineNo := 10, mCodes := [30] }
  ]

theorem crashSiemensTapUnderCycle832_rejected :
    ∃ v, checkMill5Program siemensMill5Config crashSiemensTapUnderCycle832 = .reject v ∧
         v.lineNo = 7 ∧ v.kind = .tappingModalConflict := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 13: 5-axis stepped holder clips fixture clamp at cut depth MUST be rejected! -/
def holderMill5Config : Mill5Config :=
  { clampMill5Config with holderRad := 16000, fluteLen := 15000 }

def crashMill5HolderIntoClamp : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [91, 28], z := some 0 }
  , { lineNo := 3, gCodes := [90] }
  , { lineNo := 4, mCodes := [6], t := some 1 }
  , { lineNo := 5, mCodes := [3], s := some 10000 }
  , { lineNo := 6, gCodes := [0, 43], h := some 1, x := some (-95000), y := some 0, z := some 30000 }
  , { lineNo := 7, gCodes := [1], z := some (-5000), f := some 400000 }
  , { lineNo := 8, mCodes := [5] }
  , { lineNo := 9, mCodes := [30] }
  ]

theorem crashMill5HolderIntoClamp_rejected :
    ∃ v, checkMill5Program holderMill5Config crashMill5HolderIntoClamp = .reject v ∧
         v.lineNo = 7 ∧ v.kind = .holderIntoKeepOut "fixture_clamp" := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 14: Tapping `G84` on a tilted face (`I90, J90, K0`) when only the top face
    (`0, 0, 0`) was drilled at `(0, 0)` MUST be rejected with `tapWithoutPriorDrill`! -/
def crashMill5TapWrongPlane : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [91, 28], z := some 0 }
  , { lineNo := 3, gCodes := [90] }
  , { lineNo := 4, mCodes := [6], t := some 1 }
  , { lineNo := 5, mCodes := [3], s := some 3000 }
  , { lineNo := 6, gCodes := [0, 43], h := some 1, z := some 30000 }
  , { lineNo := 7, gCodes := [99, 83], x := some 0, y := some 0, z := some (-16000), r := some 2000, f := some 400000 }
  , { lineNo := 8, gCodes := [80] }
  , { lineNo := 9, gCodes := [91, 28], z := some 0 }
  , { lineNo := 10, gCodes := [90] }
  , { lineNo := 11, gSubCodes := [(68, 2)], x := some 45000, y := some 0, z := some (-24000), i := some 90000, j := some 90000, k := some 0 }
  , { lineNo := 12, gSubCodes := [(53, 1)] }
  , { lineNo := 13, gCodes := [99, 84], x := some 0, y := some 0, z := some (-11000), r := some 2000, f := some 750000 }
  , { lineNo := 14, gCodes := [80] }
  , { lineNo := 15, gCodes := [69] }
  , { lineNo := 16, mCodes := [5] }
  , { lineNo := 17, mCodes := [30] }
  ]

theorem crashMill5TapWrongPlane_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashMill5TapWrongPlane = .reject v ∧
         v.lineNo = 13 ∧ v.kind = .tapWithoutPriorDrill := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 15: Haas `G254` emitted on a Fanuc 5-axis controller MUST be rejected! -/
def crashMill5HaasOnFanuc : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [254] }
  , { lineNo := 3, mCodes := [30] }
  ]

theorem crashMill5HaasOnFanuc_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashMill5HaasOnFanuc = .reject v ∧
         v.lineNo = 2 ∧ v.kind = .dialectCommandForbidden "G254" := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 16: `B0.` rotary axis word on an A/C trunnion (`allowB := false`) MUST be rejected! -/
def acTrunnionMill5Config : Mill5Config := { defaultMill5Config with allowB := false }

def crashMill5ForbiddenBWord : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [91, 28], z := some 0 }
  , { lineNo := 3, gCodes := [90] }
  , { lineNo := 4, gCodes := [0], a := some 0, b := some 0, c := some 0 }
  , { lineNo := 5, mCodes := [30] }
  ]

theorem crashMill5ForbiddenBWord_rejected :
    ∃ v, checkMill5Program acTrunnionMill5Config crashMill5ForbiddenBWord = .reject v ∧
         v.lineNo = 4 ∧ v.kind = .forbiddenRotaryAxis "B" := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 17: Siemens `TRANS` active at `M06` tool change MUST be rejected! -/
def crashMill5TransAtM06 : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 40, 90, 71, 94, 54] }
  , { lineNo := 2, supa := true, gCodes := [0], z := some 0, d := some 0 }
  , { lineNo := 3, transOn := true, x := some 10000, y := some 5000, z := some 0 }
  , { lineNo := 4, mCodes := [6], t := some 1 }
  , { lineNo := 5, mCodes := [30] }
  ]

theorem crashMill5TransAtM06_rejected :
    ∃ v, checkMill5Program siemensMill5Config crashMill5TransAtM06 = .reject v ∧
         v.lineNo = 4 ∧ v.kind = .transActiveAtToolChangeOrEnd := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 18: 5-axis non-helical near-zero-chord arc (`5 um` gap, `R=10mm`) MUST be rejected! -/
def crashMill5DegenerateArc : List Mill5Block :=
  [ { lineNo := 1, gCodes := [17, 21, 40, 49, 80, 90, 94] }
  , { lineNo := 2, gCodes := [91, 28], z := some 0 }
  , { lineNo := 3, gCodes := [90] }
  , { lineNo := 4, mCodes := [6], t := some 1 }
  , { lineNo := 5, mCodes := [3], s := some 10000 }
  , { lineNo := 6, gCodes := [0, 43], h := some 1, x := some 10000, y := some 0, z := some 30000 }
  , { lineNo := 7, gCodes := [1], z := some (-2000), f := some 600000 }
  , { lineNo := 8, gCodes := [2], x := some 10005, y := some 0, i := some (-10000), j := some 0 }
  , { lineNo := 9, mCodes := [5] }
  , { lineNo := 10, mCodes := [30] }
  ]

theorem crashMill5DegenerateArc_rejected :
    ∃ v, checkMill5Program defaultMill5Config crashMill5DegenerateArc = .reject v ∧
         v.lineNo = 8 ∧ v.kind = .degenerateFullCircleArc := by
  refine ⟨_, rfl, rfl, rfl⟩

end ClearNCProofs.SafetyGateMill5
