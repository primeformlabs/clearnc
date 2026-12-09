/-
  ClearNC Formally Verified Mill-Turn Safety Gatekeeper ("Proof-Carrying G-Code")
  ===============================================================================
  Pure Lean 4 (no Mathlib, zero `sorry`, zero custom axioms, zero `partial`)
  formalization of multi-tasking CNC Mill-Turn modal safety across:
    - Mazak INTEGREX (`M202`/`M200`, `M03`/`M04`/`M05`, `M303`/`M304`/`M305`,
      `M203`/`M205`, `G50`/`G96`/`G97`, `G12.1`/`G13.1`, `G68.2`/`G69`, `M30`)
    - Okuma MULTUS OSP (`G140`/`G141`, `M109`/`M110`, `M13`/`M14`/`M12`,
      `G50`/`G96`/`G97`, `CALL OO88`, `G30 P1`, `M02`)

  Exact integer arithmetic:
    - Linear coordinates: `Micron` (1 unit = 0.001 mm)
    - Rotary angles (`B`/`C`): `MilliDeg` (1 unit = 0.001 deg)

  Machine-checked soundness theorems (by induction over arbitrary-length programs):
    1. `millturn_soundness_spindle_caxis_mutex`: Main/sub turning spindle (`M03`/`M04`/`M303`/`M304`)
       is NEVER active simultaneously with C-axis / live-tool milling mode (`M200`/`M110`)
       or the live milling spindle (`M203`/`M13`/`M14`), and live milling spindle NEVER
       runs in turning mode (`M202`/`M109`).
    2. `millturn_soundness_css_clamped_and_exclusive`: Turning `G96` CSS is ALWAYS clamped
       by a valid prior `G50 S<max>` (`0 < s <= maxMachineRpm`), is NEVER active in
       C-axis / live-tool milling mode, and is NEVER active during threading (`G92`/Okuma `G71`).
    3. `millturn_soundness_safe_turret_and_chuck`: Turret tool calls (`Txxoo`) never index
       inside the unsafe workpiece/chuck envelope or under TNRC/TWP/polar mode; `M06`
       milling tool changes require machine home and clean TWP/polar/canned state; no
       turning rapid (`G00`) enters the active chuck keep-out zone, any keep-out box, or
       plunges axially into uncut bar stock.
    4. `millturn_soundness_clean_cancellations`: Polar interpolation (`G12.1`), tilted work
       plane (`G68.2`/`CALL OO88`), canned cycles, TNRC, and all spindles are cancelled/stopped
       before mode switches and before `M30`/`M02` program end.
    5. `millturn_soundness_travel_bounds`: Every linear (`X`/`Y`/`Z`) and rotary (`B`/`C`)
       motion stays within configured machine travel and rotary limits.
-/

import ClearNCProofs.SafetyGate
import ClearNCProofs.SafetyGateMill5

namespace ClearNCProofs.SafetyGateMillTurn

open ClearNCProofs.SafetyGate
open ClearNCProofs.SafetyGateMill5

/-! ## 1. Mill-Turn Dialects, Modes & Block AST -/

inductive MillTurnDialect where
  | mazakIntegrex  -- Mazak INTEGREX EIA/ISO (`M202`/`M200`, `M203`/`M205`, `G68.2`/`G69`, `M30`)
  | okumaMultus    -- Okuma MULTUS OSP (`M109`/`M110`, `M13`/`M12`, `G140`/`G141`, `CALL OO88`, `M02`)
  deriving Repr, DecidableEq

/-- Active mill-turn machining mode. -/
inductive MillTurnMode where
  | turning
  | cAxisMill
  deriving Repr, DecidableEq

/-- Active workpiece spindle (main left chuck vs sub right chuck). -/
inductive WorkSpindle where
  | main
  | sub
  deriving Repr, DecidableEq

/-- Parsed Mill-Turn NC block in exact integer micron / millidegree units. -/
structure MillTurnBlock where
  lineNo    : Nat
  gCodes    : List Int := []
  gSubCodes : List (Int × Int) := [] -- `(68, 2)` G68.2, `(53, 1)` G53.1, `(12, 1)` G12.1, `(13, 1)` G13.1
  mCodes    : List Int := []
  x         : Option Micron := none
  y         : Option Micron := none
  z         : Option Micron := none
  i         : Option Micron := none
  j         : Option Micron := none
  k         : Option Micron := none
  u         : Option Micron := none
  w         : Option Micron := none
  b         : Option MilliDeg := none
  c         : Option MilliDeg := none
  s         : Option Rpm := none
  f         : Option Int := none
  t         : Option Int := none
  h         : Option Int := none
  r         : Option Micron := none
  p         : Option Int := none
  q         : Option Int := none
  oo88On      : Bool := false          -- Okuma `CALL OO88 PX=...`
  oo88Off     : Bool := false          -- Okuma bare `CALL OO88` cancel
  unknownCmds : List String := []
  deriving Repr, DecidableEq

/-- Fail-closed whitelist of recognized Mill-Turn G-codes across Mazak INTEGREX & Okuma MULTUS. -/
def allowedMillTurnG : List Int :=
  [0, 1, 2, 3, 4, 10, 15, 17, 18, 19, 20, 21, 22, 28, 30, 32, 33, 40, 41, 42, 43, 49, 50, 52, 53,
   54, 55, 56, 57, 58, 59, 65, 68, 69, 70, 71, 73, 74, 76, 77, 80, 81, 82, 83, 84, 90, 91, 92,
   94, 95, 96, 97, 98, 99, 100, 112, 113, 130, 131, 140, 141, 274, 284]

def allowedMillTurnGSub : List (Int × Int) :=
  [(12, 1), (13, 1), (53, 1), (54, 1), (68, 2)]

/-- Fail-closed whitelist of recognized Mill-Turn M-codes (excludes `M98`/`M99` subprograms). -/
def allowedMillTurnM : List Int :=
  [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 19, 21, 22, 29, 30, 31, 32, 33, 50, 51, 53,
   73, 84, 88, 89, 91, 109, 110, 146, 147, 150, 151, 189, 200, 202, 203, 204, 205, 207, 210, 212,
   248, 249, 303, 304, 305, 306, 307, 510, 511, 513]

def MillTurnBlock.hasG (blk : MillTurnBlock) (code : Int) : Bool :=
  blk.gCodes.contains code

def MillTurnBlock.hasGSub (blk : MillTurnBlock) (major minor : Int) : Bool :=
  blk.gSubCodes.contains (major, minor)

def MillTurnBlock.hasM (blk : MillTurnBlock) (code : Int) : Bool :=
  blk.mCodes.contains code

def MillTurnBlock.isEnterMillMode (d : MillTurnDialect) (blk : MillTurnBlock) : Bool :=
  match d with
  | .mazakIntegrex => blk.hasM 200
  | .okumaMultus   => blk.hasM 110

def MillTurnBlock.isEnterTurnMode (d : MillTurnDialect) (blk : MillTurnBlock) : Bool :=
  match d with
  | .mazakIntegrex => blk.hasM 202
  | .okumaMultus   => blk.hasM 109

def MillTurnBlock.isTurnSpindleStart (blk : MillTurnBlock) : Bool :=
  blk.hasM 3 || blk.hasM 4 || blk.hasM 303 || blk.hasM 304

def MillTurnBlock.isTurnSpindleStop (blk : MillTurnBlock) : Bool :=
  blk.hasM 5 || blk.hasM 305

def MillTurnBlock.isLiveSpindleStart (d : MillTurnDialect) (blk : MillTurnBlock) : Bool :=
  match d with
  | .mazakIntegrex => blk.hasM 203 || blk.hasM 204
  | .okumaMultus   => blk.hasM 13 || blk.hasM 14

def MillTurnBlock.isLiveSpindleStop (d : MillTurnDialect) (blk : MillTurnBlock) : Bool :=
  match d with
  | .mazakIntegrex => blk.hasM 205
  | .okumaMultus   => blk.hasM 12

def MillTurnBlock.isTwpOn (blk : MillTurnBlock) : Bool :=
  blk.hasGSub 68 2 || blk.oo88On

def MillTurnBlock.isTwpOff (blk : MillTurnBlock) : Bool :=
  blk.hasG 69 || blk.oo88Off

def MillTurnBlock.isPolarOn (blk : MillTurnBlock) : Bool :=
  blk.hasGSub 12 1

def MillTurnBlock.isPolarOff (blk : MillTurnBlock) : Bool :=
  blk.hasGSub 13 1

def MillTurnBlock.isSafeHomeMove (d : MillTurnDialect) (blk : MillTurnBlock) : Bool :=
  blk.hasG 28 || (d != .okumaMultus && blk.hasG 53) || (d == .okumaMultus && blk.hasG 30)

def MillTurnBlock.isProgramEnd (d : MillTurnDialect) (blk : MillTurnBlock) : Bool :=
  blk.hasM 30 || (d == .okumaMultus && blk.hasM 2)

def MillTurnBlock.isTurretToolCall (blk : MillTurnBlock) : Bool :=
  blk.t.isSome && !blk.hasM 6 && !blk.hasG 65

def MillTurnBlock.isDrillCycle (blk : MillTurnBlock) : Bool :=
  blk.hasG 81 || blk.hasG 82 || blk.hasG 83 || blk.hasG 73

def MillTurnBlock.isCAxisTapCycle (blk : MillTurnBlock) : Bool :=
  blk.hasG 84 || blk.hasG 74 || blk.hasG 284 || blk.hasG 274

def MillTurnBlock.isTurnTapCycle (blk : MillTurnBlock) : Bool :=
  blk.hasG 84 || blk.hasG 284 || blk.hasG 274

def MillTurnBlock.isCannedCycle (blk : MillTurnBlock) : Bool :=
  blk.isDrillCycle || blk.hasG 84 || blk.hasG 284 || blk.hasG 274

def MillTurnBlock.isThreadCycle (d : MillTurnDialect) (blk : MillTurnBlock) : Bool :=
  blk.hasG 92 || blk.hasG 76 || (d == .okumaMultus && blk.hasG 71 && blk.h.isSome)

def MillTurnBlock.hasXyz (blk : MillTurnBlock) : Bool :=
  blk.x.isSome || blk.y.isSome || blk.z.isSome

def MillTurnBlock.hasIJ (blk : MillTurnBlock) : Bool :=
  blk.i.isSome || blk.j.isSome

def MillTurnBlock.hasRotary (blk : MillTurnBlock) : Bool :=
  blk.b.isSome || blk.c.isSome

def MillTurnBlock.isSubWOnly (blk : MillTurnBlock) : Bool :=
  blk.w.isSome && !blk.x.isSome && !blk.y.isSome && !blk.z.isSome

def MillTurnBlock.isMotionBlock (d : MillTurnDialect) (blk : MillTurnBlock) : Bool :=
  !blk.isSafeHomeMove d && !blk.isTwpOn && !blk.isTwpOff &&
  !blk.hasM 6 && !blk.isProgramEnd d && !blk.hasGSub 53 1 &&
  !blk.hasG 65 && !blk.isSubWOnly && !blk.hasG 50 &&
  (blk.hasXyz || blk.hasRotary)

/-! ## 2. Mill-Turn Violation Diagnostics -/

inductive MillTurnViolationKind where
  | turnSpindleInMillMode
  | liveSpindleInTurnMode
  | enterMillWithTurnSpindleRunning
  | enterTurnWithLiveSpindleRunning
  | enterTurnWithTwpOrPolarActive
  | cssG96InMillMode
  | cssG96WithoutG50Clamp
  | invalidG50Rpm
  | threadingInCssG96
  | twpOrPolarInTurnMode
  | unsafeTurretIndex
  | toolChangeWithTnrc
  | toolChangeWithTwp
  | toolChangeWithPolar
  | toolChangeWithoutHome
  | toolChangeWithCannedCycle
  | rapidIntoMainChuck
  | rapidIntoSubChuck
  | rapidIntoKeepOut (boxName : String)
  | rapidAxialPlungeIntoStock
  | linearTravelExceeded
  | rotaryLimitExceeded
  | twpActiveAtProgramEnd
  | polarActiveAtProgramEnd
  | cannedCycleActiveAtEnd
  | tnrcActiveAtProgramEnd
  | spindleRunningAtProgramEnd
  | missingProgramEnd
  | unrecognizedCommand (cmd : String)
  | arcGeometryInconsistent
  | degenerateFullCircleArc
  | tapWithoutPriorDrill
  deriving Repr, DecidableEq

structure MillTurnViolation where
  lineNo : Nat
  kind   : MillTurnViolationKind
  detail : String
  deriving Repr, DecidableEq

inductive MillTurnCheckResult where
  | accept (blocksChecked : Nat)
  | reject (violation : MillTurnViolation)
  deriving Repr, DecidableEq

/-! ## 3. Mill-Turn Configuration, State & Operational Semantics -/

structure MillTurnConfig where
  dialect          : MillTurnDialect := .mazakIntegrex
  bounds           : AxisBounds :=
    { xMin := -1000000, xMax := 1000000
      yMin := -1000000, yMax := 1000000
      zMin := -1500000, zMax := 1500000 }
  rotBounds        : RotaryBounds :=
    { aMin := -180000, aMax := 180000
      bMin := -30000,  bMax := 210000
      cMin := -360000, cMax := 360000 }
  mainChuckJawZ    : Micron := -95000   -- Op 1 main chuck jaw face (keep-out Z <= -95mm)
  subChuckJawZ     : Micron := 120000   -- Op 2 sub-spindle chuck jaw face (keep-out Z >= +120mm)
  stockOdDia       : Micron := 50000    -- Raw bar stock OD diameter (50.0mm)
  stockFrontZ      : Micron := 0        -- Main-spindle bar front Z face (0.0mm)
  safeIndexMinX    : Micron := 100000   -- Safe turret index radial X diameter (>= 100mm)
  safeIndexMinZ    : Micron := 20000    -- Safe turret index axial Z on main spindle (>= 20mm)
  subSafeIndexMaxZ : Micron := -100000  -- Safe turret index axial Z on sub-spindle (<= -100mm)
  maxMachineRpm    : Rpm := 4000        -- Machine spindle max RPM limit
  keepOuts         : List KeepOutBox := []
  deriving Repr, DecidableEq

def defaultMillTurnConfig : MillTurnConfig := {}

structure MillTurnState where
  mode           : MillTurnMode := .turning
  workSpindle    : WorkSpindle := .main
  motion         : MotionMode := .none
  planeMode      : PlaneMode := .g18XZ
  turnSpindleOn  : Bool := false
  liveSpindleOn  : Bool := false
  cssG96Active   : Bool := false
  g50Clamped     : Bool := false
  g50MaxRpm      : Rpm := 0
  twpActive      : Bool := false
  polarActive    : Bool := false
  cannedActive   : Bool := false
  cannedKind     : CannedKind := .none
  cannedZ        : Micron := 0
  tnrc           : CompMode := .offG40
  atSafeHome     : Bool := true
  curX           : Micron := 150000
  curY           : Micron := 0
  curZ           : Micron := 50000
  curB           : MilliDeg := 0
  curC           : MilliDeg := 0
  planeA         : MilliDeg := 0
  planeB         : MilliDeg := 0
  planeC         : MilliDeg := 0
  hasCenterPilot : Bool := false
  drilledHoles   : List (Micron × Micron × Micron × MilliDeg × MilliDeg × MilliDeg) := []
  programEnded   : Bool := false
  deriving Repr, DecidableEq

def initMillTurnState : MillTurnState := {}

def updateMtMotion (d : MillTurnDialect) (cur : MotionMode) (blk : MillTurnBlock) : MotionMode :=
  if blk.hasG 80 then .cannedOff
  else if blk.hasG 0 then .rapid
  else if blk.hasG 1 || blk.isThreadCycle d || blk.isCannedCycle || blk.hasG 74 then .linear
  else if blk.hasG 2 then .arcCW
  else if blk.hasG 3 then .arcCCW
  else cur

def updateMtTnrc (cur : CompMode) (blk : MillTurnBlock) : CompMode :=
  if blk.hasG 40 then .offG40
  else if blk.hasG 41 then .leftG41
  else if blk.hasG 42 then .rightG42
  else cur

/-- Independent single-block operational semantics for Mill-Turn controllers. -/
def stepMillTurn (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    MillTurnState :=
  let d := cfg.dialect
  let nextMode :=
    if blk.isEnterMillMode d then .cAxisMill
    else if blk.isEnterTurnMode d then .turning
    else st.mode
  let nextWorkSpindle :=
    match d with
    | .okumaMultus =>
      if blk.hasG 141 then .sub
      else if blk.hasG 140 then .main
      else st.workSpindle
    | .mazakIntegrex =>
      if blk.hasG 55 || blk.hasM 303 || blk.hasM 304 then .sub
      else if blk.hasG 54 then .main
      else st.workSpindle

  let nextTurnSpindle :=
    if blk.isTurnSpindleStop then false
    else if blk.isTurnSpindleStart then true
    else st.turnSpindleOn

  let nextLiveSpindle :=
    if blk.isLiveSpindleStop d || blk.hasM 6 then false
    else if blk.isLiveSpindleStart d then true
    else st.liveSpindleOn

  let (nextG50Clamped, nextG50Rpm) :=
    if blk.hasG 50 then
      match blk.s with
      | some rpm => (true, rpm)
      | none     => (st.g50Clamped, st.g50MaxRpm)
    else
      (st.g50Clamped, st.g50MaxRpm)

  let nextCss :=
    if blk.isEnterMillMode d || blk.hasG 97 then false
    else if blk.hasG 96 then true
    else st.cssG96Active

  let nextTwp :=
    if blk.isTwpOff then false
    else if blk.isTwpOn then true
    else st.twpActive

  let nextPolar :=
    if blk.isPolarOff then false
    else if blk.isPolarOn then true
    else st.polarActive

  let nextCanned :=
    if blk.hasG 80 || blk.hasM 6 then false
    else if blk.isCannedCycle || (nextMode == .cAxisMill && blk.hasG 74) then true
    else st.cannedActive
  let nextCannedKind :=
    if blk.hasG 80 || blk.hasM 6 || blk.isEnterMillMode d || blk.isEnterTurnMode d then CannedKind.none
    else if blk.isDrillCycle then CannedKind.drill
    else if (nextMode == .cAxisMill && blk.isCAxisTapCycle) ||
            (nextMode == .turning && blk.isTurnTapCycle) then CannedKind.tap
    else st.cannedKind
  let nextCannedZ :=
    if blk.isCannedCycle || (nextMode == .cAxisMill && blk.hasG 74) then blk.z.getD st.curZ
    else st.cannedZ

  let nextTnrc := updateMtTnrc st.tnrc blk
  let nextPlane := (lastPlaneMode blk.gCodes).getD st.planeMode
  let nextEnded := st.programEnded || blk.isProgramEnd d

  let nextMotion :=
    if blk.hasM 6 || blk.isEnterMillMode d || blk.isEnterTurnMode d then .none
    else if blk.isSafeHomeMove d then st.motion
    else updateMtMotion d st.motion blk

  let (nextX, nextY, nextZ, nextB, nextC, nextHome) :=
    if blk.isSafeHomeMove d then
      if blk.isSubWOnly then
        (st.curX, st.curY, st.curZ, st.curB, st.curC, st.atSafeHome)
      else
        (st.curX, st.curY, st.curZ, st.curB, st.curC, true)
    else if blk.isMotionBlock d then
      let nx := blk.x.getD st.curX
      let ny := blk.y.getD st.curY
      let nz := blk.z.getD st.curZ
      let nb := blk.b.getD st.curB
      let nc := blk.c.getD st.curC
      let home' := if blk.hasXyz then false else st.atSafeHome
      (nx, ny, nz, nb, nc, home')
    else
      (st.curX, st.curY, st.curZ, st.curB, st.curC, st.atSafeHome)

  let (nextPlaneA, nextPlaneB, nextPlaneC) :=
    if blk.isTwpOff || blk.isEnterTurnMode d then (0, 0, 0)
    else if blk.hasGSub 68 2 then (blk.i.getD 0, blk.j.getD 0, blk.k.getD 0)
    else if blk.oo88On then (0, blk.b.getD st.curB, blk.c.getD st.curC)
    else if blk.isMotionBlock d && blk.hasRotary then (0, blk.b.getD st.curB, blk.c.getD st.curC)
    else (st.planeA, st.planeB, st.planeC)

  let isTurnPilotDrill :=
    st.mode == .turning && blk.isMotionBlock d &&
    ((blk.hasG 74 && blk.z.isSome) || (updateMtMotion d st.motion blk == .linear && !blk.isTurnTapCycle && !blk.isThreadCycle d)) &&
    decide (blk.x.getD st.curX == 0) && decide (blk.z.getD st.curZ < cfg.stockFrontZ)
  let nextHasCenterPilot := st.hasCenterPilot || isTurnPilotDrill

  let nextDrilledHoles :=
    if st.mode == .cAxisMill && !blk.isSafeHomeMove d && !blk.isTwpOn && !blk.isTwpOff &&
       !blk.hasM 6 && !blk.isProgramEnd d && blk.isDrillCycle then
      let hx := blk.x.getD st.curX
      let hy := blk.y.getD st.curY
      let hz := blk.z.getD st.curZ
      st.drilledHoles ++ [(hx, hy, hz, st.planeA, st.planeB, st.planeC)]
    else if st.mode == .cAxisMill && !blk.isSafeHomeMove d && !blk.isTwpOn && !blk.isTwpOff &&
            !blk.hasM 6 && !blk.isProgramEnd d && !blk.isCannedCycle && !blk.hasG 74 &&
            st.cannedActive && !blk.hasG 80 && (blk.x.isSome || blk.y.isSome) &&
            st.cannedKind == .drill then
      let hx := blk.x.getD st.curX
      let hy := blk.y.getD st.curY
      st.drilledHoles ++ [(hx, hy, st.cannedZ, st.planeA, st.planeB, st.planeC)]
    else
      st.drilledHoles

  { mode           := nextMode
    workSpindle    := nextWorkSpindle
    motion         := nextMotion
    planeMode      := nextPlane
    turnSpindleOn  := nextTurnSpindle
    liveSpindleOn  := nextLiveSpindle
    cssG96Active   := nextCss
    g50Clamped     := nextG50Clamped
    g50MaxRpm      := nextG50Rpm
    twpActive      := nextTwp
    polarActive    := nextPolar
    cannedActive   := nextCanned
    cannedKind     := nextCannedKind
    cannedZ        := nextCannedZ
    tnrc           := nextTnrc
    atSafeHome     := nextHome
    curX           := nextX
    curY           := nextY
    curZ           := nextZ
    curB           := nextB
    curC           := nextC
    planeA         := nextPlaneA
    planeB         := nextPlaneB
    planeC         := nextPlaneC
    hasCenterPilot := nextHasCenterPilot
    drilledHoles   := nextDrilledHoles
    programEnded   := nextEnded }

structure MillTurnStepRecord where
  block : MillTurnBlock
  pre   : MillTurnState
  post  : MillTurnState
  deriving Repr, DecidableEq

def execMillTurnTrace (cfg : MillTurnConfig) (st : MillTurnState) :
    List MillTurnBlock → List MillTurnStepRecord
  | [] => []
  | b :: bs =>
    let st' := stepMillTurn cfg st b
    { block := b, pre := st, post := st' } :: execMillTurnTrace cfg st' bs

def execMillTurnState (cfg : MillTurnConfig) (st : MillTurnState) :
    List MillTurnBlock → MillTurnState
  | [] => st
  | b :: bs => execMillTurnState cfg (stepMillTurn cfg st b) bs

/-! ## 4. Independent Mathematical Safety Specifications (`Prop`) -/

/-- State invariant: turning spindle and live milling spindle are mutually exclusive,
    spindle/mode/CSS/TWP/polar flags remain consistent, and CSS is always G50-clamped. -/
def MillTurnStateInv (cfg : MillTurnConfig) (st : MillTurnState) : Prop :=
  ¬ (st.turnSpindleOn = true ∧ st.liveSpindleOn = true) ∧
  (st.mode = .cAxisMill → st.turnSpindleOn = false ∧ st.cssG96Active = false) ∧
  (st.mode = .turning → st.liveSpindleOn = false ∧ st.twpActive = false ∧ st.polarActive = false) ∧
  (st.cssG96Active = true → st.g50Clamped = true ∧ 0 < st.g50MaxRpm ∧ st.g50MaxRpm ≤ cfg.maxMachineRpm)

/-- Safe turret index envelope for turning tool changes (`Txxoo`). -/
def MillTurnSafeIndexEnvelope (cfg : MillTurnConfig) (st : MillTurnState) : Prop :=
  st.atSafeHome = true ∨
  st.curX ≥ cfg.safeIndexMinX ∨
  (st.workSpindle = .main ∧ st.curZ ≥ cfg.safeIndexMinZ) ∨
  (st.workSpindle = .sub ∧ st.curZ ≤ cfg.subSafeIndexMaxZ)

/-- Specification 1: Spindle & C-axis mode mutual exclusion. -/
def MillTurnSpindleMutexSafe (cfg : MillTurnConfig) (r : MillTurnStepRecord) : Prop :=
  let b := r.block
  let d := cfg.dialect
  let nextMode :=
    if b.isEnterMillMode d then MillTurnMode.cAxisMill
    else if b.isEnterTurnMode d then MillTurnMode.turning
    else r.pre.mode
  (b.isEnterMillMode d = true → r.pre.turnSpindleOn = false) ∧
  (b.isEnterTurnMode d = true →
    r.pre.liveSpindleOn = false ∧ r.pre.twpActive = false ∧ r.pre.polarActive = false) ∧
  (b.isTurnSpindleStart = true → nextMode = .turning ∧ r.pre.liveSpindleOn = false) ∧
  (b.isLiveSpindleStart d = true → nextMode = .cAxisMill ∧ r.pre.turnSpindleOn = false) ∧
  ((b.isTwpOn = true ∨ b.isPolarOn = true) → nextMode = .cAxisMill)

/-- Specification 2: CSS `G96` clamping & C-axis exclusivity & threading safety. -/
def MillTurnCssSafe (cfg : MillTurnConfig) (r : MillTurnStepRecord) : Prop :=
  let b := r.block
  let d := cfg.dialect
  let nextMode :=
    if b.isEnterMillMode d then MillTurnMode.cAxisMill
    else if b.isEnterTurnMode d then MillTurnMode.turning
    else r.pre.mode
  (b.hasG 50 = true →
    ∃ rpm, b.s = some rpm ∧ 0 < rpm ∧ rpm ≤ cfg.maxMachineRpm) ∧
  (b.hasG 96 = true →
    nextMode = .turning ∧
    r.post.g50Clamped = true ∧
    0 < r.post.g50MaxRpm ∧
    r.post.g50MaxRpm ≤ cfg.maxMachineRpm) ∧
  (b.isThreadCycle d = true → r.pre.cssG96Active = false)

/-- Specification 3: Safe turret indexing (`Txxoo`), milling `M06`, and chuck/stock rapid clearance. -/
def MillTurnTurretAndChuckSafe (cfg : MillTurnConfig) (r : MillTurnStepRecord) : Prop :=
  let b := r.block
  let d := cfg.dialect
  let pre := r.pre
  let nextMotion := updateMtMotion d pre.motion b
  let nextX := b.x.getD pre.curX
  let nextZ := b.z.getD pre.curZ
  (b.isTurretToolCall = true →
    MillTurnSafeIndexEnvelope cfg pre ∧
    pre.tnrc = .offG40 ∧
    pre.twpActive = false ∧
    pre.polarActive = false) ∧
  (b.hasM 6 = true →
    pre.atSafeHome = true ∧
    pre.twpActive = false ∧
    pre.polarActive = false ∧
    pre.cannedActive = false ∧
    pre.tnrc = .offG40) ∧
  (b.isMotionBlock d = true → pre.mode = .turning → b.hasXyz = true → nextMotion = .rapid →
    (pre.workSpindle = .main →
      nextZ > cfg.mainChuckJawZ ∧
      ∀ t : Rat, 0 ≤ t → t ≤ 1 → (cfg.mainChuckJawZ : Rat) < segCoord pre.curZ nextZ t) ∧
    (pre.workSpindle = .sub →
      nextZ < cfg.subChuckJawZ ∧
      ∀ t : Rat, 0 ≤ t → t ≤ 1 → segCoord pre.curZ nextZ t < (cfg.subChuckJawZ : Rat)) ∧
    outsideAllKeepOuts cfg.keepOuts nextX 0 nextZ ∧
    segmentClearsAllKeepOuts cfg.keepOuts pre.curX 0 pre.curZ nextX 0 nextZ ∧
    (pre.workSpindle = .main →
      nextZ ≠ pre.curZ →
      pre.curZ ≥ cfg.stockFrontZ →
      nextZ < cfg.stockFrontZ →
      nextX > cfg.stockOdDia ∨ pre.curX > cfg.stockOdDia))

/-- Specification 4: Clean mode cancellations at program end (`M30`/`M02`). -/
def MillTurnProgramEndClean (cfg : MillTurnConfig) (r : MillTurnStepRecord) : Prop :=
  r.block.isProgramEnd cfg.dialect = true →
    r.pre.twpActive = false ∧
    r.pre.polarActive = false ∧
    r.pre.cannedActive = false ∧
    r.pre.tnrc = .offG40 ∧
    r.pre.turnSpindleOn = false ∧
    r.pre.liveSpindleOn = false

/-- Specification 5: Linear & rotary (`B`/`C`) axis travel limits on every motion block. -/
def MillTurnTravelBoundsSafe (cfg : MillTurnConfig) (r : MillTurnStepRecord) : Prop :=
  let b := r.block
  let pre := r.pre
  let nextX := b.x.getD pre.curX
  let nextY := b.y.getD pre.curY
  let nextZ := b.z.getD pre.curZ
  let nextB := b.b.getD pre.curB
  let nextC := b.c.getD pre.curC
  b.isMotionBlock cfg.dialect = true →
    cfg.bounds.contains nextX nextY nextZ ∧
    cfg.rotBounds.contains 0 nextB nextC

/-- Specification 6 (Fail-Closed Gatekeeper): Every Mill-Turn block contains ONLY explicitly
    verified G-codes, fractional G-subcodes, M-codes, and approved probe macros. -/
def MillTurnFailClosed (r : MillTurnStepRecord) : Prop :=
  BlockFailClosed allowedMillTurnG allowedMillTurnGSub allowedMillTurnM
    r.block.unknownCmds r.block.gCodes r.block.gSubCodes r.block.mCodes r.block.p

/-- Whether a mill-turn block is a `G17` XY circular/helical milling arc in C-axis mode
    (non-polar, so `X`/`Y`/`I`/`J` are Cartesian XY without lathe diameter-vs-radius ambiguity). -/
def isMtCAxisArcIJ (d : MillTurnDialect) (st : MillTurnState) (blk : MillTurnBlock) : Bool :=
  let mot := updateMtMotion d st.motion blk
  let plane' := (lastPlaneMode blk.gCodes).getD st.planeMode
  !blk.isSafeHomeMove d && !blk.isTwpOn && !blk.isTwpOff &&
  !blk.hasM 6 && !blk.isProgramEnd d && !blk.hasGSub 53 1 &&
  !blk.hasG 65 && !blk.isSubWOnly && !blk.hasG 50 &&
  st.mode == .cAxisMill && !st.polarActive &&
  (mot == .arcCW || mot == .arcCCW) && plane' == .g17XY && blk.hasIJ

/-- Specification 7 (Mill-Turn C-Axis Milling `G17` Arc Consistency & Degenerate-Chord Rejection):
    Every `G17` XY `I`/`J` arc in C-axis milling mode satisfies exact radial consistency within 50 um,
    and every non-helical arc is NOT a degenerate near-zero-chord (`0 < chord <= 20 um`, `R >= 100 um`) sweep. -/
def MillTurnArcSafe (cfg : MillTurnConfig) (r : MillTurnStepRecord) : Prop :=
  isMtCAxisArcIJ cfg.dialect r.pre r.block = true →
    let nextX := r.block.x.getD r.pre.curX
    let nextY := r.block.y.getD r.pre.curY
    let nextZ := r.block.z.getD r.pre.curZ
    let iOff := r.block.i.getD 0
    let jOff := r.block.j.getD 0
    ArcConsistentProp r.pre.curX r.pre.curY nextX nextY iOff jOff arcConsistencyTol ∧
    (nextZ = r.pre.curZ → DegenerateArcSafeProp r.pre.curX r.pre.curY nextX nextY iOff jOff)

/-- Specification 8 (Mill-Turn Tap-Before-Drill Prerequisite):
    1. In `turning` mode, centerline tapping (`G84`/`G284`/`G274`) requires `hasCenterPilot = true`.
    2. In `cAxisMill` mode, live-tool tapping (`G84`/`G74`/`G284`/`G274` or modal tap continuation)
       requires a previously drilled matching hole on the SAME active `(planeA, planeB, planeC)` plane. -/
def MillTurnTapBeforeDrillSafe (cfg : MillTurnConfig) (r : MillTurnStepRecord) : Prop :=
  let blk := r.block
  let pre := r.pre
  let d := cfg.dialect
  let tx := blk.x.getD pre.curX
  let ty := blk.y.getD pre.curY
  let tz := blk.z.getD pre.curZ
  (pre.mode = .turning → blk.isMotionBlock d = true → blk.isTurnTapCycle = true →
    pre.hasCenterPilot = true) ∧
  (pre.mode = .cAxisMill → blk.isSafeHomeMove d = false → blk.isTwpOn = false → blk.isTwpOff = false →
    blk.hasM 6 = false → blk.isProgramEnd d = false → blk.isCAxisTapCycle = true →
    hasPriorMill5Hole pre.drilledHoles tx ty tz pre.planeA pre.planeB pre.planeC) ∧
  (pre.mode = .cAxisMill → blk.isSafeHomeMove d = false → blk.isTwpOn = false → blk.isTwpOff = false →
    blk.hasM 6 = false → blk.isProgramEnd d = false → blk.isCannedCycle = false → blk.hasG 74 = false →
    pre.cannedActive = true → blk.hasG 80 = false → (blk.x.isSome || blk.y.isSome) = true →
    pre.cannedKind = .tap →
    hasPriorMill5Hole pre.drilledHoles tx ty pre.cannedZ pre.planeA pre.planeB pre.planeC)

/-- Combined per-step Mill-Turn safety invariant (including preserved `MillTurnStateInv`). -/
def MillTurnStepSafe (cfg : MillTurnConfig) (r : MillTurnStepRecord) : Prop :=
  MillTurnSpindleMutexSafe cfg r ∧
  MillTurnCssSafe cfg r ∧
  MillTurnTurretAndChuckSafe cfg r ∧
  MillTurnProgramEndClean cfg r ∧
  MillTurnTravelBoundsSafe cfg r ∧
  MillTurnFailClosed r ∧
  MillTurnArcSafe cfg r ∧
  MillTurnTapBeforeDrillSafe cfg r ∧
  MillTurnStateInv cfg r.post

/-! ## 5. Executable Mill-Turn Safety Checker -/

def requireMT (cond : Bool) (v : MillTurnViolation) : Except MillTurnViolation Unit :=
  if cond then .ok () else .error v

private theorem requireMT_eq_ok {c : Bool} {v : MillTurnViolation}
    (h : requireMT c v = .ok ()) : c = true := by
  cases c with
  | false => simp [requireMT] at h
  | true => rfl

private theorem bind_requireMT_ok {α : Type} {c : Bool} {v : MillTurnViolation}
    {k : Unit → Except MillTurnViolation α} {res : α}
    (h : (requireMT c v >>= k) = .ok res) :
    c = true ∧ k () = .ok res := by
  cases c with
  | false => simp [requireMT, Bind.bind, Except.bind] at h
  | true =>
    simp [requireMT, Bind.bind, Except.bind] at h
    exact ⟨rfl, h⟩

private theorem bind_unitMT_ok {α : Type} {m : Except MillTurnViolation Unit}
    {k : Unit → Except MillTurnViolation α} {res : α}
    (h : (m >>= k) = .ok res) :
    m = .ok () ∧ k () = .ok res := by
  cases m with
  | error e => simp [Bind.bind, Except.bind] at h
  | ok u => cases u; simp [Bind.bind, Except.bind] at h; exact ⟨rfl, h⟩

def guardMtG50 (cfg : MillTurnConfig) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if blk.hasG 50 then
    match blk.s with
    | some rpm =>
      requireMT (decide (0 < rpm) && decide (rpm ≤ cfg.maxMachineRpm))
        { lineNo := blk.lineNo, kind := .invalidG50Rpm
          detail := s!"G50 S{rpm} is out of valid machine RPM range (1..{cfg.maxMachineRpm})." }
    | none =>
      throw { lineNo := blk.lineNo, kind := .invalidG50Rpm
              detail := "G50 spindle clamp block is missing a positive S<max_rpm> word." }

def guardMtCss (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let d := cfg.dialect
  let nextMode :=
    if blk.isEnterMillMode d then MillTurnMode.cAxisMill
    else if blk.isEnterTurnMode d then MillTurnMode.turning
    else st.mode
  let st' := stepMillTurn cfg st blk
  if blk.hasG 96 then
    requireMT (nextMode == .turning)
      { lineNo := blk.lineNo, kind := .cssG96InMillMode
        detail := "Constant surface speed G96 is FORBIDDEN in C-axis / live-tool milling mode!" }
    requireMT (st'.g50Clamped && decide (0 < st'.g50MaxRpm) && decide (st'.g50MaxRpm ≤ cfg.maxMachineRpm))
      { lineNo := blk.lineNo, kind := .cssG96WithoutG50Clamp
        detail := "Constant surface speed G96 activated without a valid prior G50 S<max_rpm> clamp!" }

def guardMtThread (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if blk.isThreadCycle cfg.dialect then
    requireMT (!st.cssG96Active)
      { lineNo := blk.lineNo, kind := .threadingInCssG96
        detail := "Synchronized threading cycle (G92/G76/G71) commanded in G96 CSS mode instead of G97 constant RPM!" }

def guardMtTurretCall (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if blk.isTurretToolCall then
    let safeEnvB :=
      st.atSafeHome ||
      decide (st.curX ≥ cfg.safeIndexMinX) ||
      (st.workSpindle == .main && decide (st.curZ ≥ cfg.safeIndexMinZ)) ||
      (st.workSpindle == .sub && decide (st.curZ ≤ cfg.subSafeIndexMaxZ))
    requireMT safeEnvB
      { lineNo := blk.lineNo, kind := .unsafeTurretIndex
        detail := s!"Turning turret index T commanded inside unsafe envelope (X={st.curX}um, Z={st.curZ}um)." }
    requireMT (st.tnrc == .offG40)
      { lineNo := blk.lineNo, kind := .toolChangeWithTnrc
        detail := "Turning turret index T commanded while G41/G42 TNRC is still active (missing G40)." }
    requireMT (!st.twpActive)
      { lineNo := blk.lineNo, kind := .toolChangeWithTwp
        detail := "Turret index T commanded while tilted work plane is still active." }
    requireMT (!st.polarActive)
      { lineNo := blk.lineNo, kind := .toolChangeWithPolar
        detail := "Turret index T commanded while G12.1 polar interpolation is still active (missing G13.1)." }

def guardMtM06 (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if blk.hasM 6 then
    requireMT st.atSafeHome
      { lineNo := blk.lineNo, kind := .toolChangeWithoutHome
        detail := "Milling tool change M06 commanded without prior safe machine-home retract (G28/G30)." }
    requireMT (!st.twpActive)
      { lineNo := blk.lineNo, kind := .toolChangeWithTwp
        detail := "Milling tool change M06 commanded while tilted work plane (G68.2/OO88) is active." }
    requireMT (!st.polarActive)
      { lineNo := blk.lineNo, kind := .toolChangeWithPolar
        detail := "Milling tool change M06 commanded while G12.1 polar interpolation is active (missing G13.1)." }
    requireMT (!st.cannedActive)
      { lineNo := blk.lineNo, kind := .toolChangeWithCannedCycle
        detail := "Milling tool change M06 commanded while a canned cycle is active (missing G80)." }
    requireMT (st.tnrc == .offG40)
      { lineNo := blk.lineNo, kind := .toolChangeWithTnrc
        detail := "Milling tool change M06 commanded while G41/G42 cutter comp is active (missing G40)." }

def guardMtProgramEnd (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if blk.isProgramEnd cfg.dialect then
    requireMT (!st.twpActive)
      { lineNo := blk.lineNo, kind := .twpActiveAtProgramEnd
        detail := "Mill-turn program ended with tilted work plane (G68.2/OO88) still active!" }
    requireMT (!st.polarActive)
      { lineNo := blk.lineNo, kind := .polarActiveAtProgramEnd
        detail := "Mill-turn program ended with polar interpolation (G12.1) still active (missing G13.1)!" }
    requireMT (!st.cannedActive)
      { lineNo := blk.lineNo, kind := .cannedCycleActiveAtEnd
        detail := "Mill-turn program ended with canned cycle still active (missing G80)!" }
    requireMT (st.tnrc == .offG40)
      { lineNo := blk.lineNo, kind := .tnrcActiveAtProgramEnd
        detail := "Mill-turn program ended with G41/G42 cutter/nose radius comp still active (missing G40)!" }
    requireMT (!st.turnSpindleOn && !st.liveSpindleOn)
      { lineNo := blk.lineNo, kind := .spindleRunningAtProgramEnd
        detail := "Mill-turn program ended with turning or live milling spindle still running (missing M05/M305/M205/M12)!" }

def guardMtTravel (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if blk.isMotionBlock cfg.dialect then
    let nextX := blk.x.getD st.curX
    let nextY := blk.y.getD st.curY
    let nextZ := blk.z.getD st.curZ
    let nextB := blk.b.getD st.curB
    let nextC := blk.c.getD st.curC
    requireMT (cfg.bounds.containsB nextX nextY nextZ)
      { lineNo := blk.lineNo, kind := .linearTravelExceeded
        detail := s!"Mill-turn linear target (X={nextX}um, Y={nextY}um, Z={nextZ}um) exceeds machine travel limits." }
    requireMT (cfg.rotBounds.containsB 0 nextB nextC)
      { lineNo := blk.lineNo, kind := .rotaryLimitExceeded
        detail := s!"Mill-turn rotary target (B={nextB}mdeg, C={nextC}mdeg) exceeds machine B/C limits." }

-- Split guards for clean proof decomposition without do-join-points:
def guardMtEnterMill (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if blk.isEnterMillMode cfg.dialect then
    requireMT (!st.turnSpindleOn)
      { lineNo := blk.lineNo, kind := .enterMillWithTurnSpindleRunning
        detail := "Cannot engage C-axis / milling mode (M200/M110) while turning spindle is still running (emit M05/M305 first)." }

def guardMtEnterTurn (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if blk.isEnterTurnMode cfg.dialect then
    requireMT (!st.liveSpindleOn)
      { lineNo := blk.lineNo, kind := .enterTurnWithLiveSpindleRunning
        detail := "Cannot switch to turning mode (M202/M109) while live milling spindle is running (emit M205/M12 first)." }
    requireMT (!st.twpActive && !st.polarActive)
      { lineNo := blk.lineNo, kind := .enterTurnWithTwpOrPolarActive
        detail := "Cannot switch to turning mode (M202/M109) while tilted work plane (G68.2) or polar mode (G12.1) is active." }

def guardMtTurnSpindleStart (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let d := cfg.dialect
  let nextMode :=
    if blk.isEnterMillMode d then MillTurnMode.cAxisMill
    else if blk.isEnterTurnMode d then MillTurnMode.turning
    else st.mode
  if blk.isTurnSpindleStart then
    requireMT (nextMode == .turning && !st.liveSpindleOn)
      { lineNo := blk.lineNo, kind := .turnSpindleInMillMode
        detail := "Main/sub turning spindle (M03/M04/M303/M304) commanded while in C-axis milling mode or while live spindle is running!" }

def guardMtLiveSpindleStart (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let d := cfg.dialect
  let nextMode :=
    if blk.isEnterMillMode d then MillTurnMode.cAxisMill
    else if blk.isEnterTurnMode d then MillTurnMode.turning
    else st.mode
  if blk.isLiveSpindleStart d then
    requireMT (nextMode == .cAxisMill && !st.turnSpindleOn)
      { lineNo := blk.lineNo, kind := .liveSpindleInTurnMode
        detail := "Live milling spindle (M203/M13/M14) commanded while in turning mode or while turning spindle is running!" }

def guardMtTwpPolarMode (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let d := cfg.dialect
  let nextMode :=
    if blk.isEnterMillMode d then MillTurnMode.cAxisMill
    else if blk.isEnterTurnMode d then MillTurnMode.turning
    else st.mode
  if blk.isTwpOn || blk.isPolarOn then
    requireMT (nextMode == .cAxisMill)
      { lineNo := blk.lineNo, kind := .twpOrPolarInTurnMode
        detail := "Tilted work plane (G68.2/OO88) or polar interpolation (G12.1) commanded while in turning mode." }

def guardMtFailClosed (blk : MillTurnBlock) : Except MillTurnViolation Unit := do
  match findDisallowedCommand allowedMillTurnG allowedMillTurnGSub allowedMillTurnM
          blk.unknownCmds blk.gCodes blk.gSubCodes blk.mCodes blk.p with
  | some badCmd =>
    throw { lineNo := blk.lineNo, kind := .unrecognizedCommand badCmd
            detail := s!"Fail-closed gatekeeper rejected unrecognized/unverified mill-turn command '{badCmd}'." }
  | none => pure ()

def guardMtRapidMainChuck (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let nextMotion := updateMtMotion cfg.dialect st.motion blk
  if blk.isMotionBlock cfg.dialect && st.mode == .turning && blk.hasXyz &&
     nextMotion == .rapid && st.workSpindle == .main then
    let nextZ := blk.z.getD st.curZ
    requireMT (decide (st.curZ > cfg.mainChuckJawZ) && decide (nextZ > cfg.mainChuckJawZ))
      { lineNo := blk.lineNo, kind := .rapidIntoMainChuck
        detail := s!"Turning rapid G00 segment Z={st.curZ}->{nextZ}um enters main chuck keep-out zone (Z <= jaw face {cfg.mainChuckJawZ}um)!" }

def guardMtRapidSubChuck (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let nextMotion := updateMtMotion cfg.dialect st.motion blk
  if blk.isMotionBlock cfg.dialect && st.mode == .turning && blk.hasXyz &&
     nextMotion == .rapid && st.workSpindle == .sub then
    let nextZ := blk.z.getD st.curZ
    requireMT (decide (st.curZ < cfg.subChuckJawZ) && decide (nextZ < cfg.subChuckJawZ))
      { lineNo := blk.lineNo, kind := .rapidIntoSubChuck
        detail := s!"Sub-spindle turning rapid G00 segment Z={st.curZ}->{nextZ}um enters sub-chuck keep-out zone (Z >= jaw face {cfg.subChuckJawZ}um)!" }

def guardMtRapidKeepOut (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let nextMotion := updateMtMotion cfg.dialect st.motion blk
  if blk.isMotionBlock cfg.dialect && st.mode == .turning && blk.hasXyz && nextMotion == .rapid then
    let nextX := blk.x.getD st.curX
    let nextZ := blk.z.getD st.curZ
    match findSegmentKeepOutCollision cfg.keepOuts st.curX 0 st.curZ nextX 0 nextZ with
    | some boxName =>
      throw { lineNo := blk.lineNo, kind := .rapidIntoKeepOut boxName
              detail := s!"Turning rapid G00 segment ({st.curX}um, {st.curZ}um) -> ({nextX}um, {nextZ}um) intersects keep-out box '{boxName}'." }
    | none => pure ()

def guardMtRapidStockPlunge (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let nextMotion := updateMtMotion cfg.dialect st.motion blk
  let nextX := blk.x.getD st.curX
  let nextZ := blk.z.getD st.curZ
  if blk.isMotionBlock cfg.dialect && st.mode == .turning && blk.hasXyz &&
     nextMotion == .rapid && st.workSpindle == .main &&
     decide (nextZ ≠ st.curZ) && decide (st.curZ ≥ cfg.stockFrontZ) && decide (nextZ < cfg.stockFrontZ) then
    requireMT (decide (nextX > cfg.stockOdDia) || decide (st.curX > cfg.stockOdDia))
      { lineNo := blk.lineNo, kind := .rapidAxialPlungeIntoStock
        detail := s!"Turning rapid G00 plunges axially into uncut bar stock (X={nextX}um <= OD {cfg.stockOdDia}um, Z={nextZ}um)." }

def guardMtArc (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  if isMtCAxisArcIJ cfg.dialect st blk then
    let nextX := blk.x.getD st.curX
    let nextY := blk.y.getD st.curY
    let nextZ := blk.z.getD st.curZ
    let iOff := blk.i.getD 0
    let jOff := blk.j.getD 0
    requireMT (arcConsistentIntB st.curX st.curY nextX nextY iOff jOff arcConsistencyTol)
      { lineNo := blk.lineNo, kind := .arcGeometryInconsistent
        detail := s!"Mill-turn C-axis G17 arc geometry inconsistent: ({st.curX},{st.curY}) -> ({nextX},{nextY}) with I={iOff}, J={jOff} exceeds {arcConsistencyTol}um radial tolerance." }
    requireMT (!(nextZ == st.curZ) || !degenerateArcIntB st.curX st.curY nextX nextY iOff jOff)
      { lineNo := blk.lineNo, kind := .degenerateFullCircleArc
        detail := s!"Mill-turn C-axis degenerate near-zero-chord non-helical G02/G03 arc ({st.curX},{st.curY}) -> ({nextX},{nextY}) with I={iOff}, J={jOff} risks unintended 360-deg sweep." }

def guardMtTapBeforeDrill (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation Unit := do
  let d := cfg.dialect
  let tx := blk.x.getD st.curX
  let ty := blk.y.getD st.curY
  let tz := blk.z.getD st.curZ
  requireMT (!(st.mode == .turning && blk.isMotionBlock d && blk.isTurnTapCycle) || st.hasCenterPilot)
    { lineNo := blk.lineNo, kind := .tapWithoutPriorDrill
      detail := "Mill-turn centerline tapping cycle (G84/G284/G274) commanded in turning mode without a prior drilled center pilot hole." }
  requireMT (!(st.mode == .cAxisMill && !blk.isSafeHomeMove d && !blk.isTwpOn && !blk.isTwpOff &&
               !blk.hasM 6 && !blk.isProgramEnd d && blk.isCAxisTapCycle) ||
    hasPriorMill5HoleB st.drilledHoles tx ty tz st.planeA st.planeB st.planeC)
    { lineNo := blk.lineNo, kind := .tapWithoutPriorDrill
      detail := s!"Mill-turn C-axis tapping cycle at ({tx}um,{ty}um,Z={tz}um) on plane ({st.planeA},{st.planeB},{st.planeC}) has no matching prior drilled hole." }
  requireMT (!(st.mode == .cAxisMill && !blk.isSafeHomeMove d && !blk.isTwpOn && !blk.isTwpOff &&
               !blk.hasM 6 && !blk.isProgramEnd d && !blk.isCannedCycle && !blk.hasG 74 &&
               st.cannedActive && !blk.hasG 80 && (blk.x.isSome || blk.y.isSome) &&
               st.cannedKind == .tap) ||
    hasPriorMill5HoleB st.drilledHoles tx ty st.cannedZ st.planeA st.planeB st.planeC)
    { lineNo := blk.lineNo, kind := .tapWithoutPriorDrill
      detail := s!"Mill-turn C-axis modal tapping hole at ({tx}um,{ty}um,Z={st.cannedZ}um) has no matching prior drilled hole." }

/-- Check one Mill-Turn block against all safety invariants using sequential non-shadowed guards. -/
def checkMillTurnBlock (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock) :
    Except MillTurnViolation MillTurnState := do
  guardMtFailClosed blk
  guardMtEnterMill cfg st blk
  guardMtEnterTurn cfg st blk
  guardMtTurnSpindleStart cfg st blk
  guardMtLiveSpindleStart cfg st blk
  guardMtTwpPolarMode cfg st blk
  guardMtG50 cfg blk
  guardMtCss cfg st blk
  guardMtThread cfg st blk
  guardMtTurretCall cfg st blk
  guardMtM06 st blk
  guardMtRapidMainChuck cfg st blk
  guardMtRapidSubChuck cfg st blk
  guardMtRapidKeepOut cfg st blk
  guardMtRapidStockPlunge cfg st blk
  guardMtProgramEnd cfg st blk
  guardMtTravel cfg st blk
  guardMtArc cfg st blk
  guardMtTapBeforeDrill cfg st blk
  pure (stepMillTurn cfg st blk)

def checkMillTurnBlocks (cfg : MillTurnConfig) (st : MillTurnState) :
    List MillTurnBlock → Except MillTurnViolation MillTurnState
  | [] => .ok st
  | b :: bs => do
    let st' ← checkMillTurnBlock cfg st b
    checkMillTurnBlocks cfg st' bs

def checkMillTurnProgram (cfg : MillTurnConfig) (prog : List MillTurnBlock) :
    MillTurnCheckResult :=
  match checkMillTurnBlocks cfg initMillTurnState prog with
  | .error v => .reject v
  | .ok finalSt =>
    if !finalSt.programEnded then
      .reject { lineNo := match prog.getLast? with | some b => b.lineNo | none => 1
                kind := .missingProgramEnd
                detail := "Mill-turn program does not contain a terminating M30 (or Okuma M02) block." }
    else
      .accept prog.length

/-! ## 6. Machine-Checked Soundness Proofs -/

private theorem initMillTurnState_inv (cfg : MillTurnConfig) :
    MillTurnStateInv cfg initMillTurnState := by
  simp [MillTurnStateInv, initMillTurnState]

private theorem guardMtEnterMill_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtEnterMill cfg st blk = .ok ()) :
    blk.isEnterMillMode cfg.dialect = true → st.turnSpindleOn = false := by
  intro hm
  unfold guardMtEnterMill at hok
  simp only [hm, ↓reduceIte] at hok
  have h := requireMT_eq_ok hok
  simp only [Bool.not_eq_true'] at h
  exact h

private theorem guardMtEnterTurn_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtEnterTurn cfg st blk = .ok ()) :
    blk.isEnterTurnMode cfg.dialect = true →
      st.liveSpindleOn = false ∧ st.twpActive = false ∧ st.polarActive = false := by
  intro ht
  unfold guardMtEnterTurn at hok
  simp only [ht, ↓reduceIte] at hok
  have ⟨h1, r1⟩ := bind_requireMT_ok hok
  have h2 := requireMT_eq_ok r1
  simp only [Bool.and_eq_true, Bool.not_eq_true'] at h1 h2
  exact ⟨h1, h2.1, h2.2⟩

private theorem guardMtTurnSpindleStart_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtTurnSpindleStart cfg st blk = .ok ()) :
    blk.isTurnSpindleStart = true →
      (if blk.isEnterMillMode cfg.dialect then MillTurnMode.cAxisMill
       else if blk.isEnterTurnMode cfg.dialect then MillTurnMode.turning
       else st.mode) = .turning ∧ st.liveSpindleOn = false := by
  intro hs
  unfold guardMtTurnSpindleStart at hok
  dsimp only at hok
  simp only [hs, ↓reduceIte] at hok
  have h := requireMT_eq_ok hok
  simp only [Bool.and_eq_true, beq_iff_eq, Bool.not_eq_true'] at h
  exact h

private theorem guardMtLiveSpindleStart_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtLiveSpindleStart cfg st blk = .ok ()) :
    blk.isLiveSpindleStart cfg.dialect = true →
      (if blk.isEnterMillMode cfg.dialect then MillTurnMode.cAxisMill
       else if blk.isEnterTurnMode cfg.dialect then MillTurnMode.turning
       else st.mode) = .cAxisMill ∧ st.turnSpindleOn = false := by
  intro hs
  unfold guardMtLiveSpindleStart at hok
  dsimp only at hok
  simp only [hs, ↓reduceIte] at hok
  have h := requireMT_eq_ok hok
  simp only [Bool.and_eq_true, beq_iff_eq, Bool.not_eq_true'] at h
  exact h

private theorem guardMtTwpPolarMode_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtTwpPolarMode cfg st blk = .ok ()) :
    (blk.isTwpOn = true ∨ blk.isPolarOn = true) →
      (if blk.isEnterMillMode cfg.dialect then MillTurnMode.cAxisMill
       else if blk.isEnterTurnMode cfg.dialect then MillTurnMode.turning
       else st.mode) = .cAxisMill := by
  intro hp
  unfold guardMtTwpPolarMode at hok
  dsimp only at hok
  have hc : (blk.isTwpOn || blk.isPolarOn) = true := by
    rcases hp with h | h <;> simp [h]
  simp only [hc, ↓reduceIte] at hok
  have h := requireMT_eq_ok hok
  simp only [beq_iff_eq] at h
  exact h

private theorem guardMtG50_sound (cfg : MillTurnConfig) (blk : MillTurnBlock)
    (hok : guardMtG50 cfg blk = .ok ()) :
    blk.hasG 50 = true → ∃ rpm, blk.s = some rpm ∧ 0 < rpm ∧ rpm ≤ cfg.maxMachineRpm := by
  intro h50
  unfold guardMtG50 at hok
  simp only [h50, ↓reduceIte] at hok
  cases hs : blk.s with
  | none =>
    rw [hs] at hok
    simp [throw] at hok
  | some rpm =>
    rw [hs] at hok
    have h := requireMT_eq_ok hok
    simp only [Bool.and_eq_true, decide_eq_true_eq] at h
    exact ⟨rpm, rfl, h.1, h.2⟩

private theorem guardMtCss_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtCss cfg st blk = .ok ()) :
    blk.hasG 96 = true →
      (if blk.isEnterMillMode cfg.dialect then MillTurnMode.cAxisMill
       else if blk.isEnterTurnMode cfg.dialect then MillTurnMode.turning
       else st.mode) = .turning ∧
      (stepMillTurn cfg st blk).g50Clamped = true ∧
      0 < (stepMillTurn cfg st blk).g50MaxRpm ∧
      (stepMillTurn cfg st blk).g50MaxRpm ≤ cfg.maxMachineRpm := by
  intro h96
  unfold guardMtCss at hok
  dsimp only at hok
  simp only [h96, ↓reduceIte] at hok
  have ⟨h1, r1⟩ := bind_requireMT_ok hok
  have h2 := requireMT_eq_ok r1
  simp only [beq_iff_eq, Bool.and_eq_true, decide_eq_true_eq] at h1 h2
  exact ⟨h1, h2.1.1, h2.1.2, h2.2⟩

private theorem guardMtThread_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtThread cfg st blk = .ok ()) :
    blk.isThreadCycle cfg.dialect = true → st.cssG96Active = false := by
  intro hth
  unfold guardMtThread at hok
  simp only [hth, ↓reduceIte] at hok
  have h := requireMT_eq_ok hok
  simp only [Bool.not_eq_true'] at h
  exact h

private theorem guardMtTurretCall_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtTurretCall cfg st blk = .ok ()) :
    blk.isTurretToolCall = true →
      MillTurnSafeIndexEnvelope cfg st ∧ st.tnrc = .offG40 ∧
      st.twpActive = false ∧ st.polarActive = false := by
  intro ht
  unfold guardMtTurretCall at hok
  simp only [ht, ↓reduceIte] at hok
  have ⟨h1, r1⟩ := bind_requireMT_ok hok
  have ⟨h2, r2⟩ := bind_requireMT_ok r1
  have ⟨h3, r3⟩ := bind_requireMT_ok r2
  have h4 := requireMT_eq_ok r3
  simp only [Bool.or_eq_true, Bool.and_eq_true, beq_iff_eq, decide_eq_true_eq, Bool.not_eq_true'] at h1 h2 h3 h4
  refine ⟨?_, h2, h3, h4⟩
  rcases h1 with ((ha | hb) | hc) | hd
  · exact Or.inl ha
  · exact Or.inr (Or.inl hb)
  · exact Or.inr (Or.inr (Or.inl hc))
  · exact Or.inr (Or.inr (Or.inr hd))

private theorem guardMtM06_sound (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtM06 st blk = .ok ()) :
    blk.hasM 6 = true →
      st.atSafeHome = true ∧ st.twpActive = false ∧ st.polarActive = false ∧
      st.cannedActive = false ∧ st.tnrc = .offG40 := by
  intro hm
  unfold guardMtM06 at hok
  simp only [hm, ↓reduceIte] at hok
  have ⟨h1, r1⟩ := bind_requireMT_ok hok
  have ⟨h2, r2⟩ := bind_requireMT_ok r1
  have ⟨h3, r3⟩ := bind_requireMT_ok r2
  have ⟨h4, r4⟩ := bind_requireMT_ok r3
  have h5 := requireMT_eq_ok r4
  simp only [Bool.not_eq_true', beq_iff_eq] at h2 h3 h4 h5
  exact ⟨h1, h2, h3, h4, h5⟩

private theorem guardMtProgramEnd_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtProgramEnd cfg st blk = .ok ()) :
    MillTurnProgramEndClean cfg { block := blk, pre := st, post := stepMillTurn cfg st blk } := by
  dsimp only [MillTurnProgramEndClean]
  intro hend
  unfold guardMtProgramEnd at hok
  simp only [hend, ↓reduceIte] at hok
  have ⟨h1, r1⟩ := bind_requireMT_ok hok
  have ⟨h2, r2⟩ := bind_requireMT_ok r1
  have ⟨h3, r3⟩ := bind_requireMT_ok r2
  have ⟨h4, r4⟩ := bind_requireMT_ok r3
  have h5 := requireMT_eq_ok r4
  simp only [Bool.and_eq_true, Bool.not_eq_true', beq_iff_eq] at h1 h2 h3 h4 h5
  exact ⟨h1, h2, h3, h4, h5.1, h5.2⟩

private theorem guardMtTravel_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtTravel cfg st blk = .ok ()) :
    MillTurnTravelBoundsSafe cfg { block := blk, pre := st, post := stepMillTurn cfg st blk } := by
  dsimp only [MillTurnTravelBoundsSafe]
  intro hmot
  unfold guardMtTravel at hok
  simp only [hmot, ↓reduceIte] at hok
  have ⟨h1, r1⟩ := bind_requireMT_ok hok
  have h2 := requireMT_eq_ok r1
  exact ⟨(AxisBounds.containsB_eq_true_iff _ _ _ _).mp h1,
         (RotaryBounds.containsB_eq_true_iff _ _ _ _).mp h2⟩

private theorem guardMtFailClosed_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtFailClosed blk = .ok ()) :
    MillTurnFailClosed { block := blk, pre := st, post := stepMillTurn cfg st blk } := by
  unfold guardMtFailClosed at hok
  cases hfc : findDisallowedCommand allowedMillTurnG allowedMillTurnGSub allowedMillTurnM
      blk.unknownCmds blk.gCodes blk.gSubCodes blk.mCodes blk.p with
  | some _ => rw [hfc] at hok; simp [throw] at hok
  | none => exact (findDisallowedCommand_eq_none_iff _ _ _ _ _ _ _ _).mp hfc

private theorem guardMtRapids_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hMain : guardMtRapidMainChuck cfg st blk = .ok ())
    (hSub : guardMtRapidSubChuck cfg st blk = .ok ())
    (hKo : guardMtRapidKeepOut cfg st blk = .ok ())
    (hPlunge : guardMtRapidStockPlunge cfg st blk = .ok ()) :
    blk.isMotionBlock cfg.dialect = true → st.mode = .turning → blk.hasXyz = true →
    updateMtMotion cfg.dialect st.motion blk = .rapid →
      (st.workSpindle = .main →
        blk.z.getD st.curZ > cfg.mainChuckJawZ ∧
        ∀ t : Rat, 0 ≤ t → t ≤ 1 → (cfg.mainChuckJawZ : Rat) < segCoord st.curZ (blk.z.getD st.curZ) t) ∧
      (st.workSpindle = .sub →
        blk.z.getD st.curZ < cfg.subChuckJawZ ∧
        ∀ t : Rat, 0 ≤ t → t ≤ 1 → segCoord st.curZ (blk.z.getD st.curZ) t < (cfg.subChuckJawZ : Rat)) ∧
      outsideAllKeepOuts cfg.keepOuts (blk.x.getD st.curX) 0 (blk.z.getD st.curZ) ∧
      segmentClearsAllKeepOuts cfg.keepOuts st.curX 0 st.curZ (blk.x.getD st.curX) 0 (blk.z.getD st.curZ) ∧
      (st.workSpindle = .main →
        blk.z.getD st.curZ ≠ st.curZ →
        st.curZ ≥ cfg.stockFrontZ →
        blk.z.getD st.curZ < cfg.stockFrontZ →
        blk.x.getD st.curX > cfg.stockOdDia ∨ st.curX > cfg.stockOdDia) := by
  intro hmot hturn hxyz hrap
  refine ⟨?_, ?_, ?_, ?_, ?_⟩
  · intro hsp
    unfold guardMtRapidMainChuck at hMain
    dsimp only at hMain
    have hc : (blk.isMotionBlock cfg.dialect && (st.mode == .turning) && blk.hasXyz &&
               (updateMtMotion cfg.dialect st.motion blk == .rapid) && (st.workSpindle == .main)) = true := by
      simp [hmot, hturn, hxyz, hrap, hsp]
    simp only [hc, ↓reduceIte] at hMain
    have h := requireMT_eq_ok hMain
    simp only [Bool.and_eq_true, decide_eq_true_eq] at h
    exact ⟨h.2, segment_clears_z_gt_of_endpoints st.curZ (blk.z.getD st.curZ) cfg.mainChuckJawZ h.1 h.2⟩
  · intro hsp
    unfold guardMtRapidSubChuck at hSub
    dsimp only at hSub
    have hc : (blk.isMotionBlock cfg.dialect && (st.mode == .turning) && blk.hasXyz &&
               (updateMtMotion cfg.dialect st.motion blk == .rapid) && (st.workSpindle == .sub)) = true := by
      simp [hmot, hturn, hxyz, hrap, hsp]
    simp only [hc, ↓reduceIte] at hSub
    have h := requireMT_eq_ok hSub
    simp only [Bool.and_eq_true, decide_eq_true_eq] at h
    exact ⟨h.2, segment_clears_z_lt_of_endpoints st.curZ (blk.z.getD st.curZ) cfg.subChuckJawZ h.1 h.2⟩
  · unfold guardMtRapidKeepOut at hKo
    dsimp only at hKo
    have hc : (blk.isMotionBlock cfg.dialect && (st.mode == .turning) && blk.hasXyz &&
               (updateMtMotion cfg.dialect st.motion blk == .rapid)) = true := by
      simp [hmot, hturn, hxyz, hrap]
    simp only [hc, ↓reduceIte] at hKo
    cases hk : findSegmentKeepOutCollision cfg.keepOuts st.curX 0 st.curZ
                 (blk.x.getD st.curX) 0 (blk.z.getD st.curZ) with
    | some nm => rw [hk] at hKo; simp [throw] at hKo
    | none =>
      have hseg := findSegmentKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ _ hk
      exact fun box hb => (box.segmentClears_implies_endpoints_outside _ _ _ _ _ _ (hseg box hb)).2
  · unfold guardMtRapidKeepOut at hKo
    dsimp only at hKo
    have hc : (blk.isMotionBlock cfg.dialect && (st.mode == .turning) && blk.hasXyz &&
               (updateMtMotion cfg.dialect st.motion blk == .rapid)) = true := by
      simp [hmot, hturn, hxyz, hrap]
    simp only [hc, ↓reduceIte] at hKo
    cases hk : findSegmentKeepOutCollision cfg.keepOuts st.curX 0 st.curZ
                 (blk.x.getD st.curX) 0 (blk.z.getD st.curZ) with
    | some nm => rw [hk] at hKo; simp [throw] at hKo
    | none => exact findSegmentKeepOutCollision_eq_none_implies_clears _ _ _ _ _ _ _ hk
  · intro hsp hne hge hlt
    unfold guardMtRapidStockPlunge at hPlunge
    dsimp only at hPlunge
    have hc : (blk.isMotionBlock cfg.dialect && (st.mode == .turning) && blk.hasXyz &&
               (updateMtMotion cfg.dialect st.motion blk == .rapid) && (st.workSpindle == .main) &&
               decide (blk.z.getD st.curZ ≠ st.curZ) && decide (st.curZ ≥ cfg.stockFrontZ) &&
               decide (blk.z.getD st.curZ < cfg.stockFrontZ)) = true := by
      simp [hmot, hturn, hxyz, hrap, hsp, hne, hge, hlt]
    simp only [hc, ↓reduceIte] at hPlunge
    have h := requireMT_eq_ok hPlunge
    simp only [Bool.or_eq_true, decide_eq_true_eq] at h
    exact h

/-- Inductive preservation of `MillTurnStateInv` across any accepted step. -/
private theorem stepMillTurn_preserves_inv (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hinv : MillTurnStateInv cfg st)
    (hMutex : MillTurnSpindleMutexSafe cfg { block := blk, pre := st, post := stepMillTurn cfg st blk })
    (hCss : MillTurnCssSafe cfg { block := blk, pre := st, post := stepMillTurn cfg st blk }) :
    MillTurnStateInv cfg (stepMillTurn cfg st blk) := by
  dsimp only [MillTurnStateInv, MillTurnSpindleMutexSafe, MillTurnCssSafe] at hinv hMutex hCss ⊢
  rcases hinv with ⟨hInvMutex, hInvMill, hInvTurn, hInvCss⟩
  rcases hMutex with ⟨hEnterM, hEnterT, hTurnStart, hLiveStart, hTwpPol⟩
  rcases hCss with ⟨hG50, hG96, _⟩
  let st' := stepMillTurn cfg st blk
  have hTurnEq : st'.turnSpindleOn =
      if blk.isTurnSpindleStop then false
      else if blk.isTurnSpindleStart then true
      else st.turnSpindleOn := rfl
  have hLiveEq : st'.liveSpindleOn =
      if blk.isLiveSpindleStop cfg.dialect || blk.hasM 6 then false
      else if blk.isLiveSpindleStart cfg.dialect then true
      else st.liveSpindleOn := rfl
  have hModeEq : st'.mode =
      if blk.isEnterMillMode cfg.dialect then MillTurnMode.cAxisMill
      else if blk.isEnterTurnMode cfg.dialect then MillTurnMode.turning
      else st.mode := rfl
  have hCssEq : st'.cssG96Active =
      if blk.isEnterMillMode cfg.dialect || blk.hasG 97 then false
      else if blk.hasG 96 then true
      else st.cssG96Active := rfl
  have hTwpEq : st'.twpActive =
      if blk.isTwpOff then false else if blk.isTwpOn then true else st.twpActive := rfl
  have hPolEq : st'.polarActive =
      if blk.isPolarOff then false else if blk.isPolarOn then true else st.polarActive := rfl
  -- Helper: mode = .cAxisMill → turnSpindleOn = false
  have hMillNoTurn : st'.mode = .cAxisMill → st'.turnSpindleOn = false := by
    intro hm
    rw [hTurnEq]
    by_cases hts : blk.isTurnSpindleStop = true
    · simp [hts]
    · simp only [hts, Bool.false_eq_true, ↓reduceIte]
      by_cases htstart : blk.isTurnSpindleStart = true
      · have hmd := (hTurnStart htstart).1
        rw [← hModeEq, hm] at hmd
        cases hmd
      · simp only [htstart, Bool.false_eq_true, ↓reduceIte]
        rw [hModeEq] at hm
        by_cases hem : blk.isEnterMillMode cfg.dialect = true
        · exact hEnterM hem
        · simp only [hem, Bool.false_eq_true, ↓reduceIte] at hm
          by_cases het : blk.isEnterTurnMode cfg.dialect = true
          · simp [het] at hm
          · simp only [het, Bool.false_eq_true, ↓reduceIte] at hm
            exact (hInvMill hm).1
  -- Helper: mode = .turning → liveSpindleOn = false
  have hTurnNoLive : st'.mode = .turning → st'.liveSpindleOn = false := by
    intro ht
    rw [hLiveEq]
    by_cases hls : (blk.isLiveSpindleStop cfg.dialect || blk.hasM 6) = true
    · simp [hls]
    · simp only [hls, Bool.false_eq_true, ↓reduceIte]
      by_cases hlstart : blk.isLiveSpindleStart cfg.dialect = true
      · have hmd := (hLiveStart hlstart).1
        rw [← hModeEq, ht] at hmd
        cases hmd
      · simp only [hlstart, Bool.false_eq_true, ↓reduceIte]
        rw [hModeEq] at ht
        by_cases hem : blk.isEnterMillMode cfg.dialect = true
        · simp [hem] at ht
        · simp only [hem, Bool.false_eq_true, ↓reduceIte] at ht
          by_cases het : blk.isEnterTurnMode cfg.dialect = true
          · exact (hEnterT het).1
          · simp only [het, Bool.false_eq_true, ↓reduceIte] at ht
            exact (hInvTurn ht).1
  refine ⟨?_, ?_, ?_, ?_⟩
  · -- 1. ¬ (st'.turnSpindleOn ∧ st'.liveSpindleOn)
    intro ⟨hT, hL⟩
    cases hm : st'.mode with
    | cAxisMill =>
      have := hMillNoTurn hm
      rw [this] at hT; cases hT
    | turning =>
      have := hTurnNoLive hm
      rw [this] at hL; cases hL
  · -- 2. st'.mode = .cAxisMill → turnSpindleOn = false ∧ cssG96Active = false
    intro hm
    refine ⟨hMillNoTurn hm, ?_⟩
    rw [hCssEq]
    by_cases hclr : (blk.isEnterMillMode cfg.dialect || blk.hasG 97) = true
    · simp [hclr]
    · simp only [hclr, Bool.false_eq_true, ↓reduceIte]
      by_cases h96 : blk.hasG 96 = true
      · have hmd := (hG96 h96).1
        rw [← hModeEq, hm] at hmd
        cases hmd
      · simp only [h96, Bool.false_eq_true, ↓reduceIte]
        rw [hModeEq] at hm
        by_cases hem : blk.isEnterMillMode cfg.dialect = true
        · exfalso; apply hclr; simp [hem]
        · simp only [hem, Bool.false_eq_true, ↓reduceIte] at hm
          by_cases het : blk.isEnterTurnMode cfg.dialect = true
          · simp [het] at hm
          · simp only [het, Bool.false_eq_true, ↓reduceIte] at hm
            exact (hInvMill hm).2
  · -- 3. st'.mode = .turning → liveSpindleOn = false ∧ twpActive = false ∧ polarActive = false
    intro ht
    refine ⟨hTurnNoLive ht, ?_, ?_⟩
    · rw [hTwpEq]
      by_cases hoff : blk.isTwpOff = true
      · simp [hoff]
      · simp only [hoff, Bool.false_eq_true, ↓reduceIte]
        by_cases hon : blk.isTwpOn = true
        · have hmd := hTwpPol (Or.inl hon)
          rw [← hModeEq, ht] at hmd
          cases hmd
        · simp only [hon, Bool.false_eq_true, ↓reduceIte]
          rw [hModeEq] at ht
          by_cases hem : blk.isEnterMillMode cfg.dialect = true
          · simp [hem] at ht
          · simp only [hem, Bool.false_eq_true, ↓reduceIte] at ht
            by_cases het : blk.isEnterTurnMode cfg.dialect = true
            · exact (hEnterT het).2.1
            · simp only [het, Bool.false_eq_true, ↓reduceIte] at ht
              exact (hInvTurn ht).2.1
    · rw [hPolEq]
      by_cases hoff : blk.isPolarOff = true
      · simp [hoff]
      · simp only [hoff, Bool.false_eq_true, ↓reduceIte]
        by_cases hon : blk.isPolarOn = true
        · have hmd := hTwpPol (Or.inr hon)
          rw [← hModeEq, ht] at hmd
          cases hmd
        · simp only [hon, Bool.false_eq_true, ↓reduceIte]
          rw [hModeEq] at ht
          by_cases hem : blk.isEnterMillMode cfg.dialect = true
          · simp [hem] at ht
          · simp only [hem, Bool.false_eq_true, ↓reduceIte] at ht
            by_cases het : blk.isEnterTurnMode cfg.dialect = true
            · exact (hEnterT het).2.2
            · simp only [het, Bool.false_eq_true, ↓reduceIte] at ht
              exact (hInvTurn ht).2.2
  · -- 4. st'.cssG96Active = true → g50Clamped ∧ 0 < g50MaxRpm ≤ maxMachineRpm
    intro hcss
    rw [hCssEq] at hcss
    by_cases hclr : (blk.isEnterMillMode cfg.dialect || blk.hasG 97) = true
    · simp [hclr] at hcss
    · simp only [hclr, Bool.false_eq_true, ↓reduceIte] at hcss
      by_cases h96 : blk.hasG 96 = true
      · exact (hG96 h96).2
      · simp only [h96, Bool.false_eq_true, ↓reduceIte] at hcss
        -- CSS persisted from previous state; check whether G50 updated g50MaxRpm
        by_cases h50 : blk.hasG 50 = true
        · rcases hG50 h50 with ⟨rpm, hs, hpos, hle⟩
          simp only [stepMillTurn, h50, ↓reduceIte, hs]
          exact ⟨trivial, hpos, hle⟩
        · simp only [stepMillTurn, h50, Bool.false_eq_true, ↓reduceIte]
          exact hInvCss hcss

private theorem guardMtArc_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtArc cfg st blk = .ok ()) :
    MillTurnArcSafe cfg { block := blk, pre := st, post := stepMillTurn cfg st blk } := by
  dsimp only [MillTurnArcSafe]
  intro harc
  unfold guardMtArc at hok
  simp only [harc, ↓reduceIte] at hok
  have ⟨hcons, hrest⟩ := bind_requireMT_ok hok
  have hdeg := requireMT_eq_ok hrest
  refine ⟨arcConsistentIntB_eq_true_implies_consistent _ _ _ _ _ _ _ (by unfold arcConsistencyTol; omega) hcons, ?_⟩
  intro hzeq
  have hzb : (blk.z.getD st.curZ == st.curZ) = true := beq_iff_eq.mpr hzeq
  simp only [hzb, Bool.not_true, Bool.false_or, Bool.not_eq_true'] at hdeg
  exact degenerateArcIntB_eq_false_implies_safe _ _ _ _ _ _ hdeg

private theorem guardMtTapBeforeDrill_sound (cfg : MillTurnConfig) (st : MillTurnState) (blk : MillTurnBlock)
    (hok : guardMtTapBeforeDrill cfg st blk = .ok ()) :
    MillTurnTapBeforeDrillSafe cfg { block := blk, pre := st, post := stepMillTurn cfg st blk } := by
  unfold guardMtTapBeforeDrill at hok
  dsimp only at hok
  have ⟨h1, r1⟩ := bind_requireMT_ok hok
  have ⟨h2, r2⟩ := bind_requireMT_ok r1
  have h3 := requireMT_eq_ok r2
  dsimp only [MillTurnTapBeforeDrillSafe]
  refine ⟨?_, ?_, ?_⟩
  · intro hmode hmot htap
    have hc : ((st.mode == .turning) && blk.isMotionBlock cfg.dialect && blk.isTurnTapCycle) = true := by
      simp [hmode, hmot, htap]
    simp only [hc, Bool.not_true, Bool.false_or] at h1
    exact h1
  · intro hmode hnh hnt1 hnt2 hnm6 hne htap
    have hc : ((st.mode == .cAxisMill) && !blk.isSafeHomeMove cfg.dialect && !blk.isTwpOn &&
               !blk.isTwpOff && !blk.hasM 6 && !blk.isProgramEnd cfg.dialect && blk.isCAxisTapCycle) = true := by
      simp [hmode, hnh, hnt1, hnt2, hnm6, hne, htap]
    simp only [hc, Bool.not_true, Bool.false_or] at h2
    exact (hasPriorMill5HoleB_eq_true_iff _ _ _ _ _ _ _).mp h2
  · intro hmode hnh hnt1 hnt2 hnm6 hne hnc hn74 hca hn80 hxy hkind
    have hc : ((st.mode == .cAxisMill) && !blk.isSafeHomeMove cfg.dialect && !blk.isTwpOn &&
               !blk.isTwpOff && !blk.hasM 6 && !blk.isProgramEnd cfg.dialect &&
               !blk.isCannedCycle && !blk.hasG 74 && st.cannedActive && !blk.hasG 80 &&
               (blk.x.isSome || blk.y.isSome) && (st.cannedKind == .tap)) = true := by
      simp [hmode, hnh, hnt1, hnt2, hnm6, hne, hnc, hn74, hca, hn80, hxy, hkind]
    simp only [hc, Bool.not_true, Bool.false_or] at h3
    exact (hasPriorMill5HoleB_eq_true_iff _ _ _ _ _ _ _).mp h3

private theorem checkMillTurnBlock_sound (cfg : MillTurnConfig) (st st' : MillTurnState) (blk : MillTurnBlock)
    (hinv : MillTurnStateInv cfg st)
    (hok : checkMillTurnBlock cfg st blk = .ok st') :
    st' = stepMillTurn cfg st blk ∧ MillTurnStepSafe cfg { block := blk, pre := st, post := st' } := by
  unfold checkMillTurnBlock at hok
  have ⟨h0, r0⟩ := bind_unitMT_ok hok
  have ⟨h1, r1⟩ := bind_unitMT_ok r0
  have ⟨h2, r2⟩ := bind_unitMT_ok r1
  have ⟨h3, r3⟩ := bind_unitMT_ok r2
  have ⟨h4, r4⟩ := bind_unitMT_ok r3
  have ⟨h5, r5⟩ := bind_unitMT_ok r4
  have ⟨h6, r6⟩ := bind_unitMT_ok r5
  have ⟨h7, r7⟩ := bind_unitMT_ok r6
  have ⟨h8, r8⟩ := bind_unitMT_ok r7
  have ⟨h9, r9⟩ := bind_unitMT_ok r8
  have ⟨h10, r10⟩ := bind_unitMT_ok r9
  have ⟨h11, r11⟩ := bind_unitMT_ok r10
  have ⟨h12, r12⟩ := bind_unitMT_ok r11
  have ⟨h13, r13⟩ := bind_unitMT_ok r12
  have ⟨h14, r14⟩ := bind_unitMT_ok r13
  have ⟨h15, r15⟩ := bind_unitMT_ok r14
  have ⟨h16, r16⟩ := bind_unitMT_ok r15
  have ⟨h17, r17⟩ := bind_unitMT_ok r16
  have ⟨h18, r18⟩ := bind_unitMT_ok r17
  simp only [Pure.pure, Except.pure, Except.ok.injEq] at r18
  subst r18
  have hMutex : MillTurnSpindleMutexSafe cfg { block := blk, pre := st, post := stepMillTurn cfg st blk } :=
    ⟨guardMtEnterMill_sound cfg st blk h1,
     guardMtEnterTurn_sound cfg st blk h2,
     guardMtTurnSpindleStart_sound cfg st blk h3,
     guardMtLiveSpindleStart_sound cfg st blk h4,
     guardMtTwpPolarMode_sound cfg st blk h5⟩
  have hCss : MillTurnCssSafe cfg { block := blk, pre := st, post := stepMillTurn cfg st blk } :=
    ⟨guardMtG50_sound cfg blk h6,
     guardMtCss_sound cfg st blk h7,
     guardMtThread_sound cfg st blk h8⟩
  have hTurretChuck : MillTurnTurretAndChuckSafe cfg { block := blk, pre := st, post := stepMillTurn cfg st blk } :=
    ⟨guardMtTurretCall_sound cfg st blk h9,
     guardMtM06_sound st blk h10,
     guardMtRapids_sound cfg st blk h11 h12 h13 h14⟩
  have hPostInv := stepMillTurn_preserves_inv cfg st blk hinv hMutex hCss
  exact ⟨rfl, hMutex, hCss, hTurretChuck,
         guardMtProgramEnd_sound cfg st blk h15,
         guardMtTravel_sound cfg st blk h16,
         guardMtFailClosed_sound cfg st blk h0,
         guardMtArc_sound cfg st blk h17,
         guardMtTapBeforeDrill_sound cfg st blk h18,
         hPostInv⟩

theorem checkMillTurnBlocks_sound (cfg : MillTurnConfig) (st finalSt : MillTurnState)
    (prog : List MillTurnBlock)
    (hinv : MillTurnStateInv cfg st)
    (hok : checkMillTurnBlocks cfg st prog = .ok finalSt) :
    finalSt = execMillTurnState cfg st prog ∧
    MillTurnStateInv cfg finalSt ∧
    ∀ r ∈ execMillTurnTrace cfg st prog, MillTurnStepSafe cfg r := by
  induction prog generalizing st with
  | nil =>
    simp only [checkMillTurnBlocks, Except.ok.injEq] at hok
    subst hok
    exact ⟨rfl, hinv, fun _ h => nomatch h⟩
  | cons b bs ih =>
    simp only [checkMillTurnBlocks, Bind.bind, Except.bind] at hok
    cases hstep : checkMillTurnBlock cfg st b with
    | error v => rw [hstep] at hok; cases hok
    | ok st1 =>
      rw [hstep] at hok
      have ⟨hst1, hsafe⟩ := checkMillTurnBlock_sound cfg st st1 b hinv hstep
      have hinv1 : MillTurnStateInv cfg st1 := hsafe.2.2.2.2.2.2.2.2
      have ⟨hfin, hfinInv, hrest⟩ := ih st1 hinv1 hok
      subst hst1
      refine ⟨hfin, hfinInv, ?_⟩
      intro r hr
      simp only [execMillTurnTrace, List.mem_cons] at hr
      rcases hr with rfl | hmem
      · exact hsafe
      · exact hrest r hmem

/-- Master Soundness Theorem for Mill-Turn:
    If `checkMillTurnProgram cfg prog = .accept n`, then EVERY step in the full execution
    trace satisfies all Mill-Turn safety invariants AND preserves `MillTurnStateInv`, and
    the program terminates cleanly with `M30`/`M02`. -/
theorem millturn_soundness_master (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    (∀ r ∈ execMillTurnTrace cfg initMillTurnState prog, MillTurnStepSafe cfg r) ∧
    MillTurnStateInv cfg (execMillTurnState cfg initMillTurnState prog) ∧
    (execMillTurnState cfg initMillTurnState prog).programEnded = true := by
  unfold checkMillTurnProgram at hacc
  cases hchk : checkMillTurnBlocks cfg initMillTurnState prog with
  | error v => rw [hchk] at hacc; cases hacc
  | ok finalSt =>
    rw [hchk] at hacc
    dsimp only at hacc
    by_cases hend : finalSt.programEnded = true
    · have ⟨hfin, hfinInv, hall⟩ :=
        checkMillTurnBlocks_sound cfg initMillTurnState finalSt prog (initMillTurnState_inv cfg) hchk
      rw [← hfin]
      exact ⟨hall, hfinInv, hend⟩
    · have hnot : (!finalSt.programEnded) = true := by
        cases h : finalSt.programEnded <;> simp_all
      simp only [hnot, ↓reduceIte] at hacc
      cases hacc

/-- Corollary 1: Main/sub turning spindle and C-axis / live-tool milling spindle are
    NEVER active simultaneously, and every mode transition enforces spindle stop. -/
theorem millturn_soundness_spindle_caxis_mutex (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    ∀ r ∈ execMillTurnTrace cfg initMillTurnState prog,
      MillTurnSpindleMutexSafe cfg r ∧
      ¬ (r.post.turnSpindleOn = true ∧ r.post.liveSpindleOn = true) ∧
      (r.post.mode = .cAxisMill → r.post.turnSpindleOn = false) ∧
      (r.post.mode = .turning → r.post.liveSpindleOn = false) := by
  intro r hr
  have hs := (millturn_soundness_master cfg prog n hacc).1 r hr
  exact ⟨hs.1, hs.2.2.2.2.2.2.2.2.1, fun h => (hs.2.2.2.2.2.2.2.2.2.1 h).1, fun h => (hs.2.2.2.2.2.2.2.2.2.2.1 h).1⟩

/-- Corollary 2: Turning `G96` CSS is ALWAYS clamped by a valid `G50 S` within machine RPM
    limits, is NEVER active in C-axis / live-tool mode, and is NEVER active during threading. -/
theorem millturn_soundness_css_clamped_and_exclusive (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    ∀ r ∈ execMillTurnTrace cfg initMillTurnState prog,
      MillTurnCssSafe cfg r ∧
      (r.post.mode = .cAxisMill → r.post.cssG96Active = false) ∧
      (r.post.cssG96Active = true →
        r.post.g50Clamped = true ∧ 0 < r.post.g50MaxRpm ∧ r.post.g50MaxRpm ≤ cfg.maxMachineRpm) := by
  intro r hr
  have hs := (millturn_soundness_master cfg prog n hacc).1 r hr
  exact ⟨hs.2.1, fun h => (hs.2.2.2.2.2.2.2.2.2.1 h).2, hs.2.2.2.2.2.2.2.2.2.2.2⟩

/-- Corollary 3: Safe turret indexing (`Txxoo`), clean `M06`, and swept-path chuck/stock rapid clearance. -/
theorem millturn_soundness_safe_turret_and_chuck (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    ∀ r ∈ execMillTurnTrace cfg initMillTurnState prog, MillTurnTurretAndChuckSafe cfg r :=
  fun r hr => ((millturn_soundness_master cfg prog n hacc).1 r hr).2.2.1

/-- Corollary 4: Clean mode cancellations (`G13.1`, `G69`, `G80`, `G40`, spindles off) at `M30`/`M02`. -/
theorem millturn_soundness_clean_cancellations (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    ∀ r ∈ execMillTurnTrace cfg initMillTurnState prog, MillTurnProgramEndClean cfg r :=
  fun r hr => ((millturn_soundness_master cfg prog n hacc).1 r hr).2.2.2.1

/-- Corollary 5: Every linear & rotary (`B`/`C`) move stays within configured travel bounds. -/
theorem millturn_soundness_travel_bounds (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    ∀ r ∈ execMillTurnTrace cfg initMillTurnState prog, MillTurnTravelBoundsSafe cfg r :=
  fun r hr => ((millturn_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.1

/-- Corollary 6 (Fail-Closed Gatekeeper): No unrecognized motion, G/M code, or unverified macro
    is ever silently skipped in an accepted mill-turn program. -/
theorem millturn_soundness_fail_closed (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    ∀ r ∈ execMillTurnTrace cfg initMillTurnState prog, MillTurnFailClosed r :=
  fun r hr => ((millturn_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.1

/-- Corollary 7 (C-Axis Milling `G17` Arc Consistency & Degenerate-Chord Rejection):
    Every `G17` XY `I`/`J` arc in C-axis milling mode satisfies exact radial consistency within 50 um
    and rejects non-helical near-zero-chord degenerate sweeps. -/
theorem millturn_soundness_arc_safety (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    ∀ r ∈ execMillTurnTrace cfg initMillTurnState prog, MillTurnArcSafe cfg r :=
  fun r hr => ((millturn_soundness_master cfg prog n hacc).1 r hr).2.2.2.2.2.2.1

/-- Corollary 8 (Mill-Turn PR #26-#31 Live Guards — Tap-Before-Drill & Degenerate Arc Safety):
    Every turning centerline tap requires a prior pilot hole, every C-axis live-tool tap requires
    a prior drilled hole on the same plane, and every C-axis non-helical arc avoids degenerate sweeps. -/
theorem millturn_soundness_pr26_31_guards (cfg : MillTurnConfig) (prog : List MillTurnBlock) (n : Nat)
    (hacc : checkMillTurnProgram cfg prog = .accept n) :
    ∀ r ∈ execMillTurnTrace cfg initMillTurnState prog,
      MillTurnTapBeforeDrillSafe cfg r ∧ MillTurnArcSafe cfg r :=
  fun r hr =>
    let hs := (millturn_soundness_master cfg prog n hacc).1 r hr
    ⟨hs.2.2.2.2.2.2.2.1, hs.2.2.2.2.2.2.1⟩

/-! ## 7. Kernel-Verified Non-Vacuity & Crash-Rejection Witnesses -/

/-- Witness 1: Safe Mazak INTEGREX turning + C-axis live-tool milling + polar + sub-spindle cycle. -/
def sampleSafeMazakMillTurn : List MillTurnBlock :=
  [ { lineNo := 1, gCodes := [21, 40, 80, 90] }
  , { lineNo := 2, gCodes := [69] }
  , { lineNo := 3, mCodes := [202] }
  , { lineNo := 4, gCodes := [0], x := some 150000, z := some 50000 }
  , { lineNo := 5, t := some 101 }
  , { lineNo := 6, gCodes := [50], s := some 3000 }
  , { lineNo := 7, gCodes := [96], s := some 180, mCodes := [3] }
  , { lineNo := 8, gCodes := [0], x := some 54000, z := some 2000 }
  , { lineNo := 9, gCodes := [1], z := some (-40000), f := some 250 }
  , { lineNo := 10, gCodes := [0], x := some 150000, z := some 50000 }
  , { lineNo := 11, mCodes := [5] }
  , { lineNo := 12, mCodes := [200] }
  , { lineNo := 13, gCodes := [91, 28], x := some 0, z := some 0 }
  , { lineNo := 14, gCodes := [90] }
  , { lineNo := 15, t := some 6, mCodes := [6] }
  , { lineNo := 16, mCodes := [203], s := some 4200 }
  , { lineNo := 17, gSubCodes := [(68, 2)], x := some 23000, y := some 0, z := some (-65000) }
  , { lineNo := 18, gSubCodes := [(53, 1)] }
  , { lineNo := 19, gCodes := [0], x := some 0, y := some 0, z := some 25000 }
  , { lineNo := 20, gCodes := [1], z := some (-3000), f := some 300000 }
  , { lineNo := 21, gCodes := [91, 28], x := some 0, z := some 0 }
  , { lineNo := 22, gCodes := [90] }
  , { lineNo := 23, gCodes := [69] }
  , { lineNo := 24, gCodes := [0], b := some 0, c := some 0 }
  , { lineNo := 25, gSubCodes := [(12, 1)] }
  , { lineNo := 26, gCodes := [1], x := some 20000, c := some 90000, f := some 400000 }
  , { lineNo := 27, gSubCodes := [(13, 1)] }
  , { lineNo := 28, mCodes := [205] }
  , { lineNo := 29, mCodes := [202] }
  , { lineNo := 30, gCodes := [55] }
  , { lineNo := 31, gCodes := [0], x := some 150000, z := some (-110000) }
  , { lineNo := 32, t := some 202 }
  , { lineNo := 33, gCodes := [50], s := some 3000 }
  , { lineNo := 34, gCodes := [96], s := some 200, mCodes := [303] }
  , { lineNo := 35, gCodes := [0], x := some 54000, z := some (-81000) }
  , { lineNo := 36, mCodes := [305] }
  , { lineNo := 37, mCodes := [5] }
  , { lineNo := 38, mCodes := [205] }
  , { lineNo := 39, gCodes := [91, 28], x := some 0, z := some 0 }
  , { lineNo := 40, gCodes := [90] }
  , { lineNo := 41, mCodes := [30] }
  ]

theorem sampleSafeMazakMillTurn_accepted :
    checkMillTurnProgram defaultMillTurnConfig sampleSafeMazakMillTurn = .accept 41 := by
  decide

/-- Crash Witness 1: Main turning spindle `M03` fired during C-axis milling mode (`M200`) MUST be rejected! -/
def crashMainSpindleInCAxisMode : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [200] }
  , { lineNo := 2, mCodes := [3], s := some 1000 } -- CRASH! M03 while C-axis engaged
  , { lineNo := 3, mCodes := [5] }
  , { lineNo := 4, mCodes := [30] }
  ]

theorem crashMainSpindleInCAxisMode_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashMainSpindleInCAxisMode = .reject v ∧
         v.lineNo = 2 ∧ v.kind = .turnSpindleInMillMode := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 2: Live milling spindle `M203` fired in turning mode (`M202`) MUST be rejected! -/
def crashLiveSpindleInTurnMode : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [202] }
  , { lineNo := 2, mCodes := [203], s := some 4000 } -- CRASH! M203 in turning mode
  , { lineNo := 3, mCodes := [205] }
  , { lineNo := 4, mCodes := [30] }
  ]

theorem crashLiveSpindleInTurnMode_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashLiveSpindleInTurnMode = .reject v ∧
         v.lineNo = 2 ∧ v.kind = .liveSpindleInTurnMode := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 3: `G96` CSS commanded in C-axis / live-tool milling mode MUST be rejected! -/
def crashG96InMillMode : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [202] }
  , { lineNo := 2, gCodes := [50], s := some 3000 }
  , { lineNo := 3, mCodes := [200] }
  , { lineNo := 4, gCodes := [96], s := some 180 } -- CRASH! G96 forbidden in C-axis mill mode
  , { lineNo := 5, mCodes := [30] }
  ]

theorem crashG96InMillMode_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashG96InMillMode = .reject v ∧
         v.lineNo = 4 ∧ v.kind = .cssG96InMillMode := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 4: `G96` CSS without prior `G50` clamp MUST be rejected! -/
def crashMtG96WithoutG50 : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [202] }
  , { lineNo := 2, gCodes := [96], s := some 180, mCodes := [3] } -- CRASH! Missing G50
  , { lineNo := 3, mCodes := [5] }
  , { lineNo := 4, mCodes := [30] }
  ]

theorem crashMtG96WithoutG50_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashMtG96WithoutG50 = .reject v ∧
         v.lineNo = 2 ∧ v.kind = .cssG96WithoutG50Clamp := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 5: Polar interpolation `G12.1` left active at `M30` MUST be rejected! -/
def crashPolarActiveAtM30 : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [200] }
  , { lineNo := 2, gSubCodes := [(12, 1)] }
  , { lineNo := 3, mCodes := [30] } -- CRASH! G12.1 not cancelled with G13.1
  ]

theorem crashPolarActiveAtM30_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashPolarActiveAtM30 = .reject v ∧
         v.lineNo = 3 ∧ v.kind = .polarActiveAtProgramEnd := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 6: Rapid into main chuck jaw face (`Z=-100mm <= -95mm`) MUST be rejected! -/
def crashMtRapidIntoMainChuck : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [202] }
  , { lineNo := 2, gCodes := [0], x := some 54000, z := some (-100000) } -- CRASH! Into main chuck
  , { lineNo := 3, mCodes := [30] }
  ]

theorem crashMtRapidIntoMainChuck_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashMtRapidIntoMainChuck = .reject v ∧
         v.lineNo = 2 ∧ v.kind = .rapidIntoMainChuck := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 7: Entering C-axis `M200` while turning spindle `M03` is spinning MUST be rejected! -/
def crashEnterM200WithM03Spinning : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [202] }
  , { lineNo := 2, gCodes := [97], s := some 1000, mCodes := [3] }
  , { lineNo := 3, mCodes := [200] } -- CRASH! M200 while main turning spindle is spinning
  , { lineNo := 4, mCodes := [30] }
  ]

theorem crashEnterM200WithM03Spinning_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashEnterM200WithM03Spinning = .reject v ∧
         v.lineNo = 3 ∧ v.kind = .enterMillWithTurnSpindleRunning := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 8 (Fail-Closed Gatekeeper): Unrecognized `G06` NURBS spline command is REJECTED! -/
def crashMtUnknownG06 : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [202] }
  , { lineNo := 2, gCodes := [6], x := some 40000 }
  , { lineNo := 3, mCodes := [30] }
  ]

theorem crashMtUnknownG06_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashMtUnknownG06 = .reject v ∧
         v.lineNo = 2 ∧ v.kind = .unrecognizedCommand "G6" := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 9: Corrupted C-axis milling `G17` `G02` arc (`rStart=10mm`, `rEnd=15mm`) is REJECTED! -/
def crashMtBadCAxisArc : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [200] }
  , { lineNo := 2, gCodes := [17, 90] }
  , { lineNo := 3, mCodes := [203], s := some 4000 }
  , { lineNo := 4, gCodes := [0], x := some 10000, y := some 0, z := some 10000 }
  , { lineNo := 5, gCodes := [2], x := some 0, y := some 15000, i := some (-10000), j := some 0 }
  , { lineNo := 6, mCodes := [205] }
  , { lineNo := 7, mCodes := [30] }
  ]

theorem crashMtBadCAxisArc_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashMtBadCAxisArc = .reject v ∧
         v.lineNo = 5 ∧ v.kind = .arcGeometryInconsistent := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 10: C-axis milling non-helical near-zero-chord arc (`5 um` gap, `R=10mm`) is REJECTED! -/
def crashMtDegenerateCAxisArc : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [200] }
  , { lineNo := 2, gCodes := [17, 90] }
  , { lineNo := 3, mCodes := [203], s := some 4000 }
  , { lineNo := 4, gCodes := [0], x := some 10000, y := some 0, z := some 10000 }
  , { lineNo := 5, gCodes := [2], x := some 10005, y := some 0, i := some (-10000), j := some 0 }
  , { lineNo := 6, mCodes := [205] }
  , { lineNo := 7, mCodes := [30] }
  ]

theorem crashMtDegenerateCAxisArc_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashMtDegenerateCAxisArc = .reject v ∧
         v.lineNo = 5 ∧ v.kind = .degenerateFullCircleArc := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 11: C-axis milling `G84` live-tool tap without prior drill on same plane is REJECTED! -/
def crashMtCAxisTapWithoutDrill : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [200] }
  , { lineNo := 2, gCodes := [17, 90] }
  , { lineNo := 3, mCodes := [203], s := some 600 }
  , { lineNo := 4, gCodes := [99, 84], x := some 8000, y := some 0, z := some (-10000), r := some 2000, f := some 750 }
  , { lineNo := 5, gCodes := [80] }
  , { lineNo := 6, mCodes := [205] }
  , { lineNo := 7, mCodes := [30] }
  ]

theorem crashMtCAxisTapWithoutDrill_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashMtCAxisTapWithoutDrill = .reject v ∧
         v.lineNo = 4 ∧ v.kind = .tapWithoutPriorDrill := by
  refine ⟨_, rfl, rfl, rfl⟩

/-- Crash Witness 12: Turning-mode centerline `G84` tap without prior center pilot drill is REJECTED! -/
def crashMtTurnTapWithoutPilot : List MillTurnBlock :=
  [ { lineNo := 1, mCodes := [202] }
  , { lineNo := 2, gCodes := [97], s := some 500, mCodes := [3] }
  , { lineNo := 3, gCodes := [0], x := some 0, z := some 2000 }
  , { lineNo := 4, gCodes := [84], z := some (-15000), f := some 1250 }
  , { lineNo := 5, gCodes := [80] }
  , { lineNo := 6, mCodes := [5] }
  , { lineNo := 7, mCodes := [30] }
  ]

theorem crashMtTurnTapWithoutPilot_rejected :
    ∃ v, checkMillTurnProgram defaultMillTurnConfig crashMtTurnTapWithoutPilot = .reject v ∧
         v.lineNo = 4 ∧ v.kind = .tapWithoutPriorDrill := by
  refine ⟨_, rfl, rfl, rfl⟩

end ClearNCProofs.SafetyGateMillTurn
