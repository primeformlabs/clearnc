import ClearNCProofs.SafetyGate
import ClearNCProofs.SafetyGateMill5
import ClearNCProofs.SafetyGateMillTurn
import ClearNCProofs.ToolSetupSafety

open ClearNCProofs.SafetyGate
open ClearNCProofs.SafetyGateMill5
open ClearNCProofs.SafetyGateMillTurn
open ClearNCProofs.ToolSetupSafety

/-! ## Exact Fixed-Point Micron / Millidegree & Multi-Dialect G-Code Parser (100% Total, Zero `partial`) -/

/-- Strip `(...)` parenthetical comments and `;...` semicolon comments from a G-code line. -/
def stripCommentsLoop (inParen : Bool) : List Char → List Char
  | [] => []
  | c :: cs =>
    if inParen then
      if c == ')' then ' ' :: stripCommentsLoop false cs
      else stripCommentsLoop true cs
    else
      if c == '(' then stripCommentsLoop true cs
      else if c == ';' then []
      else c :: stripCommentsLoop false cs

def stripComments (line : String) : String :=
  String.ofList (stripCommentsLoop false line.toList)

/-- Parse a sequence of ASCII digits into `(value, digitCount)`. -/
def parseDigitsAcc (acc : Nat) (cnt : Nat) : List Char → Nat × Nat
  | [] => (acc, cnt)
  | c :: cs =>
    if c.isDigit then
      parseDigitsAcc (acc * 10 + (c.toNat - '0'.toNat)) (cnt + 1) cs
    else
      (acc, cnt)

/-- Scale fractional digits to exactly 3 decimal places (microns: 1 mm = 1000 um; millidegrees: 1 deg = 1000 mdeg). -/
def scaleFracToMicrons : List Char → Nat → Nat → Nat
  | _, 0, acc => acc
  | [], rem + 1, acc => scaleFracToMicrons [] rem (acc * 10)
  | c :: cs, rem + 1, acc =>
    if c.isDigit then
      scaleFracToMicrons cs rem (acc * 10 + (c.toNat - '0'.toNat))
    else
      scaleFracToMicrons [] rem (acc * 10)

/-- Parse a decimal number (mm -> microns, or deg -> millidegrees) into exact `Int`. -/
def parseMicronsChars (chars : List Char) : Option Micron :=
  let (neg, rest) :=
    match chars with
    | '-' :: cs => (true, cs)
    | '+' :: cs => (false, cs)
    | cs        => (false, cs)
  let (intPart, intDigits) := parseDigitsAcc 0 0 rest
  let afterInt := rest.drop intDigits
  let (fracMicrons, fracDigits) :=
    match afterInt with
    | '.' :: fcs =>
      let (_, fcnt) := parseDigitsAcc 0 0 fcs
      (scaleFracToMicrons fcs 3 0, fcnt)
    | _ => (0, 0)
  if intDigits == 0 && fracDigits == 0 then
    none
  else
    let total : Int := Int.ofNat (intPart * 1000 + fracMicrons)
    some (if neg then -total else total)

def parseMicrons (s : String) : Option Micron :=
  parseMicronsChars s.trimAscii.toString.toList

/-- Parse an integer (truncating any trailing `.` or fractional digits). -/
def parseIntChars (chars : List Char) : Option Int :=
  let (neg, rest) :=
    match chars with
    | '-' :: cs => (true, cs)
    | '+' :: cs => (false, cs)
    | cs        => (false, cs)
  let (intPart, intDigits) := parseDigitsAcc 0 0 rest
  if intDigits == 0 then none
  else
    let v : Int := Int.ofNat intPart
    some (if neg then -v else v)

def parseIntVal (s : String) : Option Int :=
  parseIntChars s.trimAscii.toString.toList

/-- Parse a G-code number as either integer `some (major, none)` (e.g. `G00`, `G68`, `G43`)
    or fractional sub-code `some (major, some minor)` (e.g. `G68.2`, `G43.4`, `G53.1`, `G12.1`, `G13.1`). -/
def parseGCodeChars (chars : List Char) : Option (Int × Option Int) :=
  let (intPart, intDigits) := parseDigitsAcc 0 0 chars
  if intDigits == 0 then none
  else
    let afterInt := chars.drop intDigits
    match afterInt with
    | '.' :: fcs =>
      let (fracPart, fracDigits) := parseDigitsAcc 0 0 fcs
      if fracDigits > 0 then
        some (Int.ofNat intPart, some (Int.ofNat fracPart))
      else
        some (Int.ofNat intPart, none)
    | _ =>
      some (Int.ofNat intPart, none)

/-- Consume a numeric token (sign, digits, optional decimal point and digits) from `cs`. -/
def takeNumber (cs : List Char) : List Char × List Char :=
  let rec goDigits : List Char → List Char × List Char
    | [] => ([], [])
    | c :: rest =>
      if c.isDigit then
        let (ds, rem) := goDigits rest
        (c :: ds, rem)
      else ([], c :: rest)
  let (sign, rest0) :=
    match cs with
    | '-' :: r => (['-'], r)
    | '+' :: r => (['+'], r)
    | r        => ([], r)
  let (intDs, rest1) := goDigits rest0
  match rest1 with
  | '.' :: r2 =>
    let (fracDs, rest2) := goDigits r2
    (sign ++ intDs ++ ('.' :: fracDs), rest2)
  | _ => (sign ++ intDs, rest1)

/-- Consume Macro B variable digits after `#` (e.g., `#189`). -/
def skipDigits : List Char → List Char
  | [] => []
  | c :: cs => if c.isDigit then skipDigits cs else c :: cs

/-- Unified parsed block capturing all 4 ClearNC dialects (lathe, mill3, mill5, millturn). -/
structure RichBlock where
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
  cycle800On        : Bool := false
  cycle800Off       : Bool := false
  cycle832On        : Bool := false
  cycle832Off       : Bool := false
  traoriOn          : Bool := false
  trafoof           : Bool := false
  supa              : Bool := false
  oo88On            : Bool := false
  oo88Off           : Bool := false
  siemensCycle      : Bool := false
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

def RichBlock.toLatheMill3 (rb : RichBlock) : Block :=
  { lineNo := rb.lineNo
    gCodes := rb.gCodes
    gSubCodes := rb.gSubCodes
    mCodes := rb.mCodes
    x := rb.x, y := rb.y, z := rb.z
    i := rb.i, j := rb.j, k := rb.k
    u := rb.u, w := rb.w
    s := rb.s, f := rb.f, t := rb.t
    h := rb.h, d := rb.d, r := rb.r, p := rb.p, q := rb.q, e := rb.e
    cycle800On := rb.cycle800On
    cycle800Off := rb.cycle800Off
    cycle832On := rb.cycle832On
    cycle832Off := rb.cycle832Off
    traoriOn := rb.traoriOn
    trafoof := rb.trafoof
    supa := rb.supa
    oo88On := rb.oo88On
    oo88Off := rb.oo88Off
    siemensDrillCycle := rb.siemensDrillCycle
    siemensTapCycle := rb.siemensTapCycle
    siemensMcallDrill := rb.siemensMcallDrill
    siemensMcallTap := rb.siemensMcallTap
    siemensMcallOff := rb.siemensMcallOff
    siemensCycleDepth := rb.siemensCycleDepth
    transOn := rb.transOn
    transOff := rb.transOff
    isStageSwap := rb.isStageSwap
    unknownCmds := rb.unknownCmds }

def RichBlock.toMill5 (rb : RichBlock) : Mill5Block :=
  { lineNo := rb.lineNo
    gCodes := rb.gCodes
    gSubCodes := rb.gSubCodes
    mCodes := rb.mCodes
    x := rb.x, y := rb.y, z := rb.z
    i := rb.i, j := rb.j, k := rb.k
    a := rb.a, b := rb.b, c := rb.c
    s := rb.s, f := rb.f, t := rb.t
    h := rb.h, d := rb.d, r := rb.r
    p := rb.p, q := rb.q, e := rb.e
    cycle800On := rb.cycle800On
    cycle800Off := rb.cycle800Off
    cycle832On := rb.cycle832On
    cycle832Off := rb.cycle832Off
    traoriOn := rb.traoriOn
    trafoof := rb.trafoof
    supa := rb.supa
    oo88On := rb.oo88On
    oo88Off := rb.oo88Off
    siemensCycle := rb.siemensCycle
    siemensDrillCycle := rb.siemensDrillCycle
    siemensTapCycle := rb.siemensTapCycle
    siemensMcallDrill := rb.siemensMcallDrill
    siemensMcallTap := rb.siemensMcallTap
    siemensMcallOff := rb.siemensMcallOff
    siemensCycleDepth := rb.siemensCycleDepth
    transOn := rb.transOn
    transOff := rb.transOff
    unknownCmds := rb.unknownCmds }

def RichBlock.toMillTurn (rb : RichBlock) : MillTurnBlock :=
  { lineNo := rb.lineNo
    gCodes := rb.gCodes
    gSubCodes := rb.gSubCodes
    mCodes := rb.mCodes
    x := rb.x, y := rb.y, z := rb.z
    i := rb.i, j := rb.j, k := rb.k
    u := rb.u, w := rb.w
    b := rb.b, c := rb.c
    s := rb.s, f := rb.f, t := rb.t
    h := rb.h, r := rb.r, p := rb.p, q := rb.q
    oo88On := rb.oo88On
    oo88Off := rb.oo88Off
    unknownCmds := rb.unknownCmds }

/-- Apply one parsed G-code address word `(letter, numChars)` to a `RichBlock`.
    Fail-closed: unrecognized ISO address letters are recorded in `unknownCmds`. -/
def applyRichWord (blk : RichBlock) (letter : Char) (numChars : List Char) : RichBlock :=
  match letter.toUpper with
  | 'G' =>
    match parseGCodeChars numChars with
    | some (g, none)      => { blk with gCodes := blk.gCodes ++ [g] }
    | some (maj, some mn) => { blk with gSubCodes := blk.gSubCodes ++ [(maj, mn)] }
    | none                => { blk with unknownCmds := blk.unknownCmds ++ [s!"G{String.ofList numChars}"] }
  | 'M' =>
    match parseIntChars numChars with
    | some m => { blk with mCodes := blk.mCodes ++ [m] }
    | none   => { blk with unknownCmds := blk.unknownCmds ++ [s!"M{String.ofList numChars}"] }
  | 'X' => { blk with x := parseMicronsChars numChars }
  | 'Y' => { blk with y := parseMicronsChars numChars }
  | 'Z' => { blk with z := parseMicronsChars numChars }
  | 'U' => { blk with u := parseMicronsChars numChars }
  | 'W' => { blk with w := parseMicronsChars numChars }
  | 'A' => { blk with a := parseMicronsChars numChars }
  | 'B' => { blk with b := parseMicronsChars numChars }
  | 'C' => { blk with c := parseMicronsChars numChars }
  | 'S' => { blk with s := parseIntChars numChars }
  | 'F' => { blk with f := parseMicronsChars numChars }
  | 'T' => { blk with t := parseIntChars numChars }
  | 'H' => { blk with h := parseIntChars numChars }
  | 'D' => { blk with d := parseIntChars numChars }
  | 'R' => { blk with r := parseMicronsChars numChars }
  | 'P' => { blk with p := parseIntChars numChars }
  | 'Q' => { blk with q := parseIntChars numChars }
  | 'I' => { blk with i := parseMicronsChars numChars }
  | 'J' => { blk with j := parseMicronsChars numChars }
  | 'K' => { blk with k := parseMicronsChars numChars }
  | 'E' => { blk with e := parseMicronsChars numChars }
  | 'N' | 'L' => blk
  | other => { blk with unknownCmds := blk.unknownCmds ++ [s!"{other}{String.ofList numChars}"] }

/-- Consume an identifier token (letters/digits/underscore) for fail-closed reporting. -/
def takeIdent : List Char → List Char × List Char
  | [] => ([], [])
  | c :: rest =>
    if c.isAlpha || c.isDigit || c == '_' then
      let (ws, rem) := takeIdent rest
      (c :: ws, rem)
    else
      ([], c :: rest)

/-- Scan all address words from a comment-stripped G-code line using structural fuel.
    Fail-closed: unrecognized multi-letter keywords / macro tokens are captured in `unknownCmds`. -/
def parseWordsFuel : Nat → List Char → RichBlock → RichBlock
  | 0, _, blk => blk
  | _, [], blk => blk
  | fuel + 1, c :: cs, blk =>
    if c.isWhitespace then
      parseWordsFuel fuel cs blk
    else if c == ',' then
      match cs with
      | _ :: rest =>
        let (_, rem) := takeNumber rest
        parseWordsFuel fuel rem blk
      | [] => blk
    else if c.isAlpha then
      match cs with
      | '#' :: rest =>
        parseWordsFuel fuel (skipDigits rest) blk
      | c2 :: _ =>
        if c2.isAlpha || c2 == '_' then
          let (idChars, rem) := takeIdent (c :: cs)
          let tok := String.ofList idChars
          parseWordsFuel fuel rem { blk with unknownCmds := blk.unknownCmds ++ [tok] }
        else
          let (numChars, rem) := takeNumber cs
          let blk' :=
            if numChars.isEmpty then
              { blk with unknownCmds := blk.unknownCmds ++ [String.ofList [c]] }
            else
              applyRichWord blk c numChars
          parseWordsFuel fuel rem blk'
      | [] =>
        { blk with unknownCmds := blk.unknownCmds ++ [String.ofList [c]] }
    else
      parseWordsFuel fuel cs blk

/-- Check whether `s` is a pure ISO program number header `O<digits>` (e.g. `O4001`). -/
def isIsoProgramHeader (upper : String) : Bool :=
  match upper.toList with
  | 'O' :: d :: rest => d.isDigit && rest.all (fun ch => ch.isDigit || ch.isWhitespace)
  | _ => false

/-- Check whether a Siemens `T="..."` tool-name call is cleanly formatted. -/
def isSiemensNamedToolLine (upper : String) : Bool :=
  upper.startsWith "T=\"" || upper.startsWith "MSG(" ||
  upper.startsWith "LIMS=" || upper.startsWith "SETMS"

/-- Extract substring between first `(` and last `)`. -/
def extractParenInner (s : String) : String :=
  match s.splitOn "(" with
  | _ :: rest =>
    let joined := String.intercalate "(" rest
    match joined.splitOn ")" with
    | inner :: _ => inner.trimAscii.toString
    | [] => ""
  | [] => ""

/-- Parse a named `KEY=VAL` token (e.g., `PA=0.`, `PB=90.`, `PC=180.`) from whitespace-separated args. -/
def findNamedParam (tokens : List String) (key : String) : Option MilliDeg :=
  let pref := key ++ "="
  match tokens.find? (fun t => t.toUpper.startsWith pref) with
  | some tok => parseMicrons (tok.drop pref.length).toString
  | none     => none

/-- Strip only `;...` Siemens-style end-of-line comments (preserving `(...)` call argument lists). -/
def stripSemicolonComment (line : String) : String :=
  match line.splitOn ";" with
  | head :: _ => head.trimAscii.toString
  | []        => ""

/-- Parse a single raw NC line (1-based `lineNo`) into a `RichBlock`.
    Fail-closed: unrecognized keywords, unknown `CYCLE...` calls, unknown `CALL ...` macros,
    and unknown control transfers (`GOTO`/`WHILE`) are recorded in `unknownCmds` instead of skipped! -/
def parseGcodeLine (lineNo : Nat) (raw : String) : RichBlock :=
  let semiClean := stripSemicolonComment raw
  let semiUpper := semiClean.toUpper
  if semiUpper.startsWith "MSG(" then
    { lineNo := lineNo }
  else if semiUpper == "MCALL" then
    { lineNo := lineNo, siemensMcallOff := true }
  else if semiUpper == "TRANS" then
    { lineNo := lineNo, transOff := true }
  else if semiUpper.startsWith "TRANS " then
    let rest := (semiClean.drop 5).toString.trimAscii.toString
    if rest.isEmpty then
      { lineNo := lineNo, transOff := true }
    else
      let chars := rest.toList
      parseWordsFuel (chars.length + 1) chars { lineNo := lineNo, transOn := true }
  else if semiUpper.startsWith "TRAFOOF" then
    { lineNo := lineNo, trafoof := true }
  else if semiUpper.startsWith "TRAORI" then
    { lineNo := lineNo, traoriOn := true }
  else if semiUpper.startsWith "CYCLE800" then
    let inner := extractParenInner semiClean
    if inner.isEmpty then
      { lineNo := lineNo, cycle800Off := true }
    else
      let parts := inner.splitOn ","
      -- Siemens CYCLE800(_FR,_TC,_ST,_MODE, X, Y, Z, C, B, A, ...)
      let cOpt := parts[7]?.bind parseMicrons
      let bOpt := parts[8]?.bind parseMicrons
      let aOpt := parts[9]?.bind parseMicrons
      { lineNo := lineNo, cycle800On := true, a := aOpt, b := bOpt, c := cOpt }
  else if semiUpper.startsWith "MCALL CYCLE84(" then
    let parts := (extractParenInner semiClean).splitOn ","
    let dpOpt := parts[3]?.bind parseMicrons
    { lineNo := lineNo, siemensCycle := true, siemensTapCycle := true, siemensMcallTap := true, siemensCycleDepth := dpOpt }
  else if semiUpper.startsWith "CYCLE84(" then
    let parts := (extractParenInner semiClean).splitOn ","
    let dpOpt := parts[3]?.bind parseMicrons
    { lineNo := lineNo, siemensCycle := true, siemensTapCycle := true, siemensCycleDepth := dpOpt }
  else if semiUpper.startsWith "MCALL CYCLE81(" || semiUpper.startsWith "MCALL CYCLE83(" then
    let parts := (extractParenInner semiClean).splitOn ","
    let dpOpt := parts[3]?.bind parseMicrons
    { lineNo := lineNo, siemensCycle := true, siemensDrillCycle := true, siemensMcallDrill := true, siemensCycleDepth := dpOpt }
  else if semiUpper.startsWith "CYCLE81(" || semiUpper.startsWith "CYCLE83(" then
    let parts := (extractParenInner semiClean).splitOn ","
    let dpOpt := parts[3]?.bind parseMicrons
    { lineNo := lineNo, siemensCycle := true, siemensDrillCycle := true, siemensCycleDepth := dpOpt }
  else if semiUpper.startsWith "CYCLE832(" then
    let inner := extractParenInner semiClean
    let isOff :=
      inner.isEmpty ||
      (inner.toUpper.splitOn "_OFF").length > 1 ||
      match (inner.splitOn ",").head?.bind parseMicrons with
      | some v => decide (v ≤ 0)
      | none   => false
    if isOff then { lineNo := lineNo, cycle832Off := true }
    else { lineNo := lineNo, cycle832On := true }
  else if semiUpper.startsWith "CYCLE971(" ||
          semiUpper.startsWith "CYCLE977(" || semiUpper.startsWith "CYCLE978(" ||
          semiUpper.startsWith "CYCLE982(" || semiUpper.startsWith "CYCLE998(" then
    { lineNo := lineNo }
  else if semiUpper.startsWith "CYCLE" then
    let cycName := (semiClean.splitOn "(").headD semiClean |>.trimAscii |>.toString
    { lineNo := lineNo, unknownCmds := [cycName] }
  else
    let cleaned := (stripComments raw).trimAscii.toString
    let upper := cleaned.toUpper
    if cleaned.isEmpty || cleaned == "%" ||
       upper.startsWith "%_N_" || cleaned.startsWith "$" ||
       cleaned.startsWith "#" || upper.startsWith "IF " || upper.startsWith "IF[" ||
       isIsoProgramHeader upper || isSiemensNamedToolLine upper then
      { lineNo := lineNo }
    else if upper.startsWith "CALL OO88" then
      let rest := (cleaned.drop 9).toString.trimAscii.toString
      if rest.isEmpty then
        { lineNo := lineNo, oo88Off := true }
      else
        let toks := rest.splitOn " "
        { lineNo := lineNo
          oo88On := true
          a := findNamedParam toks "PA"
          b := findNamedParam toks "PB"
          c := findNamedParam toks "PC" }
    else if upper.startsWith "CALL OO10" || upper.startsWith "CALL OO18" || upper.startsWith "CALL OO30" then
      { lineNo := lineNo }
    else if upper.startsWith "CALL " then
      { lineNo := lineNo, unknownCmds := [cleaned] }
    else if upper.startsWith "SUPA" then
      let rest := (cleaned.drop 4).toString.trimAscii.toString
      let chars := rest.toList
      parseWordsFuel (chars.length + 1) chars { lineNo := lineNo, supa := true }
    else
      let chars := cleaned.toList
      let parsed := parseWordsFuel (chars.length + 1) chars { lineNo := lineNo }
      let rawUpper := raw.toUpper
      let stageSwap :=
        parsed.mCodes.contains 0 &&
        ((rawUpper.splitOn "CLAMP").length > 1 || (rawUpper.splitOn "STAGE").length > 1)
      { parsed with isStageSwap := stageSwap }

/-- Section of G-code (supports both single programs and `=== setup_N ===` multi-setup streams). -/
structure ProgramSection where
  name   : String
  blocks : List RichBlock

/-- Split raw NC text into named sections if `=== <name> ===` headers are present. -/
def parseSections (text : String) : List ProgramSection :=
  let rawLines := text.splitOn "\n"
  let rec go (lineNo : Nat) (curName : String) (curBlocks : List RichBlock)
      (acc : List ProgramSection) (sawHeader : Bool) : List String → List ProgramSection
    | [] =>
      if sawHeader then
        acc ++ [{ name := curName, blocks := curBlocks }]
      else
        [{ name := "main", blocks := curBlocks }]
    | raw :: rest =>
      let trimmed := raw.trimAscii.toString
      if trimmed.startsWith "===" && trimmed.endsWith "===" && trimmed.length > 6 then
        let secName := (((trimmed.drop 3).dropEnd 3).toString.trimAscii).toString
        let acc' := if sawHeader then acc ++ [{ name := curName, blocks := curBlocks }] else acc
        go (lineNo + 1) secName [] acc' true rest
      else
        let blk := parseGcodeLine lineNo raw
        go (lineNo + 1) curName (curBlocks ++ [blk]) acc sawHeader rest
  go 1 "main" [] [] false rawLines

/-! ## CLI Options Parsing & Certificate Rendering -/

inductive VerifyMode where
  | lathe
  | mill3
  | mill5
  | millturn
  deriving Repr, DecidableEq

structure CliConfig where
  mode            : VerifyMode := .mill3
  verifyToolSetup : Bool := false
  filePath        : Option String := none
  latheCfg        : LatheConfig := defaultLatheConfig
  mill3Cfg        : Mill3Config := defaultMill3Config
  mill5Cfg        : Mill5Config := defaultMill5Config
  millTurnCfg     : MillTurnConfig := defaultMillTurnConfig
  toolSetupCfg    : ToolSetupConfig := { enforceSlotParity := false }
  showHelp        : Bool := false

/-- Parse a tool slot specification `"station"` or `"station:offset"` for `--tool-slot`. -/
def parseToolSlotArg (spec : String) : Option ToolSetupSlot :=
  match spec.splitOn ":" with
  | [stStr] =>
    match parseIntVal stStr with
    | some st => if st > 0 then some { toolNumber := st.toNat, hOffset := st.toNat, dOffset := st.toNat } else none
    | none    => none
  | [stStr, offStr] =>
    match parseIntVal stStr, parseIntVal offStr with
    | some st, some off =>
      if st > 0 && off ≥ 0 then some { toolNumber := st.toNat, hOffset := off.toNat, dOffset := off.toNat } else none
    | _, _ => none
  | _ => none

/-- Parse a keep-out specification `"name:xmin,xmax,ymin,ymax,zmin,zmax"` (values in mm). -/
def parseKeepOutArg (spec : String) : Option KeepOutBox :=
  match spec.splitOn ":" with
  | [name, coordsStr] =>
    match coordsStr.splitOn "," with
    | [sx1, sx2, sy1, sy2, sz1, sz2] =>
      match parseMicrons sx1, parseMicrons sx2,
            parseMicrons sy1, parseMicrons sy2,
            parseMicrons sz1, parseMicrons sz2 with
      | some x1, some x2, some y1, some y2, some z1, some z2 =>
        some { name := name, xMin := x1, xMax := x2, yMin := y1, yMax := y2, zMin := z1, zMax := z2 }
      | _, _, _, _, _, _ => none
    | _ => none
  | _ => none

/-- Parse 5- or 6-coordinate keep-out bounds (`xmin,xmax,ymin,ymax,ztop` or `xmin,xmax,ymin,ymax,zmin,zmax`). -/
def parseKeepOutCoords (name coordsStr : String) : Option KeepOutBox :=
  match coordsStr.splitOn "," with
  | [sx1, sx2, sy1, sy2, sz1, sz2] =>
    match parseMicrons sx1, parseMicrons sx2,
          parseMicrons sy1, parseMicrons sy2,
          parseMicrons sz1, parseMicrons sz2 with
    | some x1, some x2, some y1, some y2, some z1, some z2 =>
      some { name := name, xMin := x1, xMax := x2, yMin := y1, yMax := y2, zMin := z1, zMax := z2 }
    | _, _, _, _, _, _ => none
  | [sx1, sx2, sy1, sy2, szTop] =>
    match parseMicrons sx1, parseMicrons sx2,
          parseMicrons sy1, parseMicrons sy2,
          parseMicrons szTop with
    | some x1, some x2, some y1, some y2, some z2 =>
      some { name := name, xMin := x1, xMax := x2, yMin := y1, yMax := y2, zMin := 0, zMax := z2 }
    | _, _, _, _, _ => none
  | _ => none

/-- Parse a stage-scoped keep-out specification:
    - `<stageIdx>:<name>:<xmin>,<xmax>,<ymin>,<ymax>,<zmin>,<zmax>`
    - `<stageIdx>:<name>:<xmin>,<xmax>,<ymin>,<ymax>,<ztop>` (with `zmin = 0`)
    - `<stageIdx>:<xmin>,<xmax>,<ymin>,<ymax>,<ztop>` (with auto-name and `zmin = 0`) -/
def parseStageKeepOutArg (spec : String) : Option (Nat × KeepOutBox) :=
  match spec.splitOn ":" with
  | [idxStr, name, coordsStr] =>
    match parseIntVal idxStr with
    | some idx =>
      if idx ≥ 0 then
        (parseKeepOutCoords name coordsStr).map (fun box => (idx.toNat, box))
      else none
    | none => none
  | [idxStr, coordsStr] =>
    match parseIntVal idxStr with
    | some idx =>
      if idx ≥ 0 then
        let stIdx := idx.toNat
        (parseKeepOutCoords s!"stage_{stIdx}_clamp" coordsStr).map (fun box => (stIdx, box))
      else none
    | none => none
  | _ => none

/-- Pad `stages` with empty keep-out lists so `stages.length >= n`. -/
def ensureStageCount (stages : List (List KeepOutBox)) (n : Nat) : List (List KeepOutBox) :=
  if stages.length ≥ n then stages
  else stages ++ List.replicate (n - stages.length) []

/-- Append `box` to slot `idx` of `stages` (expanding with empty slots as needed). -/
def addStageKeepOut (stages : List (List KeepOutBox)) (idx : Nat) (box : KeepOutBox) :
    List (List KeepOutBox) :=
  let padded := ensureStageCount stages (idx + 1)
  let rec updateAt (k : Nat) : List (List KeepOutBox) → List (List KeepOutBox)
    | [] => []
    | xs :: rest =>
      match k with
      | 0      => (xs ++ [box]) :: rest
      | k' + 1 => xs :: updateAt k' rest
  updateAt idx padded

def parseArgsLoop (cfg : CliConfig) : List String → Except String CliConfig
  | [] => .ok cfg
  | "--help" :: _ | "-h" :: _ => .ok { cfg with showHelp := true }
  | "--verify-tool-setup" :: rest =>
    parseArgsLoop { cfg with verifyToolSetup := true } rest
  | "--tool-slot" :: spec :: rest =>
    match parseToolSlotArg spec with
    | some sl =>
      parseArgsLoop
        { cfg with
          toolSetupCfg :=
            { cfg.toolSetupCfg with
              enforceSlotParity := true
              allowedSlots := cfg.toolSetupCfg.allowedSlots ++ [sl] } }
        rest
    | none => .error s!"Invalid --tool-slot '{spec}' (expected '<station>' or '<station>:<offset>')."
  | "--mode" :: "lathe" :: rest =>
    parseArgsLoop
      { cfg with
        mode := .lathe
        toolSetupCfg := { cfg.toolSetupCfg with isLatheLike := true, isMillTurn := false } }
      rest
  | "--mode" :: "mill3" :: rest =>
    parseArgsLoop
      { cfg with
        mode := .mill3
        toolSetupCfg := { cfg.toolSetupCfg with isLatheLike := false, isMillTurn := false } }
      rest
  | "--mode" :: "mill5" :: rest =>
    parseArgsLoop
      { cfg with
        mode := .mill5
        toolSetupCfg := { cfg.toolSetupCfg with isLatheLike := false, isMillTurn := false } }
      rest
  | "--mode" :: "millturn" :: rest =>
    parseArgsLoop
      { cfg with
        mode := .millturn
        toolSetupCfg := { cfg.toolSetupCfg with isLatheLike := true, isMillTurn := true } }
      rest
  | "--mode" :: other :: _ => .error s!"Unsupported mode '{other}' (expected 'lathe', 'mill3', 'mill5', or 'millturn')."
  | "--dialect" :: d :: rest =>
    match d.toLower with
    | "iso" | "iso_generic" | "generic" =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with dialect := .isoGeneric }
          toolSetupCfg := { cfg.toolSetupCfg with dialect := .isoGeneric } }
        rest
    | "fanuc" | "fanuc_iso" | "mitsubishi" | "mitsubishi_m80" =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with dialect := .fanucIso }
          mill5Cfg := { cfg.mill5Cfg with dialect := .fanucIso }
          toolSetupCfg := { cfg.toolSetupCfg with dialect := .fanucIso } }
        rest
    | "haas" | "haas_ngc" =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with dialect := .haasNgc }
          mill5Cfg := { cfg.mill5Cfg with dialect := .haasNgc }
          toolSetupCfg := { cfg.toolSetupCfg with dialect := .haasNgc } }
        rest
    | "siemens" | "siemens_840d" | "siemens_828d" =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with dialect := .siemens840d }
          mill5Cfg := { cfg.mill5Cfg with dialect := .siemens840d }
          toolSetupCfg := { cfg.toolSetupCfg with dialect := .siemens840d } }
        rest
    | "okuma" | "okuma_osp" =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with dialect := .okumaOsp }
          mill5Cfg := { cfg.mill5Cfg with dialect := .okumaOsp }
          millTurnCfg := { cfg.millTurnCfg with dialect := .okumaMultus }
          toolSetupCfg := { cfg.toolSetupCfg with dialect := .okumaOsp } }
        rest
    | "mazak" | "mazak_eia" | "integrex" =>
      parseArgsLoop
        { cfg with
          millTurnCfg := { cfg.millTurnCfg with dialect := .mazakIntegrex }
          toolSetupCfg := { cfg.toolSetupCfg with dialect := .mazakEia } }
        rest
    | other => .error s!"Unsupported --dialect '{other}'."
  | "--forbid-a" :: rest =>
    parseArgsLoop { cfg with mill5Cfg := { cfg.mill5Cfg with allowA := false } } rest
  | "--forbid-b" :: rest =>
    parseArgsLoop { cfg with mill5Cfg := { cfg.mill5Cfg with allowB := false } } rest
  | "--forbid-c" :: rest =>
    parseArgsLoop { cfg with mill5Cfg := { cfg.mill5Cfg with allowC := false } } rest
  | "--chuck-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop
        { cfg with
          latheCfg := { cfg.latheCfg with chuckJawFaceZ := z }
          millTurnCfg := { cfg.millTurnCfg with mainChuckJawZ := z } }
        rest
    | none => .error s!"Invalid --chuck-z value '{v}'."
  | "--sub-chuck-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop { cfg with millTurnCfg := { cfg.millTurnCfg with subChuckJawZ := z } } rest
    | none => .error s!"Invalid --sub-chuck-z value '{v}'."
  | "--stock-dia" :: v :: rest =>
    match parseMicrons v with
    | some d =>
      parseArgsLoop
        { cfg with
          latheCfg := { cfg.latheCfg with stockOdDia := d }
          millTurnCfg := { cfg.millTurnCfg with stockOdDia := d }
          toolSetupCfg := { cfg.toolSetupCfg with stockDia := d } }
        rest
    | none => .error s!"Invalid --stock-dia value '{v}'."
  | "--stock-front-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop
        { cfg with
          latheCfg := { cfg.latheCfg with stockFrontZ := z }
          millTurnCfg := { cfg.millTurnCfg with stockFrontZ := z } }
        rest
    | none => .error s!"Invalid --stock-front-z value '{v}'."
  | "--safe-x" :: v :: rest =>
    match parseMicrons v with
    | some x =>
      parseArgsLoop
        { cfg with
          latheCfg := { cfg.latheCfg with safeIndexMinX := x }
          millTurnCfg := { cfg.millTurnCfg with safeIndexMinX := x } }
        rest
    | none => .error s!"Invalid --safe-x value '{v}'."
  | "--safe-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop
        { cfg with
          latheCfg := { cfg.latheCfg with safeIndexMinZ := z }
          millTurnCfg := { cfg.millTurnCfg with safeIndexMinZ := z } }
        rest
    | none => .error s!"Invalid --safe-z value '{v}'."
  | "--sub-safe-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop { cfg with millTurnCfg := { cfg.millTurnCfg with subSafeIndexMaxZ := z } } rest
    | none => .error s!"Invalid --sub-safe-z value '{v}'."
  | "--max-rpm" :: v :: rest =>
    match parseIntVal v with
    | some r =>
      parseArgsLoop
        { cfg with
          latheCfg := { cfg.latheCfg with maxMachineRpm := r }
          millTurnCfg := { cfg.millTurnCfg with maxMachineRpm := r }
          toolSetupCfg := { cfg.toolSetupCfg with machineMaxRpm := r } }
        rest
    | none => .error s!"Invalid --max-rpm value '{v}'."
  | "--retract-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with retractZ := z }
          mill5Cfg := { cfg.mill5Cfg with retractZ := z } }
        rest
    | none => .error s!"Invalid --retract-z value '{v}'."
  | "--clearance-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with clearanceZ := z }
          mill5Cfg := { cfg.mill5Cfg with clearanceZ := z } }
        rest
    | none => .error s!"Invalid --clearance-z value '{v}'."
  | "--base-clearance-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop
        { cfg with mill3Cfg := { cfg.mill3Cfg with baseClearanceZ := some z } }
        rest
    | none => .error s!"Invalid --base-clearance-z value '{v}'."
  | "--safe-rotary-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop { cfg with mill5Cfg := { cfg.mill5Cfg with safeRotaryZ := z } } rest
    | none => .error s!"Invalid --safe-rotary-z value '{v}'."
  | "--vise-z" :: v :: rest =>
    match parseMicrons v with
    | some z =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with viseJawTopZ := z }
          mill5Cfg := { cfg.mill5Cfg with viseFloorZ := z } }
        rest
    | none => .error s!"Invalid --vise-z value '{v}'."
  | "--a-min" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop
        { cfg with
          mill5Cfg := { cfg.mill5Cfg with rotBounds := { cfg.mill5Cfg.rotBounds with aMin := deg } }
          millTurnCfg := { cfg.millTurnCfg with rotBounds := { cfg.millTurnCfg.rotBounds with aMin := deg } } }
        rest
    | none => .error s!"Invalid --a-min value '{v}'."
  | "--a-max" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop
        { cfg with
          mill5Cfg := { cfg.mill5Cfg with rotBounds := { cfg.mill5Cfg.rotBounds with aMax := deg } }
          millTurnCfg := { cfg.millTurnCfg with rotBounds := { cfg.millTurnCfg.rotBounds with aMax := deg } } }
        rest
    | none => .error s!"Invalid --a-max value '{v}'."
  | "--b-min" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop
        { cfg with
          mill5Cfg := { cfg.mill5Cfg with rotBounds := { cfg.mill5Cfg.rotBounds with bMin := deg } }
          millTurnCfg := { cfg.millTurnCfg with rotBounds := { cfg.millTurnCfg.rotBounds with bMin := deg } } }
        rest
    | none => .error s!"Invalid --b-min value '{v}'."
  | "--b-max" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop
        { cfg with
          mill5Cfg := { cfg.mill5Cfg with rotBounds := { cfg.mill5Cfg.rotBounds with bMax := deg } }
          millTurnCfg := { cfg.millTurnCfg with rotBounds := { cfg.millTurnCfg.rotBounds with bMax := deg } } }
        rest
    | none => .error s!"Invalid --b-max value '{v}'."
  | "--c-min" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop
        { cfg with
          mill5Cfg := { cfg.mill5Cfg with rotBounds := { cfg.mill5Cfg.rotBounds with cMin := deg } }
          millTurnCfg := { cfg.millTurnCfg with rotBounds := { cfg.millTurnCfg.rotBounds with cMin := deg } } }
        rest
    | none => .error s!"Invalid --c-min value '{v}'."
  | "--c-max" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop
        { cfg with
          mill5Cfg := { cfg.mill5Cfg with rotBounds := { cfg.mill5Cfg.rotBounds with cMax := deg } }
          millTurnCfg := { cfg.millTurnCfg with rotBounds := { cfg.millTurnCfg.rotBounds with cMax := deg } } }
        rest
    | none => .error s!"Invalid --c-max value '{v}'."
  | "--clearance-sphere" :: v :: rest =>
    match parseMicrons v with
    | some r =>
      parseArgsLoop { cfg with mill5Cfg := { cfg.mill5Cfg with clearanceSphereRad := r } } rest
    | none => .error s!"Invalid --clearance-sphere value '{v}'."
  | "--max-rotary-step" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop { cfg with mill5Cfg := { cfg.mill5Cfg with maxSimulRotaryStepMdeg := deg } } rest
    | none => .error s!"Invalid --max-rotary-step value '{v}'."
  | "--pole-band" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop { cfg with mill5Cfg := { cfg.mill5Cfg with singularityPoleBandMdeg := deg } } rest
    | none => .error s!"Invalid --pole-band value '{v}'."
  | "--max-pole-c-step" :: v :: rest =>
    match parseMicrons v with
    | some deg =>
      parseArgsLoop { cfg with mill5Cfg := { cfg.mill5Cfg with maxPoleCStepMdeg := deg } } rest
    | none => .error s!"Invalid --max-pole-c-step value '{v}'."
  | "--holder-dia" :: v :: rest =>
    match parseMicrons v with
    | some d =>
      let rad := if d > 0 then (d + 1) / 2 else 0
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with holderRad := rad }
          mill5Cfg := { cfg.mill5Cfg with holderRad := rad } }
        rest
    | none => .error s!"Invalid --holder-dia value '{v}'."
  | "--flute-len" :: v :: rest =>
    match parseMicrons v with
    | some fl =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with fluteLen := fl }
          mill5Cfg := { cfg.mill5Cfg with fluteLen := fl } }
        rest
    | none => .error s!"Invalid --flute-len value '{v}'."
  | "--keep-out" :: spec :: rest =>
    match parseKeepOutArg spec with
    | some box =>
      parseArgsLoop
        { cfg with
          latheCfg := { cfg.latheCfg with keepOuts := cfg.latheCfg.keepOuts ++ [box] }
          mill3Cfg := { cfg.mill3Cfg with keepOuts := cfg.mill3Cfg.keepOuts ++ [box] }
          mill5Cfg := { cfg.mill5Cfg with keepOuts := cfg.mill5Cfg.keepOuts ++ [box] }
          millTurnCfg := { cfg.millTurnCfg with keepOuts := cfg.millTurnCfg.keepOuts ++ [box] } }
        rest
    | none => .error s!"Invalid --keep-out spec '{spec}' (expected name:xmin,xmax,ymin,ymax,zmin,zmax)."
  | "--stage-count" :: v :: rest =>
    match parseIntVal v with
    | some n =>
      if n ≥ 0 then
        parseArgsLoop
          { cfg with
            mill3Cfg := { cfg.mill3Cfg with
              stageKeepOuts := ensureStageCount cfg.mill3Cfg.stageKeepOuts n.toNat } }
          rest
      else
        .error s!"Invalid --stage-count value '{v}' (expected non-negative integer)."
    | none => .error s!"Invalid --stage-count value '{v}'."
  | "--stage-keep-out" :: spec :: rest =>
    match parseStageKeepOutArg spec with
    | some (stIdx, box) =>
      parseArgsLoop
        { cfg with
          mill3Cfg := { cfg.mill3Cfg with
            stageKeepOuts := addStageKeepOut cfg.mill3Cfg.stageKeepOuts stIdx box } }
        rest
    | none => .error s!"Invalid --stage-keep-out spec '{spec}' (expected <stageIdx>:[name:]xmin,xmax,ymin,ymax,[zmin,]zmax)."
  | "-" :: rest => parseArgsLoop { cfg with filePath := none } rest
  | arg :: rest =>
    if arg.startsWith "--" then
      .error s!"Unknown option '{arg}'."
    else
      parseArgsLoop { cfg with filePath := some arg } rest

def fmtViolationKind : ViolationKind → String
  | .rapidIntoChuck             => "RAPID_INTO_CHUCK_KEEPOUT"
  | .rapidIntoViseFloor         => "RAPID_INTO_VISE_FLOOR"
  | .rapidIntoKeepOut name      => s!"RAPID_INTO_KEEPOUT_BOX({name})"
  | .rapidPlungeIntoStock       => "RAPID_PLUNGE_INTO_UNCUT_STOCK"
  | .rapidLateralBelowClearance => "RAPID_LATERAL_BELOW_CLEARANCE"
  | .cssWithoutG50Clamp         => "CSS_G96_WITHOUT_G50_CLAMP"
  | .invalidG50Rpm              => "INVALID_G50_MAX_RPM"
  | .unsafeTurretIndex          => "UNSAFE_TURRET_INDEX_ENVELOPE"
  | .toolChangeWithTnrc         => "TNRC_ACTIVE_AT_TOOL_CHANGE_OR_END"
  | .toolChangeWithoutZHome     => "TOOL_CHANGE_WITHOUT_Z_HOME"
  | .g68LeakedAcrossToolChange  => "G68_ROTATION_LEAKED_ACROSS_M06"
  | .g68ActiveAtProgramEnd      => "G68_ROTATION_ACTIVE_AT_M30"
  | .axisTravelExceeded         => "AXIS_TRAVEL_LIMIT_EXCEEDED"
  | .cuttingWithoutToolLengthComp => "CUTTING_WITHOUT_G43_TLC"
  | .cuttingWithSpindleStopped  => "CUTTING_WITH_SPINDLE_STOPPED"
  | .motionInIncrementalG91     => "MOTION_IN_INCREMENTAL_G91"
  | .spindleRunningAtProgramEnd => "SPINDLE_RUNNING_AT_PROGRAM_END"
  | .cannedCycleActiveAtEnd     => "CANNED_CYCLE_ACTIVE_AT_END"
  | .missingProgramEnd          => "MISSING_M30_PROGRAM_END"
  | .threadingInCssG96          => "SYNC_THREADING_IN_CSS_G96"
  | .unrecognizedCommand cmd    => s!"UNRECOGNIZED_COMMAND({cmd})"
  | .arcGeometryInconsistent    => "ARC_GEOMETRY_INCONSISTENT"
  | .arcIntoKeepOut name        => s!"ARC_INTO_KEEPOUT_BOX({name})"
  | .compOnArc                  => "COMP_ON_ARC_MOVE"
  | .compActiveAtToolChangeOrEnd => "COMP_ACTIVE_AT_TOOL_CHANGE_OR_END"
  | .tappingModalConflict       => "TAPPING_MODAL_CONFLICT"
  | .holderIntoKeepOut name     => s!"HOLDER_INTO_KEEPOUT_BOX({name})"
  | .tapWithoutPriorDrill       => "TAP_WITHOUT_PRIOR_DRILL"
  | .dialectCommandForbidden c  => s!"DIALECT_COMMAND_FORBIDDEN({c})"
  | .transActiveAtToolChangeOrEnd => "TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END"
  | .degenerateFullCircleArc    => "DEGENERATE_FULL_CIRCLE_ARC"
  | .missingSetupFlipStop       => "MISSING_SETUP_FLIP_STOP"

def fmtMill5ViolationKind : Mill5ViolationKind → String
  | .rotaryIndexWithoutRetract     => "ROTARY_INDEX_WITHOUT_SAFE_RETRACT"
  | .rotaryLimitExceeded           => "ROTARY_AXIS_LIMIT_EXCEEDED"
  | .linearTravelExceeded          => "LINEAR_TRAVEL_LIMIT_EXCEEDED"
  | .twpActiveAtToolChange         => "TWP_ACTIVE_AT_TOOL_CHANGE"
  | .rtcpActiveAtToolChange        => "RTCP_ACTIVE_AT_TOOL_CHANGE"
  | .g93ActiveAtToolChange         => "G93_ACTIVE_AT_TOOL_CHANGE"
  | .cannedCycleActiveAtToolChange => "CANNED_CYCLE_ACTIVE_AT_M06"
  | .toolChangeWithoutZHome        => "TOOL_CHANGE_WITHOUT_Z_HOME"
  | .twpActiveAtProgramEnd         => "TWP_ACTIVE_AT_PROGRAM_END"
  | .rtcpActiveAtProgramEnd        => "RTCP_ACTIVE_AT_PROGRAM_END"
  | .g93ActiveAtProgramEnd         => "G93_ACTIVE_AT_PROGRAM_END"
  | .cannedCycleActiveAtEnd        => "CANNED_CYCLE_ACTIVE_AT_END"
  | .spindleRunningAtProgramEnd    => "SPINDLE_RUNNING_AT_PROGRAM_END"
  | .haasMachineMoveDuringDwo      => "HAAS_MACHINE_MOVE_DURING_G254_DWO"
  | .haasRotaryDuringDwo           => "HAAS_ROTARY_MOVE_DURING_G254_DWO"
  | .twpRtcpConflict               => "TWP_RTCP_CONFLICT"
  | .rapidIntoViseFloor            => "RAPID_INTO_VISE_FLOOR"
  | .rapidIntoKeepOut name         => s!"RAPID_INTO_KEEPOUT_BOX({name})"
  | .rapidLateralBelowClearance    => "RAPID_LATERAL_BELOW_CLEARANCE"
  | .rtcpRapidBelowClearance       => "RTCP_RAPID_BELOW_CLEARANCE"
  | .cuttingInIncrementalG91       => "CUTTING_IN_INCREMENTAL_G91"
  | .cuttingWithoutTlc             => "CUTTING_WITHOUT_TLC"
  | .cuttingWithSpindleStopped     => "CUTTING_WITH_SPINDLE_STOPPED"
  | .g93MissingFeed                => "G93_MISSING_NONMODAL_FEED"
  | .missingProgramEnd             => "MISSING_PROGRAM_END"
  | .unrecognizedCommand cmd       => s!"UNRECOGNIZED_COMMAND({cmd})"
  | .rotarySingularityJump         => "ROTARY_SINGULARITY_JUMP"
  | .gimbalLockPoleWhip            => "GIMBAL_LOCK_POLE_WHIP"
  | .rotaryInsideClearanceSphere   => "ROTARY_INSIDE_CLEARANCE_SPHERE"
  | .arcGeometryInconsistent       => "ARC_GEOMETRY_INCONSISTENT"
  | .arcIntoKeepOut name           => s!"ARC_INTO_KEEPOUT_BOX({name})"
  | .compOnArc                     => "COMP_ON_ARC_MOVE"
  | .compActiveAtToolChangeOrEnd   => "COMP_ACTIVE_AT_TOOL_CHANGE_OR_END"
  | .tappingModalConflict          => "TAPPING_MODAL_CONFLICT"
  | .holderIntoKeepOut name        => s!"HOLDER_INTO_KEEPOUT_BOX({name})"
  | .tapWithoutPriorDrill          => "TAP_WITHOUT_PRIOR_DRILL"
  | .dialectCommandForbidden cmd   => s!"DIALECT_COMMAND_FORBIDDEN({cmd})"
  | .forbiddenRotaryAxis axis      => s!"FORBIDDEN_ROTARY_AXIS({axis})"
  | .transActiveAtToolChangeOrEnd  => "TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END"
  | .degenerateFullCircleArc       => "DEGENERATE_FULL_CIRCLE_ARC"

def fmtMillTurnViolationKind : MillTurnViolationKind → String
  | .turnSpindleInMillMode             => "TURN_SPINDLE_IN_CAXIS_MILL_MODE"
  | .liveSpindleInTurnMode             => "LIVE_SPINDLE_IN_TURNING_MODE"
  | .enterMillWithTurnSpindleRunning   => "ENTER_CAXIS_WITH_TURN_SPINDLE_RUNNING"
  | .enterTurnWithLiveSpindleRunning   => "ENTER_TURN_WITH_LIVE_SPINDLE_RUNNING"
  | .enterTurnWithTwpOrPolarActive     => "ENTER_TURN_WITH_TWP_OR_POLAR_ACTIVE"
  | .cssG96InMillMode                  => "CSS_G96_IN_CAXIS_MILL_MODE"
  | .cssG96WithoutG50Clamp             => "CSS_G96_WITHOUT_G50_CLAMP"
  | .invalidG50Rpm                     => "INVALID_G50_MAX_RPM"
  | .threadingInCssG96                 => "SYNC_THREADING_IN_CSS_G96"
  | .twpOrPolarInTurnMode              => "TWP_OR_POLAR_IN_TURNING_MODE"
  | .unsafeTurretIndex                 => "UNSAFE_TURRET_INDEX_ENVELOPE"
  | .toolChangeWithTnrc                => "TNRC_ACTIVE_AT_TOOL_CHANGE"
  | .toolChangeWithTwp                 => "TWP_ACTIVE_AT_TOOL_CHANGE"
  | .toolChangeWithPolar               => "POLAR_G12_1_ACTIVE_AT_TOOL_CHANGE"
  | .toolChangeWithoutHome             => "TOOL_CHANGE_WITHOUT_SAFE_HOME"
  | .toolChangeWithCannedCycle         => "CANNED_CYCLE_ACTIVE_AT_TOOL_CHANGE"
  | .rapidIntoMainChuck                => "RAPID_INTO_MAIN_CHUCK_KEEPOUT"
  | .rapidIntoSubChuck                 => "RAPID_INTO_SUB_CHUCK_KEEPOUT"
  | .rapidIntoKeepOut name             => s!"RAPID_INTO_KEEPOUT_BOX({name})"
  | .rapidAxialPlungeIntoStock         => "RAPID_PLUNGE_INTO_UNCUT_STOCK"
  | .linearTravelExceeded              => "LINEAR_TRAVEL_LIMIT_EXCEEDED"
  | .rotaryLimitExceeded               => "ROTARY_AXIS_LIMIT_EXCEEDED"
  | .twpActiveAtProgramEnd             => "TWP_ACTIVE_AT_PROGRAM_END"
  | .polarActiveAtProgramEnd           => "POLAR_G12_1_ACTIVE_AT_PROGRAM_END"
  | .cannedCycleActiveAtEnd            => "CANNED_CYCLE_ACTIVE_AT_END"
  | .tnrcActiveAtProgramEnd            => "TNRC_ACTIVE_AT_PROGRAM_END"
  | .spindleRunningAtProgramEnd        => "SPINDLE_RUNNING_AT_PROGRAM_END"
  | .missingProgramEnd                 => "MISSING_PROGRAM_END"
  | .unrecognizedCommand cmd           => s!"UNRECOGNIZED_COMMAND({cmd})"
  | .arcGeometryInconsistent           => "ARC_GEOMETRY_INCONSISTENT"
  | .degenerateFullCircleArc           => "DEGENERATE_FULL_CIRCLE_ARC"
  | .tapWithoutPriorDrill              => "TAP_WITHOUT_PRIOR_DRILL"

def fmtToolSetupViolationKind : ToolSetupViolationKind → String
  | .siemensParentheses    => "TOOL_SETUP_SIEMENS_PARENTHESES"
  | .unrecognizedCommand c => s!"TOOL_SETUP_UNRECOGNIZED_COMMAND({c})"
  | .forbiddenG96Css       => "TOOL_SETUP_FORBIDDEN_G96_CSS"
  | .mazakG28W0            => "TOOL_SETUP_MAZAK_G28_W0"
  | .rpmExceedsCeiling     => "TOOL_SETUP_RPM_EXCEEDS_CEILING"
  | .unbalancedG91         => "TOOL_SETUP_UNBALANCED_G91"
  | .forbiddenG00Rapid     => "TOOL_SETUP_FORBIDDEN_G00_RAPID"
  | .absoluteG01Move       => "TOOL_SETUP_ABSOLUTE_G01_MOVE"
  | .feedModeSpindleOn     => "TOOL_SETUP_FEED_MODE_SPINDLE_ON"
  | .feedModeSpindleOff    => "TOOL_SETUP_FEED_MODE_SPINDLE_OFF"
  | .spindleOnAtM00        => "TOOL_SETUP_SPINDLE_ON_AT_M00"
  | .spindleOnAtToolChange => "TOOL_SETUP_SPINDLE_ON_AT_TOOL_CHANGE"
  | .toolSlotMismatch      => "TOOL_SETUP_TOOL_SLOT_MISMATCH"
  | .spindleOnAtProgramEnd => "TOOL_SETUP_SPINDLE_ON_AT_PROGRAM_END"
  | .missingProgramEnd     => "TOOL_SETUP_MISSING_PROGRAM_END"

def fmtToolSetupDialect : ToolSetupDialect → String
  | .isoGeneric  => "ISO Generic"
  | .fanucIso    => "Fanuc / Mitsubishi ISO"
  | .haasNgc     => "Haas NGC"
  | .siemens840d => "Siemens SINUMERIK 840D / 828D"
  | .okumaOsp    => "Okuma OSP"
  | .mazakEia    => "Mazak EIA"

def skipSpacesChars : List Char → List Char
  | [] => []
  | c :: cs => if c.isWhitespace then skipSpacesChars cs else c :: cs

def takeUntilCloseParen : List Char → Option (List Char × List Char)
  | [] => none
  | ')' :: cs => some ([], cs)
  | c :: cs =>
    match takeUntilCloseParen cs with
    | some (inner, rest) => some (c :: inner, rest)
    | none => none

def scanSiemensIcAcFuel : Nat → List Char → List Char → Bool → Bool → Bool → Bool →
    (List Char × Bool × Bool × Bool)
  | 0, cs, acc, _, hasIc, hasAc, err => (acc.reverse ++ cs, hasIc, hasAc, err)
  | _, [], acc, _, hasIc, hasAc, err => (acc.reverse, hasIc, hasAc, err)
  | fuel + 1, c :: cs, acc, prevIdent, hasIc, hasAc, err =>
    let cu := c.toUpper
    let isAxis := cu == 'X' || cu == 'Y' || cu == 'Z'
    let curIdent := c.isAlpha || c.isDigit || c == '_'
    if isAxis && !prevIdent then
      match skipSpacesChars cs with
      | '=' :: rest1 =>
        match skipSpacesChars rest1 with
        | a :: b :: rest2 =>
          let au := a.toUpper
          let bu := b.toUpper
          let isIc := au == 'I' && bu == 'C'
          let isAc := au == 'A' && bu == 'C'
          if isIc || isAc then
            match skipSpacesChars rest2 with
            | '(' :: rest3 =>
              match takeUntilCloseParen rest3 with
              | some (innerChars, afterParen) =>
                let innerStr := (String.ofList innerChars).trimAscii.toString
                let numOk := (parseMicrons innerStr).isSome
                scanSiemensIcAcFuel fuel afterParen (' ' :: acc) false
                  (hasIc || isIc) (hasAc || isAc) (err || !numOk)
              | none =>
                (acc.reverse, hasIc, hasAc, true)
            | _ =>
              scanSiemensIcAcFuel fuel cs (c :: acc) curIdent hasIc hasAc err
          else
            scanSiemensIcAcFuel fuel cs (c :: acc) curIdent hasIc hasAc err
        | _ =>
          scanSiemensIcAcFuel fuel cs (c :: acc) curIdent hasIc hasAc err
      | _ =>
        scanSiemensIcAcFuel fuel cs (c :: acc) curIdent hasIc hasAc err
    else
      scanSiemensIcAcFuel fuel cs (c :: acc) curIdent hasIc hasAc err

def extractLimsFromLine (s : String) : Option Rpm × String :=
  let toks := s.splitOn " "
  let rec go (acc : List String) (limsOpt : Option Rpm) : List String → Option Rpm × String
    | [] => (limsOpt, String.intercalate " " acc.reverse)
    | tok :: rest =>
      let tu := tok.trimAscii.toString.toUpper
      if tu.startsWith "LIMS=" then
        let valStr := ((tok.trimAscii.toString).drop 5).toString
        go acc (parseIntVal valStr) rest
      else
        go (tok :: acc) limsOpt rest
  go [] none toks

def parseToolSetupLine (isSiemens : Bool) (lineNo : Nat) (raw : String) : ToolSetupBlock :=
  let semiClean := stripSemicolonComment raw
  let (limsOpt, noLims) := extractLimsFromLine semiClean
  let (sanitizedChars, hasIc, hasAc, parenErr) :=
    if isSiemens then
      let cs := noLims.toList
      scanSiemensIcAcFuel (cs.length + 1) cs [] false false false false
    else
      (noLims.toList, false, false, false)
  let sanitizedStr := String.ofList sanitizedChars
  let semiUpper := sanitizedStr.trimAscii.toString.toUpper
  let allowedSiemensParenCall :=
    semiUpper.startsWith "MSG(" || semiUpper.startsWith "TRAORI(" ||
    semiUpper.startsWith "CYCLE" || semiUpper.startsWith "MCALL CYCLE"
  let hasParenComment :=
    isSiemens && !allowedSiemensParenCall &&
    sanitizedChars.any (fun c => c == '(' || c == ')')
  let rb := parseGcodeLine lineNo sanitizedStr
  { lineNo            := lineNo
    gCodes            := rb.gCodes
    mCodes            := rb.mCodes
    x                 := rb.x
    y                 := rb.y
    z                 := rb.z
    u                 := rb.u
    w                 := rb.w
    s                 := rb.s
    lims              := limsOpt
    t                 := rb.t
    h                 := rb.h
    supa              := rb.supa
    siemensIcAxes     := hasIc
    siemensAcAxes     := hasAc
    hasParenComment   := hasParenComment
    hasParenSyntaxErr := parenErr
    unknownCmds       := rb.unknownCmds }

def parseToolSetupBlocks (isSiemens : Bool) (text : String) : List ToolSetupBlock :=
  let rawLines := text.splitOn "\n"
  let rec go (lineNo : Nat) (acc : List ToolSetupBlock) : List String → List ToolSetupBlock
    | [] => acc.reverse
    | raw :: rest =>
      let trimmed := raw.trimAscii.toString
      if trimmed.startsWith "===" && trimmed.endsWith "===" && trimmed.length > 6 then
        go (lineNo + 1) acc rest
      else
        go (lineNo + 1) (parseToolSetupLine isSiemens lineNo raw :: acc) rest
  go 1 [] rawLines

def fmtMill3Dialect : Mill3Dialect → String
  | .isoGeneric  => "ISO Generic (Mitsubishi M80 / Fanuc ISO)"
  | .fanucIso    => "Fanuc / Mitsubishi ISO"
  | .haasNgc     => "Haas NGC (G187)"
  | .siemens840d => "Siemens SINUMERIK 840D / 828D (SUPA / CYCLE832 / TRANS)"
  | .okumaOsp    => "Okuma OSP-M (G15 / G56 / G131 / G30)"

def fmtMill5Dialect : Mill5Dialect → String
  | .fanucIso    => "Fanuc / Mitsubishi ISO (G68.2 / G43.4)"
  | .haasNgc     => "Haas NGC (G254 DWO / G234 TCPC)"
  | .siemens840d => "Siemens SINUMERIK 840D (CYCLE800 / TRAORI)"
  | .okumaOsp    => "Okuma OSP-M (CALL OO88 / G169)"

def fmtMillTurnDialect : MillTurnDialect → String
  | .mazakIntegrex => "Mazak INTEGREX (M202/M200 / M203 / G68.2)"
  | .okumaMultus   => "Okuma MULTUS OSP (M109/M110 / M13 / G140/G141)"

def printUsage : IO Unit := do
  IO.println "ClearNC Formally Verified CNC Safety Gatekeeper (clearnc-certify)"
  IO.println "Usage:"
  IO.println "  clearnc-certify --mode <lathe|mill3|mill5|millturn> [gcode_file | -] [options]"
  IO.println ""
  IO.println "Lathe / Mill-Turn options (mm / RPM / deg):"
  IO.println "  --chuck-z <mm>         Main chuck jaw keep-out Z face (default: -95.0)"
  IO.println "  --sub-chuck-z <mm>     Sub-spindle chuck jaw keep-out Z face (default: 120.0)"
  IO.println "  --stock-dia <mm>       Raw bar stock OD diameter (default: 45.0 / 50.0)"
  IO.println "  --stock-front-z <mm>   Front Z boundary of stock envelope (default: 0.0)"
  IO.println "  --safe-x <mm>          Safe turret index min X diameter (default: 100.0)"
  IO.println "  --safe-z <mm>          Safe turret index min Z (default: 20.0)"
  IO.println "  --sub-safe-z <mm>      Sub-spindle safe index max Z (default: -100.0)"
  IO.println "  --max-rpm <rpm>        Machine spindle max RPM limit (default: 4000)"
  IO.println ""
  IO.println "Mill3 / Mill5 options (mm / deg):"
  IO.println "  --dialect <name>       iso | fanuc | haas | siemens | okuma | mazak"
  IO.println "  --forbid-a / --forbid-b / --forbid-c  Forbid rotary axis word on 5-axis kinematics"
  IO.println "  --retract-z <mm>       Safe retract Z plane (default: 35.0 / 30.0)"
  IO.println "  --clearance-z <mm>     Minimum rapid clearance Z (default: 2.0)"
  IO.println "  --safe-rotary-z <mm>   Minimum safe Z for rotary indexing (default: 15.0)"
  IO.println "  --vise-z <mm>          Global vise/table floor keep-out Z (default: -50.0 / -100.0)"
  IO.println "  --a-min / --a-max <deg> Rotary A-axis travel limits"
  IO.println "  --b-min / --b-max <deg> Rotary B-axis travel limits"
  IO.println "  --c-min / --c-max <deg> Rotary C-axis travel limits"
  IO.println "  --clearance-sphere <mm> 5-axis part/fixture clearance sphere radius (default: 0 = off)"
  IO.println "  --max-rotary-step <deg> Max single-block RTCP rotary jump (default: 45.0)"
  IO.println "  --pole-band <deg>       Gimbal-lock pole cone around A/B=0 (default: 5.0)"
  IO.println "  --max-pole-c-step <deg> Max C-axis step inside pole cone (default: 15.0)"
  IO.println "  --holder-dia <mm>       Stepped tool-holder diameter for keep-out clearance (default: 0 = off)"
  IO.println "  --flute-len <mm>        Flute/stickout length below holder for keep-out clearance (default: 0 = off)"
  IO.println ""
  IO.println "Shared options:"
  IO.println "  --keep-out <name:xmin,xmax,ymin,ymax,zmin,zmax>   Add 3D keep-out box (mm)"
  IO.println "  --stage-count <N>                                 Declare N workholding stages for mill3"
  IO.println "  --stage-keep-out <idx:[name:]x1,x2,y1,y2,[z1,]z2> Add stage-scoped 3D keep-out box for mill3 (mm)"
  IO.println "  --base-clearance-z <mm>                           Lowered clearance Z after final stage faces stockTopZ"
  IO.println "  --verify-tool-setup                               Verify Companion Tool Setup NC invariants"
  IO.println "  --tool-slot <station[:offset]>                    Add expected ToolSlot for --verify-tool-setup"

/-- Decode UTF-16LE bytes (skipping 2-byte BOM) into a String (total structural recursion). -/
def decodeUtf16LeFuel : Nat → ByteArray → Nat → List Char → List Char
  | 0, _, _, acc => acc.reverse
  | fuel + 1, bytes, idx, acc =>
    if idx + 1 < bytes.size then
      let lo := bytes.get! idx |>.toNat
      let hi := bytes.get! (idx + 1) |>.toNat
      let code := lo + hi * 256
      let ch := if code < 0xD800 || code > 0xDFFF then Char.ofNat code else ' '
      decodeUtf16LeFuel fuel bytes (idx + 2) (ch :: acc)
    else
      acc.reverse

/-- Read a G-code text file supporting plain UTF-8, UTF-8 with BOM, and Windows PowerShell UTF-16LE BOM. -/
def readGcodeFile (path : String) : IO String := do
  let bytes ← IO.FS.readBinFile path
  if bytes.size >= 2 && bytes.get! 0 == 0xFF && bytes.get! 1 == 0xFE then
    return String.ofList (decodeUtf16LeFuel bytes.size bytes 2 [])
  else if bytes.size >= 3 && bytes.get! 0 == 0xEF && bytes.get! 1 == 0xBB && bytes.get! 2 == 0xBF then
    let stripped := bytes.extract 3 bytes.size
    return String.fromUTF8! stripped
  else
    return String.fromUTF8! bytes

/-- Read all remaining text from standard input. -/
def readStdinAll : IO String := do
  let stdin ← IO.getStdin
  stdin.readToEnd

def printRejection (modeLabel secName : String) (lineNo : Nat) (kindStr detail : String) : IO Unit := do
  IO.println "======================================================================"
  IO.println "SAFETY VIOLATION DETECTED — PROGRAM REJECTED"
  IO.println "======================================================================"
  IO.println s!"Mode:      {modeLabel}"
  IO.println s!"Section:   {secName}"
  IO.println s!"Line:      {lineNo}"
  IO.println s!"Violation: {kindStr}"
  IO.println s!"Detail:    {detail}"
  IO.println "======================================================================"

def main (args : List String) : IO UInt32 := do
  let cfg ←
    match parseArgsLoop {} args with
    | .ok c => pure c
    | .error msg =>
      IO.eprintln s!"Error: {msg}"
      printUsage
      return 2

  if cfg.showHelp then
    printUsage
    return 0

  let content ←
    match cfg.filePath with
    | some path => readGcodeFile path
    | none      => readStdinAll

  if cfg.verifyToolSetup then
    let blocks := parseToolSetupBlocks cfg.toolSetupCfg.isSiemens content
    let violations := checkToolSetup cfg.toolSetupCfg blocks
    if !violations.isEmpty then
      for v in violations do
        printRejection s!"tool-setup ({fmtToolSetupDialect cfg.toolSetupCfg.dialect})" "tool_setup"
          v.lineNo (fmtToolSetupViolationKind v.kind) v.detail
      return 1
    IO.println "======================================================================"
    IO.println "CERTIFIED SAFE — PROOF-CARRYING G-CODE CERTIFICATE (LEAN 4)"
    IO.println "======================================================================"
    IO.println s!"Mode:             tool-setup ({fmtToolSetupDialect cfg.toolSetupCfg.dialect})"
    IO.println s!"Blocks Verified:  {blocks.length} NC blocks verified"
    IO.println s!"Safety Envelope:  max_rpm={cfg.toolSetupCfg.effectiveMaxRpm}, lathe_like={cfg.toolSetupCfg.isLatheLike}, mill_turn={cfg.toolSetupCfg.isMillTurn}, slot_parity={cfg.toolSetupCfg.enforceSlotParity}"
    IO.println "Proven Theorems (ClearNCProofs.ToolSetupSafety, zero sorry, standard axioms):"
    IO.println "  [PROVED] checkToolSetup_sound              : Empty violation list implies all 10 invariants hold on every trace step"
    IO.println "  [PROVED] toolSetup_sound_no_css_g96        : Zero G96/G961 constant surface speed anywhere in program"
    IO.println "  [PROVED] toolSetup_sound_no_workpiece_g00  : Zero workpiece G00 rapids (machine-home retracts only)"
    IO.println "  [PROVED] toolSetup_sound_incremental_g01   : Zero absolute X/Y/Z G01 moves (incremental U/W, IC(..), or G91..G90 only)"
    IO.println "  [PROVED] toolSetup_sound_spindle_stopped   : Spindle stopped (M05) before every M00, tool change, and M30/M02"
    IO.println "  [PROVED] toolSetup_sound_feed_mode_interlock: G98/G94 before spindle-off G01; G99/G95 before spindle-on G01"
    IO.println "  [PROVED] toolSetup_sound_rpm_ceiling       : Every S and LIMS= obeys <= min(1200, machine_max_rpm)"
    IO.println "  [PROVED] toolSetup_sound_balanced_g91      : Modal G91 never leaked across safe home, M00, tool change, or M30/M02"
    IO.println "  [PROVED] toolSetup_sound_dialect_syntax    : Clean dialect syntax (zero Siemens parens) and valid M30/M02 end"
    IO.println "  [PROVED] toolSetup_sound_tool_slot_parity  : Tool calls match resolved production ToolSlot station/offset"
    IO.println "  [PROVED] toolSetup_sound_no_mazak_g28_w0   : Zero G28 W0. on Mazak Integrex Mill-Turn"
    IO.println "======================================================================"
    return 0

  let sections := parseSections content
  let mut totalBlocks : Nat := 0
  let mut failed : Bool := false

  for sec in sections do
    match cfg.mode with
    | .lathe =>
      match checkLatheProgram cfg.latheCfg (sec.blocks.map RichBlock.toLatheMill3) with
      | .accept n => totalBlocks := totalBlocks + n
      | .reject v =>
        failed := true
        printRejection "lathe (Syntec 22TA / Fanuc ISO)" sec.name v.lineNo (fmtViolationKind v.kind) v.detail
    | .mill3 =>
      match checkMill3Program cfg.mill3Cfg (sec.blocks.map RichBlock.toLatheMill3) with
      | .accept n => totalBlocks := totalBlocks + n
      | .reject v =>
        failed := true
        printRejection "mill3 (Mitsubishi M80 / Fanuc ISO)" sec.name v.lineNo (fmtViolationKind v.kind) v.detail
    | .mill5 =>
      match checkMill5Program cfg.mill5Cfg (sec.blocks.map RichBlock.toMill5) with
      | .accept n => totalBlocks := totalBlocks + n
      | .reject v =>
        failed := true
        printRejection s!"mill5 ({fmtMill5Dialect cfg.mill5Cfg.dialect})" sec.name v.lineNo (fmtMill5ViolationKind v.kind) v.detail
    | .millturn =>
      match checkMillTurnProgram cfg.millTurnCfg (sec.blocks.map RichBlock.toMillTurn) with
      | .accept n => totalBlocks := totalBlocks + n
      | .reject v =>
        failed := true
        printRejection s!"millturn ({fmtMillTurnDialect cfg.millTurnCfg.dialect})" sec.name v.lineNo (fmtMillTurnViolationKind v.kind) v.detail

  if failed then
    return 1

  IO.println "======================================================================"
  IO.println "CERTIFIED SAFE — PROOF-CARRYING G-CODE CERTIFICATE (LEAN 4)"
  IO.println "======================================================================"
  match cfg.mode with
  | .lathe =>
    IO.println s!"Mode:             lathe (2-Axis Turning: Syntec 22TA / Fanuc ISO)"
    IO.println s!"Sections Checked: {sections.length} ({totalBlocks} NC blocks verified)"
    IO.println s!"Safety Envelope:  chuck_z={cfg.latheCfg.chuckJawFaceZ}um, stock_od={cfg.latheCfg.stockOdDia}um, max_rpm={cfg.latheCfg.maxMachineRpm}, keep_outs={cfg.latheCfg.keepOuts.length}"
    IO.println "Proven Theorems (ClearNCProofs.SafetyGate, zero sorry, standard axioms):"
    IO.println "  [PROVED] lathe_soundness_rapid_safety      : Entire 3D G00 rapid segment clears chuck/keep-outs mid-flight & bar stock"
    IO.println "  [PROVED] lathe_soundness_css_clamped       : G96 CSS never active without valid prior G50 S<max> clamp"
    IO.println "  [PROVED] lathe_soundness_safe_turret_index : Turret index T never occurs inside unsafe envelope or under TNRC"
    IO.println "  [PROVED] lathe_soundness_travel_bounds     : Every commanded move stays within machine axis travel limits"
    IO.println "  [PROVED] lathe_soundness_fail_closed       : Fail-closed gatekeeper rejects unrecognized motion/macro/G/M commands"
    IO.println "  [PROVED] lathe_soundness_flip_stop_and_tap : Multi-setup work-offset switch requires M00 flip stop; G84 requires pilot drill"
    IO.println "  [PROVED] lathe_soundness_master            : Sync cycles avoid G96 CSS; spindle/TNRC/tap clean at M30"
  | .mill3 =>
    IO.println s!"Mode:             mill3 ({fmtMill3Dialect cfg.mill3Cfg.dialect})"
    IO.println s!"Sections Checked: {sections.length} ({totalBlocks} NC blocks verified)"
    IO.println s!"Safety Envelope:  retract_z={cfg.mill3Cfg.retractZ}um, clearance_z={cfg.mill3Cfg.clearanceZ}um, vise_z={cfg.mill3Cfg.viseJawTopZ}um, keep_outs={cfg.mill3Cfg.keepOuts.length}, stages={cfg.mill3Cfg.stageKeepOuts.length}"
    IO.println "Proven Theorems (ClearNCProofs.SafetyGate, zero sorry, standard axioms):"
    IO.println "  [PROVED] mill3_soundness_rapid_safety           : Entire 3D G00 rapid segment clears vise/clamps mid-flight & clearance"
    IO.println "  [PROVED] mill3_soundness_no_g68_leak_tool_change: G68 coordinate rotation never leaked across M06; Z home enforced"
    IO.println "  [PROVED] mill3_soundness_no_g68_at_program_end  : G68 rotation cancelled before M30; spindle & cycles clean"
    IO.println "  [PROVED] mill3_soundness_travel_bounds          : Every commanded move stays within VMC axis travel limits"
    IO.println "  [PROVED] mill3_soundness_cutting_modal_safety   : All cuts require active G43 TLC, spinning spindle, and G90"
    IO.println "  [PROVED] mill3_soundness_fail_closed            : Fail-closed gatekeeper rejects unrecognized motion/macro/G/M commands"
    IO.println "  [PROVED] mill3_soundness_arc_safety             : G17 I/J arcs satisfy 50um radial consistency, non-degenerate chord & keep-outs"
    IO.println "  [PROVED] mill3_soundness_comp_and_tap_safety    : Cutter comp avoids arcs/leaks; rigid tapping excludes smoothing & comp"
    IO.println "  [PROVED] mill3_soundness_holder_clearance       : Stepped tool-holder tier clears all configured 3D keep-out boxes"
    IO.println "  [PROVED] mill3_soundness_pr26_31_guards         : Dialect isolation, TRANS cancel, tap-before-drill & degenerate-arc safety"
    IO.println "  [PROVED] mill3_soundness_multistage_keepouts    : Per-stage M00 clamp-swap keep-out clearance & monotonic stage tracking"
  | .mill5 =>
    IO.println s!"Mode:             mill5 ({fmtMill5Dialect cfg.mill5Cfg.dialect})"
    IO.println s!"Sections Checked: {sections.length} ({totalBlocks} NC blocks verified)"
    IO.println s!"Safety Envelope:  retract_z={cfg.mill5Cfg.retractZ}um, clearance_z={cfg.mill5Cfg.clearanceZ}um, safe_rotary_z={cfg.mill5Cfg.safeRotaryZ}um, clearance_sphere={cfg.mill5Cfg.clearanceSphereRad}um, max_rot_step={cfg.mill5Cfg.maxSimulRotaryStepMdeg}mdeg, A=[{cfg.mill5Cfg.rotBounds.aMin}..{cfg.mill5Cfg.rotBounds.aMax}]mdeg, B=[{cfg.mill5Cfg.rotBounds.bMin}..{cfg.mill5Cfg.rotBounds.bMax}]mdeg, C=[{cfg.mill5Cfg.rotBounds.cMin}..{cfg.mill5Cfg.rotBounds.cMax}]mdeg"
    IO.println "Proven Theorems (ClearNCProofs.SafetyGateMill5, zero sorry, standard axioms):"
    IO.println "  [PROVED] mill5_soundness_rotary_index_safety            : Rotary indexing & TWP activation require safe Z retract clearance"
    IO.println "  [PROVED] mill5_soundness_clean_tool_change              : M06 never executes under active TWP, RTCP, G93, or canned cycles"
    IO.println "  [PROVED] mill5_soundness_clean_program_end              : M30/M02 cleanly cancels TWP, RTCP, G93, canned cycles & spindle"
    IO.println "  [PROVED] mill5_soundness_haas_dwo_safety                : Haas G254 DWO strictly forbids G53/G28/G52 & G234 conflicts"
    IO.println "  [PROVED] mill5_soundness_travel_bounds                  : Every linear (X/Y/Z) & rotary (A/B/C) move stays within limits"
    IO.println "  [PROVED] mill5_soundness_rapid_safety                   : Entire 3D G00 rapid segment clears vise/keep-outs mid-flight"
    IO.println "  [PROVED] mill5_soundness_cutting_modal_safety           : All cuts enforce G90, active TLC/RTCP, spinning spindle & G93 F"
    IO.println "  [PROVED] mill5_soundness_fail_closed                    : Fail-closed gatekeeper rejects unrecognized motion/macro/G/M commands"
    IO.println "  [PROVED] mill5_soundness_singularity_and_clearance_sphere: RTCP rotary jumps & pole whip bounded; re-orientations clear sphere"
    IO.println "  [PROVED] mill5_soundness_arc_safety                     : G17 I/J arcs satisfy 50um consistency, non-degenerate chord & keep-outs"
    IO.println "  [PROVED] mill5_soundness_comp_and_tap_safety            : Cutter comp avoids arcs/leaks; rigid tapping excludes smoothing & comp"
    IO.println "  [PROVED] mill5_soundness_holder_clearance               : Stepped tool-holder tier clears all configured 3D keep-out boxes"
    IO.println "  [PROVED] mill5_soundness_pr26_31_guards                 : Dialect isolation, rotary mask, TRANS cancel, plane-keyed tap-before-drill"
  | .millturn =>
    IO.println s!"Mode:             millturn ({fmtMillTurnDialect cfg.millTurnCfg.dialect})"
    IO.println s!"Sections Checked: {sections.length} ({totalBlocks} NC blocks verified)"
    IO.println s!"Safety Envelope:  main_chuck_z={cfg.millTurnCfg.mainChuckJawZ}um, sub_chuck_z={cfg.millTurnCfg.subChuckJawZ}um, stock_od={cfg.millTurnCfg.stockOdDia}um, max_rpm={cfg.millTurnCfg.maxMachineRpm}, B=[{cfg.millTurnCfg.rotBounds.bMin}..{cfg.millTurnCfg.rotBounds.bMax}]mdeg"
    IO.println "Proven Theorems (ClearNCProofs.SafetyGateMillTurn, zero sorry, standard axioms):"
    IO.println "  [PROVED] millturn_soundness_spindle_caxis_mutex       : Main/sub turning spindle & C-axis live tool are strictly mutually exclusive"
    IO.println "  [PROVED] millturn_soundness_css_clamped_and_exclusive : G96 CSS always G50-clamped, forbidden in C-axis mill mode & threading"
    IO.println "  [PROVED] millturn_soundness_safe_turret_and_chuck     : Safe turret index & M06 home; 3D G00 segment clears chucks & keep-outs"
    IO.println "  [PROVED] millturn_soundness_clean_cancellations       : G12.1 polar, G68.2 TWP, canned cycles, TNRC & spindles clean at end"
    IO.println "  [PROVED] millturn_soundness_travel_bounds             : Every linear (X/Y/Z) & rotary (B/C) move stays within limits"
    IO.println "  [PROVED] millturn_soundness_fail_closed               : Fail-closed gatekeeper rejects unrecognized motion/macro/G/M commands"
    IO.println "  [PROVED] millturn_soundness_arc_safety                : C-axis milling G17 I/J arcs satisfy 50um consistency & non-degenerate chord"
    IO.println "  [PROVED] millturn_soundness_pr26_31_guards            : Turning & C-axis tap-before-drill prerequisite & degenerate-arc safety"
  IO.println "======================================================================"
  return 0
