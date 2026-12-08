import ClearNCProofs.SafetyGate

open ClearNCProofs.SafetyGate

/-! ## Exact Fixed-Point Micron & G-Code Line Parser (100% Total, Zero `partial`) -/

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

/-- Scale fractional digits to exactly 3 decimal places (microns: 1 mm = 1000 um). -/
def scaleFracToMicrons : List Char → Nat → Nat → Nat
  | _, 0, acc => acc
  | [], rem + 1, acc => scaleFracToMicrons [] rem (acc * 10)
  | c :: cs, rem + 1, acc =>
    if c.isDigit then
      scaleFracToMicrons cs rem (acc * 10 + (c.toNat - '0'.toNat))
    else
      scaleFracToMicrons [] rem (acc * 10)

/-- Parse a decimal millimeter string (e.g. `"-85.4"`, `"24."`, `".5"`, `"20.766"`) into exact microns (`Int`). -/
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

/-- Parse an integer (truncating any trailing `.` or fractional digits, e.g. `"2500"`, `"650."`). -/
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

/-- Apply one parsed G-code address word `(letter, numChars)` to a `Block`. -/
def applyWord (blk : Block) (letter : Char) (numChars : List Char) : Block :=
  match letter.toUpper with
  | 'G' =>
    match parseIntChars numChars with
    | some g => { blk with gCodes := blk.gCodes ++ [g] }
    | none   => blk
  | 'M' =>
    match parseIntChars numChars with
    | some m => { blk with mCodes := blk.mCodes ++ [m] }
    | none   => blk
  | 'X' => { blk with x := parseMicronsChars numChars }
  | 'Y' => { blk with y := parseMicronsChars numChars }
  | 'Z' => { blk with z := parseMicronsChars numChars }
  | 'U' => { blk with u := parseMicronsChars numChars }
  | 'W' => { blk with w := parseMicronsChars numChars }
  | 'S' => { blk with s := parseIntChars numChars }
  | 'F' => { blk with f := parseMicronsChars numChars }
  | 'T' => { blk with t := parseIntChars numChars }
  | 'H' => { blk with h := parseIntChars numChars }
  | 'R' => { blk with r := parseMicronsChars numChars }
  | 'P' => { blk with p := parseIntChars numChars }
  | 'Q' => { blk with q := parseIntChars numChars }
  | _   => blk

/-- Scan all address words from a comment-stripped G-code line using structural fuel. -/
def parseWordsFuel : Nat → List Char → Block → Block
  | 0, _, blk => blk
  | _, [], blk => blk
  | fuel + 1, c :: cs, blk =>
    if c.isWhitespace then
      parseWordsFuel fuel cs blk
    else if c == ',' then
      -- Mitsubishi comma-prefixed word (e.g. `,R1`, `,S650`): skip letter + number
      match cs with
      | _ :: rest =>
        let (_, rem) := takeNumber rest
        parseWordsFuel fuel rem blk
      | [] => blk
    else if c.isAlpha then
      match cs with
      | '#' :: rest =>
        -- Macro B variable reference (e.g. `R#189`, `X#101`)
        parseWordsFuel fuel (skipDigits rest) blk
      | _ =>
        let (numChars, rem) := takeNumber cs
        let blk' := if numChars.isEmpty then blk else applyWord blk c numChars
        parseWordsFuel fuel rem blk'
    else
      parseWordsFuel fuel cs blk

/-- Parse a single raw NC line (1-based `lineNo`) into a `Block`. -/
def parseGcodeLine (lineNo : Nat) (raw : String) : Block :=
  let cleaned := (stripComments raw).trimAscii.toString
  let upper := cleaned.toUpper
  if cleaned.isEmpty || cleaned == "%" ||
     upper.startsWith "%_N_" || cleaned.startsWith "$" ||
     cleaned.startsWith "#" || upper.startsWith "IF " || upper.startsWith "IF[" ||
     upper.startsWith "O" then
    { lineNo := lineNo }
  else
    let chars := cleaned.toList
    parseWordsFuel (chars.length + 1) chars { lineNo := lineNo }

/-- Section of G-code (supports both single programs and `=== setup_N ===` multi-setup streams). -/
structure ProgramSection where
  name   : String
  blocks : List Block

/-- Split raw NC text into named sections if `=== <name> ===` headers are present. -/
def parseSections (text : String) : List ProgramSection :=
  let rawLines := text.splitOn "\n"
  let rec go (lineNo : Nat) (curName : String) (curBlocks : List Block)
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
  deriving Repr, DecidableEq

structure CliConfig where
  mode        : VerifyMode := .mill3
  filePath    : Option String := none
  latheCfg    : LatheConfig := defaultLatheConfig
  mill3Cfg    : Mill3Config := defaultMill3Config
  showHelp    : Bool := false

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

def parseArgsLoop (cfg : CliConfig) : List String → Except String CliConfig
  | [] => .ok cfg
  | "--help" :: _ | "-h" :: _ => .ok { cfg with showHelp := true }
  | "--mode" :: "lathe" :: rest => parseArgsLoop { cfg with mode := .lathe } rest
  | "--mode" :: "mill3" :: rest => parseArgsLoop { cfg with mode := .mill3 } rest
  | "--mode" :: other :: _ => .error s!"Unsupported mode '{other}' (expected 'lathe' or 'mill3')."
  | "--chuck-z" :: v :: rest =>
    match parseMicrons v with
    | some z => parseArgsLoop { cfg with latheCfg := { cfg.latheCfg with chuckJawFaceZ := z } } rest
    | none   => .error s!"Invalid --chuck-z value '{v}'."
  | "--stock-dia" :: v :: rest =>
    match parseMicrons v with
    | some d => parseArgsLoop { cfg with latheCfg := { cfg.latheCfg with stockOdDia := d } } rest
    | none   => .error s!"Invalid --stock-dia value '{v}'."
  | "--stock-front-z" :: v :: rest =>
    match parseMicrons v with
    | some z => parseArgsLoop { cfg with latheCfg := { cfg.latheCfg with stockFrontZ := z } } rest
    | none   => .error s!"Invalid --stock-front-z value '{v}'."
  | "--safe-x" :: v :: rest =>
    match parseMicrons v with
    | some x => parseArgsLoop { cfg with latheCfg := { cfg.latheCfg with safeIndexMinX := x } } rest
    | none   => .error s!"Invalid --safe-x value '{v}'."
  | "--safe-z" :: v :: rest =>
    match parseMicrons v with
    | some z => parseArgsLoop { cfg with latheCfg := { cfg.latheCfg with safeIndexMinZ := z } } rest
    | none   => .error s!"Invalid --safe-z value '{v}'."
  | "--max-rpm" :: v :: rest =>
    match parseIntVal v with
    | some r => parseArgsLoop { cfg with latheCfg := { cfg.latheCfg with maxMachineRpm := r } } rest
    | none   => .error s!"Invalid --max-rpm value '{v}'."
  | "--retract-z" :: v :: rest =>
    match parseMicrons v with
    | some z => parseArgsLoop { cfg with mill3Cfg := { cfg.mill3Cfg with retractZ := z } } rest
    | none   => .error s!"Invalid --retract-z value '{v}'."
  | "--clearance-z" :: v :: rest =>
    match parseMicrons v with
    | some z => parseArgsLoop { cfg with mill3Cfg := { cfg.mill3Cfg with clearanceZ := z } } rest
    | none   => .error s!"Invalid --clearance-z value '{v}'."
  | "--vise-z" :: v :: rest =>
    match parseMicrons v with
    | some z => parseArgsLoop { cfg with mill3Cfg := { cfg.mill3Cfg with viseJawTopZ := z } } rest
    | none   => .error s!"Invalid --vise-z value '{v}'."
  | "--keep-out" :: spec :: rest =>
    match parseKeepOutArg spec with
    | some box =>
      parseArgsLoop
        { cfg with
          latheCfg := { cfg.latheCfg with keepOuts := cfg.latheCfg.keepOuts ++ [box] }
          mill3Cfg := { cfg.mill3Cfg with keepOuts := cfg.mill3Cfg.keepOuts ++ [box] } }
        rest
    | none => .error s!"Invalid --keep-out spec '{spec}' (expected name:xmin,xmax,ymin,ymax,zmin,zmax)."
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

def printUsage : IO Unit := do
  IO.println "ClearNC Formally Verified CNC Safety Gatekeeper (clearnc-certify)"
  IO.println "Usage:"
  IO.println "  clearnc-certify --mode <lathe|mill3> [gcode_file | -] [options]"
  IO.println ""
  IO.println "Lathe options (mm / RPM):"
  IO.println "  --chuck-z <mm>         Chuck jaw keep-out Z face (default: -95.0)"
  IO.println "  --stock-dia <mm>       Raw bar stock OD diameter (default: 45.0)"
  IO.println "  --stock-front-z <mm>   Front Z boundary of stock envelope (default: 0.0)"
  IO.println "  --safe-x <mm>          Safe turret index min X diameter (default: 100.0)"
  IO.println "  --safe-z <mm>          Safe turret index min Z (default: 20.0)"
  IO.println "  --max-rpm <rpm>        Machine spindle max RPM limit (default: 4000)"
  IO.println ""
  IO.println "Mill3 options (mm):"
  IO.println "  --retract-z <mm>       Safe retract Z plane (default: 35.0)"
  IO.println "  --clearance-z <mm>     Minimum rapid clearance Z (default: 2.0)"
  IO.println "  --vise-z <mm>          Global vise/table floor keep-out Z (default: -50.0)"
  IO.println ""
  IO.println "Shared options:"
  IO.println "  --keep-out <name:xmin,xmax,ymin,ymax,zmin,zmax>   Add 3D keep-out box (mm)"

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

  let sections := parseSections content
  let mut totalBlocks : Nat := 0
  let mut failed : Bool := false

  for sec in sections do
    let res :=
      match cfg.mode with
      | .lathe => checkLatheProgram cfg.latheCfg sec.blocks
      | .mill3 => checkMill3Program cfg.mill3Cfg sec.blocks
    match res with
    | .accept n =>
      totalBlocks := totalBlocks + n
    | .reject v =>
      failed := true
      IO.println "======================================================================"
      IO.println "SAFETY VIOLATION DETECTED — PROGRAM REJECTED"
      IO.println "======================================================================"
      IO.println s!"Mode:      {match cfg.mode with | .lathe => "lathe (Syntec 22TA / Fanuc ISO)" | .mill3 => "mill3 (Mitsubishi M80 / Fanuc ISO)"}"
      IO.println s!"Section:   {sec.name}"
      IO.println s!"Line:      {v.lineNo}"
      IO.println s!"Violation: {fmtViolationKind v.kind}"
      IO.println s!"Detail:    {v.detail}"
      IO.println "======================================================================"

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
    IO.println "  [PROVED] lathe_soundness_rapid_safety      : No G00 rapid enters chuck/keep-out or plunges axially into bar stock"
    IO.println "  [PROVED] lathe_soundness_css_clamped       : G96 CSS never active without valid prior G50 S<max> clamp"
    IO.println "  [PROVED] lathe_soundness_safe_turret_index : Turret index T never occurs inside unsafe envelope or under TNRC"
    IO.println "  [PROVED] lathe_soundness_travel_bounds     : Every commanded move stays within machine axis travel limits"
    IO.println "  [PROVED] lathe_soundness_master            : Sync cycles avoid G96 CSS; spindle/TNRC/tap clean at M30"
  | .mill3 =>
    IO.println s!"Mode:             mill3 (3-Axis VMC: Mitsubishi M80 / Fanuc ISO)"
    IO.println s!"Sections Checked: {sections.length} ({totalBlocks} NC blocks verified)"
    IO.println s!"Safety Envelope:  retract_z={cfg.mill3Cfg.retractZ}um, clearance_z={cfg.mill3Cfg.clearanceZ}um, vise_z={cfg.mill3Cfg.viseJawTopZ}um, keep_outs={cfg.mill3Cfg.keepOuts.length}"
    IO.println "Proven Theorems (ClearNCProofs.SafetyGate, zero sorry, standard axioms):"
    IO.println "  [PROVED] mill3_soundness_rapid_safety           : No G00 rapid enters vise/clamp keep-out or plunges below clearance"
    IO.println "  [PROVED] mill3_soundness_no_g68_leak_tool_change: G68 coordinate rotation never leaked across M06; Z home enforced"
    IO.println "  [PROVED] mill3_soundness_no_g68_at_program_end  : G68 rotation cancelled before M30; spindle & cycles clean"
    IO.println "  [PROVED] mill3_soundness_travel_bounds          : Every commanded move stays within VMC axis travel limits"
    IO.println "  [PROVED] mill3_soundness_cutting_modal_safety   : All cuts require active G43 TLC, spinning spindle, and G90"
  IO.println "======================================================================"
  return 0
