/**
 * ClearNC v1 & G-Code Syntax Highlighter + Lightweight Client-Side Symbol Extractor
 * Zero external dependencies. Deterministic line-by-line HTML rendering.
 */

export const KEYWORDS = new Set([
  'clearnc', 'v1', 'program', 'params', 'coords', 'defaults', 'stock', 'tools', 'tool',
  'profile', 'contour', 'points', 'macro', 'setup', 'step',
  'workholding', 'datum', 'safety', 'apply', 'repeat', 'times', 'as',
  'for', 'in', 'assert',
  // geometry / transform / modifiers
  'start', 'line', 'arc', 'rect', 'circle', 'polygon', 'from', 'to', 'cw', 'ccw',
  'chamfer', 'fillet', 'mirror_x', 'mirror_y', 'bolt_circle', 'grid',
  'helix', 'ramp', 'plunge', 'clamp', 'touch_center', 'touch_probe',
  'seat', 'pin', 'dowel_subplate', 'toe_clamps',
  // universal datum feature & bootstrap keywords
  'seed', 'known_rough', 'operator_seed', 'coarse_outer_then_fine',
  'two_holes', 'two_bosses', 'two_features', 'two_bores',
  'arc_three_point', 'rect_web', 'rect_pocket', 'slot_center', 'slot_angle',
  'boss', 'corner', 'edge_two_point', 'fixed_jaw', 'vise_stop',
  'dowel_pins', 'soft_jaw_pocket', 'surface', 'shelf',
  'fresh_faced_top', 'parallels_plus_height', 'subplate_face',
  // 5-axis machining, kinematics, stock forms & workholding
  'machine', 'work_plane', 'rtcp',
  'dovetail_vise', 'five_axis_vise', 'riser', 'pyramid', 'zero_point_chuck',
  'tube', 'cylinder', 'dovetail_block', 'near_net_shape', 'hex_bar', 'collet_hex',
  'across_flats', 'across_corners',
  'trunnion_ac', 'trunnion_bc', 'head_table_bc', 'hmc_4axis_b', 'mill_turn_bc',
  'inverse_time', 'mm_min', 'rapid',
  // mill-turn (Mazak INTEGREX i-200ST) & TSC coolant
  'mill_turn', 'integrex_mill_turn_bc', 'main_chuck', 'sub_spindle',
  'has_sub_spindle', 'sub_jaw_face_z', 'sub_grip_len', 'sync_rpm',
  'through_spindle', 'tsc',
]);

export const OPERATIONS = new Set([
  'face', 'back_face', 'turn_rough', 'turn_finish', 'bore_rough', 'bore_finish',
  'groove', 'thread', 'knurl', 'center_drill', 'drill', 'ream', 'tap',
  'corner_break', 'part_off', 'tailstock', 'bar_stop', 'part_transfer',
  'face_mill', 'level_rough', 'pocket', 'rest_pocket',
  'profile_outside', 'profile_inside', 'slot', 't_slot', 'engrave',
  'spot_drill', 'countersink', 'bore', 'circle_mill', 'thread_mill',
  'edge_break', 'surface_finish', 'sampled_surface', 'raw_toolpath',
  'sampled_5axis', 'dwell', 'optional_stop', 'clamp_swap',
  'datum_pickup', 'reclamp', 'locate_datum', 'check_tool', 'probe_adjust',
]);

export const BOOLEANS = new Set(['true', 'false']);

export const UNIT_WORDS = new Set(['mm', 'dia', 'rad', 'deg', 'rpm']);

export function escapeHtml(str) {
  return String(str)
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

/**
 * Tokenize a ClearNC program into typed spans across the entire source so block comments
 * and per-line overlays align identically to raw textarea characters.
 */
export function tokenizeClearNC(source) {
  const tokens = [];
  const len = source.length;
  let i = 0;

  while (i < len) {
    const ch = source[i];

    // Newline (kept as separate token so line splitting is exact)
    if (ch === '\n') {
      tokens.push({ type: 'nl', text: '\n', start: i, end: i + 1 });
      i += 1;
      continue;
    }

    // Horizontal whitespace
    if (ch === ' ' || ch === '\t' || ch === '\r') {
      const s = i;
      while (i < len && (source[i] === ' ' || source[i] === '\t' || source[i] === '\r')) i++;
      tokens.push({ type: 'ws', text: source.slice(s, i), start: s, end: i });
      continue;
    }

    // Line comment //
    if (ch === '/' && source[i + 1] === '/') {
      const s = i;
      while (i < len && source[i] !== '\n') i++;
      tokens.push({ type: 'comment', text: source.slice(s, i), start: s, end: i });
      continue;
    }

    // Block comment /* ... */
    if (ch === '/' && source[i + 1] === '*') {
      let segStart = i;
      i += 2;
      while (i < len) {
        if (source[i] === '*' && source[i + 1] === '/') {
          i += 2;
          tokens.push({ type: 'comment', text: source.slice(segStart, i), start: segStart, end: i });
          segStart = i;
          break;
        }
        if (source[i] === '\n') {
          if (i > segStart) {
            tokens.push({ type: 'comment', text: source.slice(segStart, i), start: segStart, end: i });
          }
          tokens.push({ type: 'nl', text: '\n', start: i, end: i + 1 });
          i++;
          segStart = i;
          continue;
        }
        i++;
      }
      if (i > segStart) {
        tokens.push({ type: 'comment', text: source.slice(segStart, i), start: segStart, end: i });
      }
      continue;
    }

    // String literal
    if (ch === '"') {
      const s = i;
      i++;
      while (i < len && source[i] !== '"' && source[i] !== '\n') {
        if (source[i] === '\\' && i + 1 < len) i += 2;
        else i++;
      }
      if (i < len && source[i] === '"') i++;
      tokens.push({ type: 'str', text: source.slice(s, i), start: s, end: i });
      continue;
    }

    // Compound physical units: mm/tooth, mm/rev, mm/min, m/min
    if ((ch === 'm' || ch === 'r' || ch === 'd') && (i === 0 || !/[A-Za-z0-9_]/.test(source[i - 1]))) {
      const rest = source.slice(i);
      const compoundMatch = rest.match(/^(mm\/tooth|mm\/rev|mm\/min|m\/min)(?![A-Za-z0-9_])/);
      if (compoundMatch) {
        const u = compoundMatch[1];
        tokens.push({ type: 'unit', text: u, start: i, end: i + u.length });
        i += u.length;
        continue;
      }
    }

    // Number (optionally followed directly by unit suffix like 24mm, 90deg, 65%)
    if (/[0-9]/.test(ch)) {
      const s = i;
      while (i < len && /[0-9]/.test(source[i])) i++;
      if (i < len && source[i] === '.' && source[i + 1] !== '.') {
        i++;
        while (i < len && /[0-9]/.test(source[i])) i++;
      }
      tokens.push({ type: 'num', text: source.slice(s, i), start: s, end: i });

      // Directly attached unit suffix (mm, deg, %, rpm)
      const rest = source.slice(i);
      const attached = rest.match(/^(mm\/tooth|mm\/rev|mm\/min|m\/min|mm|deg|rpm)(?![A-Za-z0-9_])/);
      if (attached) {
        const u = attached[1];
        tokens.push({ type: 'unit', text: u, start: i, end: i + u.length });
        i += u.length;
      } else if (source[i] === '%') {
        tokens.push({ type: 'unit', text: '%', start: i, end: i + 1 });
        i += 1;
      }
      continue;
    }

    // Percent sign standalone unit
    if (ch === '%') {
      tokens.push({ type: 'unit', text: '%', start: i, end: i + 1 });
      i++;
      continue;
    }

    // Identifier / Keyword / Operation / Param Key / Unit
    if (/[A-Za-z_]/.test(ch)) {
      const s = i;
      while (i < len && /[A-Za-z0-9_]/.test(source[i])) i++;
      const word = source.slice(s, i);

      // Look ahead past spaces/tabs to see if followed by ':' (parameter key!)
      let la = i;
      while (la < len && (source[la] === ' ' || source[la] === '\t')) la++;
      const followedByColon = source[la] === ':';

      let type = 'ident';
      if (followedByColon && !KEYWORDS.has(word)) {
        type = 'key';
      } else if (OPERATIONS.has(word) && !followedByColon) {
        type = 'op';
      } else if (KEYWORDS.has(word)) {
        type = 'kw';
      } else if (BOOLEANS.has(word)) {
        type = 'bool';
      } else if (UNIT_WORDS.has(word)) {
        type = 'unit';
      } else if (followedByColon) {
        type = 'key';
      }
      tokens.push({ type, text: word, start: s, end: i });
      continue;
    }

    // Punctuation & operators
    if (ch === '.' && source[i + 1] === '.') {
      tokens.push({ type: 'punct', text: '..', start: i, end: i + 2 });
      i += 2;
      continue;
    }
    if ((ch === '>' || ch === '<' || ch === '=' || ch === '!') && source[i + 1] === '=') {
      tokens.push({ type: 'punct', text: source.slice(i, i + 2), start: i, end: i + 2 });
      i += 2;
      continue;
    }

    tokens.push({ type: 'punct', text: ch, start: i, end: i + 1 });
    i++;
  }

  return tokens;
}

/**
 * Render ClearNC source into line-wrapped HTML suitable for both the synchronized editor backdrop
 * and the Read-Only Viewer mode.
 *
 * Options:
 * - activeLine: 1-based line number of cursor
 * - highlightLines: Set<number> or { start, end } of lines highlighted by step traceability
 * - diagnosticsByLine: Map<number, Diagnostic[]>
 * - tabStops: Array<{ start, end }> (character offsets)
 * - activeTabIndex: number
 */
export function renderHighlightedClearNC(source, options = {}) {
  const {
    activeLine = -1,
    highlightRange = null,
    diagnosticsByLine = null,
    tabStops = null,
    activeTabIndex = -1,
    jumpFlashLine = -1,
  } = options;

  const tokens = tokenizeClearNC(source);
  const lines = [[]];
  for (const tok of tokens) {
    if (tok.type === 'nl') {
      lines.push([]);
    } else {
      lines[lines.length - 1].push(tok);
    }
  }

  const activeStop =
    tabStops && activeTabIndex >= 0 && activeTabIndex < tabStops.length
      ? tabStops[activeTabIndex]
      : null;

  const htmlLines = [];
  for (let idx = 0; idx < lines.length; idx++) {
    const lineNum = idx + 1;
    const lineTokens = lines[idx];
    const lineDiags = diagnosticsByLine ? diagnosticsByLine.get(lineNum) : null;
    const hasError = lineDiags?.some((d) => d.severity === 'error');
    const hasWarn = !hasError && lineDiags?.some((d) => d.severity === 'warning');
    const isStepHighlight =
      highlightRange && lineNum >= highlightRange.start && lineNum <= highlightRange.end;

    const classes = ['cnc-line'];
    if (lineNum === activeLine) classes.push('is-active');
    if (isStepHighlight) classes.push('is-traced');
    if (lineNum === jumpFlashLine) classes.push('is-jump-flash');
    if (hasError) classes.push('has-error');
    else if (hasWarn) classes.push('has-warning');

    let inner = '';
    if (lineTokens.length === 0) {
      inner = '&#8203;'; // zero-width space preserves exact line height
    } else {
      for (const tok of lineTokens) {
        const cls = tok.type === 'ws' ? null : `tok-${tok.type}`;
        // Check if token overlaps with any tab-stop for visual pill highlight
        const matchingStopIdx = tabStops
          ? tabStops.findIndex((st) => st.end > tok.start && st.start < tok.end)
          : -1;

        if (matchingStopIdx !== -1 && tok.type !== 'ws') {
          const st = tabStops[matchingStopIdx];
          const isCur = matchingStopIdx === activeTabIndex;
          const stopCls = isCur ? 'tabstop-active' : 'tabstop-pending';
          // Split token cleanly if tabstop covers only part of token
          const relStart = Math.max(0, st.start - tok.start);
          const relEnd = Math.min(tok.text.length, st.end - tok.start);
          const before = tok.text.slice(0, relStart);
          const mid = tok.text.slice(relStart, relEnd);
          const after = tok.text.slice(relEnd);
          const wrapTok = (txt, extraCls = '') => {
            if (!txt) return '';
            const c = [cls, extraCls].filter(Boolean).join(' ');
            return c ? `<span class="${c}">${escapeHtml(txt)}</span>` : escapeHtml(txt);
          };
          inner += wrapTok(before) + wrapTok(mid, stopCls) + wrapTok(after);
        } else if (activeStop && tok.type === 'ws' && tok.start >= activeStop.start && tok.end <= activeStop.end) {
          inner += `<span class="tabstop-active">${escapeHtml(tok.text)}</span>`;
        } else if (cls) {
          inner += `<span class="${cls}">${escapeHtml(tok.text)}</span>`;
        } else {
          inner += escapeHtml(tok.text);
        }
      }
    }

    // Inline error/warning underline bar on non-whitespace portion of diagnostic lines
    if (hasError || hasWarn) {
      const diagClass = hasError ? 'diag-underline-error' : 'diag-underline-warn';
      const leadMatch = inner.match(/^([ \t]+)(.+)$/);
      inner = leadMatch
        ? `${leadMatch[1]}<span class="${diagClass}">${leadMatch[2]}</span>`
        : `<span class="${diagClass}">${inner}</span>`;
    }

    htmlLines.push(`<div class="${classes.join(' ')}" data-line="${lineNum}">${inner}</div>`);
  }

  return htmlLines.join('');
}

const SPECIAL_GCODES = new Set([
  // Haas NGC 5-axis & HSC
  'G234', 'G254', 'G255', 'G187',
  // Fanuc / Mitsubishi / Mazak 5-axis & AICC/HSHP
  'G68.2', 'G53.1', 'G43.4', 'G43.5',
  'G05.1', 'G05',
  // Okuma OSP Super-NURBS, 5-axis TCPC, twin-spindle & rigid tapping
  'G131', 'G130', 'G169', 'G170', 'G140', 'G141', 'G284', 'G274',
  // Brother Speedio rigid tapping & concurrent ATC
  'G77', 'G78', 'G100',
]);

const SPECIAL_MCODES = new Set([
  // Haas NGC TSC
  'M88', 'M89',
  // Brother Speedio accuracy / HSC mode
  'M298', 'M299',
]);

/**
 * Highlight balanced argument list (...) following a Siemens cycle/transform call
 * such as CYCLE800(...), CYCLE832(0.01, _FINISH, 1), or MCALL CYCLE84(...).
 */
function highlightCycleArgs(argStr) {
  let out = '';
  let i = 0;
  const n = argStr.length;
  while (i < n) {
    const ch = argStr[i];
    if (ch === '"' || ch === '\'') {
      const quote = ch;
      const s = i++;
      while (i < n && argStr[i] !== quote) i++;
      if (i < n) i++;
      out += `<span class="gc-str">${escapeHtml(argStr.slice(s, i))}</span>`;
      continue;
    }
    if (/[A-Za-z_]/.test(ch)) {
      const s = i++;
      while (i < n && /[A-Za-z0-9_]/.test(argStr[i])) i++;
      out += `<span class="gc-kw">${escapeHtml(argStr.slice(s, i))}</span>`;
      continue;
    }
    if (/[0-9]/.test(ch) || ((ch === '-' || ch === '+') && /[0-9.]/.test(argStr[i + 1] || ''))) {
      const s = i++;
      while (i < n && /[0-9.]/.test(argStr[i])) i++;
      out += `<span class="gc-coord">${escapeHtml(argStr.slice(s, i))}</span>`;
      continue;
    }
    out += `<span class="gc-punct">${escapeHtml(ch)}</span>`;
    i++;
  }
  return out;
}

/**
 * Highlight a single line of ISO, Haas NGC, Siemens SINUMERIK, Okuma OSP,
 * or Heidenhain Klartext G-code cleanly across dark and light themes.
 */
export function highlightGcodeLine(line) {
  if (!line) return '';
  let out = '';
  let i = 0;
  const n = line.length;

  // Heidenhain Klartext multi-word statement keywords at start of line
  const leadWs = line.match(/^\s*/)[0];
  const trimmed = line.slice(leadWs.length);
  const heidMatch = trimmed.match(
    /^(BEGIN\s+PGM|END\s+PGM|BLK\s+FORM|TOOL\s+CALL|PLANE\s+SPATIAL|PLANE\s+RESET|FUNCTION\s+RESET\s+TCPM|FUNCTION\s+TCPM|CYCL\s+DEF|CYCL\s+CALL)(?![A-Za-z0-9_])/
  );
  if (heidMatch) {
    out += escapeHtml(leadWs);
    out += `<span class="gc-cycle">${escapeHtml(heidMatch[1])}</span>`;
    i = leadWs.length + heidMatch[1].length;
  }

  while (i < n) {
    const ch = line[i];

    // Semicolon comment (Siemens SINUMERIK / Heidenhain)
    if (ch === ';') {
      out += `<span class="gc-comment">${escapeHtml(line.slice(i))}</span>`;
      break;
    }

    // Parenthetical comment (...) in ISO / Fanuc / Haas / Mitsubishi / Mazak / Syntec
    if (ch === '(') {
      const s = i;
      while (i < n && line[i] !== ')') i++;
      if (i < n) i++;
      out += `<span class="gc-comment">${escapeHtml(line.slice(s, i))}</span>`;
      continue;
    }

    // Siemens SINUMERIK program header %_N_<PROG>_MPF or ISO % delimiter
    if (ch === '%') {
      const siemHdr = line.slice(i).match(/^%_N_[A-Za-z0-9_]+/);
      if (siemHdr) {
        out += `<span class="gc-prog">${escapeHtml(siemHdr[0])}</span>`;
        i += siemHdr[0].length;
        continue;
      }
      out += `<span class="gc-prog">%</span>`;
      i++;
      continue;
    }

    // Okuma OSP program header $PROG.MIN%
    if (ch === '$' && i === leadWs.length) {
      const okHdr = line.slice(i).match(/^\$[A-Za-z0-9_.-]+%?/);
      if (okHdr) {
        out += `<span class="gc-prog">${escapeHtml(okHdr[0])}</span>`;
        i += okHdr[0].length;
        continue;
      }
    }

    // ISO program number O1001 or sequence number N100
    if ((ch === 'O' || ch === 'N') && (i === 0 || !/[A-Za-z_]/.test(line[i - 1])) && /[0-9]/.test(line[i + 1] || '')) {
      const s = i;
      i++;
      while (i < n && /[0-9]/.test(line[i])) i++;
      const cls = ch === 'O' ? 'gc-prog' : 'gc-seq';
      out += `<span class="${cls}">${escapeHtml(line.slice(s, i))}</span>`;
      continue;
    }

    // Multi-character controller keywords, cycles & parameter assignments
    if (/[A-Za-z]/.test(ch) && (i === 0 || !/[A-Za-z0-9_]/.test(line[i - 1]))) {
      const rest = line.slice(i);

      // Siemens named tool assignment: T="TOOL_NAME"
      const siemTool = rest.match(/^T\s*=\s*"[^"]*"/);
      if (siemTool) {
        out += `<span class="gc-t">${escapeHtml(siemTool[0])}</span>`;
        i += siemTool[0].length;
        continue;
      }

      // Siemens spindle speed limit: LIMS=3500
      const limsMatch = rest.match(/^(LIMS\s*=)([-+0-9.]+)/);
      if (limsMatch) {
        out += `<span class="gc-sf">${escapeHtml(limsMatch[1])}${escapeHtml(limsMatch[2])}</span>`;
        i += limsMatch[0].length;
        continue;
      }

      // Siemens radius/chamfer/polar & Okuma CALL OO88 parameter assignments:
      // CR=2.5, RND=1., CHF=0.5, CHR=0.5, AP=..., RP=..., PX=..., PY=..., PZ=..., PA=..., PB=..., PC=..., PH=...
      const assignMatch = rest.match(/^(CR|RND|CHF|CHR|AP|RP|PX|PY|PZ|PA|PB|PC|PH)(\s*=)([-+0-9.]+)/);
      if (assignMatch) {
        out += `<span class="gc-kw">${escapeHtml(assignMatch[1])}${escapeHtml(assignMatch[2])}</span><span class="gc-coord">${escapeHtml(assignMatch[3])}</span>`;
        i += assignMatch[0].length;
        continue;
      }

      // Siemens canned/kinematic cycles (CYCLE81..84, CYCLE800, CYCLE832, CYCLE951, CYCLE952, CYCLE99, etc.)
      // and TRAORI / TRAFOOF / MCALL
      const cycleMatch = rest.match(/^(CYCLE\d+|TRAORI|TRAFOOF|MCALL)(?![A-Za-z0-9_])/);
      if (cycleMatch) {
        out += `<span class="gc-cycle">${escapeHtml(cycleMatch[1])}</span>`;
        i += cycleMatch[1].length;
        // Highlight attached parenthetical arguments as cycle parameters rather than comments
        if (line[i] === '(') {
          const argStart = i;
          let depth = 0;
          let inQuote = null;
          while (i < n) {
            const c = line[i];
            if (inQuote) {
              if (c === inQuote) inQuote = null;
            } else if (c === '"' || c === '\'') {
              inQuote = c;
            } else if (c === '(') {
              depth++;
            } else if (c === ')') {
              depth--;
              if (depth === 0) {
                i++;
                break;
              }
            }
            i++;
          }
          out += highlightCycleArgs(line.slice(argStart, i));
        }
        continue;
      }

      // Siemens system/coordinate mode keywords & Okuma / Heidenhain keywords
      const kwMatch = rest.match(
        /^(SUPA|DIAMON|DIAMOF|TRANS|ATRANS|ROT|AROT|CALL|OO\d+|FMAX)(?![A-Za-z0-9_])/
      );
      if (kwMatch) {
        const cls = kwMatch[1].startsWith('OO') || kwMatch[1] === 'CALL' ? 'gc-cycle' : 'gc-kw';
        out += `<span class="${cls}">${escapeHtml(kwMatch[1])}</span>`;
        i += kwMatch[1].length;
        continue;
      }
    }

    // G-code / M-code / T-code / H-code / D-code / S-code / F-code / Coordinates
    if (/[A-Za-z]/.test(ch) && (i === 0 || !/[A-Za-z_]/.test(line[i - 1])) && /[-+0-9.]/.test(line[i + 1] || '')) {
      const s = i;
      const letter = ch.toUpperCase();
      i++;
      while (i < n && /[-+0-9.]/.test(line[i])) i++;
      const word = line.slice(s, i);
      const upper = word.toUpperCase();
      let cls = 'gc-coord';
      if (letter === 'G') {
        cls = SPECIAL_GCODES.has(upper) ? 'gc-g gc-special' : 'gc-g';
      } else if (letter === 'M') {
        cls = SPECIAL_MCODES.has(upper) ? 'gc-m gc-special' : 'gc-m';
      } else if (letter === 'T' || letter === 'H' || letter === 'D') {
        cls = 'gc-t';
      } else if (letter === 'S' || letter === 'F') {
        cls = 'gc-sf';
      }
      out += `<span class="${cls}">${escapeHtml(word)}</span>`;
      continue;
    }

    out += escapeHtml(ch);
    i++;
  }

  return out;
}

/**
 * Lightweight client-side metadata & symbol parser so autocomplete, flavor detection,
 * and Viewer step navigation work instantaneously without waiting for a server roundtrip.
 */
export function extractProgramContext(source) {
  const ctx = {
    programName: null,
    flavor: null,
    material: null,
    tools: [],      // [{ name, type }]
    profiles: [],   // [name]
    contours: [],   // [name]
    params: [],     // [name]
    macros: [],     // [name]
    datumTags: [],  // [tag]
    clamps: [],     // [name]
    pins: [],       // [name]
    setups: [],     // [{ index, title, line, steps: [{ index, title, line, endLine }] }]
  };

  if (!source) return ctx;

  // Strip block and line comments (preserving string literals) for clean symbol extraction
  const stripped = source
    .replace(/\/\*[\s\S]*?\*\//g, (m) => m.replace(/[^\n]/g, ' '))
    .replace(/\/\/[^\n]*/g, '');

  const pushUnique = (arr, val) => {
    if (val && !arr.includes(val)) arr.push(val);
  };

  const progMatch = stripped.match(/\bprogram\s+"([^"]+)"/);
  if (progMatch) ctx.programName = progMatch[1];

  const flavorMatch = stripped.match(/\bflavor\s*:\s*(lathe|mill_3axis|mill_5axis|mill_turn)\b/);
  if (flavorMatch) ctx.flavor = flavorMatch[1];

  const matMatch = stripped.match(/\bmaterial\s*:\s*"([^"]+)"/);
  if (matMatch) ctx.material = matMatch[1];

  // Params declared inside params { ... }
  const paramsBlockRe = /\bparams\s*\{([^}]*)\}/g;
  let m;
  while ((m = paramsBlockRe.exec(stripped)) !== null) {
    const pLineRe = /^\s*([A-Za-z_][A-Za-z0-9_]*)\s*=/gm;
    let pm;
    while ((pm = pLineRe.exec(m[1])) !== null) {
      pushUnique(ctx.params, pm[1]);
    }
  }

  // Tools
  const toolRe = /\btool\s+([A-Za-z_][A-Za-z0-9_]*)\s*\{([^}]*)\}/g;
  while ((m = toolRe.exec(stripped)) !== null) {
    const typeM = m[2].match(/\btype\s*:\s*([A-Za-z_][A-Za-z0-9_]*)/);
    if (!ctx.tools.some((t) => t.name === m[1])) {
      ctx.tools.push({ name: m[1], type: typeM ? typeM[1] : 'unknown' });
    }
  }

  // Profiles
  const profRe = /\bprofile\s+([A-Za-z_][A-Za-z0-9_]*)\b/g;
  while ((m = profRe.exec(stripped)) !== null) pushUnique(ctx.profiles, m[1]);

  // Contours
  const contRe = /\bcontour\s+([A-Za-z_][A-Za-z0-9_]*)\b/g;
  while ((m = contRe.exec(stripped)) !== null) pushUnique(ctx.contours, m[1]);

  // Macros
  const macRe = /\bmacro\s+([A-Za-z_][A-Za-z0-9_]*)\s*\(/g;
  while ((m = macRe.exec(stripped)) !== null) pushUnique(ctx.macros, m[1]);

  // Published datum_tag strings across all operations/setups
  const datumTagRe = /\bdatum_tag\s*:\s*"([^"]+)"/g;
  while ((m = datumTagRe.exec(stripped)) !== null) pushUnique(ctx.datumTags, m[1]);

  // Named clamps declared in keep_out / toe_clamps
  const clampRe = /\bclamp\s*\([^)]*\bname\s*:\s*"([^"]+)"/g;
  while ((m = clampRe.exec(stripped)) !== null) pushUnique(ctx.clamps, m[1]);

  // Named dowel pins declared in pins
  const pinRe = /\bpin\s*\([^)]*\bname\s*:\s*"([^"]+)"/g;
  while ((m = pinRe.exec(stripped)) !== null) pushUnique(ctx.pins, m[1]);

  // Setups and steps with exact line ranges by brace depth tracking
  const lines = source.split('\n');
  let depth = 0;
  let curSetup = null;
  let setupDepth = -1;
  let curStep = null;
  let stepDepth = -1;

  for (let idx = 0; idx < lines.length; idx++) {
    const raw = lines[idx];
    const lineNo = idx + 1;
    // Strip // comments for structural matching
    const code = raw.replace(/\/\/.*$/, '');

    const setupM = code.match(/^\s*setup\s+"([^"]+)"/);
    if (setupM) {
      curSetup = {
        index: ctx.setups.length + 1,
        title: setupM[1],
        line: lineNo,
        endLine: lineNo,
        steps: [],
      };
      ctx.setups.push(curSetup);
      setupDepth = depth;
    }

    const stepM = code.match(/^\s*step\s+"([^"]+)"/);
    if (stepM && curSetup) {
      curStep = {
        index: curSetup.steps.length + 1,
        title: stepM[1],
        line: lineNo,
        endLine: lineNo,
      };
      curSetup.steps.push(curStep);
      stepDepth = depth;
    }

    // Track brace depth ignoring strings
    let inStr = false;
    for (let c = 0; c < code.length; c++) {
      if (code[c] === '"' && code[c - 1] !== '\\') inStr = !inStr;
      if (inStr) continue;
      if (code[c] === '{') depth++;
      else if (code[c] === '}') {
        depth = Math.max(0, depth - 1);
        if (curStep && depth === stepDepth) {
          curStep.endLine = lineNo;
          curStep = null;
          stepDepth = -1;
        }
        if (curSetup && depth === setupDepth) {
          curSetup.endLine = lineNo;
          curSetup = null;
          setupDepth = -1;
        }
      }
    }
  }

  return ctx;
}
