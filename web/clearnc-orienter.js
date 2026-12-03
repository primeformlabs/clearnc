/**
 * ClearNC Studio Interactive Visual Part Orienter (Phase 1)
 *
 * Zero-dependency, self-contained modal that lets a machinist visually orient
 * a 3-axis milling block inside a vise across all 6 faces + flat spins,
 * previewing Op 1's actual machined contours/pockets/holes on the block, and
 * patching `setup "..." (axis: ...)` + `flip: "..."` straight back into ClearNC source.
 */

const SQRT1_2 = Math.SQRT1_2;

export const ORIENTER_MOVES = [
  // Group 1: Flip Upside Down
  {
    id: 'flip_front_to_back',
    group: 'flip',
    label: 'Flip Front↔Back',
    shortDesc: 'Roll front-over-back',
    axis: '-Z',
    quat: [0, 1, 0, 0], // 180° about X: (x, -y, -z)
    upFace: 'BOTTOM',
    fixedJawFace: 'FRONT',
    operatorFace: 'BACK',
    op1TopLocation: 'face-down on parallels',
    staysPut: 'Left / Right (X) stays put',
  },
  {
    id: 'flip_left_to_right',
    group: 'flip',
    label: 'Flip Left↔Right',
    shortDesc: 'Turn like a book page',
    axis: '-Z',
    quat: [0, 0, 1, 0], // 180° about Y: (-x, y, -z)
    upFace: 'BOTTOM',
    fixedJawFace: 'BACK',
    operatorFace: 'FRONT',
    op1TopLocation: 'face-down on parallels',
    staysPut: 'Back face stays against Fixed Jaw (+Y)',
  },
  // Group 2: Stand on a Side
  {
    id: 'stand_right_up',
    group: 'stand',
    label: 'Right Face Up',
    shortDesc: 'Tilt +X side to spindle',
    axis: '+X',
    quat: [SQRT1_2, 0, -SQRT1_2, 0], // -90° about Y: (-z, y, x)
    upFace: 'RIGHT',
    fixedJawFace: 'BACK',
    operatorFace: 'FRONT',
    op1TopLocation: 'facing Left (-X)',
    staysPut: 'Back face stays against Fixed Jaw (+Y)',
  },
  {
    id: 'stand_left_up',
    group: 'stand',
    label: 'Left Face Up',
    shortDesc: 'Tilt -X side to spindle',
    axis: '-X',
    quat: [SQRT1_2, 0, SQRT1_2, 0], // +90° about Y: (z, y, -x)
    upFace: 'LEFT',
    fixedJawFace: 'BACK',
    operatorFace: 'FRONT',
    op1TopLocation: 'facing Right (+X)',
    staysPut: 'Back face stays against Fixed Jaw (+Y)',
  },
  {
    id: 'stand_front_up',
    group: 'stand',
    label: 'Front Face Up',
    shortDesc: 'Tilt -Y side to spindle',
    axis: '-Y',
    quat: [SQRT1_2, -SQRT1_2, 0, 0], // -90° about X: (x, z, -y)
    upFace: 'FRONT',
    fixedJawFace: 'TOP',
    operatorFace: 'BOTTOM',
    op1TopLocation: 'clamped against Fixed Jaw (+Y)',
    staysPut: 'Left / Right (X) stays put',
  },
  {
    id: 'stand_back_up',
    group: 'stand',
    label: 'Back Face Up',
    shortDesc: 'Tilt +Y side to spindle',
    axis: '+Y',
    quat: [SQRT1_2, SQRT1_2, 0, 0], // +90° about X: (x, -z, y)
    upFace: 'BACK',
    fixedJawFace: 'BOTTOM',
    operatorFace: 'TOP',
    op1TopLocation: 'facing Operator (-Y)',
    staysPut: 'Left / Right (X) stays put',
  },
  // Group 3: Spin Flat in Vise
  {
    id: 'none',
    group: 'spin',
    label: 'Keep Same',
    shortDesc: 'No rotation (+Z stays up)',
    axis: '+Z',
    quat: [1, 0, 0, 0], // Identity
    upFace: 'TOP',
    fixedJawFace: 'BACK',
    operatorFace: 'FRONT',
    op1TopLocation: 'facing UP toward spindle',
    staysPut: 'All faces stay in Op 1 orientation',
  },
  {
    id: 'turn_90_cw',
    group: 'spin',
    label: 'Turn 90° CW',
    shortDesc: 'Spin flat clockwise',
    axis: '+Z',
    quat: [SQRT1_2, 0, 0, -SQRT1_2], // -90° about Z: (y, -x, z)
    upFace: 'TOP',
    fixedJawFace: 'LEFT',
    operatorFace: 'RIGHT',
    op1TopLocation: 'facing UP (rotated 90° CW)',
    staysPut: 'Op 1 Top stays UP (+Z)',
  },
  {
    id: 'turn_90_ccw',
    group: 'spin',
    label: 'Turn 90° CCW',
    shortDesc: 'Spin flat counter-CW',
    axis: '+Z',
    quat: [SQRT1_2, 0, 0, SQRT1_2], // +90° about Z: (-y, x, z)
    upFace: 'TOP',
    fixedJawFace: 'RIGHT',
    operatorFace: 'LEFT',
    op1TopLocation: 'facing UP (rotated 90° CCW)',
    staysPut: 'Op 1 Top stays UP (+Z)',
  },
  {
    id: 'turn_180',
    group: 'spin',
    label: 'Turn 180°',
    shortDesc: 'Spin end-for-end flat',
    axis: '+Z',
    quat: [0, 0, 0, 1], // 180° about Z: (-x, -y, z)
    upFace: 'TOP',
    fixedJawFace: 'FRONT',
    operatorFace: 'BACK',
    op1TopLocation: 'facing UP (spun 180°)',
    staysPut: 'Op 1 Top stays UP (+Z)',
  },
];

const MOVE_BY_ID = new Map(ORIENTER_MOVES.map((m) => [m.id, m]));

const LEGACY_FLIP_ALIASES = {
  none: 'none',
  flip_front_to_back: 'flip_front_to_back',
  '180deg_about_x': 'flip_front_to_back',
  flip_180_x: 'flip_front_to_back',
  flip_left_to_right: 'flip_left_to_right',
  '180deg_about_y': 'flip_left_to_right',
  flip_180_y: 'flip_left_to_right',
  stand_right_up: 'stand_right_up',
  '-90deg_about_y': 'stand_right_up',
  stand_left_up: 'stand_left_up',
  '90deg_about_y': 'stand_left_up',
  '+90deg_about_y': 'stand_left_up',
  stand_front_up: 'stand_front_up',
  '90deg_about_x': 'stand_front_up',
  '+90deg_about_x': 'stand_front_up',
  stand_back_up: 'stand_back_up',
  '-90deg_about_x': 'stand_back_up',
  turn_90_cw: 'turn_90_cw',
  '-90deg_about_z': 'turn_90_cw',
  turn_90_ccw: 'turn_90_ccw',
  '90deg_about_z': 'turn_90_ccw',
  '+90deg_about_z': 'turn_90_ccw',
  rotate_90_z: 'turn_90_ccw',
  turn_180: 'turn_180',
  '180deg_about_z': 'turn_180',
  flip_180_z: 'turn_180',
};

export function normalizeFlipValue(raw) {
  if (!raw || typeof raw !== 'string') return null;
  const key = raw.trim().toLowerCase();
  return LEGACY_FLIP_ALIASES[key] || null;
}

export function defaultFlipForAxis(axis) {
  switch ((axis || '').trim().toUpperCase()) {
    case '-Z':
      return 'flip_front_to_back';
    case '+X':
    case 'X':
      return 'stand_right_up';
    case '-X':
      return 'stand_left_up';
    case '-Y':
      return 'stand_front_up';
    case '+Y':
    case 'Y':
      return 'stand_back_up';
    case '+Z':
    case 'Z':
    default:
      return 'none';
  }
}

function escapeHtml(str) {
  return String(str ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;')
    .replace(/'/g, '&#39;');
}

// ===== BRACE-AWARE CLEARNC SOURCE SCANNER & PATCHER =====

/**
 * Scan ClearNC source skipping comments (`//`, `/* ... *\/`) and string literals (`"..."`)
 * to locate the 1-based `targetSetupIndex` `setup "..." ... { ... }` block.
 */
function findSetupBlock(source, targetSetupIndex) {
  const src = String(source || '');
  const n = src.length;
  let i = 0;
  let braceDepth = 0;
  let setupCount = 0;

  const isIdentChar = (c) => /[A-Za-z0-9_]/.test(c);

  const skipWsAndComments = (pos) => {
    let p = pos;
    while (p < n) {
      const ch = src[p];
      if (ch === ' ' || ch === '\t' || ch === '\r' || ch === '\n') {
        p++;
      } else if (ch === '/' && src[p + 1] === '/') {
        p += 2;
        while (p < n && src[p] !== '\n') p++;
      } else if (ch === '/' && src[p + 1] === '*') {
        p += 2;
        while (p < n && !(src[p] === '*' && src[p + 1] === '/')) p++;
        p = Math.min(n, p + 2);
      } else {
        break;
      }
    }
    return p;
  };

  const scanString = (pos) => {
    let p = pos + 1;
    while (p < n) {
      if (src[p] === '\\') {
        p += 2;
      } else if (src[p] === '"') {
        return p + 1;
      } else {
        p++;
      }
    }
    return n;
  };

  const findMatchingBrace = (openPos) => {
    let p = openPos + 1;
    let d = 1;
    while (p < n && d > 0) {
      const ch = src[p];
      if (ch === '"') {
        p = scanString(p);
      } else if (ch === '/' && src[p + 1] === '/') {
        p += 2;
        while (p < n && src[p] !== '\n') p++;
      } else if (ch === '/' && src[p + 1] === '*') {
        p += 2;
        while (p < n && !(src[p] === '*' && src[p + 1] === '/')) p++;
        p = Math.min(n, p + 2);
      } else if (ch === '{') {
        d++;
        p++;
      } else if (ch === '}') {
        d--;
        if (d === 0) return p;
        p++;
      } else {
        p++;
      }
    }
    return -1;
  };

  while (i < n) {
    const ch = src[i];
    if (ch === '"') {
      i = scanString(i);
      continue;
    }
    if (ch === '/' && src[i + 1] === '/') {
      i += 2;
      while (i < n && src[i] !== '\n') i++;
      continue;
    }
    if (ch === '/' && src[i + 1] === '*') {
      i += 2;
      while (i < n && !(src[i] === '*' && src[i + 1] === '/')) i++;
      i = Math.min(n, i + 2);
      continue;
    }
    if (ch === '{') {
      braceDepth++;
      i++;
      continue;
    }
    if (ch === '}') {
      braceDepth = Math.max(0, braceDepth - 1);
      i++;
      continue;
    }

    // Match top-level `setup "..."` declaration (inside `program { ... }` -> braceDepth === 1, or 0 for bare snippets)
    if (
      (braceDepth === 0 || braceDepth === 1) &&
      src.startsWith('setup', i) &&
      (i === 0 || !isIdentChar(src[i - 1])) &&
      !isIdentChar(src[i + 5] || '')
    ) {
      let p = skipWsAndComments(i + 5);
      if (p < n && src[p] === '"') {
        const titleStart = p;
        const titleEnd = scanString(p);
        const title = src.slice(titleStart + 1, titleEnd - 1);
        p = skipWsAndComments(titleEnd);

        let parenStart = -1;
        let parenEnd = -1;
        let axis = null;
        if (p < n && src[p] === '(') {
          parenStart = p;
          let pd = 1;
          p++;
          while (p < n && pd > 0) {
            if (src[p] === '"') {
              p = scanString(p);
            } else if (src[p] === '(') {
              pd++;
              p++;
            } else if (src[p] === ')') {
              pd--;
              p++;
            } else {
              p++;
            }
          }
          parenEnd = p;
          const parenBody = src.slice(parenStart + 1, parenEnd - 1);
          const am = parenBody.match(/\baxis\s*:\s*([+-]?[XYZxyz])/);
          if (am) axis = am[1].toUpperCase();
          p = skipWsAndComments(parenEnd);
        }

        if (p < n && src[p] === '{') {
          const openBrace = p;
          const closeBrace = findMatchingBrace(openBrace);
          if (closeBrace !== -1) {
            setupCount++;
            if (setupCount === targetSetupIndex) {
              return {
                setupIndex: setupCount,
                headerStart: i,
                title,
                titleEnd,
                parenStart,
                parenEnd,
                axis,
                openBrace,
                closeBrace,
              };
            }
            i = closeBrace + 1;
            continue;
          }
        }
      }
    }
    i++;
  }
  return null;
}

/**
 * Find `workholding { ... }` directly inside a setup body `[openBrace+1, closeBrace)`.
 */
function findWorkholdingBlock(source, setupOpenBrace, setupCloseBrace) {
  const src = String(source || '');
  const isIdentChar = (c) => /[A-Za-z0-9_]/.test(c);
  let i = setupOpenBrace + 1;
  let depth = 0;

  const scanString = (pos) => {
    let p = pos + 1;
    while (p < setupCloseBrace) {
      if (src[p] === '\\') p += 2;
      else if (src[p] === '"') return p + 1;
      else p++;
    }
    return setupCloseBrace;
  };

  while (i < setupCloseBrace) {
    const ch = src[i];
    if (ch === '"') {
      i = scanString(i);
      continue;
    }
    if (ch === '/' && src[i + 1] === '/') {
      i += 2;
      while (i < setupCloseBrace && src[i] !== '\n') i++;
      continue;
    }
    if (ch === '/' && src[i + 1] === '*') {
      i += 2;
      while (i < setupCloseBrace && !(src[i] === '*' && src[i + 1] === '/')) i++;
      i = Math.min(setupCloseBrace, i + 2);
      continue;
    }
    if (ch === '{') {
      depth++;
      i++;
      continue;
    }
    if (ch === '}') {
      depth = Math.max(0, depth - 1);
      i++;
      continue;
    }
    if (
      depth === 0 &&
      src.startsWith('workholding', i) &&
      (i === 0 || !isIdentChar(src[i - 1])) &&
      !isIdentChar(src[i + 11] || '')
    ) {
      let p = i + 11;
      while (p < setupCloseBrace && /\s/.test(src[p])) p++;
      if (p < setupCloseBrace && src[p] === '{') {
        const openBrace = p;
        let q = openBrace + 1;
        let d = 1;
        while (q < setupCloseBrace && d > 0) {
          if (src[q] === '"') q = scanString(q);
          else if (src[q] === '/' && src[q + 1] === '/') {
            q += 2;
            while (q < setupCloseBrace && src[q] !== '\n') q++;
          } else if (src[q] === '/' && src[q + 1] === '*') {
            q += 2;
            while (q < setupCloseBrace && !(src[q] === '*' && src[q + 1] === '/')) q++;
            q = Math.min(setupCloseBrace, q + 2);
          } else if (src[q] === '{') {
            d++;
            q++;
          } else if (src[q] === '}') {
            d--;
            if (d === 0) return { start: i, openBrace, closeBrace: q };
            q++;
          } else {
            q++;
          }
        }
      }
    }
    i++;
  }
  return null;
}

/**
 * Find `flip: "..."` (or `flip: ident`) at depth 0 inside a workholding block `[open+1, close)`.
 */
function findFlipField(source, whOpenBrace, whCloseBrace) {
  const src = String(source || '');
  const isIdentChar = (c) => /[A-Za-z0-9_]/.test(c);
  let i = whOpenBrace + 1;
  let depth = 0;

  while (i < whCloseBrace) {
    const ch = src[i];
    if (ch === '"') {
      i++;
      while (i < whCloseBrace) {
        if (src[i] === '\\') i += 2;
        else if (src[i] === '"') {
          i++;
          break;
        } else i++;
      }
      continue;
    }
    if (ch === '/' && src[i + 1] === '/') {
      i += 2;
      while (i < whCloseBrace && src[i] !== '\n') i++;
      continue;
    }
    if (ch === '/' && src[i + 1] === '*') {
      i += 2;
      while (i < whCloseBrace && !(src[i] === '*' && src[i + 1] === '/')) i++;
      i = Math.min(whCloseBrace, i + 2);
      continue;
    }
    if (ch === '(' || ch === '[' || ch === '{') {
      depth++;
      i++;
      continue;
    }
    if (ch === ')' || ch === ']' || ch === '}') {
      depth = Math.max(0, depth - 1);
      i++;
      continue;
    }
    if (
      depth === 0 &&
      src.startsWith('flip', i) &&
      (i === 0 || !isIdentChar(src[i - 1])) &&
      !isIdentChar(src[i + 4] || '')
    ) {
      let p = i + 4;
      while (p < whCloseBrace && (src[p] === ' ' || src[p] === '\t')) p++;
      if (src[p] === ':') {
        p++;
        while (p < whCloseBrace && (src[p] === ' ' || src[p] === '\t')) p++;
        if (src[p] === '"') {
          const valStart = p;
          p++;
          while (p < whCloseBrace) {
            if (src[p] === '\\') p += 2;
            else if (src[p] === '"') {
              p++;
              break;
            } else p++;
          }
          return {
            keyStart: i,
            valStart,
            valEnd: p,
            rawValue: src.slice(valStart + 1, p - 1),
          };
        }
      }
    }
    i++;
  }
  return null;
}

/**
 * Find `from_setup: N` at depth 0 inside a workholding block `[open+1, close)`.
 */
function findFromSetupField(source, whOpenBrace, whCloseBrace) {
  const src = String(source || '');
  const isIdentChar = (c) => /[A-Za-z0-9_]/.test(c);
  let i = whOpenBrace + 1;
  let depth = 0;

  while (i < whCloseBrace) {
    const ch = src[i];
    if (ch === '"') {
      i++;
      while (i < whCloseBrace) {
        if (src[i] === '\\') i += 2;
        else if (src[i] === '"') {
          i++;
          break;
        } else i++;
      }
      continue;
    }
    if (ch === '/' && src[i + 1] === '/') {
      i += 2;
      while (i < whCloseBrace && src[i] !== '\n') i++;
      continue;
    }
    if (ch === '/' && src[i + 1] === '*') {
      i += 2;
      while (i < whCloseBrace && !(src[i] === '*' && src[i + 1] === '/')) i++;
      i = Math.min(whCloseBrace, i + 2);
      continue;
    }
    if (ch === '(' || ch === '[' || ch === '{') {
      depth++;
      i++;
      continue;
    }
    if (ch === ')' || ch === ']' || ch === '}') {
      depth = Math.max(0, depth - 1);
      i++;
      continue;
    }
    if (
      depth === 0 &&
      src.startsWith('from_setup', i) &&
      (i === 0 || !isIdentChar(src[i - 1])) &&
      !isIdentChar(src[i + 10] || '')
    ) {
      let p = i + 10;
      while (p < whCloseBrace && (src[p] === ' ' || src[p] === '\t')) p++;
      if (src[p] === ':') {
        p++;
        while (p < whCloseBrace && (src[p] === ' ' || src[p] === '\t')) p++;
        const numStart = p;
        while (p < whCloseBrace && /[0-9]/.test(src[p])) p++;
        if (p > numStart) {
          return Number(src.slice(numStart, p));
        }
      }
    }
    i++;
  }
  return null;
}

/**
 * Read the current `(axis: ...)`, `workholding { from_setup: N }`, and `workholding { flip: "..." }`
 * for a 1-based setup index.
 */
export function readSetupOrientationFromSource(source, setupIndex) {
  const setup = findSetupBlock(source, setupIndex);
  if (!setup) return { found: false, title: '', axis: null, flip: null, fromSetup: null };
  const wh = findWorkholdingBlock(source, setup.openBrace, setup.closeBrace);
  const flipField = wh ? findFlipField(source, wh.openBrace, wh.closeBrace) : null;
  const fromSetup = wh ? findFromSetupField(source, wh.openBrace, wh.closeBrace) : null;
  return {
    found: true,
    title: setup.title,
    axis: setup.axis,
    flip: flipField ? flipField.rawValue : null,
    fromSetup,
  };
}

/**
 * Brace-aware source patcher: updates (or inserts) `(axis: ...)` on the setup header
 * AND updates (or inserts) `flip: "..."` inside that setup's `workholding { ... }` block.
 *
 * @param {string} source
 * @param {number} setupIndex - 1-based setup index (e.g. 2 for Op 2)
 * @param {{ axis: string, flip: string }} target
 * @returns {{ changed: boolean, source: string, setupTitle: string }}
 */
export function patchSetupOrientationInSource(source, setupIndex, { axis, flip }) {
  const src = String(source || '');
  const setup = findSetupBlock(src, setupIndex);
  if (!setup) {
    return { changed: false, source: src, setupTitle: '' };
  }

  // Collect non-overlapping edits as { start, end, text } and apply back-to-front
  const edits = [];

  // 1. Patch or insert `(axis: ...)` on the setup header line
  if (setup.parenStart !== -1 && setup.parenEnd !== -1) {
    const parenText = src.slice(setup.parenStart, setup.parenEnd);
    const axisRe = /(\baxis\s*:\s*)([+-]?[XYZxyz])/;
    if (axisRe.test(parenText)) {
      const updatedParen = parenText.replace(axisRe, `$1${axis}`);
      if (updatedParen !== parenText) {
        edits.push({ start: setup.parenStart, end: setup.parenEnd, text: updatedParen });
      }
    } else {
      const inner = parenText.slice(1, -1).trim();
      const updatedParen = inner ? `(${inner}, axis: ${axis})` : `(axis: ${axis})`;
      edits.push({ start: setup.parenStart, end: setup.parenEnd, text: updatedParen });
    }
  } else {
    edits.push({ start: setup.titleEnd, end: setup.titleEnd, text: ` (axis: ${axis})` });
  }

  // 2. Patch or insert `flip: "..."` inside `workholding { ... }`
  const wh = findWorkholdingBlock(src, setup.openBrace, setup.closeBrace);
  if (wh) {
    const flipField = findFlipField(src, wh.openBrace, wh.closeBrace);
    if (flipField) {
      const nextVal = `"${flip}"`;
      if (src.slice(flipField.valStart, flipField.valEnd) !== nextVal) {
        edits.push({ start: flipField.valStart, end: flipField.valEnd, text: nextVal });
      }
    } else {
      const whBody = src.slice(wh.openBrace + 1, wh.closeBrace);
      const isMultiLine = whBody.includes('\n');
      if (isMultiLine) {
        // Detect field indentation inside workholding block
        const lineIndentMatch = whBody.match(/\n([ \t]+)[A-Za-z_]/);
        const fieldIndent = lineIndentMatch ? lineIndentMatch[1] : '      ';
        // Check if `from_setup:` exists so we place `flip:` right underneath it
        const fromSetupMatch = whBody.match(/([ \t]*from_setup\s*:[^\n]*)/);
        if (fromSetupMatch) {
          const insertPos = wh.openBrace + 1 + fromSetupMatch.index + fromSetupMatch[0].length;
          // Match spacing after `from_setup:` if column-aligned
          const colonPadMatch = fromSetupMatch[1].match(/from_setup:([ \t]+)/);
          const pad = colonPadMatch && colonPadMatch[1].length > 1
            ? ' '.repeat(Math.max(1, colonPadMatch[1].length + ('from_setup'.length - 'flip'.length)))
            : ' ';
          edits.push({
            start: insertPos,
            end: insertPos,
            text: `\n${fieldIndent}flip:${pad}"${flip}"`,
          });
        } else {
          // Insert right before closing brace line
          const beforeClose = src.slice(wh.openBrace + 1, wh.closeBrace);
          const trailingWsMatch = beforeClose.match(/([ \t]*)$/);
          const insertPos = wh.closeBrace - (trailingWsMatch ? trailingWsMatch[1].length : 0);
          const needsLeadingNl = insertPos > wh.openBrace + 1 && src[insertPos - 1] !== '\n';
          edits.push({
            start: insertPos,
            end: insertPos,
            text: `${needsLeadingNl ? '\n' : ''}${fieldIndent}flip: "${flip}"\n`,
          });
        }
      } else {
        const trimmed = whBody.trim();
        const sep = trimmed.length > 0 && !trimmed.endsWith(',') ? ', ' : trimmed.length > 0 ? ' ' : ' ';
        const endTrimPos = wh.openBrace + 1 + whBody.trimEnd().length;
        edits.push({
          start: endTrimPos,
          end: endTrimPos,
          text: `${sep}flip: "${flip}"`,
        });
      }
    }
  } else {
    // No workholding block exists yet inside this setup — insert one cleanly after `{`
    const lineStart = src.lastIndexOf('\n', setup.headerStart) + 1;
    const setupIndentMatch = src.slice(lineStart, setup.headerStart).match(/^([ \t]*)/);
    const setupIndent = setupIndentMatch ? setupIndentMatch[1] : '  ';
    const innerIndent = `${setupIndent}  `;
    const insertPos = setup.openBrace + 1;
    edits.push({
      start: insertPos,
      end: insertPos,
      text: `\n${innerIndent}workholding { type: vise, from_setup: 1, flip: "${flip}" }`,
    });
  }

  if (edits.length === 0) {
    return { changed: false, source: src, setupTitle: setup.title };
  }

  // Apply edits from end to start so offsets stay valid
  edits.sort((a, b) => b.start - a.start);
  let out = src;
  for (const e of edits) {
    out = out.slice(0, e.start) + e.text + out.slice(e.end);
  }
  return { changed: out !== src, source: out, setupTitle: setup.title };
}

// ===== QUATERNION & 3D PROJECTION MATH =====

function quatNormalize(q) {
  const len = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / len, q[1] / len, q[2] / len, q[3] / len];
}

function quatConj(q) {
  return [q[0], -q[1], -q[2], -q[3]];
}

function quatMul(a, b) {
  return quatNormalize([
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ]);
}

function normalizeAxisLabel(axis) {
  switch (String(axis || '').trim().toUpperCase()) {
    case '+X':
    case 'X':
      return '+X';
    case '-X':
      return '-X';
    case '+Y':
    case 'Y':
      return '+Y';
    case '-Y':
      return '-Y';
    case '-Z':
      return '-Z';
    default:
      return '+Z';
  }
}

function vecToAxisLabel(v) {
  const ax = Math.abs(v[0]);
  const ay = Math.abs(v[1]);
  const az = Math.abs(v[2]);
  if (ax >= ay && ax >= az) return v[0] >= 0 ? '+X' : '-X';
  if (ay >= ax && ay >= az) return v[1] >= 0 ? '+Y' : '-Y';
  return v[2] >= 0 ? '+Z' : '-Z';
}

function axisFromQuat(q) {
  const pUp = rotateVecQuat([0, 0, 1], quatConj(q));
  return vecToAxisLabel(pUp);
}

function faceNameForAxis(axis) {
  switch (normalizeAxisLabel(axis)) {
    case '+X':
      return 'RIGHT';
    case '-X':
      return 'LEFT';
    case '+Y':
      return 'BACK';
    case '-Y':
      return 'FRONT';
    case '-Z':
      return 'BOTTOM';
    default:
      return 'TOP';
  }
}

function describeLocalDirection(v) {
  switch (vecToAxisLabel(v)) {
    case '+Z':
      return 'facing UP toward spindle';
    case '-Z':
      return 'face-down on parallels';
    case '+Y':
      return 'clamped against Fixed Jaw (+Y)';
    case '-Y':
      return 'facing Operator (-Y)';
    case '+X':
      return 'facing Right (+X)';
    case '-X':
      return 'facing Left (-X)';
    default:
      return 'oriented in vise';
  }
}

function defaultQuatForAxis(axis) {
  const m = MOVE_BY_ID.get(defaultFlipForAxis(axis));
  return m ? m.quat.slice() : [1, 0, 0, 0];
}

function resolveSetupQuat(simulation, targetIdx, fallbackAxis = '+Z') {
  const setups = Array.isArray(simulation?.setups) ? simulation.setups : [];
  const quats = new Map();
  for (const s of setups) {
    const idx = Number(s?.setup_index || 0);
    if (!idx) continue;
    const declAxis = normalizeAxisLabel(s.orientation || '+Z');
    if (idx <= 1) {
      quats.set(idx, defaultQuatForAxis(declAxis));
      continue;
    }
    const fromIdx = Number(s.mill?.from_setup || 1);
    const qFrom = quats.get(fromIdx) || [1, 0, 0, 0];
    const flipId = normalizeFlipValue(s.mill?.flip);
    const mv = flipId ? MOVE_BY_ID.get(flipId) : null;
    if (mv) {
      const cand = quatMul(mv.quat, qFrom);
      if (axisFromQuat(cand) === declAxis) {
        quats.set(idx, cand);
        continue;
      }
    }
    quats.set(idx, defaultQuatForAxis(declAxis));
  }
  if (quats.has(targetIdx)) return quats.get(targetIdx).slice();
  return defaultQuatForAxis(fallbackAxis);
}

/**
 * Compose a canonical flip move onto a base orientation quaternion (`fromQuat`) so target axis,
 * 3D quaternion, up face, fixed-jaw face, and Op 1 top location update dynamically for any `from_setup`.
 */
export function composeMoveFromQuat(move, fromQuat = [1, 0, 0, 0]) {
  const totalQuat = quatMul(move.quat, fromQuat);
  const axis = axisFromQuat(totalQuat);
  const upFace = faceNameForAxis(axis);
  const fixedJawAxis = vecToAxisLabel(rotateVecQuat([0, 1, 0], quatConj(totalQuat)));
  const fixedJawFace = faceNameForAxis(fixedJawAxis);
  const op1TopDir = rotateVecQuat([0, 0, 1], totalQuat);
  const op1TopLocation = describeLocalDirection(op1TopDir);
  return {
    ...move,
    axis,
    quat: totalQuat,
    upFace,
    fixedJawFace,
    op1TopLocation,
  };
}

function quatSlerp(q1, q2, t) {
  let [w1, x1, y1, z1] = q1;
  let [w2, x2, y2, z2] = q2;
  let dot = w1 * w2 + x1 * x2 + y1 * y2 + z1 * z2;
  if (dot < 0) {
    dot = -dot;
    w2 = -w2;
    x2 = -x2;
    y2 = -y2;
    z2 = -z2;
  }
  if (dot > 0.9995) {
    return quatNormalize([
      w1 + t * (w2 - w1),
      x1 + t * (x2 - x1),
      y1 + t * (y2 - y1),
      z1 + t * (z2 - z1),
    ]);
  }
  const theta0 = Math.acos(Math.min(1, Math.max(-1, dot)));
  const sin0 = Math.sin(theta0);
  const s1 = Math.sin((1 - t) * theta0) / sin0;
  const s2 = Math.sin(t * theta0) / sin0;
  return [s1 * w1 + s2 * w2, s1 * x1 + s2 * x2, s1 * y1 + s2 * y2, s1 * z1 + s2 * z2];
}

function rotateVecQuat(v, q) {
  const [w, qx, qy, qz] = q;
  const [vx, vy, vz] = v;
  // t = 2 * cross(q.xyz, v)
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  // v' = v + w * t + cross(q.xyz, t)
  return [
    vx + w * tx + (qy * tz - qz * ty),
    vy + w * ty + (qz * tx - qx * tz),
    vz + w * tz + (qx * ty - qy * tx),
  ];
}

// ===== OP 1 CAD FEATURE EXTRACTION =====

function sampleContour2D(c) {
  if (!c || typeof c !== 'object') return null;
  if (c.shape === 'rect') {
    const cx = Number(c.cx || 0);
    const cy = Number(c.cy || 0);
    const hw = Number(c.w || 0) * 0.5;
    const hh = Number(c.h || 0) * 0.5;
    const r = Math.min(Number(c.corner_rad || 0), hw, hh);
    if (hw <= 0 || hh <= 0) return null;
    if (r <= 0.1) {
      return [
        [cx - hw, cy - hh],
        [cx + hw, cy - hh],
        [cx + hw, cy + hh],
        [cx - hw, cy + hh],
      ];
    }
    const pts = [];
    const corners = [
      [cx + hw - r, cy - hh + r, -Math.PI / 2, 0],
      [cx + hw - r, cy + hh - r, 0, Math.PI / 2],
      [cx - hw + r, cy + hh - r, Math.PI / 2, Math.PI],
      [cx - hw + r, cy - hh + r, Math.PI, Math.PI * 1.5],
    ];
    for (const [ax, ay, a0, a1] of corners) {
      for (let k = 0; k <= 4; k++) {
        const a = a0 + ((a1 - a0) * k) / 4;
        pts.push([ax + Math.cos(a) * r, ay + Math.sin(a) * r]);
      }
    }
    return pts;
  }
  if (c.shape === 'circle') {
    const cx = Number(c.cx || 0);
    const cy = Number(c.cy || 0);
    const rad = Number(c.dia || 0) * 0.5;
    if (rad <= 0) return null;
    const pts = [];
    const segs = 20;
    for (let k = 0; k < segs; k++) {
      const a = (k / segs) * Math.PI * 2;
      pts.push([cx + Math.cos(a) * rad, cy + Math.sin(a) * rad]);
    }
    return pts;
  }
  if (c.shape === 'polygon' && Array.isArray(c.pts) && c.pts.length >= 3) {
    return c.pts.map((p) => [Number(p[0] || 0), Number(p[1] || 0)]);
  }
  return null;
}

/**
 * Extract Op 1 stock block dimensions + miniature outlines of Op 1's machined
 * outer contour, pockets, islands, and holes from the compiled simulation.
 */
function extractOp1Geometry(simulation, fromSetupIdx = 1) {
  const setups = Array.isArray(simulation?.setups) ? simulation.setups : [];
  const op1 =
    setups.find((s) => s.setup_index === fromSetupIdx && s.mill) ||
    setups.find((s) => s.mill) ||
    null;

  const mill = op1?.mill || null;
  const cad = mill?.cad || null;
  const smin = cad?.stock_min || mill?.stock_min || [-50, -35, -20];
  const smax = cad?.stock_max || mill?.stock_max || [50, 35, 0];

  const sx = Math.max(8, Number(smax[0] - smin[0]) || 100);
  const sy = Math.max(8, Number(smax[1] - smin[1]) || 70);
  const sz = Math.max(4, Number(smax[2] - smin[2]) || 22);
  const cx = 0.5 * (Number(smin[0]) + Number(smax[0]));
  const cy = 0.5 * (Number(smin[1]) + Number(smax[1]));

  const outerLoops = [];
  const pocketLoops = [];
  const islandLoops = [];
  const holes = [];

  if (Array.isArray(cad?.events)) {
    for (const ev of cad.events) {
      if (!ev) continue;
      if (ev.kind === 'outer_profile' && ev.contour) {
        const pts = sampleContour2D(ev.contour);
        if (pts) outerLoops.push(pts.map(([x, y]) => [x - cx, y - cy]));
      } else if (ev.kind === 'pocket' && ev.boundary) {
        const pts = sampleContour2D(ev.boundary);
        if (pts) pocketLoops.push(pts.map(([x, y]) => [x - cx, y - cy]));
        if (Array.isArray(ev.islands)) {
          for (const isl of ev.islands) {
            const ipts = sampleContour2D(isl);
            if (ipts) islandLoops.push(ipts.map(([x, y]) => [x - cx, y - cy]));
          }
        }
      } else if (ev.kind === 'hole' && Number(ev.dia) > 0) {
        const hx = Number(ev.x || 0) - cx;
        const hy = Number(ev.y || 0) - cy;
        const r = Number(ev.dia) * 0.5;
        // Deduplicate concentric drill/spot/tap events at same XY, keeping largest dia
        const existing = holes.find((h) => Math.hypot(h.x - hx, h.y - hy) < 0.4);
        if (existing) {
          existing.r = Math.max(existing.r, r);
        } else {
          holes.push({ x: hx, y: hy, r });
        }
      }
    }
  }

  return {
    sx,
    sy,
    sz,
    outerLoops,
    pocketLoops,
    islandLoops,
    holes,
    hasOp1Features: outerLoops.length > 0 || pocketLoops.length > 0 || holes.length > 0,
  };
}

// ===== INTERACTIVE 3D VISE & BLOCK CANVAS RENDERER =====

const BLOCK_FACES = [
  {
    id: 'TOP',
    label: 'TOP',
    sublabel: 'OP 1',
    normal: [0, 0, 1],
    corners: (hx, hy, hz) => [
      [-hx, -hy, hz],
      [hx, -hy, hz],
      [hx, hy, hz],
      [-hx, hy, hz],
    ],
    dark: { fill: '#1d4ed8', stroke: '#60a5fa', text: '#eff6ff' },
    light: { fill: '#2563eb', stroke: '#93c5fd', text: '#ffffff' },
  },
  {
    id: 'BOTTOM',
    label: 'BOTTOM',
    normal: [0, 0, -1],
    corners: (hx, hy, hz) => [
      [-hx, hy, -hz],
      [hx, hy, -hz],
      [hx, -hy, -hz],
      [-hx, -hy, -hz],
    ],
    dark: { fill: '#b45309', stroke: '#fbbf24', text: '#fffbeb' },
    light: { fill: '#d97706', stroke: '#fde68a', text: '#ffffff' },
  },
  {
    id: 'FRONT',
    label: 'FRONT',
    normal: [0, -1, 0],
    corners: (hx, hy, hz) => [
      [-hx, -hy, -hz],
      [hx, -hy, -hz],
      [hx, -hy, hz],
      [-hx, -hy, hz],
    ],
    dark: { fill: '#047857', stroke: '#34d399', text: '#ecfdf5' },
    light: { fill: '#059669', stroke: '#6ee7b7', text: '#ffffff' },
  },
  {
    id: 'BACK',
    label: 'BACK',
    normal: [0, 1, 0],
    corners: (hx, hy, hz) => [
      [hx, hy, -hz],
      [-hx, hy, -hz],
      [-hx, hy, hz],
      [hx, hy, hz],
    ],
    dark: { fill: '#6d28d9', stroke: '#a78bfa', text: '#f5f3ff' },
    light: { fill: '#7c3aed', stroke: '#c4b5fd', text: '#ffffff' },
  },
  {
    id: 'RIGHT',
    label: 'RIGHT',
    normal: [1, 0, 0],
    corners: (hx, hy, hz) => [
      [hx, -hy, -hz],
      [hx, hy, -hz],
      [hx, hy, hz],
      [hx, -hy, hz],
    ],
    dark: { fill: '#be123c', stroke: '#fb7185', text: '#fff1f2' },
    light: { fill: '#e11d48', stroke: '#fda4af', text: '#ffffff' },
  },
  {
    id: 'LEFT',
    label: 'LEFT',
    normal: [-1, 0, 0],
    corners: (hx, hy, hz) => [
      [-hx, hy, -hz],
      [-hx, -hy, -hz],
      [-hx, -hy, hz],
      [-hx, hy, hz],
    ],
    dark: { fill: '#0369a1', stroke: '#38bdf8', text: '#f0f9ff' },
    light: { fill: '#0284c7', stroke: '#7dd3fc', text: '#ffffff' },
  },
];

function hexToRgb(hex) {
  const m = /^#?([0-9a-f]{6})$/i.exec(hex);
  if (!m) return [128, 128, 128];
  const n = parseInt(m[1], 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}

function shadeHex(hex, factor) {
  const [r, g, b] = hexToRgb(hex);
  const clamp = (v) => Math.max(0, Math.min(255, Math.round(v * factor)));
  return `rgb(${clamp(r)}, ${clamp(g)}, ${clamp(b)})`;
}

function createOrienterCanvasController(canvas, geom, initialQuat, theme = 'dark') {
  let yaw = -0.62;
  let pitch = 0.48;
  let curQuat = initialQuat.slice();
  let animFrom = initialQuat.slice();
  let animTo = initialQuat.slice();
  let animStart = 0;
  let animDuration = 220;
  let rafId = 0;
  let destroyed = false;

  // Normalize block dimensions so the largest axis fits comfortably in our 3D unit space
  const maxDim = Math.max(geom.sx, geom.sy, geom.sz, 1);
  const scaleToUnit = 1.65 / maxDim;
  const hx = Math.max(0.18, geom.sx * 0.5 * scaleToUnit);
  const hy = Math.max(0.18, geom.sy * 0.5 * scaleToUnit);
  const hz = Math.max(0.1, geom.sz * 0.5 * scaleToUnit);

  const isDark = () => theme !== 'light';

  // Right-handed camera basis: Z up, Y back, X right
  const makeProjector = (w, h) => {
    const cy = Math.cos(yaw);
    const sy = Math.sin(yaw);
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);

    // Camera looks toward origin from direction (fwd)
    const camRight = [cy, sy, 0];
    const camUp = [-sy * sp, cy * sp, cp];
    const camDir = [sy * cp, -cy * cp, sp]; // vector from origin toward camera

    const fovDist = 5.4;
    const pxScale = Math.min(w, h) * 0.36;
    const cx = w * 0.5;
    const cyPx = h * 0.56;

    const project = (p) => {
      const rx = p[0] * camRight[0] + p[1] * camRight[1] + p[2] * camRight[2];
      const ry = p[0] * camUp[0] + p[1] * camUp[1] + p[2] * camUp[2];
      const rz = p[0] * camDir[0] + p[1] * camDir[1] + p[2] * camDir[2];
      const persp = fovDist / Math.max(1.2, fovDist - rz);
      return {
        x: cx + rx * pxScale * persp,
        y: cyPx - ry * pxScale * persp,
        z: rz,
        persp,
      };
    };
    return { project, camDir };
  };

  const buildBoxFaces = (x0, x1, y0, y1, z0, z1, meta) => [
    { pts: [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], n: [0, 0, 1], ...meta },
    { pts: [[x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0]], n: [0, 0, -1], ...meta },
    { pts: [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], n: [0, -1, 0], ...meta },
    { pts: [[x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]], n: [0, 1, 0], ...meta },
    { pts: [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]], n: [1, 0, 0], ...meta },
    { pts: [[x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]], n: [-1, 0, 0], ...meta },
  ];

  const draw = () => {
    if (destroyed) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    const cssW = Math.max(260, Math.round(rect.width || 440));
    const cssH = Math.max(240, Math.round(rect.height || 340));
    if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
      canvas.width = Math.round(cssW * dpr);
      canvas.height = Math.round(cssH * dpr);
    }

    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.save();
    ctx.scale(dpr, dpr);

    const dark = isDark();
    // Subtle workshop grid background
    ctx.fillStyle = dark ? '#0b0c0e' : '#f4f4f1';
    ctx.fillRect(0, 0, cssW, cssH);

    // Compute rotated block AABB so the part sits cleanly on z=0 parallels & jaws hug ±Y
    const cornersLocal = [
      [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
      [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz],
    ];
    let minX = Infinity, maxX = -Infinity;
    let minY = Infinity, maxY = -Infinity;
    let minZ = Infinity, maxZ = -Infinity;
    for (const c of cornersLocal) {
      const r = rotateVecQuat(c, curQuat);
      if (r[0] < minX) minX = r[0];
      if (r[0] > maxX) maxX = r[0];
      if (r[1] < minY) minY = r[1];
      if (r[1] > maxY) maxY = r[1];
      if (r[2] < minZ) minZ = r[2];
      if (r[2] > maxZ) maxZ = r[2];
    }
    const zLift = -minZ; // sit bottom face on z = 0 parallels
    const worldCenterZ = zLift;
    const topZ = maxZ + zLift;
    const halfWorldX = Math.max(0.35, 0.5 * (maxX - minX));
    const halfWorldY = Math.max(0.25, 0.5 * (maxY - minY));

    const { project, camDir } = makeProjector(cssW, cssH);
    const lightDir = [0.35, -0.45, 0.82];
    const lLen = Math.hypot(...lightDir);
    const light = lightDir.map((v) => v / lLen);

    // 1. Draw subtle vise base / parallels plate under z = 0
    const baseHalfX = Math.max(halfWorldX + 0.36, 1.05);
    const baseHalfY = Math.max(halfWorldY + 0.44, 0.92);
    const basePts = [
      [-baseHalfX, -baseHalfY, -0.02],
      [baseHalfX, -baseHalfY, -0.02],
      [baseHalfX, baseHalfY, -0.02],
      [-baseHalfX, baseHalfY, -0.02],
    ].map(project);

    ctx.beginPath();
    ctx.moveTo(basePts[0].x, basePts[0].y);
    for (let k = 1; k < 4; k++) ctx.lineTo(basePts[k].x, basePts[k].y);
    ctx.closePath();
    ctx.fillStyle = dark ? 'rgba(255, 255, 255, 0.035)' : 'rgba(15, 23, 42, 0.05)';
    ctx.fill();
    ctx.strokeStyle = dark ? 'rgba(255, 255, 255, 0.10)' : 'rgba(15, 23, 42, 0.14)';
    ctx.lineWidth = 1;
    ctx.stroke();

    // Subtle table grid lines on vise bed
    ctx.strokeStyle = dark ? 'rgba(255, 255, 255, 0.045)' : 'rgba(15, 23, 42, 0.06)';
    for (let g = -2; g <= 2; g++) {
      const gx = (g / 2.5) * baseHalfX;
      const a = project([gx, -baseHalfY, -0.015]);
      const b = project([gx, baseHalfY, -0.015]);
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }

    // 2. Collect all drawable faces (block faces + translucent orange vise jaws) for depth sorting
    const drawList = [];

    // Vise jaw geometry: rear FIXED jaw at +Y, front MOVABLE jaw at -Y
    const jawW = Math.max(halfWorldX * 1.15, 0.82);
    const jawThick = 0.22;
    const jawH = Math.min(Math.max(topZ * 0.62, 0.24), Math.max(0.45, topZ * 0.78));
    const jawGap = 0.015;

    const fixedJawFaces = buildBoxFaces(
      -jawW,
      jawW,
      halfWorldY + jawGap,
      halfWorldY + jawGap + jawThick,
      -0.02,
      jawH,
      { kind: 'jaw', jawRole: 'fixed' }
    );
    const movableJawFaces = buildBoxFaces(
      -jawW,
      jawW,
      -halfWorldY - jawGap - jawThick,
      -halfWorldY - jawGap,
      -0.02,
      jawH,
      { kind: 'jaw', jawRole: 'movable' }
    );

    for (const jf of [...fixedJawFaces, ...movableJawFaces]) {
      const dotCam = jf.n[0] * camDir[0] + jf.n[1] * camDir[1] + jf.n[2] * camDir[2];
      if (dotCam <= -0.05) continue;
      const proj = jf.pts.map(project);
      const avgZ = (proj[0].z + proj[1].z + proj[2].z + proj[3].z) * 0.25;
      drawList.push({ ...jf, proj, avgZ, dotCam });
    }

    // Block 6 faces (rotated by curQuat and lifted by worldCenterZ)
    for (const bf of BLOCK_FACES) {
      const rn = rotateVecQuat(bf.normal, curQuat);
      const dotCam = rn[0] * camDir[0] + rn[1] * camDir[1] + rn[2] * camDir[2];
      if (dotCam <= 0.01) continue;
      const worldPts = bf.corners(hx, hy, hz).map((pt) => {
        const r = rotateVecQuat(pt, curQuat);
        return [r[0], r[1], r[2] + worldCenterZ];
      });
      const proj = worldPts.map(project);
      const avgZ = (proj[0].z + proj[1].z + proj[2].z + proj[3].z) * 0.25;
      drawList.push({
        kind: 'block',
        face: bf,
        worldPts,
        rn,
        proj,
        avgZ,
        dotCam,
      });
    }

    // Painter's sort: farthest (lowest z toward camera) first
    drawList.sort((a, b) => a.avgZ - b.avgZ);

    const drawOp1FeaturesOnTopFace = () => {
      const lift = 0.008;
      const toWorld = (xMm, yMm) => {
        const lx = Math.max(-hx * 0.98, Math.min(hx * 0.98, xMm * scaleToUnit));
        const ly = Math.max(-hy * 0.98, Math.min(hy * 0.98, yMm * scaleToUnit));
        const r = rotateVecQuat([lx, ly, hz + lift], curQuat);
        return project([r[0], r[1], r[2] + worldCenterZ]);
      };

      const drawLoop = (pts, strokeStyle, fillStyle, lineWidth) => {
        if (!pts || pts.length < 3) return;
        ctx.beginPath();
        pts.forEach(([x, y], idx) => {
          const p = toWorld(x, y);
          if (idx === 0) ctx.moveTo(p.x, p.y);
          else ctx.lineTo(p.x, p.y);
        });
        ctx.closePath();
        if (fillStyle) {
          ctx.fillStyle = fillStyle;
          ctx.fill();
        }
        ctx.strokeStyle = strokeStyle;
        ctx.lineWidth = lineWidth;
        ctx.stroke();
      };

      // Outer finished contour outline
      for (const loop of geom.outerLoops) {
        drawLoop(loop, 'rgba(224, 242, 254, 0.92)', 'rgba(14, 165, 233, 0.14)', 1.6);
      }
      // Pockets (recessed dark tint + crisp cyan outline)
      for (const loop of geom.pocketLoops) {
        drawLoop(loop, 'rgba(186, 230, 253, 0.95)', 'rgba(15, 23, 42, 0.42)', 1.5);
      }
      // Islands inside pockets
      for (const loop of geom.islandLoops) {
        drawLoop(loop, 'rgba(191, 219, 254, 0.95)', 'rgba(59, 130, 246, 0.45)', 1.2);
      }
      // Holes
      for (const h of geom.holes) {
        const pts = [];
        const segs = 16;
        for (let k = 0; k < segs; k++) {
          const a = (k / segs) * Math.PI * 2;
          pts.push([h.x + Math.cos(a) * h.r, h.y + Math.sin(a) * h.r]);
        }
        drawLoop(pts, 'rgba(255, 255, 255, 0.9)', 'rgba(10, 14, 24, 0.72)', 1.2);
      }
    };

    for (const item of drawList) {
      ctx.beginPath();
      ctx.moveTo(item.proj[0].x, item.proj[0].y);
      for (let k = 1; k < item.proj.length; k++) {
        ctx.lineTo(item.proj[k].x, item.proj[k].y);
      }
      ctx.closePath();

      if (item.kind === 'jaw') {
        const isFixed = item.jawRole === 'fixed';
        const lit = 0.72 + 0.28 * Math.max(0, item.n[0] * light[0] + item.n[1] * light[1] + item.n[2] * light[2]);
        const alpha = isFixed ? (dark ? 0.34 : 0.30) : (dark ? 0.22 : 0.20);
        const r = Math.round(249 * lit);
        const g = Math.round(115 * lit);
        const b = Math.round(22 * lit);
        ctx.fillStyle = `rgba(${r}, ${g}, ${b}, ${alpha})`;
        ctx.fill();
        ctx.strokeStyle = isFixed
          ? (dark ? 'rgba(251, 146, 60, 0.82)' : 'rgba(234, 88, 12, 0.85)')
          : (dark ? 'rgba(251, 146, 60, 0.52)' : 'rgba(234, 88, 12, 0.55)');
        ctx.lineWidth = isFixed ? 1.35 : 1.05;
        ctx.stroke();
      } else {
        const pal = dark ? item.face.dark : item.face.light;
        const ndl = Math.max(0, item.rn[0] * light[0] + item.rn[1] * light[1] + item.rn[2] * light[2]);
        const shade = 0.66 + 0.42 * ndl;
        ctx.fillStyle = shadeHex(pal.fill, shade);
        ctx.fill();
        ctx.strokeStyle = pal.stroke;
        ctx.lineWidth = 1.4;
        ctx.stroke();

        // Draw Op 1 miniature CAD features directly on the TOP face!
        if (item.face.id === 'TOP') {
          drawOp1FeaturesOnTopFace();
        }

        // Draw face label at projected face center (only when not heavily foreshortened)
        if (item.dotCam > 0.22) {
          const cxFace = (item.proj[0].x + item.proj[1].x + item.proj[2].x + item.proj[3].x) * 0.25;
          const cyFace = (item.proj[0].y + item.proj[1].y + item.proj[2].y + item.proj[3].y) * 0.25;
          const edgeA = Math.hypot(item.proj[1].x - item.proj[0].x, item.proj[1].y - item.proj[0].y);
          const edgeB = Math.hypot(item.proj[2].x - item.proj[1].x, item.proj[2].y - item.proj[1].y);
          const minEdge = Math.min(edgeA, edgeB);
          if (minEdge >= 22) {
            const fontSize = Math.max(9.5, Math.min(13, minEdge * 0.26));
            ctx.save();
            ctx.font = `700 ${fontSize.toFixed(1)}px -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif`;
            ctx.textAlign = 'center';
            ctx.textBaseline = 'middle';
            const labelText = item.face.id === 'TOP' && geom.hasOp1Features ? 'OP 1 TOP' : item.face.label;
            const tw = ctx.measureText(labelText).width;
            // Pill backing so text stays crisp over Op 1 pockets/holes
            const padX = 5;
            const pillH = fontSize + 5;
            ctx.fillStyle = dark ? 'rgba(9, 10, 14, 0.58)' : 'rgba(15, 23, 42, 0.46)';
            ctx.beginPath();
            ctx.roundRect(cxFace - tw * 0.5 - padX, cyFace - pillH * 0.5, tw + padX * 2, pillH, 4);
            ctx.fill();
            ctx.fillStyle = pal.text;
            ctx.fillText(labelText, cxFace, cyFace + 0.5);
            ctx.restore();
          }
        }
      }
    }

    // 3. Draw SPINDLE (+Z ↑) indicator arrow pointing down at the active top face
    const spindleTip = project([0, 0, topZ + 0.08]);
    const spindleTop = project([0, 0, topZ + 0.68]);
    ctx.save();
    ctx.strokeStyle = dark ? '#38bdf8' : '#0284c7';
    ctx.fillStyle = dark ? '#38bdf8' : '#0284c7';
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(spindleTop.x, spindleTop.y);
    ctx.lineTo(spindleTip.x, spindleTip.y);
    ctx.stroke();

    // Arrowhead pointing down onto top face
    const ang = Math.atan2(spindleTip.y - spindleTop.y, spindleTip.x - spindleTop.x);
    const headLen = 9;
    ctx.beginPath();
    ctx.moveTo(spindleTip.x, spindleTip.y);
    ctx.lineTo(spindleTip.x - headLen * Math.cos(ang - 0.45), spindleTip.y - headLen * Math.sin(ang - 0.45));
    ctx.lineTo(spindleTip.x - headLen * Math.cos(ang + 0.45), spindleTip.y - headLen * Math.sin(ang + 0.45));
    ctx.closePath();
    ctx.fill();

    // Spindle label badge
    const drawCallout = (px, py, text, bg, border, fg) => {
      ctx.font = '700 10.5px -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      const tw = ctx.measureText(text).width;
      const bw = tw + 12;
      const bh = 19;
      const bx = Math.max(8, Math.min(cssW - bw - 8, px - bw * 0.5));
      const by = Math.max(8, Math.min(cssH - bh - 8, py - bh * 0.5));
      ctx.fillStyle = bg;
      ctx.strokeStyle = border;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(bx, by, bw, bh, 4);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = fg;
      ctx.fillText(text, bx + bw * 0.5, by + bh * 0.5 + 0.5);
    };

    drawCallout(
      spindleTop.x,
      spindleTop.y - 12,
      'SPINDLE (+Z ↑)',
      dark ? 'rgba(14, 30, 48, 0.90)' : 'rgba(224, 242, 254, 0.95)',
      dark ? 'rgba(56, 189, 248, 0.65)' : 'rgba(2, 132, 199, 0.55)',
      dark ? '#bae6fd' : '#0369a1'
    );

    // 4. On-canvas shop-floor jaw & operator callouts
    const fixedAnchor = project([0, halfWorldY + jawGap + jawThick * 0.5, jawH + 0.14]);
    drawCallout(
      fixedAnchor.x,
      fixedAnchor.y - 6,
      'FIXED JAW (+Y / Back)',
      dark ? 'rgba(56, 26, 10, 0.90)' : 'rgba(255, 237, 213, 0.95)',
      dark ? 'rgba(251, 146, 60, 0.72)' : 'rgba(234, 88, 12, 0.6)',
      dark ? '#fed7aa' : '#9a3412'
    );

    const frontAnchor = project([0, -halfWorldY - jawGap - jawThick - 0.22, -0.02]);
    drawCallout(
      frontAnchor.x,
      frontAnchor.y + 8,
      'OPERATOR / FRONT (-Y)',
      dark ? 'rgba(16, 22, 28, 0.88)' : 'rgba(241, 245, 249, 0.95)',
      dark ? 'rgba(148, 163, 184, 0.45)' : 'rgba(100, 116, 139, 0.45)',
      dark ? '#e2e8f0' : '#334155'
    );

    // 5. Compact vise axis triad in bottom-left corner
    const tx0 = 36;
    const ty0 = cssH - 32;
    const tLen = 20;
    const triadAxes = [
      { vec: [1, 0, 0], label: '+X', color: '#f87171' },
      { vec: [0, 1, 0], label: '+Y', color: '#4ade80' },
      { vec: [0, 0, 1], label: '+Z', color: '#38bdf8' },
    ];
    const originP = project([0, 0, 0]);
    for (const ax of triadAxes) {
      const tipP = project(ax.vec);
      const dx = tipP.x - originP.x;
      const dy = tipP.y - originP.y;
      const dl = Math.hypot(dx, dy) || 1;
      const ux = (dx / dl) * tLen;
      const uy = (dy / dl) * tLen;
      ctx.strokeStyle = ax.color;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(tx0, ty0);
      ctx.lineTo(tx0 + ux, ty0 + uy);
      ctx.stroke();
      ctx.fillStyle = ax.color;
      ctx.font = '700 9.5px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(ax.label, tx0 + ux * 1.42, ty0 + uy * 1.42);
    }

    // Stock dimensions pill in top-left corner
    ctx.font = '600 10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    const dimLabel = `Stock ${geom.sx.toFixed(0)} × ${geom.sy.toFixed(0)} × ${geom.sz.toFixed(0)} mm`;
    const dimW = ctx.measureText(dimLabel).width + 14;
    ctx.fillStyle = dark ? 'rgba(18, 19, 24, 0.84)' : 'rgba(255, 255, 255, 0.88)';
    ctx.strokeStyle = dark ? 'rgba(255, 255, 255, 0.12)' : 'rgba(15, 23, 42, 0.14)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(10, 10, dimW, 22, 4);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = dark ? '#cbd5e1' : '#334155';
    ctx.fillText(dimLabel, 17, 15.5);

    ctx.restore();
  };

  const animateStep = (now) => {
    if (destroyed) return;
    const elapsed = now - animStart;
    const rawT = Math.min(1, Math.max(0, elapsed / animDuration));
    // Cubic ease-out
    const eased = 1 - Math.pow(1 - rawT, 3);
    curQuat = quatSlerp(animFrom, animTo, eased);
    draw();
    if (rawT < 1) {
      rafId = requestAnimationFrame(animateStep);
    } else {
      rafId = 0;
    }
  };

  const setTargetQuat = (targetQuat) => {
    animFrom = curQuat.slice();
    animTo = targetQuat.slice();
    animStart = performance.now();
    if (!rafId) {
      rafId = requestAnimationFrame(animateStep);
    }
  };

  const resetCamera = () => {
    yaw = -0.62;
    pitch = 0.48;
    draw();
  };

  // Drag-to-orbit camera interaction
  let dragging = false;
  let lastX = 0;
  let lastY = 0;

  const onPointerDown = (e) => {
    dragging = true;
    lastX = e.clientX;
    lastY = e.clientY;
    canvas.setPointerCapture?.(e.pointerId);
    canvas.style.cursor = 'grabbing';
  };
  const onPointerMove = (e) => {
    if (!dragging) return;
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX;
    lastY = e.clientY;
    yaw -= dx * 0.011;
    pitch = Math.max(-1.35, Math.min(1.42, pitch + dy * 0.01));
    draw();
  };
  const onPointerUp = (e) => {
    if (!dragging) return;
    dragging = false;
    canvas.releasePointerCapture?.(e.pointerId);
    canvas.style.cursor = 'grab';
  };
  const onDblClick = () => resetCamera();

  canvas.style.cursor = 'grab';
  canvas.addEventListener('pointerdown', onPointerDown);
  canvas.addEventListener('pointermove', onPointerMove);
  canvas.addEventListener('pointerup', onPointerUp);
  canvas.addEventListener('pointercancel', onPointerUp);
  canvas.addEventListener('dblclick', onDblClick);

  const ro = typeof ResizeObserver !== 'undefined' ? new ResizeObserver(() => draw()) : null;
  ro?.observe(canvas);
  draw();

  return {
    setTargetQuat,
    resetCamera,
    redraw: draw,
    destroy() {
      destroyed = true;
      if (rafId) cancelAnimationFrame(rafId);
      ro?.disconnect();
      canvas.removeEventListener('pointerdown', onPointerDown);
      canvas.removeEventListener('pointermove', onPointerMove);
      canvas.removeEventListener('pointerup', onPointerUp);
      canvas.removeEventListener('pointercancel', onPointerUp);
      canvas.removeEventListener('dblclick', onDblClick);
    },
  };
}

// ===== MODAL UI =====

function renderMoveButtons(groupId, activeMoveId, fromQuat) {
  return ORIENTER_MOVES.filter((m) => m.group === groupId)
    .map((m) => {
      const composed = composeMoveFromQuat(m, fromQuat);
      const active = m.id === activeMoveId ? 'active' : '';
      return `
        <button type="button" class="ori-move-btn ${active}" data-ori-move="${escapeHtml(m.id)}" title="${escapeHtml(m.shortDesc)} (${escapeHtml(composed.axis)} up)">
          <span class="ori-move-label">${escapeHtml(m.label)}</span>
          <span class="ori-move-axis">${escapeHtml(composed.axis)}</span>
        </button>
      `;
    })
    .join('');
}

function renderSummaryHtml(move, setupTitle, fromSetupIndex = 1, fromSetupAxis = '+Z') {
  const safeTitle = setupTitle || 'Op 2';
  const fromClause = fromSetupIndex > 1 ? `from_setup: ${fromSetupIndex}, ` : '';
  return `
    <div class="ori-summary-lines">
      <div class="ori-summary-row">
        <span class="ori-summary-dot is-up"></span>
        <span>Op 1 <strong>${escapeHtml(move.upFace)}</strong> face is now <strong>UP</strong> <span class="ori-muted">(Spindle axis: <code>${escapeHtml(move.axis)}</code>, from Op ${escapeHtml(fromSetupIndex)} ${escapeHtml(fromSetupAxis)})</span></span>
      </div>
      <div class="ori-summary-row">
        <span class="ori-summary-dot is-jaw"></span>
        <span>Op 1 <strong>${escapeHtml(move.fixedJawFace)}</strong> face sits against <strong>Fixed Jaw (+Y)</strong></span>
      </div>
      <div class="ori-summary-row">
        <span class="ori-summary-dot is-op1"></span>
        <span>Op 1 machined <strong>TOP</strong> features are ${escapeHtml(move.op1TopLocation)}</span>
      </div>
    </div>
    <div class="ori-snippet">
      <div class="ori-snippet-hdr">ClearNC Setup Preview</div>
      <pre class="ori-snippet-code">setup "${escapeHtml(safeTitle)}" (axis: ${escapeHtml(move.axis)}) {
  workholding { ${escapeHtml(fromClause)}... flip: "${escapeHtml(move.id)}" }
}</pre>
    </div>
  `;
}

/**
 * Open the Interactive Visual Part Orienter modal inside Studio's shadow DOM.
 *
 * @param {ShadowRoot|HTMLElement} hostRoot
 * @param {{
 *   setupIndex: number,
 *   setupTitle?: string,
 *   currentAxis?: string,
 *   currentFlip?: string,
 *   fromSetupIndex?: number,
 *   simulation?: object,
 *   source?: string,
 *   theme?: 'dark'|'light',
 *   readOnly?: boolean,
 *   onApply?: (result: { setupIndex: number, axis: string, flip: string, move: object }) => void,
 *   onClose?: () => void,
 * }} options
 */
export function openVisualOrienterModal(hostRoot, options = {}) {
  if (!hostRoot || typeof document === 'undefined') {
    throw new Error('openVisualOrienterModal requires a DOM hostRoot');
  }

  const mountTarget =
    (hostRoot.querySelector && hostRoot.querySelector('.studio-root')) || hostRoot;

  // Remove any existing orienter modal
  const existing = mountTarget.querySelector?.('.ori-backdrop');
  if (existing) existing.remove();

  const setupIndex = Number(options.setupIndex || 2);
  const srcInfo = options.source
    ? readSetupOrientationFromSource(options.source, setupIndex)
    : { found: false, title: '', axis: null, flip: null, fromSetup: null };

  const fromSetupIndex = Number(options.fromSetupIndex || srcInfo.fromSetup || 1);
  const simSetups = Array.isArray(options.simulation?.setups) ? options.simulation.setups : [];
  const fromSimSetup = simSetups.find((s) => Number(s?.setup_index) === fromSetupIndex) || null;
  const fromSetupAxis = normalizeAxisLabel(
    options.fromSetupAxis || fromSimSetup?.orientation || '+Z'
  );
  const fromQuat = resolveSetupQuat(options.simulation, fromSetupIndex, fromSetupAxis);

  const setupTitle = options.setupTitle || srcInfo.title || `Op ${setupIndex}`;
  const rawFlip = options.currentFlip || srcInfo.flip || null;
  const rawAxis = normalizeAxisLabel(options.currentAxis || srcInfo.axis || '-Z');
  let initialMoveId = normalizeFlipValue(rawFlip);
  if (!initialMoveId) {
    const matched = ORIENTER_MOVES.find((m) => composeMoveFromQuat(m, fromQuat).axis === rawAxis);
    initialMoveId = matched ? matched.id : defaultFlipForAxis(rawAxis);
  }
  let selectedBaseMove = MOVE_BY_ID.get(initialMoveId) || ORIENTER_MOVES[0];
  let selectedMove = composeMoveFromQuat(selectedBaseMove, fromQuat);

  // Always extract Op 1 stock block & TOP-face features as the canonical 3D block being oriented
  const geom = extractOp1Geometry(options.simulation, 1);
  const theme = options.theme || (mountTarget.getAttribute?.('data-theme') === 'light' ? 'light' : 'dark');
  const readOnly = Boolean(options.readOnly);

  const backdrop = document.createElement('div');
  backdrop.className = 'ori-backdrop';
  backdrop.setAttribute('role', 'dialog');
  backdrop.setAttribute('aria-modal', 'true');
  backdrop.setAttribute('aria-label', 'Visual Part Orienter');

  backdrop.innerHTML = `
    <div class="ori-modal">
      <div class="ori-header">
        <div class="ori-title-wrap">
          <span class="ori-badge">OP ${escapeHtml(setupIndex)}</span>
          <div>
            <div class="ori-title">Visual Part Orienter</div>
            <div class="ori-subtitle">${escapeHtml(setupTitle)} &middot; Choose how the part sits in the vise relative to Op ${escapeHtml(fromSetupIndex)} (${escapeHtml(fromSetupAxis)})</div>
          </div>
        </div>
        <button type="button" class="ori-close-btn" data-ori-action="close" title="Close (Esc)" aria-label="Close">&times;</button>
      </div>

      <div class="ori-body">
        <div class="ori-canvas-col">
          <div class="ori-canvas-wrap">
            <canvas class="ori-canvas" data-ori-el="canvas"></canvas>
            <div class="ori-canvas-bar">
              <span class="ori-canvas-hint">Drag to inspect all 6 faces &middot; Double-click to reset</span>
              <button type="button" class="ori-reset-cam-btn" data-ori-action="reset-cam">Reset View</button>
            </div>
          </div>
          <div class="ori-face-legend">
            <span class="ori-fchip"><i style="background:#2563eb"></i>TOP (Op 1)</span>
            <span class="ori-fchip"><i style="background:#d97706"></i>BOTTOM</span>
            <span class="ori-fchip"><i style="background:#059669"></i>FRONT (-Y)</span>
            <span class="ori-fchip"><i style="background:#7c3aed"></i>BACK (+Y)</span>
            <span class="ori-fchip"><i style="background:#e11d48"></i>RIGHT (+X)</span>
            <span class="ori-fchip"><i style="background:#0284c7"></i>LEFT (-X)</span>
          </div>
        </div>

        <div class="ori-controls-col">
          <div class="ori-group">
            <div class="ori-group-title">Flip Upside Down</div>
            <div class="ori-btn-grid is-2col" data-ori-group="flip">
              ${renderMoveButtons('flip', selectedMove.id, fromQuat)}
            </div>
          </div>

          <div class="ori-group">
            <div class="ori-group-title">Stand on a Side</div>
            <div class="ori-btn-grid is-2col" data-ori-group="stand">
              ${renderMoveButtons('stand', selectedMove.id, fromQuat)}
            </div>
          </div>

          <div class="ori-group">
            <div class="ori-group-title">Spin Flat in Vise</div>
            <div class="ori-btn-grid is-2col" data-ori-group="spin">
              ${renderMoveButtons('spin', selectedMove.id, fromQuat)}
            </div>
          </div>

          <div class="ori-summary-card" data-ori-el="summary">
            ${renderSummaryHtml(selectedMove, setupTitle, fromSetupIndex, fromSetupAxis)}
          </div>
        </div>
      </div>

      <div class="ori-footer">
        <div class="ori-footer-note">
          ${readOnly ? 'Switch to Edit mode to patch setup orientation directly.' : 'Updates setup <code>axis</code> and <code>workholding.flip</code>, then recompiles immediately.'}
        </div>
        <div class="ori-footer-actions">
          <button type="button" class="ori-btn ori-btn-secondary" data-ori-action="cancel">Cancel</button>
          <button type="button" class="ori-btn ori-btn-primary" data-ori-action="apply" ${readOnly ? 'disabled' : ''}>Apply to Setup</button>
        </div>
      </div>
    </div>
  `;

  mountTarget.appendChild(backdrop);

  const canvasEl = backdrop.querySelector('[data-ori-el="canvas"]');
  const summaryEl = backdrop.querySelector('[data-ori-el="summary"]');
  const controller = createOrienterCanvasController(canvasEl, geom, selectedMove.quat, theme);

  const selectMove = (moveId) => {
    const nextBase = MOVE_BY_ID.get(moveId);
    if (!nextBase) return;
    selectedBaseMove = nextBase;
    selectedMove = composeMoveFromQuat(nextBase, fromQuat);
    backdrop.querySelectorAll('[data-ori-move]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.oriMove === selectedMove.id);
    });
    if (summaryEl) {
      summaryEl.innerHTML = renderSummaryHtml(
        selectedMove,
        setupTitle,
        fromSetupIndex,
        fromSetupAxis
      );
    }
    controller.setTargetQuat(selectedMove.quat);
  };

  backdrop.querySelectorAll('[data-ori-move]').forEach((btn) => {
    btn.addEventListener('click', () => selectMove(btn.dataset.oriMove));
  });

  const close = () => {
    controller.destroy();
    window.removeEventListener('keydown', onKeyDown, true);
    backdrop.remove();
    options.onClose?.();
  };

  const onKeyDown = (e) => {
    if (e.key === 'Escape') {
      e.preventDefault();
      e.stopPropagation();
      close();
    }
  };
  window.addEventListener('keydown', onKeyDown, true);

  backdrop.addEventListener('click', (e) => {
    if (e.target === backdrop) close();
  });
  backdrop.querySelector('[data-ori-action="close"]')?.addEventListener('click', close);
  backdrop.querySelector('[data-ori-action="cancel"]')?.addEventListener('click', close);
  backdrop.querySelector('[data-ori-action="reset-cam"]')?.addEventListener('click', () => {
    controller.resetCamera();
  });
  backdrop.querySelector('[data-ori-action="apply"]')?.addEventListener('click', () => {
    const chosen = selectedMove;
    close();
    options.onApply?.({
      setupIndex,
      axis: chosen.axis,
      flip: chosen.id,
      move: chosen,
    });
  });

  return { close, selectMove, element: backdrop };
}
