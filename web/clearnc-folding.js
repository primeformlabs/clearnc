/**
 * ClearNC Code-Block Folding Engine (Pure, Zero-DOM, Node Unit-Testable)
 *
 * - Scans ClearNC `.cnc` source for multi-line `{ ... }` and `[ ... ]` blocks
 *   while accurately ignoring delimiters inside `//` line comments, `/* ... *\/`
 *   block comments, and `"..."` string literals.
 * - Projects canonical unfolded source onto visible display lines for the
 *   `<textarea>` + synchronized syntax-highlight backdrop + gutter architecture,
 *   preserving true 1-based canonical line numbers and lossless edits.
 */

function normalizeSource(source) {
  return String(source ?? '').replace(/\r\n/g, '\n');
}

function countNewlines(str) {
  let count = 0;
  for (let i = 0; i < str.length; i++) {
    if (str.charCodeAt(i) === 10) count++;
  }
  return count;
}

function computeLineStarts(text) {
  const starts = [0];
  for (let i = 0; i < text.length; i++) {
    if (text.charCodeAt(i) === 10) starts.push(i + 1);
  }
  return starts;
}

function binarySearchLineIndex(lineStarts, offset) {
  let lo = 0;
  let hi = lineStarts.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (lineStarts[mid] <= offset) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

/**
 * Checks whether the remainder of a line after a closing delimiter (`}` or `]`)
 * contains only trivia (whitespace, optional `,`/`;`, and optional comments).
 * When true, hiding the closing line itself yields clean compact folds
 * (`setup "Op 1" { … 14 lines }`) with zero orphan closing-brace clutter.
 */
function lineRemainderIsTrivia(source, afterCloseIdx) {
  const n = source.length;
  let i = afterCloseIdx;
  let inInlineBlockComment = false;

  while (i < n && source.charCodeAt(i) !== 10) {
    const ch = source[i];
    const next = source[i + 1];

    if (inInlineBlockComment) {
      if (ch === '*' && next === '/') {
        inInlineBlockComment = false;
        i += 2;
        continue;
      }
      i++;
      continue;
    }

    if (ch === ' ' || ch === '\t' || ch === '\r' || ch === ',' || ch === ';') {
      i++;
      continue;
    }
    if (ch === '/' && next === '/') {
      return true; // line comment to EOL
    }
    if (ch === '/' && next === '*') {
      inInlineBlockComment = true;
      i += 2;
      continue;
    }
    return false;
  }

  return !inInlineBlockComment;
}

/**
 * Finds all foldable multi-line `{ ... }` and `[ ... ]` block ranges in ClearNC source.
 * Returns ranges sorted by `startLine` ascending (1-based line numbers).
 *
 * Each range:
 * {
 *   startLine: number,     // 1-based opening line (stays visible when folded)
 *   endLine: number,       // 1-based last hidden line (startLine + 1 .. endLine are hidden)
 *   closeLine: number,     // 1-based line containing the matching closing delimiter
 *   kind: 'brace' | 'bracket',
 *   openChar: '{' | '[',
 *   closeChar: '}' | ']',
 *   includesClose: boolean,// true when closeLine is hidden inside the fold
 *   depth: number,         // 0 for top-level blocks, 1+ for nested blocks
 * }
 */
export function findFoldableRanges(source) {
  const text = normalizeSource(source);
  const n = text.length;
  const stack = [];
  const rawByStart = new Map();

  let line = 1;
  let inLineComment = false;
  let inBlockComment = false;
  let inString = false;

  for (let i = 0; i < n; i++) {
    const ch = text[i];
    const next = text[i + 1];

    if (ch === '\n') {
      line++;
      inLineComment = false;
      inString = false; // matches clearnc-highlighter.js: unclosed string ends at EOL
      continue;
    }

    if (inLineComment) continue;

    if (inBlockComment) {
      if (ch === '*' && next === '/') {
        inBlockComment = false;
        i++;
      }
      continue;
    }

    if (inString) {
      if (ch === '\\') {
        if (i + 1 < n && text[i + 1] !== '\n') i++;
        continue;
      }
      if (ch === '"') {
        inString = false;
      }
      continue;
    }

    if (ch === '/' && next === '/') {
      inLineComment = true;
      i++;
      continue;
    }

    if (ch === '/' && next === '*') {
      inBlockComment = true;
      i++;
      continue;
    }

    if (ch === '"') {
      inString = true;
      continue;
    }

    if (ch === '{' || ch === '[') {
      stack.push({ ch, line, offset: i });
      continue;
    }

    if (ch === '}' || ch === ']') {
      const wantOpen = ch === '}' ? '{' : '[';
      let matchIdx = -1;
      for (let k = stack.length - 1; k >= 0; k--) {
        if (stack[k].ch === wantOpen) {
          matchIdx = k;
          break;
        }
      }
      if (matchIdx === -1) continue;

      const open = stack[matchIdx];
      stack.length = matchIdx;

      if (line > open.line) {
        const includesClose = lineRemainderIsTrivia(text, i + 1);
        const effectiveEndLine = includesClose ? line : line - 1;
        if (effectiveEndLine > open.line) {
          const prev = rawByStart.get(open.line);
          if (!prev || effectiveEndLine > prev.endLine) {
            rawByStart.set(open.line, {
              startLine: open.line,
              endLine: effectiveEndLine,
              closeLine: line,
              kind: open.ch === '{' ? 'brace' : 'bracket',
              openChar: open.ch,
              closeChar: ch,
              includesClose,
              depth: 0,
            });
          }
        }
      }
    }
  }

  const ranges = Array.from(rawByStart.values()).sort((a, b) => a.startLine - b.startLine);

  // Compute nesting depth using an active-ancestor stack in O(R)
  const ancestors = [];
  for (const r of ranges) {
    while (ancestors.length > 0 && ancestors[ancestors.length - 1].endLine < r.startLine) {
      ancestors.pop();
    }
    r.depth = ancestors.length;
    ancestors.push(r);
  }

  return ranges;
}

/**
 * Formats the compact inline placeholder label shown after a folded header line.
 */
export function formatFoldPlaceholder(fold) {
  if (!fold) return '…';
  const count = Math.max(1, Number(fold.hiddenCount) || 1);
  const noun = count === 1 ? 'line' : 'lines';
  const closeSuffix = fold.includesClose && fold.closeChar ? ` ${fold.closeChar}` : '';
  return `… ${count} ${noun}${closeSuffix}`;
}

/**
 * Projects canonical source + active folded start lines onto visible display lines
 * and provides exact bidirectional line and character-offset mappings.
 */
export function buildFoldProjection(source, ranges, foldedStartLines) {
  const text = normalizeSource(source);
  const sourceLines = text.split('\n');
  const totalLines = sourceLines.length;
  const sourceLineStarts = computeLineStarts(text);

  const rangeList = Array.isArray(ranges) ? ranges : findFoldableRanges(text);
  const rangeByStart = new Map();
  for (const r of rangeList) {
    rangeByStart.set(r.startLine, r);
  }

  const validFolded = new Set();
  if (foldedStartLines) {
    for (const ln of foldedStartLines) {
      if (rangeByStart.has(ln)) validFolded.add(ln);
    }
  }

  const visibleLines = [];
  const sourceToVisual = new Map();
  const hiddenBy = new Map();
  const activeFolds = new Map();

  for (let ln = 1; ln <= totalLines; ln++) {
    const visIdx = visibleLines.length;
    visibleLines.push(ln);
    sourceToVisual.set(ln, visIdx);

    if (validFolded.has(ln)) {
      const r = rangeByStart.get(ln);
      const hiddenEnd = Math.min(r.endLine, totalLines);
      if (hiddenEnd > ln) {
        const hiddenCount = hiddenEnd - ln;
        activeFolds.set(ln, {
          ...r,
          endLine: hiddenEnd,
          visualIndex: visIdx,
          hiddenCount,
          anchorDisplayOffset: 0, // populated once displayLineStarts is built
        });
        for (let h = ln + 1; h <= hiddenEnd; h++) {
          hiddenBy.set(h, ln);
        }
        ln = hiddenEnd;
      }
    }
  }

  const hasFolds = activeFolds.size > 0;
  const displayLines = hasFolds ? visibleLines.map((ln) => sourceLines[ln - 1]) : sourceLines;
  const displayText = hasFolds ? displayLines.join('\n') : text;
  const displayLineStarts = hasFolds ? computeLineStarts(displayText) : sourceLineStarts;

  if (hasFolds) {
    for (const fold of activeFolds.values()) {
      const v = fold.visualIndex;
      fold.anchorDisplayOffset = displayLineStarts[v] + displayLines[v].length;
    }
  }

  function isLineHidden(lineNum) {
    return hiddenBy.has(lineNum);
  }

  function sourceLineToVisualIndex(lineNum) {
    const idx = sourceToVisual.get(lineNum);
    return idx === undefined ? -1 : idx;
  }

  function visualIndexToSourceLine(visIdx) {
    if (visIdx < 0 || visIdx >= visibleLines.length) return -1;
    return visibleLines[visIdx];
  }

  function displayOffsetToSourceOffset(dOffset) {
    const clamped = Math.max(0, Math.min(Number(dOffset) || 0, displayText.length));
    if (!hasFolds) return clamped;
    const visIdx = binarySearchLineIndex(displayLineStarts, clamped);
    const col0 = clamped - displayLineStarts[visIdx];
    const srcLine = visibleLines[visIdx];
    return sourceLineStarts[srcLine - 1] + col0;
  }

  function sourceOffsetToDisplayOffset(sOffset) {
    const clamped = Math.max(0, Math.min(Number(sOffset) || 0, text.length));
    if (!hasFolds) return clamped;
    const srcIdx = binarySearchLineIndex(sourceLineStarts, clamped);
    const srcLine = srcIdx + 1;
    const col0 = clamped - sourceLineStarts[srcIdx];
    const visIdx = sourceToVisual.get(srcLine);
    if (visIdx !== undefined) {
      return displayLineStarts[visIdx] + Math.min(col0, displayLines[visIdx].length);
    }
    const ownerLine = hiddenBy.get(srcLine);
    if (ownerLine !== undefined) {
      const ownerVis = sourceToVisual.get(ownerLine);
      if (ownerVis !== undefined) {
        return displayLineStarts[ownerVis] + displayLines[ownerVis].length;
      }
    }
    return displayText.length;
  }

  function sourceOffsetToLineCol(sOffset) {
    const clamped = Math.max(0, Math.min(Number(sOffset) || 0, text.length));
    const idx = binarySearchLineIndex(sourceLineStarts, clamped);
    return { line: idx + 1, col: clamped - sourceLineStarts[idx] + 1 };
  }

  function sourceLineColToOffset(lineNum, colNum = 1) {
    const clampedLine = Math.max(1, Math.min(Number(lineNum) || 1, totalLines));
    const lineText = sourceLines[clampedLine - 1];
    const col0 = Math.max(0, Math.min((Number(colNum) || 1) - 1, lineText.length));
    return sourceLineStarts[clampedLine - 1] + col0;
  }

  return {
    source: text,
    sourceLines,
    totalLines,
    sourceLineStarts,
    ranges: rangeList,
    rangeByStart,
    foldedLines: validFolded,
    visibleLines,
    sourceToVisual,
    hiddenBy,
    activeFolds,
    hasFolds,
    displayLines,
    displayText,
    displayLineStarts,
    isLineHidden,
    sourceLineToVisualIndex,
    visualIndexToSourceLine,
    displayOffsetToSourceOffset,
    sourceOffsetToDisplayOffset,
    sourceOffsetToLineCol,
    sourceLineColToOffset,
  };
}

/**
 * Losslessly applies a `<textarea>` display-text edit back onto the canonical full source,
 * keeping all untouched hidden folded blocks intact and shifting folded line numbers accurately.
 */
export function applyDisplayEdit(
  prevProjection,
  nextDisplayText,
  nextDisplaySelStart,
  nextDisplaySelEnd
) {
  const nextDisplay = normalizeSource(nextDisplayText);
  const dSelStart = Math.max(
    0,
    Math.min(
      typeof nextDisplaySelStart === 'number' ? nextDisplaySelStart : nextDisplay.length,
      nextDisplay.length
    )
  );
  const dSelEnd = Math.max(
    dSelStart,
    Math.min(
      typeof nextDisplaySelEnd === 'number' ? nextDisplaySelEnd : dSelStart,
      nextDisplay.length
    )
  );

  if (!prevProjection || !prevProjection.hasFolds) {
    return {
      source: nextDisplay,
      foldedLines: new Set(),
      srcSelStart: dSelStart,
      srcSelEnd: dSelEnd,
      unfoldedLines: [],
    };
  }

  const prevDisplay = prevProjection.displayText;
  const prevSource = prevProjection.source;

  if (nextDisplay === prevDisplay) {
    return {
      source: prevSource,
      foldedLines: new Set(prevProjection.foldedLines),
      srcSelStart: prevProjection.displayOffsetToSourceOffset(dSelStart),
      srcSelEnd: prevProjection.displayOffsetToSourceOffset(dSelEnd),
      unfoldedLines: [],
    };
  }

  // Compute minimal edit diff [start, oldEnd) -> [start, newEnd) on displayText
  let start = 0;
  const maxPrefix = Math.min(prevDisplay.length, nextDisplay.length);
  while (start < maxPrefix && prevDisplay.charCodeAt(start) === nextDisplay.charCodeAt(start)) {
    start++;
  }
  if (dSelStart < start) {
    start = dSelStart;
  }

  let oldEnd = prevDisplay.length;
  let newEnd = nextDisplay.length;
  while (
    oldEnd > start &&
    newEnd > start &&
    prevDisplay.charCodeAt(oldEnd - 1) === nextDisplay.charCodeAt(newEnd - 1)
  ) {
    oldEnd--;
    newEnd--;
  }

  const inserted = nextDisplay.slice(start, newEnd);
  const isWholeDocReplace = start === 0 && oldEnd === prevDisplay.length;

  // If the last visible line is an EOF-reaching fold and the edit replaces/deletes
  // from the beginning of (or before) that header line all the way to EOF (e.g. Ctrl+A + paste
  // sharing a common prefix like `clearnc v1\n`), include the hidden EOF tail in srcEnd.
  let eofFold = null;
  if (oldEnd === prevDisplay.length) {
    const lastVisLine = prevProjection.visibleLines[prevProjection.visibleLines.length - 1];
    const candidate = prevProjection.activeFolds.get(lastVisLine);
    if (candidate && candidate.endLine === prevProjection.totalLines) {
      eofFold = candidate;
    }
  }
  const spansWholeEofFold = Boolean(
    eofFold && start <= prevProjection.displayLineStarts[eofFold.visualIndex] && oldEnd === prevDisplay.length
  );

  let srcStart = isWholeDocReplace ? 0 : prevProjection.displayOffsetToSourceOffset(start);
  let srcEnd =
    isWholeDocReplace || spansWholeEofFold
      ? prevSource.length
      : prevProjection.displayOffsetToSourceOffset(oldEnd);

  // If an edit starts AT a fold's trailing newline (start === anchor && oldEnd > anchor),
  // advance srcStart past the hidden lines to the end of fold.endLine so hidden lines are never silently deleted.
  if (!isWholeDocReplace && oldEnd > start) {
    for (const fold of prevProjection.activeFolds.values()) {
      if (start === fold.anchorDisplayOffset) {
        const endLineIdx = fold.endLine - 1;
        srcStart =
          prevProjection.sourceLineStarts[endLineIdx] +
          prevProjection.sourceLines[endLineIdx].length;
        break;
      }
    }
  }

  // Guard against inverted range on boundary cases
  if (srcEnd < srcStart) srcEnd = srcStart;

  const nextSource = prevSource.slice(0, srcStart) + inserted + prevSource.slice(srcEnd);
  const deletedSourceNewlines = countNewlines(prevSource.slice(srcStart, srcEnd));
  const insertedNewlines = countNewlines(inserted);
  const lineDelta = insertedNewlines - deletedSourceNewlines;

  const startLoc = prevProjection.sourceOffsetToLineCol(srcStart);
  const endLoc = prevProjection.sourceOffsetToLineCol(srcEnd);

  // Detect if user inserted a newline right at a folded header's anchor -> auto-unfold that block
  const unfoldedLines = [];
  const unfoldSet = new Set();
  if (insertedNewlines > 0) {
    for (const fold of prevProjection.activeFolds.values()) {
      if (start === fold.anchorDisplayOffset && oldEnd === fold.anchorDisplayOffset) {
        unfoldSet.add(fold.startLine);
        unfoldedLines.push(fold.startLine);
      }
    }
  }

  const nextFoldedLines = new Set();
  if (!isWholeDocReplace) {
    for (const oldFoldLine of prevProjection.foldedLines) {
      if (unfoldSet.has(oldFoldLine)) continue;
      if (oldFoldLine < startLoc.line) {
        nextFoldedLines.add(oldFoldLine);
      } else if (oldFoldLine === startLoc.line) {
        // Keep fold if edit did not cross past this header line's newline
        if (endLoc.line === startLoc.line) {
          nextFoldedLines.add(oldFoldLine);
        } else {
          unfoldedLines.push(oldFoldLine);
        }
      } else if (oldFoldLine > endLoc.line) {
        const shifted = oldFoldLine + lineDelta;
        if (shifted >= 1) nextFoldedLines.add(shifted);
      } else {
        // Fold header fell strictly inside a deleted/replaced span -> drop it
        unfoldedLines.push(oldFoldLine);
      }
    }
  }

  // Map new display caret back to exact canonical source offset
  const srcDeltaAfterEdit = (srcStart + inserted.length) - newEnd;
  const mapNewDisplayPos = (dPos) => {
    if (dPos <= start) {
      return prevProjection.displayOffsetToSourceOffset(dPos);
    }
    if (dPos <= newEnd) {
      return srcStart + (dPos - start);
    }
    // Position after the edit corresponds to oldEnd + (dPos - newEnd) in prevDisplay
    const prevDPos = oldEnd + (dPos - newEnd);
    const prevSPos = prevProjection.displayOffsetToSourceOffset(prevDPos);
    return Math.max(0, Math.min(nextSource.length, prevSPos + (srcStart + inserted.length - srcEnd)));
  };

  const srcSelStart = Math.max(0, Math.min(nextSource.length, mapNewDisplayPos(dSelStart)));
  const srcSelEnd = Math.max(srcSelStart, Math.min(nextSource.length, mapNewDisplayPos(dSelEnd)));

  // Reference srcDeltaAfterEdit to avoid unused lint if checked
  void srcDeltaAfterEdit;

  return {
    source: nextSource,
    foldedLines: nextFoldedLines,
    srcSelStart,
    srcSelEnd,
    unfoldedLines,
  };
}

/**
 * Shifts folded line numbers cleanly when canonical source is modified programmatically
 * (e.g., comment toggle, auto-format, autocomplete insertion, replace, undo/redo).
 */
export function shiftFoldedLinesForCanonicalEdit(prevSource, nextSource, prevFoldedLines) {
  if (!prevFoldedLines || prevFoldedLines.size === 0) return new Set();
  const prev = normalizeSource(prevSource);
  const next = normalizeSource(nextSource);
  if (prev === next) return new Set(prevFoldedLines);

  let start = 0;
  const maxPrefix = Math.min(prev.length, next.length);
  while (start < maxPrefix && prev.charCodeAt(start) === next.charCodeAt(start)) {
    start++;
  }

  let oldEnd = prev.length;
  let newEnd = next.length;
  while (
    oldEnd > start &&
    newEnd > start &&
    prev.charCodeAt(oldEnd - 1) === next.charCodeAt(newEnd - 1)
  ) {
    oldEnd--;
    newEnd--;
  }

  const startLine = countNewlines(prev.slice(0, start)) + 1;
  const deletedNewlines = countNewlines(prev.slice(start, oldEnd));
  const insertedNewlines = countNewlines(next.slice(start, newEnd));
  const endLine = startLine + deletedNewlines;
  const lineDelta = insertedNewlines - deletedNewlines;

  // If line counts are identical (e.g. Shift+Alt+F auto-format!), preserve all still-valid folds
  if (lineDelta === 0 && countNewlines(prev) === countNewlines(next)) {
    return new Set(prevFoldedLines);
  }

  const shifted = new Set();
  for (const ln of prevFoldedLines) {
    if (ln < startLine) {
      shifted.add(ln);
    } else if (ln === startLine && deletedNewlines === 0) {
      shifted.add(ln);
    } else if (ln > endLine) {
      const nextLn = ln + lineDelta;
      if (nextLn >= 1) shifted.add(nextLn);
    }
  }
  return shifted;
}

/**
 * Filters full line-by-line HTML from `renderHighlightedClearNC` down to only
 * visible lines in `projection`, preserving all per-line syntax classes, diagnostic
 * underlines, and `data-line="N"` attributes with true canonical line numbers.
 */
export function filterHighlightedHtmlLines(fullHtml, projection) {
  if (!projection || !projection.hasFolds || !fullHtml) return fullHtml;
  const parts = fullHtml.split(/(?=<div class="cnc-line)/);
  if (parts.length !== projection.totalLines) {
    return fullHtml;
  }
  const out = new Array(projection.visibleLines.length);
  for (let i = 0; i < projection.visibleLines.length; i++) {
    out[i] = parts[projection.visibleLines[i] - 1];
  }
  return out.join('');
}

/**
 * Stateful manager for code-block folding in ClearNC Studio's editor.
 */
export class FoldManager {
  constructor(source = '') {
    this.source = normalizeSource(source);
    this.ranges = findFoldableRanges(this.source);
    this.foldedLines = new Set();
    this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
  }

  _rebuild() {
    this.ranges = findFoldableRanges(this.source);
    this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
    this.foldedLines = new Set(this.projection.foldedLines);
  }

  setSource(source, { preserveFolds = false } = {}) {
    const next = normalizeSource(source);
    if (!preserveFolds) {
      this.foldedLines = new Set();
    } else {
      this.foldedLines = shiftFoldedLinesForCanonicalEdit(this.source, next, this.foldedLines);
    }
    this.source = next;
    this._rebuild();
    return this.projection;
  }

  applyCanonicalEdit(nextSource) {
    const next = normalizeSource(nextSource);
    this.foldedLines = shiftFoldedLinesForCanonicalEdit(this.source, next, this.foldedLines);
    this.source = next;
    this._rebuild();
    return this.projection;
  }

  applyDisplayEdit(nextDisplayText, nextDisplaySelStart, nextDisplaySelEnd) {
    const prevDisplay = this.projection.displayText;
    const res = applyDisplayEdit(
      this.projection,
      nextDisplayText,
      nextDisplaySelStart,
      nextDisplaySelEnd
    );
    this.source = res.source;
    this.foldedLines = res.foldedLines;
    this._rebuild();
    return {
      source: this.source,
      srcSelStart: res.srcSelStart,
      srcSelEnd: res.srcSelEnd,
      unfoldedLines: res.unfoldedLines,
      displayChanged: this.projection.displayText !== normalizeSource(nextDisplayText),
      prevDisplay,
      projection: this.projection,
    };
  }

  getRanges() {
    return this.ranges;
  }

  getRangeAt(startLine) {
    return this.projection.rangeByStart.get(startLine) || null;
  }

  isFoldable(startLine) {
    return this.projection.rangeByStart.has(startLine);
  }

  isFolded(startLine) {
    return this.projection.foldedLines.has(startLine);
  }

  hasFolds() {
    return this.projection.hasFolds;
  }

  getFoldedLines() {
    return Array.from(this.projection.foldedLines).sort((a, b) => a - b);
  }

  setFoldedLines(lines) {
    this.foldedLines = new Set(
      Array.isArray(lines) ? lines.map((n) => Number(n)).filter((n) => Number.isInteger(n) && n > 0) : []
    );
    this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
    this.foldedLines = new Set(this.projection.foldedLines);
    return this.projection;
  }

  fold(startLine) {
    if (!this.projection.rangeByStart.has(startLine)) return false;
    if (this.foldedLines.has(startLine)) return false;
    this.foldedLines.add(startLine);
    this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
    return true;
  }

  unfold(startLine) {
    if (!this.foldedLines.has(startLine)) return false;
    this.foldedLines.delete(startLine);
    this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
    return true;
  }

  toggle(startLine) {
    if (this.foldedLines.has(startLine)) {
      return this.unfold(startLine);
    }
    return this.fold(startLine);
  }

  /**
   * Folds the innermost unfolded foldable block enclosing `cursorLine` (`Ctrl+Shift+[`).
   */
  foldAtLine(cursorLine) {
    const ln = Number(cursorLine) || 1;
    let best = null;
    for (const r of this.ranges) {
      if (r.startLine <= ln && r.endLine >= ln && !this.foldedLines.has(r.startLine)) {
        if (!best || r.startLine > best.startLine) {
          best = r;
        }
      }
    }
    if (!best) return { changed: false, targetLine: ln };
    this.fold(best.startLine);
    return { changed: true, targetLine: best.startLine };
  }

  /**
   * Unfolds the block at `cursorLine` if folded, otherwise unfolds the innermost
   * folded block enclosing `cursorLine` (`Ctrl+Shift+]`).
   */
  unfoldAtLine(cursorLine) {
    const ln = Number(cursorLine) || 1;
    if (this.foldedLines.has(ln)) {
      this.unfold(ln);
      return { changed: true, targetLine: ln };
    }
    let best = null;
    for (const r of this.ranges) {
      if (r.startLine <= ln && r.endLine >= ln && this.foldedLines.has(r.startLine)) {
        if (!best || r.startLine > best.startLine) {
          best = r;
        }
      }
    }
    if (!best) return { changed: false, targetLine: ln };
    this.unfold(best.startLine);
    return { changed: true, targetLine: best.startLine };
  }

  /**
   * Folds all foldable blocks (`Ctrl+K Ctrl+0`).
   */
  foldAll() {
    if (this.ranges.length === 0) return false;
    let changed = false;
    for (const r of this.ranges) {
      if (!this.foldedLines.has(r.startLine)) {
        this.foldedLines.add(r.startLine);
        changed = true;
      }
    }
    if (changed) {
      this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
    }
    return changed;
  }

  /**
   * Unfolds all folded blocks (`Ctrl+K Ctrl+J`).
   */
  unfoldAll() {
    if (this.foldedLines.size === 0) return false;
    this.foldedLines.clear();
    this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
    return true;
  }

  /**
   * Ensures 1-based canonical `lineNum` is visible by unfolding every enclosing
   * folded block that hides it. Returns `true` if any block was unfolded.
   */
  revealLine(lineNum) {
    const ln = Number(lineNum);
    if (!ln || ln < 1 || this.foldedLines.size === 0) return false;
    let changed = false;
    for (const r of this.ranges) {
      if (this.foldedLines.has(r.startLine) && ln > r.startLine && ln <= r.endLine) {
        this.foldedLines.delete(r.startLine);
        changed = true;
      }
    }
    if (changed) {
      this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
    }
    return changed;
  }

  /**
   * Ensures all lines intersecting canonical offset range `[srcStart, srcEnd]` are visible.
   */
  revealOffsetRange(srcStart, srcEnd = srcStart) {
    if (this.foldedLines.size === 0) return false;
    const sLoc = this.projection.sourceOffsetToLineCol(srcStart);
    const eLoc = this.projection.sourceOffsetToLineCol(Math.max(srcStart, srcEnd));
    let changed = false;
    for (const r of this.ranges) {
      if (!this.foldedLines.has(r.startLine)) continue;
      // Fold hides lines (r.startLine + 1 .. r.endLine)
      if (eLoc.line > r.startLine && sLoc.line <= r.endLine) {
        // Only unfold if at least one hidden line is actually touched
        const touchesHidden =
          (sLoc.line > r.startLine && sLoc.line <= r.endLine) ||
          (eLoc.line > r.startLine && eLoc.line <= r.endLine) ||
          (sLoc.line <= r.startLine && eLoc.line > r.endLine);
        if (touchesHidden) {
          this.foldedLines.delete(r.startLine);
          changed = true;
        }
      }
    }
    if (changed) {
      this.projection = buildFoldProjection(this.source, this.ranges, this.foldedLines);
    }
    return changed;
  }

  /**
   * Returns the folded block startLine if a collapsed display caret sits right at
   * the fold's end-of-line anchor (used to auto-unfold safely on Delete/Enter).
   */
  getBoundaryFoldAtDisplayAnchor(displayCaret) {
    if (!this.projection.hasFolds) return -1;
    for (const fold of this.projection.activeFolds.values()) {
      if (fold.anchorDisplayOffset === displayCaret) return fold.startLine;
    }
    return -1;
  }

  /**
   * Returns the folded block startLine if a collapsed display caret sits at column 1
   * of the line immediately following a folded block (used to auto-unfold safely on Backspace).
   */
  getBoundaryFoldBeforeDisplayLineStart(displayCaret) {
    if (!this.projection.hasFolds || displayCaret <= 0) return -1;
    for (const fold of this.projection.activeFolds.values()) {
      if (fold.anchorDisplayOffset + 1 === displayCaret) return fold.startLine;
    }
    return -1;
  }
}
