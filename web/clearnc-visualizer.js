/**
 * ClearNC Live 2D Lathe & 3D Isometric Milling Visual Playback & Crash Visualizer
 * Pure HTML5 Canvas — zero external CDN or WebGL dependencies (instant on shop-floor HMIs).
 */

import { escapeHtml } from './clearnc-highlighter.js';

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

export class ClearNCVisualizer {
  constructor(hostEl, options = {}) {
    this.hostEl = hostEl;
    this.onStepActive = options.onStepActive || (() => {});
    this.onCollisionClick = options.onCollisionClick || (() => {});

    this.simulation = null;
    this.theme = options.theme || 'dark';
    this.setupIdx = 0; // 0-based index into simulation.setups

    // Playback state
    this.playing = false;
    this.speed = 1;
    // float position in [0, segments.length]
    this.playPos = 0;
    this._rafId = null;
    this._lastTs = 0;
    this._pulsePhase = 0;
    this._lastNotifiedStepKey = null;

    // Display toggles
    this.showRapids = true;
    this.showStockGhost = true;
    this.focusedCollision = null;

    // Camera state (3D Mill)
    this.yaw = -0.66;   // ~ -38 deg
    this.pitch = 0.58;  // ~ 33 deg
    this.millZoom = 1.0;
    this.millPanX = 0;
    this.millPanY = 0;

    // Camera state (2D Lathe)
    this.latheZoom = 1.0;
    this.lathePanX = 0;
    this.lathePanY = 0;

    // Pointer drag state
    this._dragging = false;
    this._dragMode = 'orbit';
    this._dragLastX = 0;
    this._dragLastY = 0;
    this._hitCrashBoxes = []; // [{ x, y, r, collision }]

    // Cached carved geometry for current playback frame
    this._carveCacheKey = '';
    this._carveCacheData = null;

    this._buildDom();
    this._bindEvents();
    this._startPulseLoop();
  }

  _buildDom() {
    this.hostEl.innerHTML = `
      <div class="viz-root">
        <div class="viz-topbar">
          <div class="viz-topbar-group" data-el="viz-setups"></div>
          <div class="viz-topbar-group" data-el="viz-cameras">
            <button type="button" class="viz-btn" data-cam="iso" title="Isometric 3D view">Iso</button>
            <button type="button" class="viz-btn" data-cam="top" title="Top-down XY view">Top</button>
            <button type="button" class="viz-btn" data-cam="front" title="Front XZ view">Front</button>
            <button type="button" class="viz-btn" data-cam="fit" title="Reset camera">Fit</button>
          </div>
          <div class="viz-topbar-group">
            <button type="button" class="viz-btn active" data-toggle="rapids" title="Toggle amber rapid moves">Rapids</button>
            <button type="button" class="viz-btn active" data-toggle="stock" title="Toggle raw stock wireframe">Stock</button>
          </div>
        </div>

        <div class="viz-stage">
          <canvas class="viz-canvas"></canvas>

          <div class="viz-hud viz-hud-tl" data-el="hud-tl">
            <div class="viz-hud-step" data-el="hud-step">No simulation loaded</div>
            <div class="viz-hud-sub" data-el="hud-sub">Compile a ClearNC program to preview stock &amp; toolpath</div>
            <div class="viz-hud-coords" data-el="hud-coords"></div>
          </div>

          <button type="button" class="viz-crash-pill" data-el="crash-pill" style="display:none;"></button>

          <div class="viz-hud viz-hud-bl">
            <span class="viz-leg"><i style="background:#22c55e"></i>Cut</span>
            <span class="viz-leg"><i style="background:#f59e0b"></i>Rapid</span>
            <span class="viz-leg"><i style="background:#38bdf8"></i>Cycle</span>
            <span class="viz-leg"><i style="background:#fb923c"></i>Clamp/Jaw</span>
            <span class="viz-leg"><i style="background:#ef4444"></i>Crash</span>
          </div>

          <div class="viz-hud viz-hud-br" data-el="hud-hint">Drag to orbit &middot; Scroll to zoom</div>
        </div>

        <div class="viz-controls">
          <div class="viz-ctrl-row">
            <button type="button" class="viz-btn viz-play-btn" data-action="play" title="Play / Pause simulation">&#9654; Play</button>
            <button type="button" class="viz-btn" data-action="prev-step" title="Previous step">&laquo; Step</button>
            <button type="button" class="viz-btn" data-action="next-step" title="Next step">Step &raquo;</button>
            <select class="viz-select" data-el="speed" title="Playback speed">
              <option value="0.5">0.5x</option>
              <option value="1" selected>1x</option>
              <option value="2">2x</option>
              <option value="4">4x</option>
            </select>
            <div class="viz-scrubber-wrap">
              <input type="range" class="viz-scrubber" data-el="scrubber" min="0" max="100" step="1" value="100" aria-label="Toolpath playback position" />
              <div class="viz-scrubber-marks" data-el="scrubber-marks"></div>
            </div>
            <span class="viz-move-counter" data-el="move-counter">0 / 0</span>
          </div>
        </div>
      </div>
    `;

    const q = (s) => this.hostEl.querySelector(s);
    this.setupsEl = q('[data-el="viz-setups"]');
    this.camerasEl = q('[data-el="viz-cameras"]');
    this.stageEl = q('.viz-stage');
    this.canvas = q('.viz-canvas');
    this.ctx = this.canvas.getContext('2d');
    this.hudStepEl = q('[data-el="hud-step"]');
    this.hudSubEl = q('[data-el="hud-sub"]');
    this.hudCoordsEl = q('[data-el="hud-coords"]');
    this.hudHintEl = q('[data-el="hud-hint"]');
    this.crashPillEl = q('[data-el="crash-pill"]');
    this.playBtnEl = q('[data-action="play"]');
    this.speedEl = q('[data-el="speed"]');
    this.scrubberEl = q('[data-el="scrubber"]');
    this.scrubberMarksEl = q('[data-el="scrubber-marks"]');
    this.moveCounterEl = q('[data-el="move-counter"]');

    this._resizeObserver = new ResizeObserver(() => this.resize());
    this._resizeObserver.observe(this.stageEl);
  }

  _bindEvents() {
    this.playBtnEl.addEventListener('click', () => this.togglePlay());
    this.hostEl.querySelector('[data-action="prev-step"]').addEventListener('click', () => this.stepBy(-1));
    this.hostEl.querySelector('[data-action="next-step"]').addEventListener('click', () => this.stepBy(1));

    this.speedEl.addEventListener('change', () => {
      this.speed = Number(this.speedEl.value) || 1;
    });

    this.scrubberEl.addEventListener('input', () => {
      this.pause();
      this.playPos = Number(this.scrubberEl.value) || 0;
      this._notifyCurrentStep();
      this.render();
    });

    this.camerasEl.querySelectorAll('[data-cam]').forEach((btn) => {
      btn.addEventListener('click', () => this.setCameraPreset(btn.dataset.cam));
    });

    this.hostEl.querySelectorAll('[data-toggle]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.toggle;
        if (key === 'rapids') {
          this.showRapids = !this.showRapids;
          btn.classList.toggle('active', this.showRapids);
        } else if (key === 'stock') {
          this.showStockGhost = !this.showStockGhost;
          btn.classList.toggle('active', this.showStockGhost);
        }
        this.render();
      });
    });

    this.crashPillEl.addEventListener('click', () => {
      const colls = this.simulation?.collisions || [];
      if (colls.length === 0) return;
      const curIdx = this.focusedCollision
        ? colls.findIndex((c) => c === this.focusedCollision)
        : -1;
      const next = colls[(curIdx + 1) % colls.length];
      this.jumpToCollision(next);
      this.onCollisionClick(next);
    });

    // Canvas mouse/wheel interaction
    this.canvas.addEventListener('mousedown', (e) => {
      // Check crash callout click first
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      for (const hit of this._hitCrashBoxes) {
        if (Math.hypot(mx - hit.x, my - hit.y) <= hit.r + 6) {
          this.jumpToCollision(hit.collision);
          this.onCollisionClick(hit.collision);
          return;
        }
      }
      this._dragging = true;
      this._dragMode = (e.button === 2 || e.shiftKey || this.simulation?.flavor === 'lathe') ? 'pan' : 'orbit';
      this._dragLastX = e.clientX;
      this._dragLastY = e.clientY;
    });

    this.canvas.addEventListener('contextmenu', (e) => e.preventDefault());

    window.addEventListener('mousemove', (e) => {
      if (!this._dragging) return;
      const dx = e.clientX - this._dragLastX;
      const dy = e.clientY - this._dragLastY;
      this._dragLastX = e.clientX;
      this._dragLastY = e.clientY;

      if (this.simulation?.flavor === 'lathe') {
        this.lathePanX += dx;
        this.lathePanY += dy;
      } else if (this._dragMode === 'pan') {
        this.millPanX += dx;
        this.millPanY += dy;
      } else {
        this.yaw += dx * 0.008;
        this.pitch = clamp(this.pitch + dy * 0.008, -0.25, 1.54);
      }
      this.render();
    });

    window.addEventListener('mouseup', () => {
      this._dragging = false;
    });

    this.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.12 : 0.89;
      if (this.simulation?.flavor === 'lathe') {
        this.latheZoom = clamp(this.latheZoom * factor, 0.35, 8.0);
      } else {
        this.millZoom = clamp(this.millZoom * factor, 0.35, 6.0);
      }
      this.render();
    }, { passive: false });
  }

  setTheme(theme) {
    this.theme = theme === 'light' ? 'light' : 'dark';
    this.render();
  }

  setSimulation(sim, { preservePosition = false } = {}) {
    const prevFlavor = this.simulation?.flavor;
    this.simulation = sim || null;
    this._carveCacheKey = '';
    this._carveCacheData = null;
    this.focusedCollision = null;

    if (!this.simulation || !Array.isArray(this.simulation.setups) || this.simulation.setups.length === 0) {
      this.pause();
      this.setupIdx = 0;
      this.playPos = 0;
      this._updateChrome();
      this.render();
      return;
    }

    if (this.setupIdx >= this.simulation.setups.length) {
      this.setupIdx = 0;
    }
    if (prevFlavor !== this.simulation.flavor) {
      this.setCameraPreset('iso', { silent: true });
    }

    const setup = this._activeSetup();
    const total = setup?.segments?.length || 0;

    // If collisions exist, default to jumping to the first collision so the crash is immediately visible!
    const colls = this.simulation.collisions || [];
    if (colls.length > 0 && !preservePosition) {
      this.pause();
      this.jumpToCollision(colls[0], { silent: true });
    } else if (!preservePosition) {
      this.pause();
      this.playPos = total; // Show final machined state by default; user can scrub or press Play
    } else {
      this.playPos = clamp(this.playPos, 0, total);
    }

    this._updateChrome();
    this.resize();
  }

  setCameraPreset(preset, { silent = false } = {}) {
    if (this.simulation?.flavor === 'lathe') {
      this.latheZoom = 1.0;
      this.lathePanX = 0;
      this.lathePanY = 0;
    } else {
      if (preset === 'top') {
        this.yaw = 0;
        this.pitch = 1.54;
      } else if (preset === 'front') {
        this.yaw = 0;
        this.pitch = 0.06;
      } else {
        this.yaw = -0.66;
        this.pitch = 0.58;
      }
      this.millZoom = 1.0;
      this.millPanX = 0;
      this.millPanY = 0;
    }
    if (!silent) this.render();
  }

  selectSetup(setupNumber) {
    if (!this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === setupNumber);
    if (idx === -1) return;
    this.setupIdx = idx;
    this._carveCacheKey = '';
    const total = this._activeSetup()?.segments?.length || 0;
    this.playPos = total;
    this._updateChrome();
    this.render();
  }

  jumpToStep(setupNumber, stepNumber) {
    if (!this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === setupNumber);
    if (idx !== -1 && idx !== this.setupIdx) {
      this.setupIdx = idx;
      this._carveCacheKey = '';
    }
    const setup = this._activeSetup();
    if (!setup) return;

    this.pause();
    const segs = setup.segments || [];
    let lastSegIdx = -1;
    for (let i = 0; i < segs.length; i++) {
      if (segs[i].step_index === stepNumber) lastSegIdx = i;
    }
    if (lastSegIdx >= 0) {
      this.playPos = lastSegIdx + 1;
    } else {
      this.playPos = segs.length;
    }
    this._updateChrome();
    this.render();
  }

  jumpToCollision(collision, { silent = false } = {}) {
    if (!collision || !this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === collision.setup_index);
    if (idx !== -1) {
      this.setupIdx = idx;
      this._carveCacheKey = '';
    }
    this.pause();
    this.focusedCollision = collision;
    const total = this._activeSetup()?.segments?.length || 0;
    const target = typeof collision.move_index === 'number' ? collision.move_index + 1 : total;
    this.playPos = clamp(target, 0, total);
    this._updateChrome();
    this.render();
    if (!silent) this._notifyCurrentStep();
  }

  togglePlay() {
    if (this.playing) {
      this.pause();
    } else {
      const total = this._activeSetup()?.segments?.length || 0;
      if (total === 0) return;
      if (this.playPos >= total - 0.01) {
        this.playPos = 0;
      }
      this.playing = true;
      this._lastTs = performance.now();
      this.playBtnEl.innerHTML = '&#10074;&#10074; Pause';
      this.playBtnEl.classList.add('active');
    }
  }

  pause() {
    this.playing = false;
    this.playBtnEl.innerHTML = '&#9654; Play';
    this.playBtnEl.classList.remove('active');
  }

  stepBy(delta) {
    const setup = this._activeSetup();
    if (!setup || !setup.segments?.length) return;
    this.pause();
    const segs = setup.segments;
    // Collect unique step end positions
    const stepEnds = [0];
    let curStep = segs[0].step_index;
    for (let i = 0; i < segs.length; i++) {
      if (segs[i].step_index !== curStep) {
        stepEnds.push(i);
        curStep = segs[i].step_index;
      }
    }
    stepEnds.push(segs.length);

    const cur = Math.round(this.playPos);
    if (delta > 0) {
      const nxt = stepEnds.find((p) => p > cur);
      this.playPos = nxt !== undefined ? nxt : segs.length;
    } else {
      const prevs = stepEnds.filter((p) => p < cur);
      this.playPos = prevs.length > 0 ? prevs[prevs.length - 1] : 0;
    }
    this._updateChrome();
    this._notifyCurrentStep();
    this.render();
  }

  resize() {
    const rect = this.stageEl.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    this.canvas.width = Math.round(rect.width * dpr);
    this.canvas.height = Math.round(rect.height * dpr);
    this.canvas.style.width = `${rect.width}px`;
    this.canvas.style.height = `${rect.height}px`;
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.render();
  }

  _startPulseLoop() {
    const tick = (ts) => {
      const dt = this._lastTs ? Math.min(0.1, (ts - this._lastTs) / 1000) : 0.016;
      this._lastTs = ts;
      this._pulsePhase = (this._pulsePhase + dt * 4.5) % (Math.PI * 2);

      let needsDraw = false;
      if (this.playing) {
        const setup = this._activeSetup();
        const total = setup?.segments?.length || 0;
        if (total > 0) {
          // Adaptive playback speed: ~8–16 moves/sec scaled by speed multiplier
          const baseRate = Math.max(5, Math.min(26, total / 10));
          this.playPos += dt * baseRate * this.speed;
          if (this.playPos >= total) {
            this.playPos = total;
            this.pause();
          }
          this.scrubberEl.value = String(Math.floor(this.playPos));
          this._notifyCurrentStep();
          needsDraw = true;
        } else {
          this.pause();
        }
      }

      // Gently animate red crash pulse rings if active setup has collisions
      if (!needsDraw && this.simulation?.collision_count > 0 && this.hostEl.offsetParent !== null) {
        needsDraw = true;
      }

      if (needsDraw) this.render();
      this._rafId = requestAnimationFrame(tick);
    };
    this._rafId = requestAnimationFrame(tick);
  }

  _activeSetup() {
    return this.simulation?.setups?.[this.setupIdx] || null;
  }

  _updateChrome() {
    const sim = this.simulation;
    const setup = this._activeSetup();
    const isLathe = sim?.flavor === 'lathe';

    // Camera buttons visibility
    this.camerasEl.querySelector('[data-cam="iso"]').style.display = isLathe ? 'none' : '';
    this.camerasEl.querySelector('[data-cam="top"]').style.display = isLathe ? 'none' : '';
    this.camerasEl.querySelector('[data-cam="front"]').style.display = isLathe ? 'none' : '';
    this.hudHintEl.textContent = isLathe
      ? 'Drag to pan · Scroll to zoom'
      : 'Drag to orbit · Shift+Drag pan · Scroll zoom';

    // Setup pills
    if (sim && sim.setups && sim.setups.length > 0) {
      this.setupsEl.innerHTML = sim.setups
        .map((s, idx) => {
          const active = idx === this.setupIdx ? 'active' : '';
          return `<button type="button" class="viz-btn ${active}" data-viz-setup="${idx}">Op ${s.setup_index}</button>`;
        })
        .join('');
      this.setupsEl.querySelectorAll('[data-viz-setup]').forEach((btn) => {
        btn.addEventListener('click', () => {
          this.setupIdx = Number(btn.dataset.vizSetup);
          this._carveCacheKey = '';
          this.playPos = this._activeSetup()?.segments?.length || 0;
          this._updateChrome();
          this.render();
        });
      });
    } else {
      this.setupsEl.innerHTML = '';
    }

    // Scrubber range & crash/step marks
    const total = setup?.segments?.length || 0;
    this.scrubberEl.max = String(total);
    this.scrubberEl.value = String(Math.min(total, Math.floor(this.playPos)));

    if (total > 0 && setup) {
      const marks = [];
      let prevStep = null;
      for (let i = 0; i < setup.segments.length; i++) {
        const seg = setup.segments[i];
        const pct = ((i + 1) / total) * 100;
        if (seg.collision) {
          marks.push(`<span class="viz-mark crash" style="left:${pct.toFixed(2)}%" title="Collision at move ${i + 1}"></span>`);
        } else if (prevStep !== null && seg.step_index !== prevStep) {
          marks.push(`<span class="viz-mark step" style="left:${((i / total) * 100).toFixed(2)}%"></span>`);
        }
        prevStep = seg.step_index;
      }
      this.scrubberMarksEl.innerHTML = marks.join('');
    } else {
      this.scrubberMarksEl.innerHTML = '';
    }

    // Collision alert pill
    const colls = sim?.collisions || [];
    if (colls.length > 0) {
      this.crashPillEl.style.display = 'inline-flex';
      this.crashPillEl.textContent = `⚠ ${colls.length} CRASH${colls.length === 1 ? '' : 'ES'} DETECTED — Jump`;
    } else {
      this.crashPillEl.style.display = 'none';
    }
  }

  _notifyCurrentStep() {
    const setup = this._activeSetup();
    if (!setup || !setup.segments?.length) return;
    const idx = clamp(Math.ceil(this.playPos) - 1, 0, setup.segments.length - 1);
    const seg = setup.segments[idx];
    if (!seg) return;
    const key = `${seg.setup_index}:${seg.step_index}`;
    if (key !== this._lastNotifiedStepKey) {
      this._lastNotifiedStepKey = key;
      this.onStepActive({
        setup_index: seg.setup_index,
        step_index: seg.step_index,
        step_title: seg.step_title,
        source_line: seg.source_line,
      });
    }
  }

  _updateHud(setup, seg, pos, total) {
    this.moveCounterEl.textContent = `${Math.floor(this.playPos)} / ${total}`;
    this.scrubberEl.value = String(Math.floor(this.playPos));

    if (!setup) {
      this.hudStepEl.textContent = 'No simulation available';
      this.hudSubEl.textContent = 'Fix syntax errors or compile to visualize stock removal';
      this.hudCoordsEl.textContent = '';
      return;
    }

    if (!seg) {
      this.hudStepEl.textContent = `${setup.title} — Raw Stock`;
      this.hudSubEl.textContent = 'Press Play or drag scrubber to simulate cutting';
      this.hudCoordsEl.textContent = '';
      return;
    }

    const toolInfo = setup.tools?.[seg.tool_name];
    const toolMeta = toolInfo
      ? `${seg.tool_name} (${toolInfo.dia_mm ? `Ø${toolInfo.dia_mm}mm` : toolInfo.tool_type})`
      : (seg.tool_name || seg.op_kind);

    this.hudStepEl.textContent = `S${seg.setup_index}.${seg.step_index} · ${seg.step_title}`;
    this.hudSubEl.textContent = `${seg.op_kind.toUpperCase()} · Tool: ${toolMeta} · ${seg.kind.toUpperCase()}`;

    if (this.simulation.flavor === 'lathe') {
      const dia = Math.abs(pos[0] * 2);
      this.hudCoordsEl.textContent = `Ø ${dia.toFixed(2)} mm   Z ${pos[2].toFixed(2)} mm`;
    } else {
      this.hudCoordsEl.textContent = `X ${pos[0].toFixed(2)}   Y ${pos[1].toFixed(2)}   Z ${pos[2].toFixed(2)} mm`;
    }
  }

  /* ===== MASTER RENDER ===== */

  render() {
    const ctx = this.ctx;
    const rect = this.stageEl.getBoundingClientRect();
    const W = rect.width;
    const H = rect.height;
    if (W < 10 || H < 10) return;

    const isDark = this.theme === 'dark';
    ctx.clearRect(0, 0, W, H);

    // Subtle engineering grid backdrop
    ctx.fillStyle = isDark ? '#0a0f16' : '#f1f5f9';
    ctx.fillRect(0, 0, W, H);
    this._drawBackdropGrid(ctx, W, H, isDark);

    this._hitCrashBoxes = [];
    const setup = this._activeSetup();
    if (!setup) {
      this._updateHud(null, null, [0, 0, 0], 0);
      return;
    }

    if (this.simulation.flavor === 'lathe' && setup.lathe) {
      this._renderLathe(ctx, W, H, setup, isDark);
    } else if (setup.mill) {
      this._renderMill3D(ctx, W, H, setup, isDark);
    }
  }

  _drawBackdropGrid(ctx, W, H, isDark) {
    ctx.save();
    ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.06)' : 'rgba(15, 23, 42, 0.05)';
    ctx.lineWidth = 1;
    const step = 32;
    ctx.beginPath();
    for (let x = 0; x < W; x += step) {
      ctx.moveTo(x + 0.5, 0);
      ctx.lineTo(x + 0.5, H);
    }
    for (let y = 0; y < H; y += step) {
      ctx.moveTo(0, y + 0.5);
      ctx.lineTo(W, y + 0.5);
    }
    ctx.stroke();
    ctx.restore();
  }

  /* ===== LATHE 2D AXISYMMETRIC CROSS-SECTION ===== */

  _getLatheProfileAt(setup, segCount, fracPos) {
    const L = setup.lathe;
    const segs = setup.segments || [];
    if (segCount <= 0) {
      return { od: L.initial_od_r, id: L.initial_id_r };
    }
    if (segCount >= segs.length && (!fracPos || fracPos >= segs.length)) {
      return { od: L.final_od_r, id: L.final_id_r };
    }

    const cacheKey = `lathe:${this.setupIdx}:${segCount}`;
    if (this._carveCacheKey === cacheKey && this._carveCacheData) {
      return this._carveCacheData;
    }

    // Start from latest step_snapshot with after_segment <= segCount
    let baseIdx = 0;
    let od = Float64Array.from(L.initial_od_r);
    let id = Float64Array.from(L.initial_id_r);
    if (Array.isArray(L.step_snapshots)) {
      for (const snap of L.step_snapshots) {
        if (snap.after_segment <= segCount && snap.after_segment > baseIdx) {
          baseIdx = snap.after_segment;
          od = Float64Array.from(snap.od_r);
          id = Float64Array.from(snap.id_r);
        }
      }
    }

    // Carve remaining cutting segments from baseIdx up to segCount
    const zBins = L.z_bins;
    const binSize = L.bin_size_mm || 0.5;
    const z0Bin = zBins[0] ?? L.z_min_mm;
    const nBins = zBins.length;

    for (let i = baseIdx; i < Math.min(segCount, segs.length); i++) {
      const s = segs[i];
      if (s.kind === 'rapid' || s.kind === 'pause') continue;
      const r0 = Math.abs(s.from[0]);
      const z0 = s.from[2];
      const r1 = Math.abs(s.to[0]);
      const z1 = s.to[2];
      const toolInfo = setup.tools?.[s.tool_name];
      const halfW = (toolInfo?.width_mm || 0.4) * 0.5;
      const isInternal = s.op_kind.startsWith('bore') || s.op_kind === 'drill' || s.op_kind === 'center_drill' || s.op_kind === 'ream' || s.op_kind === 'tap';

      const zLo = Math.min(z0, z1) - halfW;
      const zHi = Math.max(z0, z1) + halfW;
      const iLo = clamp(Math.floor((zLo - z0Bin) / binSize), 0, nBins - 1);
      const iHi = clamp(Math.ceil((zHi - z0Bin) / binSize), 0, nBins - 1);

      for (let b = iLo; b <= iHi; b++) {
        const zb = zBins[b];
        const t = Math.abs(z1 - z0) > 1e-6 ? clamp((zb - z0) / (z1 - z0), 0, 1) : 1;
        const rAt = lerp(r0, r1, t);
        if (s.op_kind === 'drill' || s.op_kind === 'center_drill' || s.op_kind === 'ream' || s.op_kind === 'tap') {
          const drillR = (toolInfo?.dia_mm || 10) * 0.5;
          if (drillR > id[b]) id[b] = Math.min(od[b], drillR);
        } else if (isInternal) {
          if (rAt > id[b]) id[b] = Math.min(od[b], rAt);
        } else if (s.op_kind === 'face') {
          if (zb >= Math.min(z0, z1)) od[b] = Math.min(od[b], Math.min(r0, r1));
        } else {
          if (rAt < od[b]) od[b] = Math.max(id[b], rAt);
        }
      }
    }

    const res = { od, id };
    this._carveCacheKey = cacheKey;
    this._carveCacheData = res;
    return res;
  }

  _renderLathe(ctx, W, H, setup, isDark) {
    const L = setup.lathe;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    let toolPos = [L.stock_dia_mm * 0.5 + 15, 0, L.z_max_mm + 10];
    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = [
        lerp(activeSeg.from[0], activeSeg.to[0], t),
        0,
        lerp(activeSeg.from[2], activeSeg.to[2], t),
      ];
    }

    this._updateHud(setup, activeSeg, toolPos, total);

    // Coordinate transform: Z horizontal (left negative, right positive), R vertical (mirrored ±R)
    const zLeft = Math.min(L.jaw_face_z_mm - L.grip_len_mm, L.z_min_mm - 12);
    const zRight = Math.max(L.z_max_mm + 18, 20);
    const maxR = Math.max(L.stock_dia_mm * 0.5 + 18, 36);

    const spanZ = Math.max(20, zRight - zLeft);
    const spanR = maxR * 2.2;
    const baseScale = Math.min((W - 90) / spanZ, (H - 120) / spanR);
    const scale = baseScale * this.latheZoom;

    const midZ = (zLeft + zRight) * 0.5;
    const originX = W * 0.52 + this.lathePanX - midZ * scale;
    const originY = H * 0.52 + this.lathePanY;

    const toX = (z) => originX + z * scale;
    const toY = (r) => originY - r * scale; // +R upward, -R downward

    // 1. Centerline axis (R = 0) & Z ruler ticks
    ctx.save();
    ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.35)' : 'rgba(71, 85, 105, 0.35)';
    ctx.setLineDash([8, 4, 2, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(20, originY);
    ctx.lineTo(W - 20, originY);
    ctx.stroke();
    ctx.setLineDash([]);

    // Z0 datum line
    ctx.strokeStyle = isDark ? 'rgba(56, 189, 248, 0.35)' : 'rgba(2, 132, 199, 0.35)';
    ctx.beginPath();
    ctx.moveTo(toX(0), 50);
    ctx.lineTo(toX(0), H - 30);
    ctx.stroke();
    ctx.fillStyle = isDark ? '#7dd3fc' : '#0369a1';
    ctx.font = '600 11px monospace';
    ctx.fillText('Z0', toX(0) + 4, 62);
    ctx.restore();

    // 2. Chuck jaws (top +R and bottom -R)
    const jawZ0 = L.jaw_face_z_mm - L.grip_len_mm;
    const jawZ1 = L.jaw_face_z_mm;
    const stockR = L.stock_dia_mm * 0.5;
    const jawOuterR = stockR + Math.max(16, stockR * 0.65);

    const drawJaw = (sign) => {
      const x1 = toX(jawZ0);
      const x2 = toX(jawZ1);
      const yInner = toY(sign * stockR);
      const yOuter = toY(sign * jawOuterR);
      ctx.save();
      ctx.fillStyle = isDark ? 'rgba(251, 146, 60, 0.24)' : 'rgba(234, 88, 12, 0.20)';
      ctx.strokeStyle = '#fb923c';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.rect(x1, Math.min(yInner, yOuter), x2 - x1, Math.abs(yOuter - yInner));
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    };
    drawJaw(1);
    drawJaw(-1);

    ctx.save();
    ctx.fillStyle = '#fb923c';
    ctx.font = '600 10.5px monospace';
    ctx.fillText('CHUCK JAWS', toX(jawZ0) + 4, toY(jawOuterR) - 5);
    ctx.restore();

    // Optional tailstock cone
    if (L.tailstock_active && L.tailstock_center_z_mm != null) {
      const tz = L.tailstock_center_z_mm;
      ctx.save();
      ctx.fillStyle = 'rgba(251, 146, 60, 0.25)';
      ctx.strokeStyle = '#fb923c';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(toX(tz), originY);
      ctx.lineTo(toX(tz + 18), toY(10));
      ctx.lineTo(toX(tz + 18), toY(-10));
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 3. Raw bar stock ghost outline
    if (this.showStockGhost) {
      ctx.save();
      ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.42)' : 'rgba(71, 85, 105, 0.42)';
      ctx.fillStyle = isDark ? 'rgba(148, 163, 184, 0.06)' : 'rgba(71, 85, 105, 0.06)';
      ctx.setLineDash([5, 4]);
      ctx.lineWidth = 1.2;
      const sx = toX(L.z_min_mm);
      const sw = toX(L.z_max_mm) - sx;
      const sy = toY(stockR);
      const sh = toY(-stockR) - sy;
      ctx.fillRect(sx, sy, sw, sh);
      ctx.strokeRect(sx, sy, sw, sh);
      ctx.setLineDash([]);
      ctx.fillStyle = isDark ? '#94a3b8' : '#475569';
      ctx.font = '10.5px monospace';
      ctx.fillText(`Raw Ø${L.stock_dia_mm.toFixed(1)}mm`, sx + 6, sy - 6);
      ctx.restore();
    }

    // 4. Live Machined Workpiece Profile (mirrored top +R and bottom -R with hollow bore!)
    const { od, id } = this._getLatheProfileAt(setup, fullCount, this.playPos);
    const zBins = L.z_bins;
    if (zBins && zBins.length > 1) {
      const drawHalf = (sign) => {
        ctx.save();
        const grad = ctx.createLinearGradient(0, toY(sign * stockR), 0, originY);
        if (isDark) {
          grad.addColorStop(0, '#475569');
          grad.addColorStop(0.45, '#94a3b8');
          grad.addColorStop(1, '#334155');
        } else {
          grad.addColorStop(0, '#64748b');
          grad.addColorStop(0.45, '#cbd5e1');
          grad.addColorStop(1, '#475569');
        }
        ctx.fillStyle = grad;
        ctx.strokeStyle = isDark ? '#e2e8f0' : '#0f172a';
        ctx.lineWidth = 1.5;

        // Draw continuous non-empty segments (handles part-off gap cleanly!)
        let runStart = -1;
        const flushRun = (a, b) => {
          if (b < a) return;
          ctx.beginPath();
          ctx.moveTo(toX(zBins[a]), toY(sign * od[a]));
          for (let i = a + 1; i <= b; i++) {
            ctx.lineTo(toX(zBins[i]), toY(sign * od[i]));
          }
          for (let i = b; i >= a; i--) {
            ctx.lineTo(toX(zBins[i]), toY(sign * id[i]));
          }
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
        };

        for (let i = 0; i < zBins.length; i++) {
          const solid = od[i] - id[i] > 0.05;
          if (solid && runStart === -1) runStart = i;
          if (!solid && runStart !== -1) {
            flushRun(runStart, i - 1);
            runStart = -1;
          }
        }
        if (runStart !== -1) flushRun(runStart, zBins.length - 1);
        ctx.restore();
      };
      drawHalf(1);
      drawHalf(-1);
    }

    // 5. Toolpaths (upper +R side, standard CNC lathe front/rear turret convention)
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    ctx.save();
    for (let i = 0; i < drawLimit; i++) {
      const s = segs[i];
      if (s.kind === 'pause') continue;
      if (s.kind === 'rapid' && !this.showRapids && !s.collision) continue;

      const isCurrent = i === fullCount && fullCount < total;
      const tEnd = isCurrent ? frac : 1;
      const r0 = Math.abs(s.from[0]);
      const z0 = s.from[2];
      const r1 = lerp(r0, Math.abs(s.to[0]), tEnd);
      const z1 = lerp(z0, s.to[2], tEnd);

      ctx.beginPath();
      if (s.collision) {
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
      } else if (s.kind === 'rapid') {
        ctx.strokeStyle = 'rgba(245, 158, 11, 0.72)';
        ctx.lineWidth = 1.2;
        ctx.setLineDash([4, 4]);
      } else if (s.kind === 'drill' || s.kind === 'thread') {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.9;
        ctx.setLineDash([]);
      } else {
        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 1.8;
        ctx.setLineDash([]);
      }
      ctx.moveTo(toX(z0), toY(r0));
      ctx.lineTo(toX(z1), toY(r1));
      ctx.stroke();
    }
    ctx.restore();

    // 6. Animated Lathe Tool Insert + Holder
    if (activeSeg) {
      const tx = toX(toolPos[2]);
      const ty = toY(Math.abs(toolPos[0]));
      const toolType = setup.tools?.[activeSeg.tool_name]?.tool_type || 'od_turn';
      ctx.save();
      if (toolType === 'twist_drill' || toolType === 'center_drill') {
        // Horizontal drill on spindle centerline
        const dr = Math.max(4, ((setup.tools?.[activeSeg.tool_name]?.dia_mm || 10) * 0.5) * scale);
        ctx.fillStyle = '#e2e8f0';
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(tx, originY);
        ctx.lineTo(tx + 8, originY - dr);
        ctx.lineTo(tx + 54, originY - dr);
        ctx.lineTo(tx + 54, originY + dr);
        ctx.lineTo(tx + 8, originY + dr);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      } else if (toolType === 'id_bore') {
        // Boring bar extending along +Z
        ctx.fillStyle = '#94a3b8';
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.4;
        ctx.fillRect(tx, ty + 2, 56, 8);
        ctx.strokeRect(tx, ty + 2, 56, 8);
        // Gold carbide insert at tip
        ctx.fillStyle = '#fbbf24';
        ctx.beginPath();
        ctx.moveTo(tx, ty);
        ctx.lineTo(tx + 7, ty + 3);
        ctx.lineTo(tx + 2, ty + 8);
        ctx.closePath();
        ctx.fill();
      } else {
        // OD turn / groove / thread / part-off insert + shank extending upward
        ctx.fillStyle = '#64748b';
        ctx.strokeStyle = '#cbd5e1';
        ctx.lineWidth = 1.2;
        ctx.fillRect(tx - 5, ty - 42, 14, 34);
        ctx.strokeRect(tx - 5, ty - 42, 14, 34);
        // Gold insert diamond at tip
        ctx.fillStyle = '#fbbf24';
        ctx.strokeStyle = '#92400e';
        ctx.beginPath();
        ctx.moveTo(tx, ty);
        ctx.lineTo(tx - 6, ty - 11);
        ctx.lineTo(tx + 6, ty - 11);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
    }

    // 7. Pulsing Red Crash Callouts
    const setupColls = (this.simulation.collisions || []).filter(
      (c) => c.setup_index === setup.setup_index
    );
    for (const c of setupColls) {
      const cr = c.dia != null ? Math.abs(c.dia * 0.5) : Math.abs(c.x || 0);
      const cz = c.z || 0;
      const cx = toX(cz);
      const cy = toY(cr);
      this._drawCrashMarker(ctx, W, H, cx, cy, c, isDark);
    }
  }

  /* ===== 3-AXIS MILLING INTERACTIVE 3D ISOMETRIC HEIGHT-MAP ===== */

  _getMillHeightsAt(setup, segCount) {
    const M = setup.mill;
    const segs = setup.segments || [];
    if (segCount <= 0) return M.initial_z;
    if (segCount >= segs.length) return M.final_z;

    const cacheKey = `mill:${this.setupIdx}:${segCount}`;
    if (this._carveCacheKey === cacheKey && this._carveCacheData) {
      return this._carveCacheData;
    }

    // Start from latest step_snapshot <= segCount
    let baseIdx = 0;
    let heights = Float32Array.from(M.initial_z);
    if (Array.isArray(M.step_snapshots)) {
      for (const snap of M.step_snapshots) {
        if (snap.after_segment <= segCount && snap.after_segment > baseIdx) {
          baseIdx = snap.after_segment;
          heights = Float32Array.from(snap.heights_z);
        }
      }
    }

    // Progressively sweep cutting segments from baseIdx to segCount
    const [xMin, yMin] = M.stock_min;
    const [xMax, yMax] = M.stock_max;
    const nx = M.nx;
    const ny = M.ny;
    const dx = (xMax - xMin) / nx;
    const dy = (yMax - yMin) / ny;

    for (let i = baseIdx; i < Math.min(segCount, segs.length); i++) {
      const s = segs[i];
      if (s.kind === 'rapid' || s.kind === 'pause') continue;
      const dia = setup.tools?.[s.tool_name]?.dia_mm || 8;
      const r = dia * 0.5;
      const r2 = r * r;
      const [x0, y0, z0] = s.from;
      const [x1, y1, z1] = s.to;
      const cutZ = Math.min(z0, z1);

      const ix0 = clamp(Math.floor((Math.min(x0, x1) - r - xMin) / dx), 0, nx - 1);
      const ix1 = clamp(Math.ceil((Math.max(x0, x1) + r - xMin) / dx), 0, nx - 1);
      const iy0 = clamp(Math.floor((Math.min(y0, y1) - r - yMin) / dy), 0, ny - 1);
      const iy1 = clamp(Math.ceil((Math.max(y0, y1) + r - yMin) / dy), 0, ny - 1);

      const vx = x1 - x0;
      const vy = y1 - y0;
      const len2 = vx * vx + vy * vy;

      for (let iy = iy0; iy <= iy1; iy++) {
        const cy = yMin + (iy + 0.5) * dy;
        const rowOff = iy * nx;
        for (let ix = ix0; ix <= ix1; ix++) {
          const cx = xMin + (ix + 0.5) * dx;
          let t = 0;
          if (len2 > 1e-8) t = clamp(((cx - x0) * vx + (cy - y0) * vy) / len2, 0, 1);
          const px = x0 + t * vx;
          const py = y0 + t * vy;
          const d2 = (cx - px) * (cx - px) + (cy - py) * (cy - py);
          if (d2 <= r2) {
            const zAt = len2 > 1e-8 ? lerp(z0, z1, t) : cutZ;
            const idx = rowOff + ix;
            if (zAt < heights[idx]) heights[idx] = zAt;
          }
        }
      }
    }

    this._carveCacheKey = cacheKey;
    this._carveCacheData = heights;
    return heights;
  }

  _renderMill3D(ctx, W, H, setup, isDark) {
    const M = setup.mill;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    const [xMin, yMin, zMin] = M.stock_min;
    const [xMax, yMax, zMax] = M.stock_max;
    const cx = (xMin + xMax) * 0.5;
    const cy = (yMin + yMax) * 0.5;
    const cz = (zMin + zMax) * 0.5;
    const span = Math.max(xMax - xMin, yMax - yMin, zMax - zMin, 40);

    let toolPos = [cx, cy, zMax + 25];
    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = [
        lerp(activeSeg.from[0], activeSeg.to[0], t),
        lerp(activeSeg.from[1], activeSeg.to[1], t),
        lerp(activeSeg.from[2], activeSeg.to[2], t),
      ];
    }

    this._updateHud(setup, activeSeg, toolPos, total);

    // 3D Orthographic Orbit Projection
    const cosY = Math.cos(this.yaw);
    const sinY = Math.sin(this.yaw);
    const cosP = Math.cos(this.pitch);
    const sinP = Math.sin(this.pitch);
    const scale = (Math.min(W, H) * 0.62 / span) * this.millZoom;
    const centerX = W * 0.5 + this.millPanX;
    const centerY = H * 0.54 + this.millPanY;

    const project = (x, y, z) => {
      const rx = x - cx;
      const ry = y - cy;
      const rz = z - cz;
      // Rotate around Z (yaw)
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      // Tilt around X (pitch)
      const y2 = y1 * sinP + rz * cosP;
      const depth = y1 * cosP - rz * sinP;
      return [centerX + x1 * scale, centerY - y2 * scale, depth];
    };

    // 1. Vise jaw base plane (if jaw_top_z_mm is set)
    if (M.jaw_top_z_mm != null && M.workholding_type === 'vise') {
      const jz = M.jaw_top_z_mm;
      const pad = 10;
      const drawJawBox = (ya, yb) => {
        this._drawBox3D(ctx, project, xMin - 4, xMax + 4, ya, yb, zMin - 6, jz,
          isDark ? 'rgba(251, 146, 60, 0.22)' : 'rgba(234, 88, 12, 0.18)',
          'rgba(251, 146, 60, 0.7)');
      };
      drawJawBox(yMax, yMax + pad);
      drawJawBox(yMin - pad, yMin);
    }

    // 2. Machined Height-Map Surface (painter's order back-to-front)
    const heights = this._getMillHeightsAt(setup, fullCount);
    const nx = M.nx;
    const ny = M.ny;
    const step = (this._dragging || this.playing) ? Math.max(1, Math.floor(nx / 32)) : Math.max(1, Math.floor(nx / 48));
    const dx = (xMax - xMin) / nx;
    const dy = (yMax - yMin) / ny;
    const zSpan = Math.max(1, zMax - zMin);

    // Determine back-to-front traversal direction from camera forward vector
    // Camera looks along (-sinY, -cosY) in XY
    const xInc = sinY >= 0 ? step : -step;
    const yInc = cosY >= 0 ? step : -step;
    const ixStart = xInc > 0 ? 0 : nx - step;
    const iyStart = yInc > 0 ? 0 : ny - step;

    const zColor = (zVal, shade) => {
      const norm = clamp((zVal - zMin) / zSpan, 0, 1);
      // Uncut top stock vs machined metallic depth ramp
      let r, g, b;
      if (norm > 0.96) {
        // Top raw / faced surface: crisp brushed silver-blue
        r = 165; g = 182; b = 202;
      } else {
        // Machined depth ramp: bright sky-silver near top -> deep industrial teal/blue in deep pockets/holes
        r = lerp(42, 145, norm);
        g = lerp(95, 198, norm);
        b = lerp(148, 224, norm);
      }
      const k = clamp(0.55 + shade * 0.55, 0.35, 1.18);
      return `rgb(${Math.round(r * k)},${Math.round(g * k)},${Math.round(b * k)})`;
    };

    // Draw solid lower billet sides (back faces first)
    this._drawBox3D(
      ctx,
      project,
      xMin, xMax, yMin, yMax, zMin, zMin + Math.max(0.5, zSpan * 0.08),
      isDark ? 'rgba(51, 65, 85, 0.7)' : 'rgba(100, 116, 139, 0.5)',
      isDark ? 'rgba(148, 163, 184, 0.35)' : 'rgba(71, 85, 105, 0.4)'
    );

    ctx.save();
    for (let iy = iyStart; yInc > 0 ? iy < ny : iy >= 0; iy += yInc) {
      const iy2 = Math.min(ny - 1, iy + step);
      const y0 = yMin + iy * dy;
      const y1 = yMin + Math.min(ny, iy + step) * dy;
      for (let ix = ixStart; xInc > 0 ? ix < nx : ix >= 0; ix += xInc) {
        const ix2 = Math.min(nx - 1, ix + step);
        const x0 = xMin + ix * dx;
        const x1 = xMin + Math.min(nx, ix + step) * dx;

        const z00 = heights[iy * nx + ix];
        const z10 = heights[iy * nx + ix2];
        const z11 = heights[iy2 * nx + ix2];
        const z01 = heights[iy2 * nx + ix];

        const avgZ = (z00 + z10 + z11 + z01) * 0.25;
        // Simple directional normal shading from slopes
        const dzdx = (z10 - z00) / Math.max(dx * step, 0.1);
        const dzdy = (z01 - z00) / Math.max(dy * step, 0.1);
        const nLen = Math.hypot(dzdx, dzdy, 1);
        const shade = (-dzdx * 0.45 - dzdy * 0.35 + 0.82) / nLen;

        const p00 = project(x0, y0, z00);
        const p10 = project(x1, y0, z10);
        const p11 = project(x1, y1, z11);
        const p01 = project(x0, y1, z01);

        ctx.fillStyle = zColor(avgZ, shade);
        ctx.beginPath();
        ctx.moveTo(p00[0], p00[1]);
        ctx.lineTo(p10[0], p10[1]);
        ctx.lineTo(p11[0], p11[1]);
        ctx.lineTo(p01[0], p01[1]);
        ctx.closePath();
        ctx.fill();
      }
    }
    ctx.restore();

    // 3. Raw Stock Bounding Wireframe
    if (this.showStockGhost) {
      this._drawWireBox3D(
        ctx,
        project,
        xMin, xMax, yMin, yMax, zMin, zMax,
        isDark ? 'rgba(148, 163, 184, 0.35)' : 'rgba(71, 85, 105, 0.38)'
      );
    }

    // 4. Strap Clamps Keep-Out Boxes (honoring clamp_swap released_at_segment!)
    if (Array.isArray(M.clamps)) {
      for (const cl of M.clamps) {
        const released = cl.released_at_segment != null && fullCount >= cl.released_at_segment;
        const fill = released
          ? 'rgba(148, 163, 184, 0.08)'
          : 'rgba(251, 146, 60, 0.32)';
        const stroke = released
          ? 'rgba(148, 163, 184, 0.35)'
          : '#fb923c';
        this._drawBox3D(ctx, project, cl.x_min, cl.x_max, cl.y_min, cl.y_max, zMax - 1, cl.z_top, fill, stroke);
        const lblPt = project((cl.x_min + cl.x_max) * 0.5, (cl.y_min + cl.y_max) * 0.5, cl.z_top + 2);
        ctx.save();
        ctx.fillStyle = released ? (isDark ? '#64748b' : '#94a3b8') : '#fb923c';
        ctx.font = '600 10px monospace';
        ctx.fillText(released ? `${cl.name} (released)` : cl.name, lblPt[0] - 24, lblPt[1] - 4);
        ctx.restore();
      }
    }

    // 5. 3D Toolpath Segments
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    ctx.save();
    for (let i = 0; i < drawLimit; i++) {
      const s = segs[i];
      if (s.kind === 'pause') continue;
      if (s.kind === 'rapid' && !this.showRapids && !s.collision) continue;

      const isCurrent = i === fullCount && fullCount < total;
      const tEnd = isCurrent ? frac : 1;
      const p0 = project(s.from[0], s.from[1], s.from[2]);
      const p1 = project(
        lerp(s.from[0], s.to[0], tEnd),
        lerp(s.from[1], s.to[1], tEnd),
        lerp(s.from[2], s.to[2], tEnd)
      );

      ctx.beginPath();
      if (s.collision) {
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
      } else if (s.kind === 'rapid') {
        ctx.strokeStyle = 'rgba(245, 158, 11, 0.65)';
        ctx.lineWidth = 1.1;
        ctx.setLineDash([4, 4]);
      } else if (s.kind === 'drill') {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.8;
        ctx.setLineDash([]);
      } else {
        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 1.65;
        ctx.setLineDash([]);
      }
      ctx.moveTo(p0[0], p0[1]);
      ctx.lineTo(p1[0], p1[1]);
      ctx.stroke();
    }
    ctx.restore();

    // 6. Animated 3D End Mill / Drill / Face Mill + Shank + Holder
    if (activeSeg) {
      const tInfo = setup.tools?.[activeSeg.tool_name];
      const dia = tInfo?.dia_mm || 10;
      const fluteLen = tInfo?.flute_len_mm || Math.min(24, dia * 2.5);
      const reach = tInfo?.reach_mm || Math.max(fluteLen + 14, 35);
      const rPx = Math.max(3, (dia * 0.5) * scale);

      const pTip = project(toolPos[0], toolPos[1], toolPos[2]);
      const pFluteTop = project(toolPos[0], toolPos[1], toolPos[2] + fluteLen);
      const pShankTop = project(toolPos[0], toolPos[1], toolPos[2] + reach);
      const pHolderTop = project(toolPos[0], toolPos[1], toolPos[2] + reach + 16);

      ctx.save();
      // Flute section (bright carbide gold/silver)
      ctx.strokeStyle = '#fbbf24';
      ctx.lineWidth = Math.max(3, rPx * 1.8);
      ctx.lineCap = 'butt';
      ctx.beginPath();
      ctx.moveTo(pTip[0], pTip[1]);
      ctx.lineTo(pFluteTop[0], pFluteTop[1]);
      ctx.stroke();

      // Non-cutting shank (dark steel)
      ctx.strokeStyle = isDark ? '#94a3b8' : '#475569';
      ctx.lineWidth = Math.max(3, rPx * 1.7);
      ctx.beginPath();
      ctx.moveTo(pFluteTop[0], pFluteTop[1]);
      ctx.lineTo(pShankTop[0], pShankTop[1]);
      ctx.stroke();

      // Tool holder collar
      ctx.strokeStyle = isDark ? '#475569' : '#1e293b';
      ctx.lineWidth = Math.max(10, rPx * 2.8);
      ctx.beginPath();
      ctx.moveTo(pShankTop[0], pShankTop[1]);
      ctx.lineTo(pHolderTop[0], pHolderTop[1]);
      ctx.stroke();

      // Glowing tip dot
      ctx.fillStyle = activeSeg.collision ? '#ef4444' : '#38bdf8';
      ctx.beginPath();
      ctx.arc(pTip[0], pTip[1], 3.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    }

    // 7. Pulsing Red 3D Crash Markers
    const setupColls = (this.simulation.collisions || []).filter(
      (c) => c.setup_index === setup.setup_index
    );
    for (const c of setupColls) {
      const p = project(c.x || 0, c.y || 0, c.z || 0);
      this._drawCrashMarker(ctx, W, H, p[0], p[1], c, isDark);
    }

    // 8. Mini XYZ Triad in bottom-left above legend
    this._drawAxesTriad(ctx, 42, H - 62, cosY, sinY, cosP, sinP);
  }

  _drawBox3D(ctx, project, x0, x1, y0, y1, z0, z1, fill, stroke) {
    const v = [
      project(x0, y0, z0), project(x1, y0, z0), project(x1, y1, z0), project(x0, y1, z0),
      project(x0, y0, z1), project(x1, y0, z1), project(x1, y1, z1), project(x0, y1, z1),
    ];
    const faces = [
      [4, 5, 6, 7], // top
      [0, 1, 5, 4], // front
      [1, 2, 6, 5], // right
      [2, 3, 7, 6], // back
      [3, 0, 4, 7], // left
    ];
    ctx.save();
    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 1;
    for (const f of faces) {
      ctx.beginPath();
      ctx.moveTo(v[f[0]][0], v[f[0]][1]);
      ctx.lineTo(v[f[1]][0], v[f[1]][1]);
      ctx.lineTo(v[f[2]][0], v[f[2]][1]);
      ctx.lineTo(v[f[3]][0], v[f[3]][1]);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    ctx.restore();
  }

  _drawWireBox3D(ctx, project, x0, x1, y0, y1, z0, z1, stroke) {
    const v = [
      project(x0, y0, z0), project(x1, y0, z0), project(x1, y1, z0), project(x0, y1, z0),
      project(x0, y0, z1), project(x1, y0, z1), project(x1, y1, z1), project(x0, y1, z1),
    ];
    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
    ctx.save();
    ctx.strokeStyle = stroke;
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (const [a, b] of edges) {
      ctx.moveTo(v[a][0], v[a][1]);
      ctx.lineTo(v[b][0], v[b][1]);
    }
    ctx.stroke();
    ctx.restore();
  }

  _drawAxesTriad(ctx, ox, oy, cosY, sinY, cosP, sinP) {
    const len = 22;
    const axes = [
      { vec: [1, 0, 0], color: '#f87171', label: 'X' },
      { vec: [0, 1, 0], color: '#4ade80', label: 'Y' },
      { vec: [0, 0, 1], color: '#38bdf8', label: 'Z' },
    ];
    ctx.save();
    ctx.font = '700 10px monospace';
    for (const a of axes) {
      const [rx, ry, rz] = a.vec;
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      const y2 = y1 * sinP + rz * cosP;
      const ex = ox + x1 * len;
      const ey = oy - y2 * len;
      ctx.strokeStyle = a.color;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(ex, ey);
      ctx.stroke();
      ctx.fillStyle = a.color;
      ctx.fillText(a.label, ex + 2, ey + 3);
    }
    ctx.restore();
  }

  _drawCrashMarker(ctx, W, H, x, y, collision, isDark) {
    const pulse = 0.5 + 0.5 * Math.sin(this._pulsePhase);
    const outerR = 11 + pulse * 10;

    this._hitCrashBoxes.push({ x, y, r: 16, collision });

    ctx.save();
    // Pulsing outer red ring
    ctx.strokeStyle = `rgba(239, 68, 68, ${(0.85 - pulse * 0.5).toFixed(2)})`;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(x, y, outerR, 0, Math.PI * 2);
    ctx.stroke();

    // Solid red crash center
    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    ctx.arc(x, y, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    ctx.stroke();

    // Callout label card
    const coordTxt =
      collision.dia != null
        ? `Ø${collision.dia.toFixed(1)} Z${(collision.z || 0).toFixed(1)}`
        : `X${(collision.x || 0).toFixed(1)} Y${(collision.y || 0).toFixed(1)} Z${(collision.z || 0).toFixed(1)}`;
    const title = `${collision.code} · ${collision.kind.replace(/_/g, ' ')}`;
    const sub = `L${collision.source_line} @ ${coordTxt}`;

    ctx.font = '700 11px monospace';
    const w1 = ctx.measureText(title).width;
    ctx.font = '10.5px monospace';
    const w2 = ctx.measureText(sub).width;
    const boxW = Math.max(w1, w2) + 16;
    const boxH = 34;

    let bx = x + 16;
    let by = y - boxH - 10;
    if (bx + boxW > W - 10) bx = x - boxW - 16;
    if (by < 48) by = y + 14;
    bx = clamp(bx, 10, W - boxW - 10);
    by = clamp(by, 48, H - boxH - 36);

    // Leader line
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(bx + (bx > x ? 0 : boxW), by + boxH * 0.5);
    ctx.stroke();

    // Callout box
    ctx.fillStyle = isDark ? 'rgba(30, 10, 14, 0.94)' : 'rgba(254, 242, 242, 0.96)';
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(bx, by, boxW, boxH, 5);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = isDark ? '#fca5a5' : '#b91c1c';
    ctx.font = '700 11px monospace';
    ctx.fillText(title, bx + 8, by + 14);
    ctx.fillStyle = isDark ? '#e2e8f0' : '#450a0a';
    ctx.font = '10.5px monospace';
    ctx.fillText(sub, bx + 8, by + 27);
    ctx.restore();
  }
}
