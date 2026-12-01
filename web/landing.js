/**
 * ClearNC Public Landing & Incremental Tutorial Interactivity
 * Zero external dependencies.
 * Features:
 *  - Dark/Light theme persistence & toggle
 *  - Mobile navigation drawer
 *  - Click-to-zoom Lightbox with keyboard navigation (Esc / Left / Right)
 *  - Authentic ClearNC v1 syntax highlighting (matching ClearNC Studio)
 *  - One-click copy buttons for every code snippet
 *  - Tutorial scroll-spy & lesson progress bar
 */

(() => {
  'use strict';

  /* ===== 0. OLD LESSON LINKS ===== */
  // The lessons lived on index.html before tutorial.html; send old #lesson-N links there.
  if (/^#lesson-\d+$/.test(window.location.hash) && /(^|\/)(index\.html)?$/.test(window.location.pathname)) {
    window.location.replace('./tutorial.html' + window.location.hash);
    return;
  }

  /* ===== 1. THEME TOGGLE ===== */
  const THEME_KEY = 'clearnc-landing-theme';
  const rootEl = document.documentElement;

  function applyTheme(theme) {
    const normalized = theme === 'light' ? 'light' : 'dark';
    rootEl.setAttribute('data-theme', normalized);
    try {
      localStorage.setItem(THEME_KEY, normalized);
    } catch (_) {
      // Ignore storage restrictions in private browsing
    }
    const toggleBtn = document.getElementById('theme-toggle');
    if (toggleBtn) {
      const nextLabel = normalized === 'dark' ? 'Switch to light theme' : 'Switch to dark theme';
      toggleBtn.setAttribute('aria-label', nextLabel);
      toggleBtn.setAttribute('title', nextLabel);
    }
  }

  function initTheme() {
    let saved = 'dark';
    try {
      const stored = localStorage.getItem(THEME_KEY);
      if (stored === 'light' || stored === 'dark') {
        saved = stored;
      }
    } catch (_) {
      saved = 'dark';
    }
    applyTheme(saved);

    const toggleBtn = document.getElementById('theme-toggle');
    if (toggleBtn) {
      toggleBtn.addEventListener('click', () => {
        const current = rootEl.getAttribute('data-theme') || 'dark';
        switchTheme(current === 'dark' ? 'light' : 'dark', toggleBtn);
      });
    }
  }

  /* ===== 2. MOBILE MENU ===== */
  function initMobileMenu() {
    const menuBtn = document.getElementById('mobile-menu-btn');
    const drawer = document.getElementById('mobile-drawer');
    if (!menuBtn || !drawer) return;

    function closeDrawer() {
      drawer.classList.remove('open');
      menuBtn.setAttribute('aria-expanded', 'false');
    }

    menuBtn.addEventListener('click', () => {
      const isOpen = drawer.classList.toggle('open');
      menuBtn.setAttribute('aria-expanded', String(isOpen));
    });

    drawer.querySelectorAll('a').forEach((link) => {
      link.addEventListener('click', closeDrawer);
    });

    window.addEventListener('resize', () => {
      if (window.innerWidth > 900) closeDrawer();
    });
  }

  /* ===== 3. CLEARNC v1 SYNTAX HIGHLIGHTER ===== */
  const CLEARNC_KEYWORDS = new Set([
    'clearnc', 'v1', 'program', 'params', 'machine', 'stock', 'tools', 'tool',
    'profile', 'contour', 'points', 'macro', 'setup', 'step', 'work_plane',
    'workholding', 'datum', 'safety', 'apply', 'repeat', 'times', 'as',
    'for', 'in', 'assert',
    'start', 'line', 'arc', 'rect', 'circle', 'slot', 'polygon', 'rapid',
    'from', 'to', 'cw', 'ccw', 'through', 'across_flats', 'sides', 'origin',
    'chamfer', 'fillet', 'mirror_x', 'mirror_y', 'bolt_circle', 'grid',
    'helix', 'ramp', 'plunge', 'clamp', 'touch_center', 'touch_probe',
    'seat', 'pin', 'dowel_subplate', 'toe_clamps',
    // 5-axis & mill-turn kinematics, stock forms, workholding & modes
    'mill_3axis', 'mill_5axis', 'mill_turn', 'lathe',
    'trunnion_ac', 'trunnion_bc', 'head_table_bc', 'integrex_mill_turn_bc',
    'tube', 'cylinder', 'dovetail_block', 'near_net_shape',
    'dovetail_vise', 'five_axis_vise', 'riser', 'pyramid', 'zero_point_chuck',
    'main_chuck', 'sub_spindle', 'hard_3jaw', 'through_spindle',
    'inverse_time', 'ball_end_mill',
    // universal datum feature & bootstrap keywords
    'seed', 'known_rough', 'operator_seed', 'coarse_outer_then_fine',
    'two_holes', 'two_bosses', 'two_features', 'two_bores',
    'arc_three_point', 'rect_web', 'rect_pocket', 'slot_center', 'slot_angle',
    'boss', 'corner', 'edge_two_point', 'fixed_jaw', 'vise_stop',
    'dowel_pins', 'soft_jaw_pocket', 'surface', 'shelf',
    'fresh_faced_top', 'parallels_plus_height', 'subplate_face',
    'bore', 'axis', 'side', 'order', 'strict',
  ]);

  const CLEARNC_OPERATIONS = new Set([
    'face', 'back_face', 'turn_rough', 'turn_finish', 'bore_rough', 'bore_finish',
    'groove', 'thread', 'center_drill', 'drill', 'ream', 'tap',
    'corner_break', 'part_off', 'part_transfer',
    'face_mill', 'level_rough', 'pocket', 'rest_pocket',
    'profile_outside', 'profile_inside', 'spot_drill',
    'countersink', 'edge_break', 'surface_finish', 'clamp_swap',
    'datum_pickup', 'reclamp', 'locate_datum', 'sampled_5axis',
  ]);

  const CLEARNC_BOOLEANS = new Set(['true', 'false']);
  const CLEARNC_UNIT_WORDS = new Set(['mm', 'dia', 'rad', 'deg', 'rpm']);

  function escapeHtml(str) {
    return String(str)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;');
  }

  function highlightClearNC(source) {
    const out = [];
    const len = source.length;
    let i = 0;

    while (i < len) {
      const ch = source[i];

      // Whitespace
      if (ch === ' ' || ch === '\t' || ch === '\r' || ch === '\n') {
        const s = i;
        while (i < len && (source[i] === ' ' || source[i] === '\t' || source[i] === '\r' || source[i] === '\n')) {
          i++;
        }
        out.push(source.slice(s, i));
        continue;
      }

      // Line comment //
      if (ch === '/' && source[i + 1] === '/') {
        const s = i;
        while (i < len && source[i] !== '\n') i++;
        out.push('<span class="tok-comment">' + escapeHtml(source.slice(s, i)) + '</span>');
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
        out.push('<span class="tok-str">' + escapeHtml(source.slice(s, i)) + '</span>');
        continue;
      }

      // Compound speed/feed units: mm/min, mm/rev, m/min
      if (
        source.startsWith('mm/min', i) ||
        source.startsWith('mm/rev', i) ||
        source.startsWith('m/min', i)
      ) {
        const uLen = source.startsWith('m/min', i) ? 5 : 6;
        const nextCh = source[i + uLen] || '';
        if (!/[A-Za-z0-9_]/.test(nextCh)) {
          out.push('<span class="tok-unit">' + escapeHtml(source.slice(i, i + uLen)) + '</span>');
          i += uLen;
          continue;
        }
      }

      // Number with optional glued unit (e.g., 140mm, 90deg, 65%, 0.5mm)
      if (/[0-9]/.test(ch)) {
        const numStart = i;
        while (i < len && /[0-9]/.test(source[i])) i++;
        if (source[i] === '.' && /[0-9]/.test(source[i + 1] || '')) {
          i++;
          while (i < len && /[0-9]/.test(source[i])) i++;
        }
        const numText = source.slice(numStart, i);
        out.push('<span class="tok-num">' + escapeHtml(numText) + '</span>');

        // Glued unit suffix
        if (source[i] === '%') {
          out.push('<span class="tok-unit">%</span>');
          i++;
        } else if (/[a-zA-Z]/.test(source[i] || '')) {
          const uStart = i;
          while (i < len && /[a-zA-Z]/.test(source[i])) i++;
          const uText = source.slice(uStart, i);
          if (CLEARNC_UNIT_WORDS.has(uText)) {
            out.push('<span class="tok-unit">' + escapeHtml(uText) + '</span>');
          } else {
            out.push('<span class="tok-ident">' + escapeHtml(uText) + '</span>');
          }
        }
        continue;
      }

      // Identifier / keyword / operation / property key
      if (/[A-Za-z_]/.test(ch)) {
        const s = i;
        while (i < len && /[A-Za-z0-9_]/.test(source[i])) i++;
        const word = source.slice(s, i);

        // Look ahead for colon (property key like `tool:` or `step_down:`)
        let k = i;
        while (k < len && (source[k] === ' ' || source[k] === '\t')) k++;
        const isPropKey = source[k] === ':' && source[k + 1] !== ':';

        let cls = 'tok-ident';
        if (isPropKey && !CLEARNC_OPERATIONS.has(word)) {
          cls = 'tok-key';
        } else if (CLEARNC_OPERATIONS.has(word)) {
          cls = 'tok-op';
        } else if (CLEARNC_KEYWORDS.has(word)) {
          cls = 'tok-kw';
        } else if (CLEARNC_BOOLEANS.has(word)) {
          cls = 'tok-bool';
        } else if (CLEARNC_UNIT_WORDS.has(word)) {
          cls = 'tok-unit';
        }
        out.push('<span class="' + cls + '">' + escapeHtml(word) + '</span>');
        continue;
      }

      // Punctuation / operators
      out.push('<span class="tok-punct">' + escapeHtml(ch) + '</span>');
      i++;
    }

    return out.join('');
  }

  function initCodeBlocks() {
    const blocks = document.querySelectorAll('.code-block');
    blocks.forEach((block) => {
      const codeEl = block.querySelector('pre code');
      if (!codeEl) return;

      const rawText = codeEl.textContent.replace(/^\n+|\n+$/g, '');
      block.dataset.rawCode = rawText;

      if (codeEl.dataset.lang === 'clearnc') {
        codeEl.innerHTML = highlightClearNC(rawText);
      } else {
        codeEl.textContent = rawText;
      }

      const copyBtn = block.querySelector('.copy-btn');
      if (copyBtn) {
        copyBtn.addEventListener('click', () => {
          copyToClipboard(rawText, copyBtn);
        });
      }
    });
  }

  function copyToClipboard(text, btn) {
    const finish = () => {
      const original = btn.dataset.label || btn.textContent;
      btn.dataset.label = original;
      btn.textContent = 'Copied';
      btn.classList.add('copied');
      window.clearTimeout(btn._copyTimer);
      btn._copyTimer = window.setTimeout(() => {
        btn.textContent = original;
        btn.classList.remove('copied');
      }, 1800);
    };

    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(text).then(finish).catch(() => fallbackCopy(text, finish));
    } else {
      fallbackCopy(text, finish);
    }
  }

  function fallbackCopy(text, cb) {
    const ta = document.createElement('textarea');
    ta.value = text;
    ta.setAttribute('readonly', '');
    ta.style.position = 'fixed';
    ta.style.opacity = '0';
    document.body.appendChild(ta);
    ta.select();
    try {
      document.execCommand('copy');
      cb();
    } catch (_) {
      // Ignore if copy is blocked
    }
    document.body.removeChild(ta);
  }

  /* ===== 4. CLICK-TO-ZOOM LIGHTBOX ===== */
  function initLightbox() {
    const lightbox = document.getElementById('lightbox');
    if (!lightbox) return;

    const imgEl = document.getElementById('lightbox-img');
    const titleEl = document.getElementById('lightbox-title');
    const captionEl = document.getElementById('lightbox-caption');
    const counterEl = document.getElementById('lightbox-counter');
    const prevBtn = document.getElementById('lightbox-prev');
    const nextBtn = document.getElementById('lightbox-next');
    const closeBtn = document.getElementById('lightbox-close');

    const triggers = Array.from(document.querySelectorAll('[data-lightbox-src]'));
    if (triggers.length === 0) return;

    let currentIndex = 0;
    let lastFocused = null;

    function renderSlide(idx) {
      currentIndex = (idx + triggers.length) % triggers.length;
      const el = triggers[currentIndex];
      const src = el.getAttribute('data-lightbox-src') || '';
      const title = el.getAttribute('data-lightbox-title') || 'ClearNC Studio Screenshot';
      const caption = el.getAttribute('data-lightbox-caption') || '';

      imgEl.src = src;
      imgEl.alt = title;
      titleEl.textContent = title;
      captionEl.textContent = caption;
      counterEl.textContent = (currentIndex + 1) + ' / ' + triggers.length;
    }

    function openLightbox(idx, triggerEl) {
      lastFocused = triggerEl || document.activeElement;
      renderSlide(idx);
      lightbox.classList.add('open');
      lightbox.setAttribute('aria-hidden', 'false');
      document.body.style.overflow = 'hidden';
      if (closeBtn) closeBtn.focus();
    }

    function closeLightbox() {
      lightbox.classList.remove('open');
      lightbox.setAttribute('aria-hidden', 'true');
      document.body.style.overflow = '';
      if (lastFocused && typeof lastFocused.focus === 'function') {
        lastFocused.focus();
      }
    }

    triggers.forEach((el, idx) => {
      el.addEventListener('click', () => openLightbox(idx, el));
    });

    if (prevBtn) prevBtn.addEventListener('click', () => renderSlide(currentIndex - 1));
    if (nextBtn) nextBtn.addEventListener('click', () => renderSlide(currentIndex + 1));
    if (closeBtn) closeBtn.addEventListener('click', closeLightbox);

    lightbox.addEventListener('click', (evt) => {
      if (evt.target === lightbox) closeLightbox();
    });

    document.addEventListener('keydown', (evt) => {
      if (!lightbox.classList.contains('open')) return;
      if (evt.key === 'Escape') {
        closeLightbox();
      } else if (evt.key === 'ArrowLeft') {
        renderSlide(currentIndex - 1);
      } else if (evt.key === 'ArrowRight') {
        renderSlide(currentIndex + 1);
      }
    });
  }

  /* ===== 5. TUTORIAL SCROLL-SPY & PROGRESS ===== */
  function initTutorialScrollSpy() {
    const lessons = Array.from(document.querySelectorAll('.lesson-card[id]'));
    const tocLinks = Array.from(document.querySelectorAll('.toc-link[data-lesson]'));
    const progressFill = document.getElementById('tutorial-progress');
    const progressLabel = document.getElementById('tutorial-step-label');

    if (lessons.length === 0 || tocLinks.length === 0) return;

    function setActive(lessonId) {
      const index = lessons.findIndex((el) => el.id === lessonId);
      const safeIndex = index >= 0 ? index : 0;

      tocLinks.forEach((link) => {
        const active = link.getAttribute('data-lesson') === lessons[safeIndex].id;
        link.classList.toggle('active', active);
        if (active) link.setAttribute('aria-current', 'step');
        else link.removeAttribute('aria-current');
      });

      const pct = Math.round(((safeIndex + 1) / lessons.length) * 100);
      if (progressFill) progressFill.style.width = pct + '%';
      if (progressLabel) progressLabel.textContent = (safeIndex + 1) + ' / ' + lessons.length;
    }

    function updateFromScroll() {
      const offset = 150;
      let activeId = lessons[0].id;
      for (const lesson of lessons) {
        const rect = lesson.getBoundingClientRect();
        if (rect.top <= offset) {
          activeId = lesson.id;
        }
      }
      setActive(activeId);
    }

    let ticking = false;
    window.addEventListener(
      'scroll',
      () => {
        if (ticking) return;
        ticking = true;
        window.requestAnimationFrame(() => {
          updateFromScroll();
          ticking = false;
        });
      },
      { passive: true }
    );

    tocLinks.forEach((link) => {
      link.addEventListener('click', () => {
        const target = link.getAttribute('data-lesson');
        if (target) setActive(target);
      });
    });

    updateFromScroll();
  }

  /* ===== 6. CHANGELOG CATEGORY FILTERS ===== */
  function initChangelogFilters() {
    const filterButtons = Array.from(document.querySelectorAll('.filter-pill[data-filter]'));
    const entries = Array.from(document.querySelectorAll('.release-entry[data-categories]'));
    const countEl = document.getElementById('changelog-count');
    const emptyEl = document.getElementById('changelog-empty');

    if (filterButtons.length === 0 || entries.length === 0) return;

    function applyFilter(category) {
      let visibleCount = 0;

      entries.forEach((entry) => {
        const cats = (entry.getAttribute('data-categories') || '')
          .split(/\s+/)
          .filter(Boolean);
        const show = category === 'all' || cats.includes(category);
        entry.hidden = !show;
        if (show) visibleCount += 1;
      });

      filterButtons.forEach((btn) => {
        const isActive = btn.getAttribute('data-filter') === category;
        btn.classList.toggle('active', isActive);
        btn.setAttribute('aria-pressed', String(isActive));
      });

      if (countEl) {
        countEl.textContent = 'Showing ' + visibleCount + ' of ' + entries.length + ' releases';
      }
      if (emptyEl) {
        emptyEl.hidden = visibleCount > 0;
      }
    }

    filterButtons.forEach((btn) => {
      btn.addEventListener('click', () => {
        const cat = btn.getAttribute('data-filter') || 'all';
        applyFilter(cat);
        flashIn(entries.filter((entry) => !entry.hidden));
      });
    });

    applyFilter('all');
  }

  /* ===== 7. MOTION ===== */
  // Decoration only: without JavaScript, or with reduced motion, every page is whole and still.
  const prefersReduced = window.matchMedia('(prefers-reduced-motion: reduce)');
  const motionOK = () => !prefersReduced.matches;

  // Below the fold, sections draw their rule and their contents rise as they come into view, a
  // row's cells one after another. What is in view on load is left as it is.
  function initReveal() {
    if (!motionOK() || !('IntersectionObserver' in window)) return;
    const fold = window.innerHeight * 0.94;
    const below = (el) => el.getBoundingClientRect().top > fold;
    const io = new IntersectionObserver((entries) => {
      entries.forEach((entry) => {
        if (!entry.isIntersecting) return;
        entry.target.classList.add('is-in');
        io.unobserve(entry.target);
      });
    }, { rootMargin: '0px 0px -6% 0px', threshold: 0.04 });
    const watch = (el, cls) => {
      if (!below(el)) return;
      el.classList.add(cls);
      io.observe(el);
    };

    rootEl.classList.add('motion');
    document.querySelectorAll('.section-header').forEach((head) => {
      Array.from(head.children).forEach((el, i) => el.style.setProperty('--i', i));
    });
    document.querySelectorAll('.compare-grid, .problems-grid, .gallery-grid, .lesson-index, .controllers-grid, .examples-grid').forEach((grid) => {
      let top = null;
      let k = 0;
      Array.from(grid.children).forEach((el) => {
        if (el.offsetTop !== top) { top = el.offsetTop; k = 0; }
        el.style.setProperty('--i', Math.min(k++, 5));
      });
    });
    document.querySelectorAll('.section-header > *, .problems-title, .section-actions, .footer-cta-band > *, .lesson-card, .release-entry, '
      + '.compare-grid > *, .problems-grid > *, .gallery-grid > *, .lesson-index > *, .controllers-grid > *, .examples-grid > *')
      .forEach((el) => watch(el, 'reveal'));
    document.querySelectorAll('main .section, .changelog-section, .site-footer').forEach((el) => watch(el, 'rule-draw'));
  }

  // Figures count up the first time they are seen, odometer style.
  function initCounters() {
    const els = Array.from(document.querySelectorAll('.count[data-to]'));
    if (!els.length || !motionOK() || !('IntersectionObserver' in window)) return;
    const run = (el) => {
      const to = Number(el.getAttribute('data-to')) || 0;
      const digits = String(to).length;
      const start = performance.now();
      const tick = (now) => {
        const t = Math.min(1, (now - start) / 1200);
        el.textContent = String(Math.round(to * (1 - Math.pow(1 - t, 3)))).padStart(digits, '0');
        if (t < 1) requestAnimationFrame(tick);
      };
      requestAnimationFrame(tick);
    };
    const io = new IntersectionObserver((entries) => {
      entries.forEach((entry) => {
        if (!entry.isIntersecting) return;
        io.unobserve(entry.target);
        run(entry.target);
      });
    }, { threshold: 1 });
    els.forEach((el) => {
      if (el.getBoundingClientRect().top < window.innerHeight) return;
      el.textContent = '0'.repeat(el.textContent.length);
      io.observe(el);
    });
  }

  // Screenshots lean towards a mouse pointer, lit where it is.
  function initTilt() {
    if (!motionOK()) return;
    document.querySelectorAll('.gallery-media').forEach((el) => {
      let frame = 0;
      el.addEventListener('pointermove', (evt) => {
        if (evt.pointerType !== 'mouse') return;
        const r = el.getBoundingClientRect();
        const x = (evt.clientX - r.left) / r.width;
        const y = (evt.clientY - r.top) / r.height;
        cancelAnimationFrame(frame);
        frame = requestAnimationFrame(() => {
          el.classList.add('is-tilting');
          el.style.setProperty('--rx', ((0.5 - y) * 6).toFixed(2) + 'deg');
          el.style.setProperty('--ry', ((x - 0.5) * 8).toFixed(2) + 'deg');
          el.style.setProperty('--mx', (x * 100).toFixed(1) + '%');
          el.style.setProperty('--my', (y * 100).toFixed(1) + '%');
        });
      });
      el.addEventListener('pointerleave', () => {
        cancelAnimationFrame(frame);
        el.classList.remove('is-tilting');
        el.style.setProperty('--rx', '0deg');
        el.style.setProperty('--ry', '0deg');
      });
    });
  }

  // On wide screens a marker rides the left rail, carrying the number of the section in view.
  function initRailMarker() {
    const sections = Array.from(document.querySelectorAll('main .section')).filter((s) => s.querySelector('.section-kicker'));
    if (sections.length < 2) return;
    const marker = document.createElement('div');
    marker.className = 'rail-marker';
    marker.setAttribute('aria-hidden', 'true');
    marker.innerHTML = '<span class="rail-marker-num"></span>';
    document.body.appendChild(marker);
    const num = marker.firstChild;
    const header = document.querySelector('.site-header');
    let shown = -1;
    let queued = false;
    const update = () => {
      queued = false;
      const head = header ? header.offsetHeight : 0;
      const max = Math.max(1, document.documentElement.scrollHeight - window.innerHeight);
      const progress = Math.min(1, Math.max(0, window.scrollY / max));
      const travel = window.innerHeight - head - 32 - marker.offsetHeight;
      marker.style.transform = 'translateY(' + Math.round(head + 16 + progress * Math.max(0, travel)) + 'px)';
      let current = -1;
      sections.forEach((s, i) => {
        if (s.getBoundingClientRect().top < window.innerHeight * 0.45) current = i;
      });
      marker.classList.toggle('is-on', current >= 0);
      if (current < 0 || current === shown) return;
      shown = current;
      num.textContent = String(current + 1).padStart(2, '0');
      if (motionOK()) {
        num.classList.remove('flip');
        void num.offsetWidth;
        num.classList.add('flip');
      }
    };
    const queue = () => {
      if (queued) return;
      queued = true;
      requestAnimationFrame(update);
    };
    window.addEventListener('scroll', queue, { passive: true });
    window.addEventListener('resize', queue);
    update();
  }

  // The theme toggle repaints the page in a circle that opens from the button.
  function switchTheme(next, fromEl) {
    rootEl.classList.add('theme-anim');
    if (!document.startViewTransition || !motionOK() || !fromEl) {
      applyTheme(next);
      return;
    }
    const r = fromEl.getBoundingClientRect();
    const x = r.left + r.width / 2;
    const y = r.top + r.height / 2;
    const end = Math.hypot(Math.max(x, window.innerWidth - x), Math.max(y, window.innerHeight - y));
    const transition = document.startViewTransition(() => applyTheme(next));
    transition.ready.then(() => {
      rootEl.animate(
        { clipPath: ['circle(0px at ' + x + 'px ' + y + 'px)', 'circle(' + end + 'px at ' + x + 'px ' + y + 'px)'] },
        { duration: 650, easing: 'cubic-bezier(0.2, 0.7, 0.1, 1)', pseudoElement: '::view-transition-new(root)' }
      );
    }).catch(() => {});
  }

  // Filtered changelog entries settle in one after another.
  function flashIn(els) {
    if (!motionOK() || !Element.prototype.animate) return;
    els.slice(0, 8).forEach((el, i) => {
      el.animate(
        [{ opacity: 0, transform: 'translateY(10px)' }, { opacity: 1, transform: 'none' }],
        { duration: 420, delay: i * 45, easing: 'cubic-bezier(0.2, 0.7, 0.1, 1)', fill: 'backwards' }
      );
    });
  }

  function initMotion() {
    initReveal();
    initCounters();
    initTilt();
    initRailMarker();
  }

  /* ===== BOOTSTRAP ===== */
  document.addEventListener('DOMContentLoaded', () => {
    initTheme();
    initMobileMenu();
    initCodeBlocks();
    initLightbox();
    initTutorialScrollSpy();
    initChangelogFilters();
    initMotion();
  });
})();
