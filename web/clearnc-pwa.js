/**
 * ClearNC Studio PWA & Native Mobile Bridge Helper (Zero External Dependencies)
 *
 * Handles:
 *  - Service Worker registration (skipped cleanly inside native Capacitor WebView)
 *  - `beforeinstallprompt` + `appinstalled` lifecycle & iOS Safari 2-step Install Guide modal
 *  - Automatic `[data-m-install-app]` wiring across Document and `<clearnc-studio>` Shadow DOM
 *  - Live `<meta name="theme-color">` and iOS status-bar style synchronization on theme toggles
 *  - Non-blocking "Update Ready · Reload" bottom toast for atomic SW upgrades
 *  - Standalone-mode external link escape hatch for `./index.html`, `./changelog.html`, `./tutorial.html`
 *  - Web File Handling API (`window.launchQueue`) for opening `.cnc` files directly in Studio
 */
(function () {
  'use strict';

  if (typeof window === 'undefined' || typeof document === 'undefined') return;

  const THEME_DARK_COLOR = '#0b1120';
  const THEME_LIGHT_COLOR = '#fbfbfa';

  /** @type {any} */
  let deferredPrompt = null;
  /** @type {ServiceWorker | null} */
  let waitingWorker = null;
  let updateReadyWithoutWaiting = false;
  let userRequestedReload = false;
  let reloadingForUpdate = false;
  let installedThisSession = false;
  let promptInFlight = false;

  /** @type {WeakSet<Element>} */
  const wiredInstallButtons = new WeakSet();
  /** @type {WeakSet<Node>} */
  const observedRoots = new WeakSet();
  /** @type {WeakSet<Node>} */
  const standaloneLinkRoots = new WeakSet();

  function isNativeCapacitor() {
    try {
      return Boolean(
        window.Capacitor &&
          typeof window.Capacitor.isNativePlatform === 'function' &&
          window.Capacitor.isNativePlatform()
      );
    } catch (_err) {
      return false;
    }
  }

  function isStandalone() {
    if (isNativeCapacitor()) return true;
    try {
      if (window.matchMedia && window.matchMedia('(display-mode: standalone)').matches) {
        return true;
      }
    } catch (_err) {
      /* ignore */
    }
    if (window.navigator && window.navigator.standalone === true) return true;
    return false;
  }

  function isIosDevice() {
    const ua = (navigator.userAgent || '').toString();
    const isLegacyIos = /iPad|iPhone|iPod/.test(ua);
    const isIpadOs = navigator.platform === 'MacIntel' && Number(navigator.maxTouchPoints || 0) > 1;
    return isLegacyIos || isIpadOs;
  }

  function isIosSafari() {
    if (!isIosDevice()) return false;
    const ua = (navigator.userAgent || '').toString();
    const isNonSafariIos = /CriOS|FxiOS|EdgiOS|OPiOS|DuckDuckGo|GSA\//i.test(ua);
    return !isNonSafariIos && /Safari/i.test(ua);
  }

  function canShowInstall() {
    if (isStandalone() || installedThisSession) return false;
    return Boolean(deferredPrompt) || isIosSafari();
  }

  /* ===== THEME COLOR & STATUS BAR SYNC ===== */

  function detectCurrentTheme() {
    const studioEl = document.querySelector('clearnc-studio');
    const shadowRootEl = studioEl && studioEl.shadowRoot
      ? studioEl.shadowRoot.querySelector('.studio-root')
      : null;
    const studioTheme =
      (shadowRootEl && shadowRootEl.getAttribute('data-theme')) ||
      document.documentElement.getAttribute('data-theme');
    if (studioTheme === 'light' || studioTheme === 'dark') return studioTheme;
    try {
      const saved =
        localStorage.getItem('clearnc-studio-theme') ||
        localStorage.getItem('clearnc-landing-theme');
      if (saved === 'light' || saved === 'dark') return saved;
    } catch (_err) {
      /* ignore */
    }
    return 'dark';
  }

  function syncThemeColor(theme) {
    const resolved = theme === 'light' ? 'light' : 'dark';
    const color = resolved === 'light' ? THEME_LIGHT_COLOR : THEME_DARK_COLOR;
    const appleStatusStyle = resolved === 'light' ? 'default' : 'black-translucent';

    const existingThemeMetas = Array.from(document.querySelectorAll('meta[name="theme-color"]'));
    if (existingThemeMetas.length === 0) {
      const meta = document.createElement('meta');
      meta.setAttribute('name', 'theme-color');
      meta.setAttribute('content', color);
      document.head.appendChild(meta);
    } else {
      // Keep the primary theme-color tag unconditional so manual theme toggles override prefers-color-scheme.
      const primary = existingThemeMetas[0];
      primary.removeAttribute('media');
      primary.setAttribute('content', color);
      for (let i = 1; i < existingThemeMetas.length; i += 1) {
        existingThemeMetas[i].setAttribute('content', color);
      }
    }

    let appleMeta = document.querySelector('meta[name="apple-mobile-web-app-status-bar-style"]');
    if (!appleMeta) {
      appleMeta = document.createElement('meta');
      appleMeta.setAttribute('name', 'apple-mobile-web-app-status-bar-style');
      document.head.appendChild(appleMeta);
    }
    appleMeta.setAttribute('content', appleStatusStyle);

    // Optional native Capacitor StatusBar sync
    try {
      const statusBar = window.Capacitor && window.Capacitor.Plugins && window.Capacitor.Plugins.StatusBar;
      if (statusBar) {
        if (typeof statusBar.setBackgroundColor === 'function') {
          statusBar.setBackgroundColor({ color }).catch(() => {});
        }
        if (typeof statusBar.setStyle === 'function') {
          statusBar.setStyle({ style: resolved === 'light' ? 'LIGHT' : 'DARK' }).catch(() => {});
        }
      }
    } catch (_err) {
      /* ignore */
    }
  }

  /* ===== INSTALL MODAL (iOS 2-STEP GUIDE & FALLBACK INSTRUCTIONS) ===== */

  function removeExistingModal() {
    const prev = document.getElementById('clearnc-pwa-install-modal');
    if (prev) prev.remove();
  }

  function showInstallGuideModal(mode) {
    removeExistingModal();
    const isLight = detectCurrentTheme() === 'light';
    const surfaceBg = isLight ? '#ffffff' : '#111827';
    const cardBorder = isLight ? 'rgba(15, 23, 42, 0.14)' : 'rgba(148, 163, 184, 0.22)';
    const textPrimary = isLight ? '#0f172a' : '#f1f5f9';
    const textMuted = isLight ? '#475569' : '#94a3b8';
    const stepBg = isLight ? '#f8fafc' : '#0b1120';

    const isIosMode = mode === 'ios';
    const title = isIosMode ? 'Install ClearNC on Home Screen' : 'Install ClearNC Studio';
    const subtitle = isIosMode
      ? 'Run 100% full-screen with zero Safari address bar and full offline shop-floor WASM support.'
      : 'Install ClearNC Studio as a standalone app for full-screen, offline shop-floor use.';

    const stepsHtml = isIosMode
      ? `
        <div class="cnc-pwa-step">
          <span class="cnc-pwa-step-num">1</span>
          <div>
            <strong>Tap Share <span aria-hidden="true" style="display:inline-block;padding:0 5px;border:1px solid ${cardBorder};border-radius:6px;font-weight:700;">&#x238B;</span> at the bottom of Safari</strong>
            <div class="cnc-pwa-step-desc">Look for the square-with-arrow Share icon in Safari's toolbar.</div>
          </div>
        </div>
        <div class="cnc-pwa-step">
          <span class="cnc-pwa-step-num">2</span>
          <div>
            <strong>Tap &ldquo;Add to Home Screen&rdquo; &rarr; Add</strong>
            <div class="cnc-pwa-step-desc">ClearNC Studio launches full-screen offline directly from your Home Screen.</div>
          </div>
        </div>
      `
      : `
        <div class="cnc-pwa-step">
          <span class="cnc-pwa-step-num">1</span>
          <div>
            <strong>Open your browser menu</strong>
            <div class="cnc-pwa-step-desc">Tap the browser menu (&#x22EE; / &#x22EF;) or the Install icon in the address bar.</div>
          </div>
        </div>
        <div class="cnc-pwa-step">
          <span class="cnc-pwa-step-num">2</span>
          <div>
            <strong>Choose &ldquo;Install App&rdquo; or &ldquo;Add to Home screen&rdquo;</strong>
            <div class="cnc-pwa-step-desc">Opens full-screen with no browser chrome and works 100% offline.</div>
          </div>
        </div>
      `;

    const backdrop = document.createElement('div');
    backdrop.id = 'clearnc-pwa-install-modal';
    backdrop.setAttribute('role', 'dialog');
    backdrop.setAttribute('aria-modal', 'true');
    backdrop.setAttribute('aria-label', title);
    backdrop.style.cssText = [
      'position:fixed',
      'inset:0',
      'z-index:2147483000',
      'display:flex',
      'align-items:flex-end',
      'justify-content:center',
      'padding:16px 16px max(16px, env(safe-area-inset-bottom)) 16px',
      'background:rgba(2, 6, 23, 0.68)',
      'backdrop-filter:blur(6px)',
      '-webkit-backdrop-filter:blur(6px)',
      'font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Helvetica,Arial,sans-serif',
    ].join(';');

    backdrop.innerHTML = `
      <style>
        #clearnc-pwa-install-modal .cnc-pwa-sheet {
          width: 100%;
          max-width: 420px;
          background: ${surfaceBg};
          color: ${textPrimary};
          border: 1px solid ${cardBorder};
          border-radius: 18px;
          padding: 20px;
          box-shadow: 0 24px 64px rgba(0, 0, 0, 0.45);
          box-sizing: border-box;
        }
        #clearnc-pwa-install-modal .cnc-pwa-head {
          display: flex;
          align-items: center;
          justify-content: space-between;
          gap: 12px;
          margin-bottom: 8px;
        }
        #clearnc-pwa-install-modal .cnc-pwa-title {
          margin: 0;
          font-size: 16px;
          font-weight: 700;
          letter-spacing: -0.01em;
        }
        #clearnc-pwa-install-modal .cnc-pwa-close {
          background: transparent;
          border: 1px solid ${cardBorder};
          color: ${textMuted};
          border-radius: 8px;
          width: 32px;
          height: 32px;
          font-size: 18px;
          line-height: 1;
          cursor: pointer;
          display: inline-flex;
          align-items: center;
          justify-content: center;
        }
        #clearnc-pwa-install-modal .cnc-pwa-sub {
          margin: 0 0 14px 0;
          font-size: 13px;
          line-height: 1.45;
          color: ${textMuted};
        }
        #clearnc-pwa-install-modal .cnc-pwa-steps {
          display: flex;
          flex-direction: column;
          gap: 10px;
          margin-bottom: 16px;
        }
        #clearnc-pwa-install-modal .cnc-pwa-step {
          display: flex;
          align-items: flex-start;
          gap: 12px;
          padding: 12px;
          border-radius: 12px;
          background: ${stepBg};
          border: 1px solid ${cardBorder};
          font-size: 13px;
          line-height: 1.4;
        }
        #clearnc-pwa-install-modal .cnc-pwa-step-num {
          flex: 0 0 24px;
          width: 24px;
          height: 24px;
          border-radius: 999px;
          background: #4cc283;
          color: #062116;
          font-weight: 800;
          font-size: 12px;
          display: inline-flex;
          align-items: center;
          justify-content: center;
          margin-top: 1px;
        }
        #clearnc-pwa-install-modal .cnc-pwa-step-desc {
          margin-top: 3px;
          font-size: 12px;
          color: ${textMuted};
        }
        #clearnc-pwa-install-modal .cnc-pwa-done {
          width: 100%;
          padding: 11px 14px;
          border-radius: 10px;
          border: none;
          background: #4cc283;
          color: #062116;
          font-size: 14px;
          font-weight: 700;
          cursor: pointer;
        }
      </style>
      <div class="cnc-pwa-sheet">
        <div class="cnc-pwa-head">
          <h2 class="cnc-pwa-title">${title}</h2>
          <button type="button" class="cnc-pwa-close" data-pwa-close aria-label="Close">&times;</button>
        </div>
        <p class="cnc-pwa-sub">${subtitle}</p>
        <div class="cnc-pwa-steps">${stepsHtml}</div>
        <button type="button" class="cnc-pwa-done" data-pwa-close>Got it</button>
      </div>
    `;

    const close = () => {
      document.removeEventListener('keydown', onKeyDown);
      backdrop.remove();
    };
    const onKeyDown = (ev) => {
      if (ev.key === 'Escape') close();
    };

    backdrop.addEventListener('click', (ev) => {
      if (ev.target === backdrop || (ev.target instanceof Element && ev.target.closest('[data-pwa-close]'))) {
        close();
      }
    });
    document.addEventListener('keydown', onKeyDown);
    document.body.appendChild(backdrop);
  }

  async function promptInstall() {
    if (isStandalone()) {
      return { outcome: 'already-installed' };
    }
    if (promptInFlight) {
      return { outcome: 'in-flight' };
    }
    if (deferredPrompt && typeof deferredPrompt.prompt === 'function') {
      const promptEvent = deferredPrompt;
      deferredPrompt = null;
      promptInFlight = true;
      try {
        await promptEvent.prompt();
        const choice = await promptEvent.userChoice;
        if (choice && choice.outcome === 'accepted') {
          installedThisSession = true;
        }
        refreshInstallButtons();
        dispatchPwaChange();
        return choice || { outcome: 'dismissed' };
      } catch (_err) {
        refreshInstallButtons();
        return { outcome: 'error' };
      } finally {
        promptInFlight = false;
      }
    }
    if (isIosDevice()) {
      showInstallGuideModal('ios');
      return { outcome: 'ios-guide' };
    }
    showInstallGuideModal('browser');
    return { outcome: 'browser-guide' };
  }

  /* ===== AUTO-MANAGEMENT OF [data-m-install-app] BUTTONS ===== */

  function collectInstallButtons() {
    const results = new Set();
    document.querySelectorAll('[data-m-install-app]').forEach((el) => results.add(el));
    const studioEl = document.querySelector('clearnc-studio');
    if (studioEl && studioEl.shadowRoot) {
      studioEl.shadowRoot.querySelectorAll('[data-m-install-app]').forEach((el) => results.add(el));
    }
    return Array.from(results);
  }

  function refreshInstallButtons() {
    const visible = canShowInstall();
    const buttons = collectInstallButtons();
    for (const el of buttons) {
      if (el instanceof HTMLElement) {
        el.hidden = !visible;
        el.style.display = visible ? '' : 'none';
      }
      if (!wiredInstallButtons.has(el)) {
        wiredInstallButtons.add(el);
        if (el instanceof HTMLElement) {
          el.dataset.pwaClickWired = '1';
        }
        el.addEventListener('click', (ev) => {
          ev.preventDefault();
          promptInstall();
        });
      }
    }
  }

  function dispatchPwaChange() {
    const detail = {
      standalone: isStandalone(),
      canShowInstall: canShowInstall(),
      hasUpdate: Boolean(waitingWorker) || updateReadyWithoutWaiting,
    };
    try {
      window.dispatchEvent(new CustomEvent('clearnc:pwa-change', { detail }));
      window.dispatchEvent(new CustomEvent('clearnc-pwa-change', { detail }));
    } catch (_err) {
      /* ignore */
    }
  }

  /* ===== NON-BLOCKING "UPDATE READY · RELOAD" TOAST ===== */

  function applyUpdate() {
    userRequestedReload = true;
    if (
      waitingWorker &&
      waitingWorker.state === 'installed' &&
      navigator.serviceWorker.controller !== waitingWorker
    ) {
      try {
        waitingWorker.postMessage({ type: 'SKIP_WAITING' });
        return true;
      } catch (_err) {
        // Fall through to direct reload if worker messaging fails
      }
    }
    if (
      updateReadyWithoutWaiting ||
      (waitingWorker &&
        (waitingWorker.state === 'activated' ||
          waitingWorker.state === 'activating' ||
          navigator.serviceWorker.controller === waitingWorker))
    ) {
      if (!reloadingForUpdate) {
        reloadingForUpdate = true;
        window.location.reload();
      }
      return true;
    }
    return false;
  }

  function showUpdateToast(worker) {
    if (worker && worker.state === 'installed') {
      waitingWorker = worker;
    } else {
      waitingWorker = null;
      updateReadyWithoutWaiting = true;
    }
    dispatchPwaChange();

    const existing = document.getElementById('clearnc-pwa-update-toast');
    if (existing) return;

    const toast = document.createElement('div');
    toast.id = 'clearnc-pwa-update-toast';
    toast.setAttribute('role', 'status');
    toast.setAttribute('aria-live', 'polite');
    toast.style.cssText = [
      'position:fixed',
      'left:50%',
      'bottom:max(18px, calc(env(safe-area-inset-bottom) + 12px))',
      'transform:translateX(-50%)',
      'z-index:2147482900',
      'display:flex',
      'align-items:center',
      'gap:10px',
      'padding:10px 14px',
      'border-radius:999px',
      'background:#0f172a',
      'color:#f8fafc',
      'border:1px solid rgba(76, 194, 131, 0.45)',
      'box-shadow:0 12px 32px rgba(0, 0, 0, 0.42)',
      'font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Helvetica,Arial,sans-serif',
      'font-size:13px',
      'font-weight:600',
      'white-space:nowrap',
    ].join(';');

    const label = document.createElement('span');
    label.textContent = 'Update Ready';

    const dot = document.createElement('span');
    dot.setAttribute('aria-hidden', 'true');
    dot.textContent = '·';
    dot.style.opacity = '0.55';

    const reloadBtn = document.createElement('button');
    reloadBtn.type = 'button';
    reloadBtn.textContent = 'Reload';
    reloadBtn.style.cssText = [
      'border:none',
      'border-radius:999px',
      'padding:5px 12px',
      'background:#4cc283',
      'color:#062116',
      'font-size:12px',
      'font-weight:700',
      'cursor:pointer',
    ].join(';');
    reloadBtn.addEventListener('click', () => {
      reloadBtn.disabled = true;
      reloadBtn.textContent = 'Updating...';
      applyUpdate();
    });

    const dismissBtn = document.createElement('button');
    dismissBtn.type = 'button';
    dismissBtn.setAttribute('aria-label', 'Dismiss update notification');
    dismissBtn.textContent = '×';
    dismissBtn.style.cssText = [
      'border:none',
      'background:transparent',
      'color:#94a3b8',
      'font-size:16px',
      'line-height:1',
      'cursor:pointer',
      'padding:0 2px',
    ].join(';');
    dismissBtn.addEventListener('click', () => toast.remove());

    toast.append(label, dot, reloadBtn, dismissBtn);
    document.body.appendChild(toast);
  }

  /* ===== SERVICE WORKER REGISTRATION ===== */

  function registerServiceWorker() {
    if (isNativeCapacitor()) return;
    if (!('serviceWorker' in navigator)) return;
    if (window.location.protocol !== 'https:' && window.location.protocol !== 'http:') return;

    const hadInitialController = Boolean(navigator.serviceWorker.controller);

    navigator.serviceWorker.addEventListener('controllerchange', () => {
      if (!hadInitialController) return;
      if (userRequestedReload) {
        if (reloadingForUpdate) return;
        reloadingForUpdate = true;
        window.location.reload();
      } else {
        // New SW activated cleanly via skipWaiting(); notify active tab without discarding edits.
        showUpdateToast(null);
      }
    });

    const doRegister = () => {
      navigator.serviceWorker
        .register('./sw.js', { scope: './', updateViaCache: 'none' })
        .then((registration) => {
          if (registration.waiting && navigator.serviceWorker.controller) {
            showUpdateToast(registration.waiting);
          }

          registration.addEventListener('updatefound', () => {
            const installing = registration.installing;
            if (!installing) return;
            installing.addEventListener('statechange', () => {
              if (installing.state === 'installed' && navigator.serviceWorker.controller) {
                showUpdateToast(installing);
              }
            });
          });

          // Automatically re-check for fresh releases when the user returns to this tab or regains network.
          let lastUpdateCheck = Date.now();
          const checkForUpdate = () => {
            const now = Date.now();
            if (now - lastUpdateCheck < 60000) return;
            lastUpdateCheck = now;
            registration.update().catch(() => {});
          };
          document.addEventListener('visibilitychange', () => {
            if (document.visibilityState === 'visible') checkForUpdate();
          });
          window.addEventListener('online', checkForUpdate);
        })
        .catch(() => {
          // Non-fatal on restricted origins or private browsing
        });
    };

    if (document.readyState === 'complete') {
      doRegister();
    } else {
      window.addEventListener('load', doRegister, { once: true });
    }
  }

  /* ===== STANDALONE EXTERNAL-LINK ESCAPE HATCH ===== */

  function isTrapDocHref(href) {
    if (!href) return false;
    try {
      const resolved = new URL(href, window.location.href);
      if (resolved.origin !== window.location.origin) return false;
      const path = resolved.pathname.toLowerCase();
      return (
        path.endsWith('/index.html') ||
        path.endsWith('/changelog.html') ||
        path.endsWith('/tutorial.html')
      );
    } catch (_err) {
      return false;
    }
  }

  function handleStandaloneLinkClick(ev) {
    if (!isStandalone()) return;
    if (ev.defaultPrevented || ev.button !== 0 || ev.metaKey || ev.ctrlKey || ev.shiftKey || ev.altKey) {
      return;
    }
    const path = typeof ev.composedPath === 'function' ? ev.composedPath() : [ev.target];
    let anchor = null;
    for (const node of path) {
      if (node && node.tagName === 'A' && typeof node.getAttribute === 'function') {
        anchor = node;
        break;
      }
    }
    if (!anchor) return;
    const rawHref = anchor.getAttribute('href');
    if (!isTrapDocHref(rawHref)) return;

    anchor.setAttribute('target', '_blank');
    anchor.setAttribute('rel', 'noopener noreferrer');
  }

  function attachStandaloneLinkGuard(root) {
    if (!root || standaloneLinkRoots.has(root)) return;
    standaloneLinkRoots.add(root);
    root.addEventListener('click', handleStandaloneLinkClick, true);
  }

  /* ===== WEB FILE HANDLING API (launchQueue) FOR .cnc FILES ===== */

  function openCncTextInStudio(filename, sourceText) {
    const applyToStudio = async () => {
      const studioEl = document.querySelector('clearnc-studio');
      if (!studioEl) return false;

      if (studioEl.workspace && typeof studioEl.workspace.createFile === 'function') {
        try {
          const cleanName = (filename || 'opened.cnc').replace(/\.cnc$/i, '') + '.cnc';
          const rec = await studioEl.workspace.createFile({
            name: cleanName,
            source: sourceText,
          });
          if (typeof studioEl.openWorkspaceFile === 'function' && rec && rec.id) {
            await studioEl.openWorkspaceFile(rec.id);
            return true;
          }
        } catch (_err) {
          // Fall back to direct setSource below
        }
      }

      if (typeof studioEl.setSource === 'function') {
        studioEl.setSource(sourceText, { compile: true });
        return true;
      }
      return false;
    };

    let attempts = 0;
    const tryApply = async () => {
      if (await applyToStudio()) return;
      attempts += 1;
      if (attempts < 40) {
        setTimeout(tryApply, 150);
      }
    };
    tryApply();
  }

  function setupFileHandling() {
    if (!('launchQueue' in window) || !window.launchQueue || typeof window.launchQueue.setConsumer !== 'function') {
      return;
    }
    window.launchQueue.setConsumer(async (launchParams) => {
      if (!launchParams || !Array.isArray(launchParams.files) || launchParams.files.length === 0) {
        return;
      }
      try {
        const handle = launchParams.files[0];
        if (!handle || typeof handle.getFile !== 'function') return;
        const file = await handle.getFile();
        const text = await file.text();
        openCncTextInStudio(file.name, text);
      } catch (_err) {
        // Ignore unreadable file handles
      }
    });
  }

  /* ===== DOM & SHADOW-DOM OBSERVATION ===== */

  function observeThemeAndButtons() {
    const docEl = document.documentElement;
    if (!observedRoots.has(docEl)) {
      observedRoots.add(docEl);
      const docObserver = new MutationObserver(() => {
        syncThemeColor(detectCurrentTheme());
        refreshInstallButtons();
      });
      docObserver.observe(docEl, {
        attributes: true,
        attributeFilter: ['data-theme'],
      });
    }

    const bindStudioShadow = () => {
      const studioEl = document.querySelector('clearnc-studio');
      if (!studioEl || !studioEl.shadowRoot) return false;
      const sr = studioEl.shadowRoot;
      attachStandaloneLinkGuard(sr);

      const studioRoot = sr.querySelector('.studio-root');
      if (studioRoot && !observedRoots.has(studioRoot)) {
        observedRoots.add(studioRoot);
        const rootObserver = new MutationObserver(() => {
          syncThemeColor(detectCurrentTheme());
        });
        rootObserver.observe(studioRoot, {
          attributes: true,
          attributeFilter: ['data-theme'],
        });
      }

      if (!observedRoots.has(sr)) {
        observedRoots.add(sr);
        const shadowObserver = new MutationObserver(() => {
          const innerRoot = sr.querySelector('.studio-root');
          if (innerRoot && !observedRoots.has(innerRoot)) {
            observedRoots.add(innerRoot);
            const innerObs = new MutationObserver(() => syncThemeColor(detectCurrentTheme()));
            innerObs.observe(innerRoot, { attributes: true, attributeFilter: ['data-theme'] });
          }
          syncThemeColor(detectCurrentTheme());
          refreshInstallButtons();
        });
        shadowObserver.observe(sr, { childList: true, subtree: true });
      }

      syncThemeColor(detectCurrentTheme());
      refreshInstallButtons();
      return Boolean(studioRoot);
    };

    if (!bindStudioShadow()) {
      let tries = 0;
      const poll = setInterval(() => {
        tries += 1;
        if (bindStudioShadow() || tries >= 40) {
          clearInterval(poll);
        }
      }, 100);
    }
  }

  /* ===== INSTALL EVENT LISTENERS ===== */

  window.addEventListener('beforeinstallprompt', (ev) => {
    ev.preventDefault();
    deferredPrompt = ev;
    refreshInstallButtons();
    dispatchPwaChange();
  });

  window.addEventListener('appinstalled', () => {
    deferredPrompt = null;
    installedThisSession = true;
    removeExistingModal();
    refreshInstallButtons();
    dispatchPwaChange();
  });

  if (window.matchMedia) {
    try {
      const mq = window.matchMedia('(display-mode: standalone)');
      const onChange = () => {
        refreshInstallButtons();
        dispatchPwaChange();
      };
      if (typeof mq.addEventListener === 'function') {
        mq.addEventListener('change', onChange);
      } else if (typeof mq.addListener === 'function') {
        mq.addListener(onChange);
      }
    } catch (_err) {
      /* ignore */
    }
  }

  /* ===== PUBLIC API ===== */

  window.clearncPwa = {
    isStandalone,
    isNative: isNativeCapacitor,
    isIosSafari,
    canShowInstall,
    promptInstall,
    syncThemeColor,
    refreshInstallButtons,
    applyUpdate,
  };

  /* ===== BOOT ===== */

  attachStandaloneLinkGuard(document);
  syncThemeColor(detectCurrentTheme());
  registerServiceWorker();
  setupFileHandling();

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', () => {
      observeThemeAndButtons();
      refreshInstallButtons();
    });
  } else {
    observeThemeAndButtons();
    refreshInstallButtons();
  }
})();
