/**
 * ClearNC Studio Offline-First Service Worker
 *
 * Version-locked precaching for 100% air-gapped shop-floor execution of the
 * ClearNC Rust WebAssembly compiler (`clearnc.wasm`) and Studio IDE.
 *
 * Release bump checklist:
 *   Keep `CLEARNC_CACHE_VERSION` in lockstep with `Cargo.toml` and `?v=...` query strings.
 */

const CLEARNC_CACHE_VERSION = '0.29.49';
const CACHE_PREFIX = 'clearnc-studio-v';
const CACHE_NAME = `${CACHE_PREFIX}${CLEARNC_CACHE_VERSION}`;

const CORE_STATIC_URLS = [
  './studio.html',
  './manifest.webmanifest',
  './clearnc-icon.svg',
  './icons/icon-192.png',
  './icons/icon-512.png',
  './icons/icon-maskable-192.png',
  './icons/icon-maskable-512.png',
  './icons/apple-touch-icon-180.png',
  './icons/favicon-32.png',
];

const VERSIONED_STUDIO_MODULES = [
  'clearnc-cad.js',
  'clearnc-certify.js',
  'clearnc-compiler-worker.js',
  'clearnc-context.js',
  'clearnc-dev-api.js',
  'clearnc-dropzone.js',
  'clearnc-editor.js',
  'clearnc-folding.js',
  'clearnc-health.js',
  'clearnc-hierarchy.js',
  'clearnc-highlighter.js',
  'clearnc-measure.js',
  'clearnc-mobile.js',
  'clearnc-orienter.js',
  'clearnc-pwa.js',
  'clearnc-review-submit.js',
  'clearnc-schema.js',
  'clearnc-step-diff.js',
  'clearnc-step-preview.js',
  'clearnc-step-provider.js',
  'clearnc-step-worker.js',
  'clearnc-studio.js',
  'clearnc-styles.js',
  'clearnc-team.js',
  'clearnc-tooling-ui.js',
  'clearnc-tooling.js',
  'clearnc-tools-viz.js',
  'clearnc-visualizer.js',
  'clearnc-wasm.js',
  'clearnc-workspace.js',
];

const VERSIONED_ASSET_URLS = [
  `./clearnc.wasm?v=${CLEARNC_CACHE_VERSION}`,
  ...VERSIONED_STUDIO_MODULES.map((file) => `./${file}?v=${CLEARNC_CACHE_VERSION}`),
];

const EXAMPLES_PRECACHE_URL = `./examples.json?v=${CLEARNC_CACHE_VERSION}`;
const PRECACHE_URLS = [...CORE_STATIC_URLS, ...VERSIONED_ASSET_URLS];

/**
 * Clone a Response with `X-ClearNC-Server` removed so offline cached `examples.json`
 * never tricks ClearNC Studio into assuming a live `clearnc serve` backend is attached.
 */
async function stripServerHeader(response) {
  if (!response) return response;
  const headers = new Headers(response.headers);
  headers.delete('X-ClearNC-Server');
  headers.delete('x-clearnc-server');
  const body = await response.clone().arrayBuffer();
  return new Response(body, {
    status: response.status,
    statusText: response.statusText,
    headers,
  });
}

function isExamplesRequest(url) {
  return url.pathname.endsWith('/examples.json');
}

function isBypassPath(pathname) {
  return (
    pathname.startsWith('/api/') ||
    pathname === '/api' ||
    pathname.startsWith('/auth/') ||
    pathname === '/auth' ||
    pathname.includes('/api/') ||
    pathname.includes('/auth/') ||
    pathname.endsWith('/sw.js')
  );
}

function isStudioNavigation(request, url) {
  if (request.mode === 'navigate') return true;
  return url.pathname.endsWith('.html');
}

function buildFreshNetworkRequest(request) {
  if (request.mode === 'navigate') {
    return new Request(request.url, {
      cache: 'no-cache',
      credentials: 'same-origin',
      redirect: 'manual',
    });
  }
  return new Request(request, { cache: 'no-cache' });
}

function isCacheFirstAsset(url) {
  const p = url.pathname;
  if (p.endsWith('.wasm')) return true;
  if (p.includes('/icons/') || p.endsWith('/clearnc-icon.svg')) return true;
  if (url.searchParams.has('v') && !isExamplesRequest(url)) return true;
  return false;
}

async function fetchWithTimeout(request, timeoutMs) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), timeoutMs);
  try {
    return await fetch(request, { signal: controller.signal });
  } finally {
    clearTimeout(timer);
  }
}

async function precacheResilient(cache, urls) {
  const requests = urls.map((url) =>
    url.includes('?v=') ? url : new Request(url, { cache: 'reload' })
  );
  try {
    await cache.addAll(requests);
    return;
  } catch (_bulkErr) {
    // Fall back to individual fetches so a single optional or transiently missing file
    // never aborts installation of the core Studio shell & WASM engine.
  }
  await Promise.allSettled(
    urls.map(async (url) => {
      try {
        const resp = await fetch(new Request(url, { cache: 'reload' }));
        if (resp && resp.ok) {
          await cache.put(url, resp);
        }
      } catch (_itemErr) {
        // Ignore individual optional fetch errors during resilient fallback
      }
    })
  );
}

async function precacheSanitizedExamples(cache) {
  try {
    const resp = await fetch(new Request(EXAMPLES_PRECACHE_URL, { cache: 'reload' }));
    if (resp && resp.ok) {
      const sanitized = await stripServerHeader(resp);
      await cache.put(EXAMPLES_PRECACHE_URL, sanitized);
    }
  } catch (_err) {
    // Non-fatal; will be cached on first online fetch
  }
}

self.addEventListener('install', (event) => {
  // Activate immediately after precaching so returning users get the newly deployed release
  // on their very next reload without an old SW lingering in `waiting` state.
  // clearnc-pwa.js listens for activation/controllerchange and prompts open editing tabs
  // via the non-blocking "Update Ready · Reload" toast instead of force-reloading active edits.
  event.waitUntil(
    caches
      .open(CACHE_NAME)
      .then(async (cache) => {
        await precacheResilient(cache, PRECACHE_URLS);
        await precacheSanitizedExamples(cache);
      })
      .then(() => self.skipWaiting())
  );
});

self.addEventListener('activate', (event) => {
  event.waitUntil(
    (async () => {
      const keys = await caches.keys();
      await Promise.all(
        keys
          .filter((key) => key.startsWith(CACHE_PREFIX) && key !== CACHE_NAME)
          .map((key) => caches.delete(key))
      );
      await self.clients.claim();
      const clients = await self.clients.matchAll({ type: 'window', includeUncontrolled: true });
      for (const client of clients) {
        client.postMessage({ type: 'CLEARNC_SW_ACTIVATED', version: CLEARNC_CACHE_VERSION });
      }
    })()
  );
});

self.addEventListener('message', (event) => {
  const data = event.data;
  if (data && data.type === 'SKIP_WAITING') {
    self.skipWaiting();
  }
});

self.addEventListener('fetch', (event) => {
  const { request } = event;
  if (request.method !== 'GET') return;

  const url = new URL(request.url);
  if (url.origin !== self.location.origin) return;
  if (isBypassPath(url.pathname)) return;

  // 1. examples.json: network-first online (preserves live X-ClearNC-Server when clearnc serve
  // is running), but strips X-ClearNC-Server on cached fallback so offline Studio stays on WASM.
  if (isExamplesRequest(url)) {
    event.respondWith(
      (async () => {
        const cache = await caches.open(CACHE_NAME);
        try {
          const networkResp = await fetchWithTimeout(buildFreshNetworkRequest(request), 3000);
          if (networkResp && networkResp.ok) {
            const sanitized = await stripServerHeader(networkResp);
            await cache.put(request, sanitized);
            return networkResp;
          }
        } catch (_netErr) {
          // Fall through to offline cache
        }
        const cached =
          (await cache.match(request)) ||
          (await cache.match(request, { ignoreSearch: true })) ||
          (await cache.match(EXAMPLES_PRECACHE_URL));
        if (cached) {
          return stripServerHeader(cached);
        }
        return new Response('[]', {
          status: 503,
          headers: { 'Content-Type': 'application/json; charset=utf-8' },
        });
      })()
    );
    return;
  }

  // 2. Navigation & HTML entrypoints: network-first (bypassing browser max-age cache) with offline cache fallback.
  if (isStudioNavigation(request, url)) {
    event.respondWith(
      (async () => {
        const cache = await caches.open(CACHE_NAME);
        try {
          const networkResp = await fetchWithTimeout(buildFreshNetworkRequest(request), 3500);
          if (networkResp && networkResp.ok && url.pathname.endsWith('/studio.html')) {
            await cache.put('./studio.html', networkResp.clone());
          }
          if (networkResp) return networkResp;
        } catch (_netErr) {
          // Offline — serve cached studio shell regardless of ?source=pwa or ?example=... query
        }
        const exact = await cache.match(request, { ignoreSearch: true });
        if (exact) return exact;
        const studioShell = await cache.match('./studio.html', { ignoreSearch: true });
        if (studioShell) return studioShell;
        return new Response('ClearNC Studio is offline and has not been cached yet.', {
          status: 503,
          headers: { 'Content-Type': 'text/plain; charset=utf-8' },
        });
      })()
    );
    return;
  }

  // 3. Versioned static assets (?v=), clearnc.wasm, and icons: cache-first -> network fill.
  if (isCacheFirstAsset(url)) {
    event.respondWith(
      (async () => {
        const cache = await caches.open(CACHE_NAME);
        const cached = await cache.match(request);
        if (cached) return cached;

        try {
          const networkResp = await fetch(request);
          if (networkResp && networkResp.ok) {
            await cache.put(request, networkResp.clone());
          }
          return networkResp;
        } catch (_netErr) {
          const fallback = await cache.match(request, { ignoreSearch: true });
          if (fallback) return fallback;
          return new Response('Offline asset unavailable', {
            status: 503,
            headers: { 'Content-Type': 'text/plain; charset=utf-8' },
          });
        }
      })()
    );
    return;
  }

  // 4. manifest.webmanifest and other same-origin static assets: stale-while-revalidate.
  if (url.pathname.endsWith('.webmanifest')) {
    event.respondWith(
      (async () => {
        const cache = await caches.open(CACHE_NAME);
        const cached = await cache.match(request, { ignoreSearch: true });
        const revalidate = fetch(request)
          .then((resp) => {
            if (resp && resp.ok) {
              cache.put(request, resp.clone());
            }
            return resp;
          })
          .catch(() => null);
        return cached || (await revalidate) || new Response('{}', { status: 503 });
      })()
    );
  }
});
