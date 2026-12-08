/*!
 * Cross-Origin Isolation Service Worker for Arena Sim
 * MIT License — inspired by coi-serviceworker (Guido Zuidhof).
 *
 * Injects Cross-Origin-Opener-Policy and Cross-Origin-Embedder-Policy headers
 * on static hosts (such as GitHub Pages) so desktop Chromium/Firefox/Edge can
 * enable SharedArrayBuffer and run the multi-threaded WebAssembly (Web_MT) build.
 */

'use strict';

const CACHE_PREFIX = 'arena-sim-cache-';
const FALLBACK_CACHE_NAME = CACHE_PREFIX + 'default';
const CACHEABLE_EXT_RE = /\.(wasm|pck|js|json|html)$/i;

let activeCacheNamePromise = null;
let activePrecachePromise = null;

function getCachesApi() {
  try {
    if (typeof self.caches !== 'undefined' && self.caches) {
      return self.caches;
    }
  } catch (_e) {
    // Hardened privacy contexts may throw SecurityError on caches access.
  }
  return null;
}

function isCacheableAsset(reqUrl) {
  if (!reqUrl || reqUrl.origin !== self.location.origin) {
    return false;
  }
  const p = reqUrl.pathname || '';
  return p.endsWith('/') || CACHEABLE_EXT_RE.test(p);
}

function withCoiHeaders(response) {
  if (!response || response.status === 0) {
    return response;
  }
  const headers = new Headers(response.headers);
  headers.set('Cross-Origin-Embedder-Policy', 'require-corp');
  headers.set('Cross-Origin-Opener-Policy', 'same-origin');
  headers.set('Cross-Origin-Resource-Policy', 'cross-origin');

  return new Response(response.body, {
    status: response.status,
    statusText: response.statusText,
    headers,
  });
}

function normalizeCacheKeyUrl(reqUrl) {
  const p = reqUrl.pathname || '';
  if (p === '/' || p.endsWith('/') || p.endsWith('.html')) {
    return reqUrl.origin + reqUrl.pathname;
  }
  return reqUrl.href;
}

async function fetchBuildManifest() {
  try {
    const manifestUrl = new URL('./build-manifest.json', self.location.href).href;
    const resp = await fetch(manifestUrl, { cache: 'no-cache' });
    if (resp && resp.ok) {
      const cloned = resp.clone();
      const data = await resp.json();
      return { manifest: data, manifestResp: cloned };
    }
  } catch (_e) {
    // Manifest optional or currently offline.
  }
  return { manifest: null, manifestResp: null };
}

function cacheNameFromManifest(manifest) {
  if (manifest && typeof manifest.manifestHash === 'string' && manifest.manifestHash.trim()) {
    return CACHE_PREFIX + manifest.manifestHash.trim();
  }
  return FALLBACK_CACHE_NAME;
}

async function getActiveCacheName() {
  if (activeCacheNamePromise) {
    return activeCacheNamePromise;
  }
  const { manifest } = await fetchBuildManifest();
  if (manifest && typeof manifest.manifestHash === 'string' && manifest.manifestHash.trim()) {
    const hashed = cacheNameFromManifest(manifest);
    activeCacheNamePromise = Promise.resolve(hashed);
    return hashed;
  }
  const cachesApi = getCachesApi();
  if (cachesApi) {
    try {
      const keys = await cachesApi.keys();
      const hashedExisting = keys.find(
        (k) => typeof k === 'string' && k.startsWith(CACHE_PREFIX) && k !== FALLBACK_CACHE_NAME
      );
      if (hashedExisting) {
        return hashedExisting;
      }
      const anyExisting = keys.find((k) => typeof k === 'string' && k.startsWith(CACHE_PREFIX));
      if (anyExisting) {
        return anyExisting;
      }
    } catch (_e) {
      // Ignore Cache Storage errors.
    }
  }
  return FALLBACK_CACHE_NAME;
}

async function cleanupOldCaches(keepName) {
  const cachesApi = getCachesApi();
  if (!cachesApi) {
    return;
  }
  try {
    const keys = await cachesApi.keys();
    await Promise.all(
      keys
        .filter((k) => typeof k === 'string' && k.startsWith(CACHE_PREFIX) && k !== keepName)
        .map((k) => cachesApi.delete(k).catch(() => false))
    );
  } catch (_e) {
    // Ignore Cache Storage cleanup errors.
  }
}

async function precacheFromManifest() {
  const cachesApi = getCachesApi();
  if (!cachesApi) {
    return;
  }
  const { manifest, manifestResp } = await fetchBuildManifest();
  if (!manifest || typeof manifest.manifestHash !== 'string' || !manifest.manifestHash.trim()) {
    return;
  }
  const targetCacheName = cacheNameFromManifest(manifest);
  activeCacheNamePromise = Promise.resolve(targetCacheName);

  await cleanupOldCaches(targetCacheName);

  let cache;
  try {
    cache = await cachesApi.open(targetCacheName);
  } catch (_e) {
    return;
  }

  if (manifestResp) {
    try {
      const manifestUrl = new URL('./build-manifest.json', self.location.href).href;
      await cache.put(manifestUrl, manifestResp.clone());
    } catch (_e) {
      // Ignore Cache Storage write errors.
    }
  }

  const defaultUrls = [
    './',
    './index.html',
    './shared/index.pck',
    './mujoco-worker.js',
    './vendor/mujoco/mujoco.js',
    './vendor/mujoco/mujoco.wasm',
    './st/index.html',
    './st/index.js',
    './st/index.wasm',
    './mt/index.html',
    './mt/index.js',
    './mt/index.wasm',
  ];
  const rawUrls =
    manifest && Array.isArray(manifest.precacheUrls) && manifest.precacheUrls.length > 0
      ? manifest.precacheUrls
      : defaultUrls;

  for (const rel of rawUrls) {
    try {
      const absUrl = new URL(String(rel), self.location.href);
      if (!isCacheableAsset(absUrl)) {
        continue;
      }
      const key = normalizeCacheKeyUrl(absUrl);
      const existing = await cache.match(key);
      if (existing) {
        continue;
      }
      const resp = await fetch(absUrl.href, { cache: 'no-cache' });
      if (resp && resp.ok && resp.status === 200) {
        const cloned = resp.clone();
        await cache.put(key, cloned);
      }
    } catch (_e) {
      // Best-effort precaching; never fail activation or throw unhandled rejections.
    }
  }
}

function triggerPrecache() {
  if (!activePrecachePromise) {
    activePrecachePromise = precacheFromManifest()
      .catch(() => {})
      .finally(() => {
        activePrecachePromise = null;
      });
  }
  return activePrecachePromise;
}

async function putInCache(reqUrl, clonedResponse) {
  const cachesApi = getCachesApi();
  if (!cachesApi || !clonedResponse) {
    return;
  }
  try {
    const cacheName = await getActiveCacheName();
    const cache = await cachesApi.open(cacheName);
    const key = normalizeCacheKeyUrl(reqUrl);
    await cache.put(key, clonedResponse);
  } catch (_e) {
    // Ignore Cache Storage write errors (quota, SecurityError, etc.).
  }
}

async function matchFromCache(req, reqUrl) {
  const cachesApi = getCachesApi();
  if (!cachesApi) {
    return null;
  }
  try {
    const candidates = [req, normalizeCacheKeyUrl(reqUrl), reqUrl.href];
    if (reqUrl.pathname.endsWith('/')) {
      candidates.push(reqUrl.origin + reqUrl.pathname + 'index.html');
    } else if (reqUrl.pathname.endsWith('/index.html')) {
      candidates.push(reqUrl.origin + reqUrl.pathname.slice(0, -'index.html'.length));
    }

    const keys = await cachesApi.keys();
    const cacheKeys = keys.filter((k) => typeof k === 'string' && k.startsWith(CACHE_PREFIX));
    if (cacheKeys.length === 0) {
      return null;
    }

    const preferredName = await getActiveCacheName();
    const orderedKeys = cacheKeys.includes(preferredName)
      ? [preferredName, ...cacheKeys.filter((k) => k !== preferredName)]
      : cacheKeys;

    for (const k of orderedKeys) {
      const cache = await cachesApi.open(k);
      for (const key of candidates) {
        const hit = await cache.match(key);
        if (hit) {
          return hit;
        }
      }
    }
  } catch (_e) {
    // Ignore Cache Storage read errors.
  }
  return null;
}

self.addEventListener('install', () => {
  self.skipWaiting();
});

self.addEventListener('activate', (event) => {
  triggerPrecache();
  event.waitUntil(self.clients.claim());
});

self.addEventListener('message', (event) => {
  if (!event.data) {
    return;
  }
  if (event.data.type === 'deregister') {
    self.registration
      .unregister()
      .then(() => self.clients.matchAll())
      .then((clients) => {
        clients.forEach((client) => client.navigate(client.url));
      });
  } else if (event.data.type === 'precache') {
    const p = triggerPrecache();
    if (event.waitUntil) {
      event.waitUntil(p);
    }
  }
});

self.addEventListener('fetch', (event) => {
  const req = event.request;
  if (req.cache === 'only-if-cached' && req.mode !== 'same-origin') {
    return;
  }

  // Only intercept same-origin requests so static hosting remains 100% self-contained.
  let reqUrl;
  try {
    reqUrl = new URL(req.url);
  } catch (_) {
    return;
  }
  if (reqUrl.origin !== self.location.origin) {
    return;
  }

  event.respondWith(
    fetch(req)
      .then((response) => {
        if (response.status === 0) {
          return response;
        }
        if (req.method === 'GET' && reqUrl.pathname.endsWith('/build-manifest.json') && response.ok) {
          event.waitUntil(triggerPrecache());
        }
        const shouldCache =
          req.method === 'GET' &&
          isCacheableAsset(reqUrl) &&
          response.ok &&
          response.status === 200;
        let responseForCache = null;
        if (shouldCache) {
          try {
            responseForCache = response.clone();
          } catch (_e) {
            responseForCache = null;
          }
        }
        const wrapped = withCoiHeaders(response);
        if (responseForCache) {
          event.waitUntil(putInCache(reqUrl, responseForCache));
        }
        return wrapped;
      })
      .catch(async (err) => {
        if (req.method === 'GET' && isCacheableAsset(reqUrl)) {
          const cached = await matchFromCache(req, reqUrl);
          if (cached) {
            return withCoiHeaders(cached);
          }
        }
        throw err;
      })
  );
});
