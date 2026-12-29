#!/usr/bin/env node
'use strict';

const fs = require('fs');
const http = require('http');
const os = require('os');
const path = require('path');
const { execFileSync } = require('child_process');
const zlib = require('zlib');

const IOS_SAFARI_UA =
  'Mozilla/5.0 (iPhone; CPU iPhone OS 18_0 like Mac OS X) AppleWebKit/605.1.15 ' +
  '(KHTML, like Gecko) Version/18.0 Mobile/15E148 Safari/604.1';

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.mjs': 'application/javascript; charset=utf-8',
  '.wasm': 'application/wasm',
  '.pck': 'application/octet-stream',
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.svg': 'image/svg+xml',
  '.css': 'text/css; charset=utf-8',
  '.ico': 'image/x-icon',
};

function parseArgs(argv) {
  const opts = {
    distDir: path.resolve(process.cwd(), 'arena_sim/dist/web'),
    shotsDir: path.resolve(process.cwd(), 'arena_sim/dist/web-verify-screenshots'),
    timeoutMs: 90000,
  };
  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    if (arg === '--dist' && i + 1 < argv.length) {
      opts.distDir = path.resolve(argv[++i]);
    } else if (arg === '--shots-dir' && i + 1 < argv.length) {
      opts.shotsDir = path.resolve(argv[++i]);
    } else if (arg === '--no-shots') {
      opts.shotsDir = null;
    } else if (arg === '--timeout-ms' && i + 1 < argv.length) {
      opts.timeoutMs = Number(argv[++i]);
    } else if (arg === '-h' || arg === '--help') {
      console.log(
        'Usage: node arena_sim/tools/verify_web.cjs [--dist DIR] [--shots-dir DIR | --no-shots] [--timeout-ms MS]'
      );
      process.exit(0);
    } else {
      throw new Error(`Unknown argument: ${arg}`);
    }
  }
  return opts;
}

function resolvePlaywright() {
  for (const pkg of ['playwright', 'playwright-core']) {
    try {
      return require(require.resolve(pkg));
    } catch (_) {
      // Try explicit candidate directories next.
    }
  }

  const candidates = [];
  if (process.env.PLAYWRIGHT_PATH) {
    candidates.push(process.env.PLAYWRIGHT_PATH);
  }
  if (process.env.PLAYWRIGHT_NODE_PATH) {
    candidates.push(process.env.PLAYWRIGHT_NODE_PATH);
  }
  if (process.env.NODE_PATH) {
    for (const entry of process.env.NODE_PATH.split(path.delimiter)) {
      if (entry) candidates.push(entry);
    }
  }
  candidates.push(
    path.resolve(process.cwd(), 'node_modules'),
    path.resolve(__dirname, '..', 'node_modules'),
    path.resolve(__dirname, '..', '..', 'node_modules')
  );
  try {
    const globalRoot = execFileSync('npm', ['root', '-g'], {
      encoding: 'utf8',
      stdio: ['ignore', 'pipe', 'ignore'],
    }).trim();
    if (globalRoot) candidates.push(globalRoot);
  } catch (_) {
    // Ignore npm lookup failure in restricted environments.
  }
  candidates.push(
    path.join(os.homedir(), '.cache', 'node-copies', 'courselab-frontend', 'node_modules')
  );

  for (const base of candidates) {
    for (const pkg of ['playwright', 'playwright-core']) {
      const target = base.endsWith(pkg) ? base : path.join(base, pkg);
      if (fs.existsSync(target)) {
        return require(target);
      }
    }
  }

  throw new Error(
    'Unable to resolve playwright or playwright-core. Install playwright-core or set PLAYWRIGHT_PATH.'
  );
}

function resolveChromiumExecutable(pw) {
  const envExec = process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH;
  if (envExec && fs.existsSync(envExec)) {
    return envExec;
  }
  if (pw && pw.chromium && typeof pw.chromium.executablePath === 'function') {
    try {
      const defaultExec = pw.chromium.executablePath();
      if (defaultExec && fs.existsSync(defaultExec)) {
        return defaultExec;
      }
    } catch (_) {
      // Fall back to ms-playwright cache discovery.
    }
  }
  const cacheDir = path.join(os.homedir(), '.cache', 'ms-playwright');
  if (fs.existsSync(cacheDir)) {
    const parseRev = (name) => {
      const m = name.match(/^chromium-(\d+)$/);
      return m ? Number(m[1]) : -1;
    };
    const entries = fs
      .readdirSync(cacheDir)
      .filter((d) => d.startsWith('chromium-'))
      .sort((a, b) => parseRev(b) - parseRev(a) || b.localeCompare(a));
    for (const entry of entries) {
      for (const rel of ['chrome-linux64/chrome', 'chrome-linux/chrome']) {
        const candidate = path.join(cacheDir, entry, rel);
        if (fs.existsSync(candidate)) {
          return candidate;
        }
      }
    }
  }
  throw new Error('Unable to locate headless Chromium executable for Playwright.');
}

function startStaticServer(distDir, { coopCoep = false } = {}) {
  const rootReal = fs.realpathSync(distDir);
  return new Promise((resolve, reject) => {
    const server = http.createServer((req, res) => {
      const rawUrl = req.url || '/';
      const urlPath = rawUrl.split('?')[0];
      let decoded;
      try {
        decoded = decodeURIComponent(urlPath);
      } catch (_) {
        res.writeHead(400, { 'Content-Type': 'text/plain' });
        res.end('Bad Request');
        return;
      }
      const relPath =
        decoded === '/' || decoded === ''
          ? 'index.html'
          : decoded.endsWith('/')
            ? `${decoded.replace(/^\/+/, '')}index.html`
            : decoded.replace(/^\/+/, '');
      const candidate = path.resolve(rootReal, relPath);
      if (candidate !== rootReal && !candidate.startsWith(rootReal + path.sep)) {
        res.writeHead(403, { 'Content-Type': 'text/plain' });
        res.end('Forbidden');
        return;
      }
      if (!fs.existsSync(candidate) || !fs.statSync(candidate).isFile()) {
        if (urlPath === '/favicon.ico') {
          res.writeHead(204, { 'Cache-Control': 'no-cache' });
          res.end();
          return;
        }
        res.writeHead(404, { 'Content-Type': 'text/plain' });
        res.end('Not found');
        return;
      }
      const ext = path.extname(candidate).toLowerCase();
      const stat = fs.statSync(candidate);
      const headers = {
        'Content-Type': MIME_TYPES[ext] || 'application/octet-stream',
        'Content-Length': stat.size,
        // Use no-cache (not no-store) with explicit Content-Length so Chromium does not
        // emit net::ERR_ABORTED when Godot's Preloader clones streaming .wasm Responses.
        'Cache-Control': 'no-cache',
      };
      if (coopCoep) {
        headers['Cross-Origin-Opener-Policy'] = 'same-origin';
        headers['Cross-Origin-Embedder-Policy'] = 'require-corp';
        headers['Cross-Origin-Resource-Policy'] = 'same-origin';
      }
      res.writeHead(200, headers);
      fs.createReadStream(candidate).pipe(res);
    });
    server.on('error', reject);
    server.listen(0, '127.0.0.1', () => {
      const addr = server.address();
      resolve({ server, port: addr.port });
    });
  });
}

function paethPredictor(a, b, c) {
  const p = a + b - c;
  const pa = Math.abs(p - a);
  const pb = Math.abs(p - b);
  const pc = Math.abs(p - c);
  if (pa <= pb && pa <= pc) return a;
  if (pb <= pc) return b;
  return c;
}

function analyzePngBuffer(pngBuf) {
  const sig = Buffer.from([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
  if (pngBuf.length < 32 || !pngBuf.subarray(0, 8).equals(sig)) {
    throw new Error('Buffer is not a valid PNG screenshot');
  }
  let offset = 8;
  let width = 0;
  let height = 0;
  let bitDepth = 0;
  let colorType = 0;
  const idatChunks = [];
  while (offset + 8 <= pngBuf.length) {
    const length = pngBuf.readUInt32BE(offset);
    const type = pngBuf.subarray(offset + 4, offset + 8).toString('ascii');
    const data = pngBuf.subarray(offset + 8, offset + 8 + length);
    if (type === 'IHDR') {
      width = data.readUInt32BE(0);
      height = data.readUInt32BE(4);
      bitDepth = data[8];
      colorType = data[9];
    } else if (type === 'IDAT') {
      idatChunks.push(data);
    } else if (type === 'IEND') {
      break;
    }
    offset += 12 + length;
  }
  if (bitDepth !== 8 || (colorType !== 2 && colorType !== 6)) {
    throw new Error(`Unsupported PNG format: bitDepth=${bitDepth} colorType=${colorType}`);
  }
  const bpp = colorType === 6 ? 4 : 3;
  const stride = width * bpp;
  const raw = zlib.inflateSync(Buffer.concat(idatChunks));
  const decoded = Buffer.alloc(height * stride);
  for (let y = 0; y < height; y += 1) {
    const filter = raw[y * (stride + 1)];
    const rowIn = y * (stride + 1) + 1;
    const rowOut = y * stride;
    for (let x = 0; x < stride; x += 1) {
      const val = raw[rowIn + x];
      const a = x >= bpp ? decoded[rowOut + x - bpp] : 0;
      const b = y > 0 ? decoded[rowOut - stride + x] : 0;
      const c = x >= bpp && y > 0 ? decoded[rowOut - stride + x - bpp] : 0;
      let recon = val;
      if (filter === 1) recon = (val + a) & 0xff;
      else if (filter === 2) recon = (val + b) & 0xff;
      else if (filter === 3) recon = (val + ((a + b) >> 1)) & 0xff;
      else if (filter === 4) recon = (val + paethPredictor(a, b, c)) & 0xff;
      decoded[rowOut + x] = recon;
    }
  }

  const colors = new Set();
  let minLuma = 255;
  let maxLuma = 0;
  let nonBlackCount = 0;
  let sampleCount = 0;
  const stepX = Math.max(1, Math.floor(width / 40));
  const stepY = Math.max(1, Math.floor(height / 30));
  for (let y = 0; y < height; y += stepY) {
    for (let x = 0; x < width; x += stepX) {
      const idx = y * stride + x * bpp;
      const r = decoded[idx];
      const g = decoded[idx + 1];
      const b = decoded[idx + 2];
      colors.add(`${r >> 3},${g >> 3},${b >> 3}`);
      const luma = 0.2126 * r + 0.7152 * g + 0.0722 * b;
      if (luma > 8) nonBlackCount += 1;
      sampleCount += 1;
      if (luma < minLuma) minLuma = luma;
      if (luma > maxLuma) maxLuma = luma;
    }
  }
  return {
    width,
    height,
    distinctBuckets: colors.size,
    lumaSpread: Math.round((maxLuma - minLuma) * 100) / 100,
    nonBlackFraction: Math.round((nonBlackCount / Math.max(1, sampleCount)) * 1000) / 1000,
  };
}

function assert(cond, msg) {
  if (!cond) {
    throw new Error(`Assertion failed: ${msg}`);
  }
}

async function waitFrames(page, ms = 400) {
  await page.evaluate(
    () => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve)))
  );
  if (ms > 0) {
    await page.waitForTimeout(ms);
  }
}

async function captureAndVerify(page, shotsDir, filename) {
  const buf = await page.screenshot({ type: 'png' });
  const stats = analyzePngBuffer(buf);
  assert(
    stats.distinctBuckets >= 12,
    `${filename} looks blank/uniform (${stats.distinctBuckets} distinct color buckets)`
  );
  assert(
    stats.lumaSpread >= 25,
    `${filename} has insufficient contrast spread (${stats.lumaSpread})`
  );
  assert(
    stats.nonBlackFraction >= 0.25,
    `${filename} appears mostly black (${stats.nonBlackFraction})`
  );
  if (shotsDir) {
    fs.mkdirSync(shotsDir, { recursive: true });
    fs.writeFileSync(path.join(shotsDir, filename), buf);
  }
  return { buf, stats };
}

function attachPageGuards(page, originPrefix) {
  const consoleErrors = [];
  const pageErrors = [];
  const httpErrors = [];
  const requestFailures = [];
  const externalRequests = [];
  let navigationCount = 0;

  page.on('framenavigated', (frame) => {
    if (frame === page.mainFrame()) {
      navigationCount += 1;
    }
  });
  page.on('pageerror', (err) => {
    pageErrors.push(err && err.message ? err.message : String(err));
  });
  page.on('console', (msg) => {
    if (msg.type() === 'error') {
      consoleErrors.push(msg.text());
    }
  });
  page.on('requestfailed', (req) => {
    const errText = req.failure() ? req.failure().errorText : 'unknown';
    requestFailures.push(`${req.url()} (${errText})`);
  });
  page.on('response', (res) => {
    if (res.status() >= 400) {
      httpErrors.push(`http_${res.status()}: ${res.url()}`);
    }
  });

  const routePromise = page.route('**/*', (route) => {
    const url = route.request().url();
    if (
      url.startsWith(originPrefix) ||
      url.startsWith('data:') ||
      url.startsWith('blob:')
    ) {
      return route.continue();
    }
    externalRequests.push(url);
    return route.abort();
  });

  return {
    ready: routePromise,
    getNavigationCount: () => navigationCount,
    assertClean: (passLabel) => {
      assert(
        externalRequests.length === 0,
        `${passLabel}: external network requests detected: ${externalRequests.join(', ')}`
      );
      assert(
        pageErrors.length === 0,
        `${passLabel}: page errors recorded:\n${pageErrors.join('\n')}`
      );
      assert(
        consoleErrors.length === 0,
        `${passLabel}: console.error recorded:\n${consoleErrors.join('\n')}`
      );
      assert(
        httpErrors.length === 0,
        `${passLabel}: HTTP >= 400 responses:\n${httpErrors.join('\n')}`
      );
      assert(
        requestFailures.length === 0,
        `${passLabel}: failed requests:\n${requestFailures.join('\n')}`
      );
    },
    counts: () => ({
      consoleErrors: consoleErrors.length,
      pageErrors: pageErrors.length,
      httpErrors: httpErrors.length,
      requestFailures: requestFailures.length,
      externalRequests: externalRequests.length,
    }),
  };
}

async function waitForSimulationReady(page, timeoutMs) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    try {
      const status = await page.evaluate(() => {
        const boot = window.__ARENA_SIM_BOOT__ || null;
        const sim = window.__ARENA_SIM__ || null;
        return {
          bootError: boot ? boot.error : null,
          ready: Boolean(sim && sim.ready === true),
        };
      });
      if (status.bootError) {
        throw new Error(`Boot shell reported error: ${status.bootError}`);
      }
      if (status.ready) {
        return;
      }
    } catch (err) {
      const msg = err && err.message ? err.message : String(err);
      if (
        !msg.includes('Execution context was destroyed') &&
        !msg.includes('Cannot find context') &&
        !msg.includes('Target page, context or browser has been closed')
      ) {
        throw err;
      }
    }
    await page.waitForTimeout(250);
  }
  throw new Error(`Timed out after ${timeoutMs}ms waiting for window.__ARENA_SIM__.ready === true`);
}

async function runPass1_iOSSafariST(browser, plainPort, opts) {
  const origin = `http://127.0.0.1:${plainPort}/`;
  const context = await browser.newContext({
    viewport: { width: 430, height: 932 },
    userAgent: IOS_SAFARI_UA,
    hasTouch: true,
    isMobile: true,
    deviceScaleFactor: 2,
  });
  context.setDefaultTimeout(opts.timeoutMs);
  try {
    const page = await context.newPage();
    const guards = attachPageGuards(page, origin);
    await guards.ready;

    await page.goto(origin, { waitUntil: 'domcontentloaded', timeout: opts.timeoutMs });

    const headers = await page.evaluate(async (url) => {
      const resp = await fetch(url);
      return {
        coop: resp.headers.get('cross-origin-opener-policy'),
        coep: resp.headers.get('cross-origin-embedder-policy'),
      };
    }, origin);
    assert(
      headers.coop === null && headers.coep === null,
      `Pass 1: plain HTTP server must not send COOP/COEP headers (got ${JSON.stringify(headers)})`
    );

    await waitForSimulationReady(page, opts.timeoutMs);
    await waitFrames(page, 600);

    const navCount = guards.getNavigationCount();
    assert(navCount === 1, `Pass 1: expected navigationCount === 1 (zero reload loop), got ${navCount}`);

    const boot = await page.evaluate(() => ({ ...window.__ARENA_SIM_BOOT__ }));
    const diag = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    const mujocoLazy = await page.evaluate(() => {
      const m = window.__ARENA_SIM_MUJOCO__;
      return m && typeof m === 'object'
        ? { available: Boolean(m.available), workerStarted: Boolean(m.workerStarted) }
        : null;
    });
    const canvasBox = await page.locator('#canvas').boundingBox();

    assert(boot.mode === 'st', `Pass 1: expected boot.mode === "st", got ${JSON.stringify(boot)}`);
    assert(boot.iosSafari === true, `Pass 1: expected boot.iosSafari === true, got ${JSON.stringify(boot)}`);
    assert(boot.reloadedOnce === false, `Pass 1: expected reloadedOnce === false, got ${boot.reloadedOnce}`);
    assert(
      boot.crossOriginIsolated === false,
      `Pass 1: expected crossOriginIsolated === false on plain HTTP iOS, got ${boot.crossOriginIsolated}`
    );
    assert(boot.error === null, `Pass 1: unexpected boot.error: ${boot.error}`);
    assert(diag && diag.ready === true, 'Pass 1: expected diag.ready === true');
    assert(
      diag.mobile_touch_visible === true,
      `Pass 1: expected mobile_touch_visible === true on iOS Safari touch viewport, got ${diag && diag.mobile_touch_visible}`
    );
    assert(
      mujocoLazy && mujocoLazy.available === true && mujocoLazy.workerStarted === false,
      `Pass 1: MuJoCo WASM worker must remain lazy/idle at boot, got ${JSON.stringify(mujocoLazy)}`
    );
    assert(
      diag.soft_contact_state && diag.soft_contact_state.worker_started === false,
      `Pass 1: expected diag.soft_contact_state.worker_started === false, got ${JSON.stringify(diag.soft_contact_state)}`
    );
    assert(
      canvasBox && canvasBox.width >= 400 && canvasBox.height >= 850,
      `Pass 1: unexpected portrait canvas bounding box: ${JSON.stringify(canvasBox)}`
    );

    const shot = await captureAndVerify(page, opts.shotsDir, '01-ios-portrait-st.png');

    // Wave 75/80 mobile portrait check: Assembly & BOM 2D CAD Deck Blueprint + real tap hole-to-hole measurement fit inside portrait viewport without horizontal overflow
    await page.evaluate(() => window.__ARENA_SIM__.setActiveDrawer('assembly'));
    await waitFrames(page, 250);
    const bpMobile = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpMobile &&
        Array.isArray(bpMobile.canvas_global_rect) &&
        Array.isArray(bpMobile.viewport_size) &&
        bpMobile.canvas_global_rect[0] >= 0 &&
        bpMobile.canvas_global_rect[2] > 60 &&
        bpMobile.canvas_global_rect[0] + bpMobile.canvas_global_rect[2] <= bpMobile.viewport_size[0] + 1.0 &&
        bpMobile.measure_mode === false &&
        bpMobile.show_wheel_sweep === true &&
        bpMobile.show_motor_bodies === false &&
        bpMobile.show_sizing_box === false &&
        bpMobile.tolerance_checks &&
        typeof bpMobile.tolerance_checks.overall_status === 'string',
      `Pass 1: Wave 75/80 portrait 2D blueprint overflowed viewport or missing tolerance summary: ${JSON.stringify(bpMobile)}`
    );
    const bpMobMeasOn = await page.evaluate(() =>
      window.__ARENA_SIM__.setDeckBlueprintOptions({ measure_mode: true })
    );
    await waitFrames(page, 180);
    const bpMobLayout = (bpMobMeasOn && bpMobMeasOn.summary) || bpMobile;
    if (
      Array.isArray(bpMobLayout.sample_hole_global_pos) &&
      bpMobLayout.sample_hole_global_pos.length === 2 &&
      Array.isArray(bpMobLayout.sample_hole_b_global_pos) &&
      bpMobLayout.sample_hole_b_global_pos.length === 2
    ) {
      const mSx = canvasBox.width / Math.max(1, Number(bpMobLayout.viewport_size[0]));
      const mSy = canvasBox.height / Math.max(1, Number(bpMobLayout.viewport_size[1]));
      const maX = canvasBox.x + Number(bpMobLayout.sample_hole_global_pos[0]) * mSx;
      const maY = canvasBox.y + Number(bpMobLayout.sample_hole_global_pos[1]) * mSy;
      const mbX = canvasBox.x + Number(bpMobLayout.sample_hole_b_global_pos[0]) * mSx;
      const mbY = canvasBox.y + Number(bpMobLayout.sample_hole_b_global_pos[1]) * mSy;
      await page.mouse.click(maX, maY);
      await waitFrames(page, 120);
      await page.mouse.click(mbX, mbY);
      await waitFrames(page, 160);
      const bpMobMeasured = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
      assert(
        bpMobMeasured &&
          bpMobMeasured.measurement &&
          bpMobMeasured.measurement.active === true &&
          bpMobMeasured.measurement.kind === 'hole_to_hole' &&
          Number(bpMobMeasured.measurement.center_dist_mm) > 5.0,
        `Pass 1: Wave 80b portrait click-to-measure failed: ${JSON.stringify(bpMobMeasured && bpMobMeasured.measurement)}`
      );
    }
    await page.evaluate(() => {
      window.__ARENA_SIM__.clearDeckBlueprintMeasurement();
      window.__ARENA_SIM__.setDeckBlueprintOptions({ measure_mode: false });
      window.__ARENA_SIM__.setActiveDrawer('');
    });
    await waitFrames(page, 120);

    guards.assertClean('Pass 1 (iOS Safari ST)');

    return {
      pass: '1_iOS_Safari_Plain_HTTP_ST',
      navigationCount: navCount,
      boot,
      canvasBox,
      mobileTouchVisible: diag.mobile_touch_visible,
      visualTier: diag.visual_tier,
      tier1LoadedCount: diag.tier1_loaded_count,
      mujocoWorkerStarted: mujocoLazy.workerStarted,
      screenshotStats: shot.stats,
      errors: guards.counts(),
    };
  } finally {
    await context.close();
  }
}

async function runPass2_PlainHttpDesktopCoiGuard(browser, plainPort, opts) {
  const origin = `http://127.0.0.1:${plainPort}/`;

  // Sub-pass 2A: Fresh desktop browser on plain HTTP — registers coi-serviceworker once,
  // sets sessionStorage 1-reload guard, reloads into crossOriginIsolated === true + Web_MT.
  let subA;
  const ctxA = await browser.newContext({ viewport: { width: 1280, height: 720 } });
  ctxA.setDefaultTimeout(opts.timeoutMs);
  try {
    const page = await ctxA.newPage();
    const guards = attachPageGuards(page, origin);
    await guards.ready;

    await page.goto(origin, { waitUntil: 'domcontentloaded', timeout: opts.timeoutMs });
    await waitForSimulationReady(page, opts.timeoutMs);
    await waitFrames(page, 500);

    const navCount = guards.getNavigationCount();
    assert(
      navCount === 2,
      `Pass 2A: expected navigationCount === 2 (1-reload COI SW upgrade), got ${navCount}`
    );

    const boot = await page.evaluate(() => ({ ...window.__ARENA_SIM_BOOT__ }));
    const diag = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    const guardFlag = await page.evaluate(() => window.sessionStorage.getItem('arena_sim_coi_attempted'));
    assert(boot.error === null, `Pass 2A: unexpected boot.error: ${boot.error}`);
    assert(
      boot.crossOriginIsolated === true,
      `Pass 2A: expected COI SW upgrade to crossOriginIsolated === true, got ${JSON.stringify(boot)}`
    );
    assert(boot.mode === 'mt', `Pass 2A: expected mode === "mt" after COI SW reload, got ${boot.mode}`);
    assert(boot.reloadedOnce === true, `Pass 2A: expected reloadedOnce === true, got ${boot.reloadedOnce}`);
    assert(guardFlag === '1', `Pass 2A: expected sessionStorage guard flag "1", got ${guardFlag}`);
    assert(diag && diag.ready === true, 'Pass 2A: expected diag.ready === true');

    guards.assertClean('Pass 2A (Desktop Plain HTTP COI SW -> Web_MT)');
    const onlineErrorCounts = guards.counts();

    // v9 Offline Pit-Table Cache verification: coi-serviceworker.js controller + manifest-hash Cache API + Airplane Mode reload
    const swManifest = JSON.parse(
      fs.readFileSync(path.join(opts.distDir, 'build-manifest.json'), 'utf8')
    );
    const expectedCacheName = `arena-sim-cache-${swManifest.manifestHash}`;
    const cacheDeadline = Date.now() + 15000;
    let swCacheState = null;
    while (Date.now() < cacheDeadline) {
      swCacheState = await page.evaluate(async (cacheName) => {
        const ctrl = navigator.serviceWorker && navigator.serviceWorker.controller;
        if (!ctrl || typeof window.caches === 'undefined') {
          return { hasController: Boolean(ctrl), hasCache: false, urls: [] };
        }
        const keys = await window.caches.keys();
        if (!keys.includes(cacheName)) {
          ctrl.postMessage({ type: 'precache' });
          return { hasController: true, scriptURL: ctrl.scriptURL, hasCache: false, keys, urls: [] };
        }
        const cache = await window.caches.open(cacheName);
        const reqs = await cache.keys();
        const urls = reqs.map((r) => new URL(r.url).pathname);
        return { hasController: true, scriptURL: ctrl.scriptURL, hasCache: true, keys, urls };
      }, expectedCacheName);
      if (
        swCacheState &&
        swCacheState.hasController &&
        swCacheState.hasCache &&
        swCacheState.urls.some((u) => u.endsWith('/shared/index.pck')) &&
        swCacheState.urls.some((u) => u.endsWith('/mt/index.wasm')) &&
        swCacheState.urls.some((u) => u.endsWith('/st/index.wasm'))
      ) {
        break;
      }
      await page.waitForTimeout(120);
    }
    assert(
      swCacheState &&
        swCacheState.hasController === true &&
        String(swCacheState.scriptURL || '').endsWith('coi-serviceworker.js') &&
        swCacheState.hasCache === true &&
        swCacheState.urls.some((u) => u.endsWith('/shared/index.pck')) &&
        swCacheState.urls.some((u) => u.endsWith('/mt/index.wasm')) &&
        swCacheState.urls.some((u) => u.endsWith('/st/index.wasm')),
      `Pass 2A: coi-serviceworker offline cache not populated cleanly (${expectedCacheName}): ${JSON.stringify(swCacheState)}`
    );

    const offlinePageErrors = [];
    page.on('pageerror', (err) => {
      offlinePageErrors.push(err && err.message ? err.message : String(err));
    });
    let offlineCheck = null;
    await ctxA.setOffline(true);
    try {
      const offlineFetches = await page.evaluate(async () => {
        const pckResp = await fetch('./shared/index.pck');
        const pckBuf = await pckResp.arrayBuffer();
        const wasmResp = await fetch('./mt/index.wasm');
        const wasmBuf = await wasmResp.arrayBuffer();
        return {
          pckStatus: pckResp.status,
          pckBytes: pckBuf.byteLength,
          pckCoop: pckResp.headers.get('cross-origin-opener-policy'),
          pckCoep: pckResp.headers.get('cross-origin-embedder-policy'),
          pckCorp: pckResp.headers.get('cross-origin-resource-policy'),
          wasmStatus: wasmResp.status,
          wasmBytes: wasmBuf.byteLength,
          wasmType: wasmResp.headers.get('content-type'),
          wasmCoop: wasmResp.headers.get('cross-origin-opener-policy'),
          wasmCoep: wasmResp.headers.get('cross-origin-embedder-policy'),
          wasmCorp: wasmResp.headers.get('cross-origin-resource-policy'),
        };
      });
      assert(
        offlineFetches.pckStatus === 200 &&
          offlineFetches.pckBytes > 100000 &&
          offlineFetches.pckCoop === 'same-origin' &&
          offlineFetches.pckCoep === 'require-corp' &&
          offlineFetches.pckCorp === 'cross-origin' &&
          offlineFetches.wasmStatus === 200 &&
          offlineFetches.wasmBytes > 100000 &&
          String(offlineFetches.wasmType || '').includes('application/wasm') &&
          offlineFetches.wasmCoop === 'same-origin' &&
          offlineFetches.wasmCoep === 'require-corp' &&
          offlineFetches.wasmCorp === 'cross-origin',
        `Pass 2A: offline cached Response headers/payload invalid: ${JSON.stringify(offlineFetches)}`
      );

      await page.reload({ waitUntil: 'domcontentloaded', timeout: opts.timeoutMs });
      await waitForSimulationReady(page, opts.timeoutMs);
      await waitFrames(page, 300);
      const offlineBoot = await page.evaluate(() => ({ ...window.__ARENA_SIM_BOOT__ }));
      const offlineDiag = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
      assert(
        offlineBoot.crossOriginIsolated === true &&
          offlineBoot.mode === 'mt' &&
          offlineBoot.error === null &&
          offlineDiag &&
          offlineDiag.ready === true &&
          offlinePageErrors.length === 0,
        `Pass 2A: offline Airplane Mode reload boot failed: ${JSON.stringify({
          offlineBoot,
          ready: offlineDiag && offlineDiag.ready,
          offlinePageErrors,
        })}`
      );
      offlineCheck = {
        cacheName: expectedCacheName,
        cachedUrlCount: swCacheState.urls.length,
        pckBytes: offlineFetches.pckBytes,
        wasmBytes: offlineFetches.wasmBytes,
        offlineReloadMode: offlineBoot.mode,
        offlineCrossOriginIsolated: offlineBoot.crossOriginIsolated,
      };
    } finally {
      await ctxA.setOffline(false).catch(() => {});
    }

    subA = { navigationCount: navCount, boot, guardFlag, offlineCheck, errors: onlineErrorCounts };
  } finally {
    await ctxA.close();
  }

  // Sub-pass 2B: Pre-set 1-reload guard flag in sessionStorage on plain HTTP — must NEVER reload again
  // and must immediately fall back to Web_ST with navigationCount === 1.
  let subB;
  const ctxB = await browser.newContext({ viewport: { width: 1280, height: 720 } });
  ctxB.setDefaultTimeout(opts.timeoutMs);
  try {
    await ctxB.addInitScript(() => {
      try {
        window.sessionStorage.setItem('arena_sim_coi_attempted', '1');
      } catch (_) {
        // Ignore storage errors.
      }
    });
    const page = await ctxB.newPage();
    const guards = attachPageGuards(page, origin);
    await guards.ready;

    const deepUrl = `${origin}?world=world-cw-line-sq-adv-align&seed=104&ctrl=sensed_recovery&cam=onboard&speed=2`;
    await page.goto(deepUrl, { waitUntil: 'domcontentloaded', timeout: opts.timeoutMs });
    await waitForSimulationReady(page, opts.timeoutMs);
    await waitFrames(page, 450);

    const navCount = guards.getNavigationCount();
    assert(
      navCount === 1,
      `Pass 2B: 1-reload guard tripped must NOT reload again (got navigationCount=${navCount})`
    );
    const boot = await page.evaluate(() => ({ ...window.__ARENA_SIM_BOOT__ }));
    const diag = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    const shareQuery = await page.evaluate(() => window.__ARENA_SIM__.getShareQuery());
    assert(boot.mode === 'st', `Pass 2B: expected fallback mode === "st", got ${JSON.stringify(boot)}`);
    assert(boot.reloadedOnce === true, `Pass 2B: expected reloadedOnce === true, got ${JSON.stringify(boot)}`);
    assert(boot.error === null, `Pass 2B: unexpected boot.error: ${boot.error}`);
    assert(diag && diag.ready === true, 'Pass 2B: expected diag.ready === true');
    assert(
      diag.world_id === 'world-cw-line-sq-adv-align' &&
        Number(diag.seed) === 104 &&
        diag.controller_mode === 'sensed_recovery' &&
        diag.camera_mode === 'onboard' &&
        Math.abs(Number(diag.sim_speed) - 2.0) < 0.01 &&
        typeof shareQuery === 'string' &&
        shareQuery.includes('world=world-cw-line-sq-adv-align') &&
        shareQuery.includes('seed=104'),
      `Pass 2B: URL deep-link boot parameters did not apply cleanly: ${JSON.stringify({
        world_id: diag.world_id,
        seed: diag.seed,
        controller_mode: diag.controller_mode,
        camera_mode: diag.camera_mode,
        sim_speed: diag.sim_speed,
        shareQuery,
      })}`
    );

    guards.assertClean('Pass 2B (Desktop 1-Reload Guard -> Web_ST)');
    subB = { navigationCount: navCount, boot, errors: guards.counts() };
  } finally {
    await ctxB.close();
  }

  // Sub-pass 2C (Review Focus #4): Blocked/throwing sessionStorage (SecurityError) on plain HTTP —
  // must NEVER register SW or reload, and must boot Web_ST cleanly with navigationCount === 1.
  let subC;
  const ctxC = await browser.newContext({ viewport: { width: 1280, height: 720 } });
  ctxC.setDefaultTimeout(opts.timeoutMs);
  try {
    const page = await ctxC.newPage();
    await page.addInitScript(() => {
      Object.defineProperty(window, 'sessionStorage', {
        configurable: true,
        get() {
          throw new DOMException('Blocked sessionStorage (hardened privacy mode)', 'SecurityError');
        },
      });
    });
    const guards = attachPageGuards(page, origin);
    await guards.ready;

    await page.goto(origin, { waitUntil: 'domcontentloaded', timeout: opts.timeoutMs });
    await waitForSimulationReady(page, opts.timeoutMs);
    await waitFrames(page, 450);

    const navCount = guards.getNavigationCount();
    assert(
      navCount === 1,
      `Pass 2C: blocked sessionStorage must NOT reload (got navigationCount=${navCount})`
    );
    const boot = await page.evaluate(() => ({ ...window.__ARENA_SIM_BOOT__ }));
    const diag = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(boot.mode === 'st', `Pass 2C: expected immediate fallback mode === "st", got ${JSON.stringify(boot)}`);
    assert(
      boot.crossOriginIsolated === false,
      `Pass 2C: expected crossOriginIsolated === false, got ${boot.crossOriginIsolated}`
    );
    assert(boot.error === null, `Pass 2C: unexpected boot.error: ${boot.error}`);
    assert(diag && diag.ready === true, 'Pass 2C: expected diag.ready === true');
    assert(
      diag.audio_enabled === false && diag.vault_auto_restored === false,
      `Pass 2C: expected audio_enabled=false and vault_auto_restored=false under blocked storage, got ${JSON.stringify({
        audio_enabled: diag.audio_enabled,
        vault_auto_restored: diag.vault_auto_restored,
      })}`
    );

    guards.assertClean('Pass 2C (Desktop Blocked sessionStorage -> Web_ST)');
    subC = { navigationCount: navCount, boot, errors: guards.counts() };
  } finally {
    await ctxC.close();
  }

  return {
    pass: '2_Desktop_Plain_HTTP_COI_Guard',
    coiServiceWorkerUpgrade: subA,
    reloadGuardFallback: subB,
    blockedSessionStorageFallback: subC,
  };
}

async function runPass3_IsolatedDesktopMT(browser, isolatedPort, opts) {
  const origin = `http://127.0.0.1:${isolatedPort}/`;
  const context = await browser.newContext({ viewport: { width: 1280, height: 720 } });
  context.setDefaultTimeout(opts.timeoutMs);
  try {
    const page = await context.newPage();
    const guards = attachPageGuards(page, origin);
    await guards.ready;

    await page.goto(origin, { waitUntil: 'domcontentloaded', timeout: opts.timeoutMs });

    const headers = await page.evaluate(async (url) => {
      const resp = await fetch(url);
      return {
        coop: resp.headers.get('cross-origin-opener-policy'),
        coep: resp.headers.get('cross-origin-embedder-policy'),
      };
    }, origin);
    assert(
      headers.coop === 'same-origin' && headers.coep === 'require-corp',
      `Pass 3: isolated server must send COOP/COEP headers (got ${JSON.stringify(headers)})`
    );

    await waitForSimulationReady(page, opts.timeoutMs);
    await waitFrames(page, 600);

    const navCount = guards.getNavigationCount();
    assert(navCount === 1, `Pass 3: expected navigationCount === 1 on pre-isolated server, got ${navCount}`);

    const boot = await page.evaluate(() => ({ ...window.__ARENA_SIM_BOOT__ }));
    assert(
      boot.crossOriginIsolated === true && boot.mode === 'mt' && boot.error === null,
      `Pass 3: expected crossOriginIsolated=true, mode="mt", error=null; got ${JSON.stringify(boot)}`
    );

    const canvasBox = await page.locator('#canvas').boundingBox();
    assert(
      canvasBox && canvasBox.width >= 1000 && canvasBox.height >= 600,
      `Pass 3: unexpected canvas bounding box: ${JSON.stringify(canvasBox)}`
    );

    // 1. Lazy MuJoCo worker untouched at boot + Tier-1 PBR loaded + live tier1 <-> tier0 toggle
    const mujocoBootBridge = await page.evaluate(() => {
      const m = window.__ARENA_SIM_MUJOCO__;
      if (!m || typeof m !== 'object') return null;
      return {
        available: Boolean(m.available),
        workerStarted: Boolean(m.workerStarted),
        backend: m.backend || null,
        mujocoVersion: m.mujocoVersion || null,
        hasLoadBench: typeof m.loadBench === 'function',
        hasStepBench: typeof m.stepBench === 'function',
        hasResetBench: typeof m.resetBench === 'function',
        hasDispose: typeof m.dispose === 'function',
      };
    });
    assert(
      mujocoBootBridge &&
        mujocoBootBridge.available === true &&
        mujocoBootBridge.workerStarted === false &&
        mujocoBootBridge.hasLoadBench &&
        mujocoBootBridge.hasStepBench &&
        mujocoBootBridge.hasResetBench &&
        mujocoBootBridge.hasDispose,
      `Pass 3: window.__ARENA_SIM_MUJOCO__ missing or started prematurely at boot: ${JSON.stringify(mujocoBootBridge)}`
    );

    const diag0 = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(diag0 && diag0.ready === true, 'Pass 3: diag0.ready must be true');
    assert(diag0.world_id === 'world-ccw-line-sq-adv-align', `Pass 3: unexpected default world ${diag0.world_id}`);
    assert(diag0.mobile_touch_visible === false, 'Pass 3: desktop mobile_touch_visible must be false');
    assert(diag0.camera_mode === 'orbit', `Pass 3: expected default camera orbit, got ${diag0.camera_mode}`);
    assert(diag0.visual_tier === 'tier1', `Pass 3: expected default visual_tier=tier1, got ${diag0.visual_tier}`);
    assert(
      Number(diag0.tier1_loaded_count) >= 12,
      `Pass 3: expected >= 12 Tier-1 PBR assets cached on initial scene, got ${diag0.tier1_loaded_count}`
    );
    assert(
      diag0.soft_contact_slot_ready === true &&
        diag0.soft_contact_state &&
        diag0.soft_contact_state.worker_started === false,
      `Pass 3: expected lazy soft-contact slot at boot, got ${JSON.stringify(diag0.soft_contact_state)}`
    );
    // Preserve clean boot defaults (Wave 78 reference ghost strictly OFF at boot alongside PiP/minimap/heatmap;
    // v9 defaults: 14 mm pit rail, 0.0 in G02, audio muted, vault not auto-restored, 4 MuJoCo benches)
    assert(
      diag0.robot_config &&
        diag0.robot_config.chassis_id === 'square_10in' &&
        diag0.obstacle_preset === 'single_plush' &&
        diag0.hardware_noise_profile === 'nominal' &&
        diag0.lighting_mood === 'studio_bright' &&
        diag0.pit_fixture_enabled === true &&
        Math.abs(Number(diag0.g02_tolerance_in)) < 1e-6 &&
        diag0.audio_enabled === false &&
        diag0.vault_auto_restored === false &&
        Array.isArray(diag0.soft_contact_benches) &&
        JSON.stringify(diag0.soft_contact_benches) === JSON.stringify([
          'tire_acquisition_bench',
          'plush_obstacle_contact_bench',
          'drivetrain_traction_curb_bench',
          'flat_floor_tire_acquisition_bench',
          'bore_mandrel_fork_bench',
        ]) &&
        diag0.pip_fpv_enabled === false &&
        diag0.minimap_enabled === false &&
        diag0.reference_ghost_pinned === false &&
        diag0.reference_ghost_visible === false &&
        diag0.overlay_flags &&
        diag0.overlay_flags.contact_heatmap === false &&
        diag0.overlay_flags.reference_ghost === false,
      `Pass 3: boot default invariant drifted: ${JSON.stringify({
        chassis: diag0.robot_config && diag0.robot_config.chassis_id,
        obs: diag0.obstacle_preset,
        noise: diag0.hardware_noise_profile,
        mood: diag0.lighting_mood,
        pitFixture: diag0.pit_fixture_enabled,
        g02TolIn: diag0.g02_tolerance_in,
        audioEnabled: diag0.audio_enabled,
        vaultAutoRestored: diag0.vault_auto_restored,
        softContactBenches: diag0.soft_contact_benches,
        pip: diag0.pip_fpv_enabled,
        minimap: diag0.minimap_enabled,
        refPinned: diag0.reference_ghost_pinned,
        refVis: diag0.reference_ghost_visible,
        overlays: diag0.overlay_flags,
      })}`
    );

    // Pause during initial visual comparison & inspection so screenshots are crisp & deterministic
    await page.evaluate(() => window.__ARENA_SIM__.setPaused(true));
    await waitFrames(page, 300);
    const tier1ArenaShot = await captureAndVerify(page, opts.shotsDir, '02-desktop-mt-arena.png');

    // Toggle tier1 -> tier0 -> tier1 live
    const t0Res = await page.evaluate(() => window.__ARENA_SIM__.setVisualTier('tier0'));
    await waitFrames(page, 300);
    const diagT0 = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      t0Res && t0Res.ok === true && diagT0.visual_tier === 'tier0',
      `Pass 3: setVisualTier("tier0") failed: ${JSON.stringify({ t0Res, tier: diagT0.visual_tier })}`
    );
    const tier0Buf = await page.screenshot({ type: 'png' });
    const tier0Stats = analyzePngBuffer(tier0Buf);
    assert(
      !tier0Buf.equals(tier1ArenaShot.buf),
      'Pass 3: tier0 blockout render must visually differ from tier1 PBR render'
    );

    const t1Res = await page.evaluate(() => window.__ARENA_SIM__.setVisualTier('tier1'));
    await waitFrames(page, 300);
    const diagT1 = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      t1Res && t1Res.ok === true && diagT1.visual_tier === 'tier1',
      `Pass 3: setVisualTier("tier1") restore failed: ${JSON.stringify({ t1Res, tier: diagT1.visual_tier })}`
    );

    // 2. World switching + experimental placeholder confirmation
    const wSmall = await page.evaluate(() => window.__ARENA_SIM__.setWorld('world-ccw-line-sq-adv-small', 102));
    assert(
      wSmall && wSmall.ok === true && wSmall.experimental_placeholder === true,
      `Pass 3: world-ccw-line-sq-adv-small expected experimental_placeholder=true, got ${JSON.stringify(wSmall)}`
    );
    const wCw = await page.evaluate(() => window.__ARENA_SIM__.setWorld('world-cw-line-sq-adv-align', 101));
    assert(
      wCw && wCw.ok === true && wCw.world_id === 'world-cw-line-sq-adv-align' && wCw.experimental_placeholder === false,
      `Pass 3: world-cw-line-sq-adv-align switch failed: ${JSON.stringify(wCw)}`
    );
    const wEnf = await page.evaluate(() => window.__ARENA_SIM__.setWorld('world-ccw-line-sq-enf-align', 103));
    const diagEnf = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      wEnf &&
        wEnf.ok === true &&
        diagEnf.world_id === 'world-ccw-line-sq-enf-align' &&
        diagEnf.experimental_placeholder === true &&
        String(diagEnf.placeholder_reason || '').toLowerCase().includes('enforced'),
      `Pass 3: world-ccw-line-sq-enf-align placeholder verification failed: ${JSON.stringify({
        wEnf,
        exp: diagEnf.experimental_placeholder,
        reason: diagEnf.placeholder_reason,
      })}`
    );
    const wDefault = await page.evaluate(() => window.__ARENA_SIM__.setWorld('world-ccw-line-sq-adv-align', 100));
    assert(
      wDefault && wDefault.ok === true && wDefault.experimental_placeholder === false,
      `Pass 3: restore default world failed: ${JSON.stringify(wDefault)}`
    );

    // 3. Live robot part swaps (exercise all remaining Tier-1 GLBs + mass/10in/8mm motor-gap gates)
    // First warm 60mm & 90mm wheels briefly, verify default 190 mm track fails 8 mm motor-gap gate
    assert(
      diag0.gates && diag0.gates.sizing_box_pass === true && diag0.gates.motor_gap_pass === false,
      `Pass 3: expected default 190mm track to pass 10in & fail 8mm gap, got ${JSON.stringify(diag0.gates)}`
    );
    await page.evaluate(() => window.__ARENA_SIM__.applyRobotPatch({ wheel_id: '60mm_high_grip' }));
    await page.evaluate(() => window.__ARENA_SIM__.applyRobotPatch({ wheel_id: '90mm_wide' }));

    // Check oversize 11 in chassis fails 10 in sizing box gate, then apply round_10in + high_speed_50to1 + compliant_roller_scoop
    const oversizeRes = await page.evaluate(() =>
      window.__ARENA_SIM__.applyRobotPatch({ chassis_id: 'custom', chassis_width_in: 11.0, chassis_length_in: 10.0 })
    );
    assert(
      oversizeRes && oversizeRes.ok === true && oversizeRes.gates && oversizeRes.gates.sizing_box_pass === false,
      `Pass 3: 11.0 in chassis must fail 10 in sizing-box gate, got ${JSON.stringify(oversizeRes)}`
    );

    // Invalid patch rejected atomically
    const invalidPatch = await page.evaluate(() =>
      window.__ARENA_SIM__.applyRobotPatch({ chassis_mass_kg: 0.0 })
    );
    assert(invalidPatch && invalidPatch.ok === false, 'Pass 3: zero chassis mass patch must be rejected');

    const swapRes = await page.evaluate(() =>
      window.__ARENA_SIM__.applyRobotPatch({
        chassis_id: 'round_10in',
        motor_id: 'high_speed_50to1',
        wheel_id: '80mm_rubber',
        mechanism_id: 'compliant_roller_scoop',
        track_mm: 210.0,
      })
    );
    const diagSwapped = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      swapRes &&
        swapRes.ok === true &&
        diagSwapped.robot_config.chassis_id === 'round_10in' &&
        diagSwapped.robot_config.motor_id === 'high_speed_50to1' &&
        diagSwapped.robot_config.mechanism_id === 'compliant_roller_scoop' &&
        diagSwapped.gates.sizing_box_pass === true &&
        diagSwapped.gates.motor_gap_pass === true &&
        Number(diagSwapped.gates.motor_gap_mm) >= 8.0 &&
        Math.abs(Number(diagSwapped.gates.total_mass_kg) - Number(diag0.gates.total_mass_kg)) > 0.01 &&
        Number(diagSwapped.gates.max_wheel_speed_m_s) > Number(diag0.gates.max_wheel_speed_m_s),
      `Pass 3: round_10in + high_speed_50to1 + compliant_roller_scoop swap check failed: ${JSON.stringify({
        swapRes,
        gates: diagSwapped.gates,
      })}`
    );

    // 4. Exploded Assembly slider (0.0 -> 1.0 -> 0.0) + 10 in sizing-box cage
    await page.evaluate(() => window.__ARENA_SIM__.applyPreset('exploded_assembly'));
    await waitFrames(page, 400);
    const diagExp = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      Math.abs(Number(diagExp.exploded_factor) - 1.0) < 1e-4 &&
        diagExp.sizing_box_visible === true &&
        diagExp.active_drawer === 'assembly',
      `Pass 3: exploded_assembly preset state mismatch: ${JSON.stringify({
        exploded_factor: diagExp.exploded_factor,
        sizing_box_visible: diagExp.sizing_box_visible,
        active_drawer: diagExp.active_drawer,
      })}`
    );
    const explodedShot = await captureAndVerify(page, opts.shotsDir, '03-exploded-assembly.png');
    assert(!explodedShot.buf.equals(tier1ArenaShot.buf), 'Pass 3: exploded assembly view must differ from default');

    await page.evaluate(() => {
      window.__ARENA_SIM__.setExplodedFactor(0.0);
      window.__ARENA_SIM__.setSizingBoxVisible(false);
      window.__ARENA_SIM__.setActiveDrawer('');
    });
    const diagAssembled = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      Math.abs(Number(diagAssembled.exploded_factor)) < 1e-4 && diagAssembled.sizing_box_visible === false,
      `Pass 3: failed to restore exploded_factor=0.0`
    );

    // 5. All 4 cameras (orbit, chase, onboard, walk) + ToF/EKF overlays
    const ovRes = await page.evaluate(() =>
      window.__ARENA_SIM__.setOverlayFlags({
        tof_rays: true,
        camera_cone: true,
        ekf_ghost: true,
        planned_path: true,
        clearance_gaps: true,
        colliders: false,
      })
    );
    assert(ovRes && ovRes.ok === true, `Pass 3: setOverlayFlags failed: ${JSON.stringify(ovRes)}`);

    let onboardShot = null;
    for (const cmode of ['chase', 'onboard', 'walk', 'orbit']) {
      const cres = await page.evaluate((m) => window.__ARENA_SIM__.setCameraMode(m), cmode);
      await waitFrames(page, 350);
      const cdiag = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
      assert(
        cres && cres.ok === true && cdiag.camera_mode === cmode,
        `Pass 3: failed to switch camera mode to ${cmode}`
      );
      if (cmode === 'onboard') {
        onboardShot = await captureAndVerify(page, opts.shotsDir, '04-onboard-cam.png');
        assert(
          !onboardShot.buf.equals(tier1ArenaShot.buf),
          'Pass 3: onboard camera screenshot must visually differ from orbit camera'
        );
      }
    }

    // 6. Build Mode placing a plush_guide + human_disc and verifying live clearance warning + all 18 Tier-1 GLBs cached
    await page.evaluate(() => window.__ARENA_SIM__.applyPreset('edit_arena'));
    const placeHuman = await page.evaluate(() =>
      window.__ARENA_SIM__.placeBuildItem('human_disc', 38.0, 24.0, 0.0)
    );
    const placePlush = await page.evaluate(() =>
      window.__ARENA_SIM__.placeBuildItem('plush_guide', 62.0, 12.25, 0.0)
    );
    await waitFrames(page, 400);
    const diagBuild = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      placeHuman && placeHuman.ok === true && placePlush && placePlush.ok === true,
      `Pass 3: Build Mode placements failed: ${JSON.stringify({ placeHuman, placePlush })}`
    );
    assert(
      diagBuild.build_mode_active === true &&
        Array.isArray(diagBuild.clearance_warnings) &&
        diagBuild.clearance_warnings.length > 0,
      `Pass 3: expected active build mode and live clearance warning, got ${JSON.stringify({
        build_mode_active: diagBuild.build_mode_active,
        clearance_warnings: diagBuild.clearance_warnings,
      })}`
    );
    assert(
      Number(diagBuild.tier1_loaded_count) >= 18,
      `Pass 3: expected all 18 Tier-1 PBR GLBs cached after part/world/build coverage, got ${diagBuild.tier1_loaded_count}`
    );
    const buildShot = await captureAndVerify(page, opts.shotsDir, '05-build-mode-swap.png');
    const rstBuildRes = await page.evaluate(() => {
      const preDup = Number(window.__ARENA_SIM__.getDiagnostics().build_item_count);
      const cycSel = window.__ARENA_SIM__.cycleBuildSelection(1);
      const nudgeOk = window.__ARENA_SIM__.nudgeSelectedBuildItem(0.5, 0.0);
      const dupOk = window.__ARENA_SIM__.duplicateSelectedBuildItem(2.0, 0.0);
      const beforeCount = Number(window.__ARENA_SIM__.getDiagnostics().build_item_count);
      const rstLayout = window.__ARENA_SIM__.resetBuildLayout();
      const baseCount = Number(window.__ARENA_SIM__.getDiagnostics().build_item_count);
      const undoRst = window.__ARENA_SIM__.undoBuildEdit();
      const afterUndoCount = Number(window.__ARENA_SIM__.getDiagnostics().build_item_count);
      const redoRst = window.__ARENA_SIM__.redoBuildEdit();
      const afterRedoCount = Number(window.__ARENA_SIM__.getDiagnostics().build_item_count);
      const rstCam = window.__ARENA_SIM__.resetCamera();
      return { preDup, cycSel, nudgeOk, dupOk, beforeCount, rstLayout, baseCount, undoRst, afterUndoCount, redoRst, afterRedoCount, rstCam };
    });
    assert(
      rstBuildRes &&
        rstBuildRes.cycSel &&
        rstBuildRes.cycSel.ok === true &&
        rstBuildRes.nudgeOk &&
        rstBuildRes.nudgeOk.ok === true &&
        rstBuildRes.dupOk &&
        rstBuildRes.dupOk.ok === true &&
        rstBuildRes.beforeCount === rstBuildRes.preDup + 1 &&
        rstBuildRes.rstLayout &&
        rstBuildRes.rstLayout.ok === true &&
        rstBuildRes.rstLayout.build_mode_active === true &&
        rstBuildRes.undoRst &&
        rstBuildRes.undoRst.ok === true &&
        rstBuildRes.afterUndoCount === rstBuildRes.beforeCount &&
        rstBuildRes.redoRst &&
        rstBuildRes.redoRst.ok === true &&
        rstBuildRes.afterRedoCount === rstBuildRes.baseCount &&
        rstBuildRes.rstCam &&
        rstBuildRes.rstCam.ok === true,
      `Pass 3: Wave 31/37/38/39 Build Mode nudge/dup/reset/undo/redo/resetCamera failed: ${JSON.stringify(rstBuildRes)}`
    );
    await page.evaluate(() => {
      window.__ARENA_SIM__.setBuildMode(false);
      window.__ARENA_SIM__.setActiveDrawer('');
    });

    // 7. Autonomous stepping (Physical Jolt Exchange & Timed Parity toggle) + custom rl-policy/1 import & atomic rollback
    await page.evaluate(() => window.__ARENA_SIM__.setWorld('world-ccw-line-sq-adv-align', 100));
    await page.evaluate(() => window.__ARENA_SIM__.setExchangeMode(true));
    const stepPhys = await page.evaluate(() => window.__ARENA_SIM__.stepTicks(90));
    assert(
      stepPhys &&
        Number(stepPhys.sim_ticks) === 90 &&
        Number(stepPhys.sim_time_s) > 0.7 &&
        stepPhys.phase !== 'WAIT_START' &&
        stepPhys.physical_exchange === true &&
        Array.isArray(stepPhys.pose_in) &&
        stepPhys.pose_in.every((n) => typeof n === 'number' && Number.isFinite(n)) &&
        Number(stepPhys.pose_in[0]) > 19.6,
      `Pass 3: physical exchange autonomous step failed: ${JSON.stringify({
        ticks: stepPhys && stepPhys.sim_ticks,
        phase: stepPhys && stepPhys.phase,
        pose: stepPhys && stepPhys.pose_in,
      })}`
    );

    const exTimed = await page.evaluate(() => window.__ARENA_SIM__.setExchangeMode(false));
    const stepTimed = await page.evaluate(() => window.__ARENA_SIM__.stepTicks(60));
    assert(
      exTimed &&
        exTimed.ok === true &&
        stepTimed &&
        stepTimed.physical_exchange === false &&
        Number(stepTimed.sim_ticks) === 60 &&
        stepTimed.phase !== 'WAIT_START',
      `Pass 3: timed parity autonomous step failed: ${JSON.stringify({
        exTimed,
        ticks: stepTimed && stepTimed.sim_ticks,
        phase: stepTimed && stepTimed.phase,
      })}`
    );
    await page.evaluate(() => window.__ARENA_SIM__.setExchangeMode(true));

    // Custom rl-policy/1 JSON import & corrupt-policy atomic rollback
    const weights38 = Array.from({ length: 38 }, (_, i) => (i % 2 === 0 ? 0.04 : -0.015));
    const customPolicyJson = JSON.stringify({
      schema: 'rl-policy/1',
      policy_id: 'web_e2e_custom_policy',
      training_world_id: 'world-ccw-line-sq-adv-align',
      robot_config_sha256: diagSwapped.robot_config_sha256,
      weights: weights38,
    });
    const rlImpOk = await page.evaluate((raw) => window.__ARENA_SIM__.importRlPolicyJson(raw), customPolicyJson);
    const diagRlOk = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      rlImpOk &&
        rlImpOk.ok === true &&
        diagRlOk.controller_mode === 'custom_rl_policy' &&
        diagRlOk.custom_policy_loaded === true &&
        diagRlOk.custom_policy_meta.policy_id === 'web_e2e_custom_policy',
      `Pass 3: valid rl-policy/1 import failed: ${JSON.stringify({ rlImpOk, diagRlOk })}`
    );

    for (const badPolicy of [
      JSON.stringify({ schema: 'rl-policy/1', policy_id: 'bad_37', weights: weights38.slice(0, 37) }),
      JSON.stringify({ schema: 'rl-policy/99', policy_id: 'bad_schema', weights: weights38 }),
      '{bad_json',
    ]) {
      const rlBad = await page.evaluate((raw) => window.__ARENA_SIM__.importRlPolicyJson(raw), badPolicy);
      const diagAfterBadRl = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
      assert(
        rlBad &&
          rlBad.ok === false &&
          diagAfterBadRl.custom_policy_loaded === true &&
          diagAfterBadRl.controller_mode === 'custom_rl_policy' &&
          diagAfterBadRl.custom_policy_meta.policy_id === 'web_e2e_custom_policy',
        `Pass 3: corrupt rl-policy import did not roll back atomically: ${JSON.stringify({
          rlBad,
          meta: diagAfterBadRl.custom_policy_meta,
        })}`
      );
    }

    const stepCustomRl = await page.evaluate(() => window.__ARENA_SIM__.stepTicks(60));
    assert(
      stepCustomRl &&
        Number(stepCustomRl.sim_ticks) === 60 &&
        stepCustomRl.controller_mode === 'custom_rl_policy' &&
        stepCustomRl.pose_in.every((n) => typeof n === 'number' && Number.isFinite(n)),
      `Pass 3: custom_rl_policy stepTicks(60) failed: ${JSON.stringify(stepCustomRl && stepCustomRl.pose_in)}`
    );

    // 7b. Built-in 3D-safe rl_single_plush_policy, driven_trail toggle, speed step, and CW world switch in live WASM
    const singleRlRes = await page.evaluate(() => {
      window.__ARENA_SIM__.setObstaclePreset('single_plush');
      const cr = window.__ARENA_SIM__.setController('rl_single_plush_policy');
      const st = window.__ARENA_SIM__.stepTicks(90);
      return { cr, st };
    });
    assert(
      singleRlRes &&
        singleRlRes.cr &&
        singleRlRes.cr.ok === true &&
        singleRlRes.st &&
        singleRlRes.st.controller_mode === 'rl_single_plush_policy' &&
        Number(singleRlRes.st.sim_ticks) === 90 &&
        Number(singleRlRes.st.driven_trail_points) > 0 &&
        singleRlRes.st.pose_in.every((n) => typeof n === 'number' && Number.isFinite(n)) &&
        singleRlRes.st.events &&
        typeof singleRlRes.st.events === 'object',
      `Pass 3: rl_single_plush_policy live WASM step failed: ${JSON.stringify({
        cr: singleRlRes && singleRlRes.cr,
        mode: singleRlRes && singleRlRes.st && singleRlRes.st.controller_mode,
        trail: singleRlRes && singleRlRes.st && singleRlRes.st.driven_trail_points,
      })}`
    );

    const speedAndCw = await page.evaluate(() => {
      const ovOff = window.__ARENA_SIM__.setOverlayFlags({ driven_trail: false });
      const ovOn = window.__ARENA_SIM__.setOverlayFlags({ driven_trail: true });
      const sp4 = window.__ARENA_SIM__.setSimSpeed(4.0);
      const sp1 = window.__ARENA_SIM__.setSimSpeed(1.0);
      const cw = window.__ARENA_SIM__.setWorld('world-cw-line-sq-adv-align', 102);
      const cwDiag = window.__ARENA_SIM__.getDiagnostics();
      const ccw = window.__ARENA_SIM__.setWorld('world-ccw-line-sq-adv-align', 100);
      window.__ARENA_SIM__.setController('classical');
      return { ovOff, ovOn, sp4, sp1, cw, cwDiag, ccw };
    });
    assert(
      speedAndCw &&
        speedAndCw.ovOff &&
        speedAndCw.ovOff.overlay_flags &&
        speedAndCw.ovOff.overlay_flags.driven_trail === false &&
        speedAndCw.ovOn &&
        speedAndCw.ovOn.overlay_flags &&
        speedAndCw.ovOn.overlay_flags.driven_trail === true &&
        speedAndCw.sp4 &&
        Math.abs(Number(speedAndCw.sp4.sim_speed) - 4.0) < 0.01 &&
        speedAndCw.sp1 &&
        Math.abs(Number(speedAndCw.sp1.sim_speed) - 1.0) < 0.01 &&
        speedAndCw.cw &&
        speedAndCw.cw.ok === true &&
        speedAndCw.cwDiag &&
        speedAndCw.cwDiag.world_id === 'world-cw-line-sq-adv-align' &&
        Number(speedAndCw.cwDiag.seed) === 102 &&
        speedAndCw.ccw &&
        speedAndCw.ccw.ok === true,
      `Pass 3: driven_trail/speed/CW WASM integration check failed: ${JSON.stringify({
        sp4: speedAndCw && speedAndCw.sp4,
        cwWorld: speedAndCw && speedAndCw.cwDiag && speedAndCw.cwDiag.world_id,
      })}`
    );

    // 7c. Wave 26-27: sensed_recovery + 3D sensed_map overlay + camera_read + manual_teleop live WASM integration
    const sensedAndTeleop = await page.evaluate(() => {
      const scRes = window.__ARENA_SIM__.setController('sensed_recovery');
      const smOff = window.__ARENA_SIM__.setOverlayFlags({ sensed_map: false });
      const smOn = window.__ARENA_SIM__.setOverlayFlags({ sensed_map: true });
      const stSensed = window.__ARENA_SIM__.stepTicks(90);
      const mtRes = window.__ARENA_SIM__.setController('manual_teleop');
      const stManual = window.__ARENA_SIM__.stepTicks(20);
      const urlRes = window.__ARENA_SIM__.applyUrlParams({ cam: 'chase', speed: 2 });
      const shareQ = window.__ARENA_SIM__.getShareQuery();
      const pipOn = window.__ARENA_SIM__.setPipFpvEnabled(true);
      const pipOff = window.__ARENA_SIM__.setPipFpvEnabled(false);
      const repOn = window.__ARENA_SIM__.setReplayActive(true);
      const repScrub = window.__ARENA_SIM__.scrubReplayIndex(0);
      const repOff = window.__ARENA_SIM__.setReplayActive(false);
      const hnOn = window.__ARENA_SIM__.setHardwareNoiseProfile('bench_conservative');
      const hnOff = window.__ARENA_SIM__.setHardwareNoiseProfile('nominal');
      const picoPy = window.__ARENA_SIM__.exportPico2ConfigPy();
      window.__ARENA_SIM__.applyUrlParams({ cam: 'orbit', speed: 1, ctrl: 'classical' });
      return { scRes, smOff, smOn, stSensed, mtRes, stManual, urlRes, shareQ, pipOn, pipOff, repOn, repScrub, repOff, hnOn, hnOff, picoPy };
    });
    assert(
      sensedAndTeleop &&
        sensedAndTeleop.scRes &&
        sensedAndTeleop.scRes.ok === true &&
        sensedAndTeleop.smOff &&
        sensedAndTeleop.smOff.overlay_flags &&
        sensedAndTeleop.smOff.overlay_flags.sensed_map === false &&
        sensedAndTeleop.smOn &&
        sensedAndTeleop.smOn.overlay_flags &&
        sensedAndTeleop.smOn.overlay_flags.sensed_map === true &&
        sensedAndTeleop.stSensed &&
        sensedAndTeleop.stSensed.controller_mode === 'sensed_recovery' &&
        Number.isInteger(Number(sensedAndTeleop.stSensed.sensed_vehicle_count)) &&
        Number(sensedAndTeleop.stSensed.sensed_vehicle_count) >= 0 &&
        sensedAndTeleop.stSensed.camera_read &&
        typeof sensedAndTeleop.stSensed.camera_read.tag_visible === 'boolean' &&
        sensedAndTeleop.mtRes &&
        sensedAndTeleop.mtRes.ok === true &&
        sensedAndTeleop.stManual &&
        sensedAndTeleop.stManual.controller_mode === 'manual_teleop' &&
        sensedAndTeleop.stManual.pose_in.every((n) => typeof n === 'number' && Number.isFinite(n)) &&
        sensedAndTeleop.urlRes &&
        sensedAndTeleop.urlRes.ok === true &&
        typeof sensedAndTeleop.shareQ === 'string' &&
        sensedAndTeleop.shareQ.includes('cam=chase') &&
        sensedAndTeleop.shareQ.includes('speed=2') &&
        sensedAndTeleop.pipOn &&
        sensedAndTeleop.pipOn.ok === true &&
        sensedAndTeleop.pipOn.pip_fpv_enabled === true &&
        sensedAndTeleop.pipOff &&
        sensedAndTeleop.pipOff.ok === true &&
        sensedAndTeleop.pipOff.pip_fpv_enabled === false &&
        sensedAndTeleop.repOn &&
        sensedAndTeleop.repOn.ok === true &&
        sensedAndTeleop.repOn.replay_active === true &&
        sensedAndTeleop.repScrub &&
        sensedAndTeleop.repScrub.ok === true &&
        Number(sensedAndTeleop.repScrub.replay_index) === 0 &&
        sensedAndTeleop.repOff &&
        sensedAndTeleop.repOff.ok === true &&
        sensedAndTeleop.repOff.replay_active === false &&
        sensedAndTeleop.hnOn &&
        sensedAndTeleop.hnOn.ok === true &&
        sensedAndTeleop.hnOn.hardware_noise_profile === 'bench_conservative' &&
        sensedAndTeleop.hnOff &&
        sensedAndTeleop.hnOff.ok === true &&
        sensedAndTeleop.hnOff.hardware_noise_profile === 'nominal' &&
        typeof sensedAndTeleop.picoPy === 'string' &&
        sensedAndTeleop.picoPy.includes('COUNTS_PER_OUTPUT_REV = 800') &&
        sensedAndTeleop.picoPy.includes('AUTO_STOP_MS = 178000') &&
        sensedAndTeleop.picoPy.includes('UNVALIDATED simulation-derived starting values'),
      `Pass 3: sensed_recovery / sensed_map / manual_teleop WASM check failed: ${JSON.stringify({
        sensedCount: sensedAndTeleop && sensedAndTeleop.stSensed && sensedAndTeleop.stSensed.sensed_vehicle_count,
        cameraRead: sensedAndTeleop && sensedAndTeleop.stSensed && sensedAndTeleop.stSensed.camera_read,
        manualMode: sensedAndTeleop && sensedAndTeleop.stManual && sensedAndTeleop.stManual.controller_mode,
      })}`
    );

    // 8. Lazy real @mujoco/mujoco@4.1.0 WASM Web Worker across ALL 3 benches
    const preBenchWorker = await page.evaluate(() => ({
      bridgeStarted: Boolean(window.__ARENA_SIM_MUJOCO__ && window.__ARENA_SIM_MUJOCO__.workerStarted),
      diagStarted: Boolean(window.__ARENA_SIM__.getDiagnostics().soft_contact_state.worker_started),
    }));
    assert(
      preBenchWorker.bridgeStarted === false && preBenchWorker.diagStarted === false,
      `Pass 3: MuJoCo WASM worker started prematurely before opening bench: ${JSON.stringify(preBenchWorker)}`
    );

    const waitForSoftState = async (predicate, label, waitTimeoutMs = 25000) => {
      const deadline = Date.now() + waitTimeoutMs;
      let latest = null;
      while (Date.now() < deadline) {
        latest = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics().soft_contact_state);
        if (latest && predicate(latest)) {
          return latest;
        }
        await page.waitForTimeout(100);
      }
      throw new Error(
        `Pass 3: timed out waiting for MuJoCo WASM ${label}; last=${JSON.stringify(latest)}`
      );
    };

    // Open Soft Bench drawer -> starts lazy worker on tire_acquisition_bench
    await page.evaluate(() => window.__ARENA_SIM__.applyPreset('soft_contact_bench'));
    const workerStartedAfterOpen = await page.evaluate(() =>
      Boolean(window.__ARENA_SIM_MUJOCO__ && window.__ARENA_SIM_MUJOCO__.workerStarted)
    );
    assert(workerStartedAfterOpen === true, 'Pass 3: MuJoCo WASM worker must start when soft_contact bench opens');

    // Bench 1: tire_acquisition_bench (nominal -> lift_stall -> gate_pinch_jam -> reset)
    await waitForSoftState(
      (sc) => sc.bench_id === 'tire_acquisition_bench' && sc.backend === 'wasm_worker' && sc.worker_started === true,
      'tire_acquisition_bench wasm_worker init'
    );
    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        { lift_force_n: 8.0, gate_force_n: 4.0, gate_stroke_mm: 54.0, lateral_offset_mm: 0.0 },
        450,
        true
      )
    );
    const tireNom = await waitForSoftState(
      (sc) => sc.bench_id === 'tire_acquisition_bench' && sc.backend === 'wasm_worker' && Number(sc.step_count) >= 450,
      'tire_acquisition_bench nominal'
    );
    assert(
      tireNom.all_finite === true &&
        tireNom.mujoco_version === '4.1.0' &&
        Number(tireNom.displacement_mm) > 12.0 &&
        Array.isArray(tireNom.active_hazards) &&
        tireNom.active_hazards.length === 0,
      `Pass 3: tire_acquisition_bench nominal invalid: ${JSON.stringify(tireNom)}`
    );

    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        { lift_force_n: 0.4, gate_force_n: 4.0, gate_stroke_mm: 54.0, lateral_offset_mm: 0.0 },
        450,
        true
      )
    );
    const tireStall = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'tire_acquisition_bench' &&
        Number(sc.step_count) >= 450 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.includes('mujoco_lift_stall'),
      'tire_acquisition_bench mujoco_lift_stall'
    );
    assert(tireStall.all_finite === true, `Pass 3: tire_stall non-finite: ${JSON.stringify(tireStall)}`);

    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        { lift_force_n: 8.0, gate_force_n: 28.0, gate_stroke_mm: 54.0, lateral_offset_mm: 0.0 },
        450,
        true
      )
    );
    const tirePinch = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'tire_acquisition_bench' &&
        Number(sc.step_count) >= 450 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.includes('mujoco_gate_pinch_jam'),
      'tire_acquisition_bench mujoco_gate_pinch_jam'
    );
    assert(
      tirePinch.all_finite === true && Number(tirePinch.peak_force_n) > 15.0,
      `Pass 3: tire_pinch invalid: ${JSON.stringify(tirePinch)}`
    );

    await page.evaluate(() => window.__ARENA_SIM__.resetSoftContactBench());
    const tireReset = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'tire_acquisition_bench' &&
        Number(sc.step_count) === 0 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.length === 0 &&
        sc.all_finite === true,
      'tire_acquisition_bench reset'
    );

    // Bench 2: plush_obstacle_contact_bench (nominal -> mujoco_plush_wedge_stall + screenshot -> reset)
    await page.evaluate(() => window.__ARENA_SIM__.openSoftContactBench('plush_obstacle_contact_bench'));
    await waitForSoftState(
      (sc) => sc.bench_id === 'plush_obstacle_contact_bench' && sc.backend === 'wasm_worker' && Number(sc.step_count) === 0,
      'plush_obstacle_contact_bench init'
    );
    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench({ approach_speed_m_s: 0.25, lateral_offset_mm: 15.0 }, 350, true)
    );
    const plushNom = await waitForSoftState(
      (sc) => sc.bench_id === 'plush_obstacle_contact_bench' && Number(sc.step_count) >= 350,
      'plush_obstacle_contact_bench nominal'
    );
    assert(
      plushNom.all_finite === true &&
        Number(plushNom.displacement_mm) > 5.0 &&
        Array.isArray(plushNom.active_hazards) &&
        plushNom.active_hazards.length === 0,
      `Pass 3: plush_obstacle_contact_bench nominal invalid: ${JSON.stringify(plushNom)}`
    );

    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench({ approach_speed_m_s: 1.0, lateral_offset_mm: 45.0 }, 350, true)
    );
    const plushOverload = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'plush_obstacle_contact_bench' &&
        Number(sc.step_count) >= 350 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.includes('mujoco_plush_wedge_stall'),
      'plush_obstacle_contact_bench mujoco_plush_wedge_stall'
    );
    assert(
      plushOverload.all_finite === true &&
        Number(plushOverload.peak_force_n) > 18.0 &&
        plushOverload.delta_vs_nominal &&
        plushOverload.delta_vs_nominal.has_delta === true &&
        Number(plushOverload.delta_vs_nominal.peak_force_n) > 50.0,
      `Pass 3: plush_overload (or Wave 35 delta_vs_nominal) invalid: ${JSON.stringify(plushOverload)}`
    );

    await waitFrames(page, 350);
    const mujocoShot = await captureAndVerify(page, opts.shotsDir, '06-mujoco-soft-contact.png');

    // Wave 26: Nominal Test recovery after overload clears hazards cleanly in live MuJoCo WASM Worker
    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench({ approach_speed_m_s: 0.25, lateral_offset_mm: 15.0 }, 200, true)
    );
    const plushRecovered = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'plush_obstacle_contact_bench' &&
        Number(sc.step_count) >= 200 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.length === 0 &&
        sc.all_finite === true,
      'plush_obstacle_contact_bench nominal recovery after overload'
    );
    assert(
      plushRecovered.all_finite === true &&
        plushRecovered.active_hazards.length === 0 &&
        plushRecovered.delta_vs_nominal &&
        plushRecovered.delta_vs_nominal.has_delta === true &&
        Math.abs(Number(plushRecovered.delta_vs_nominal.peak_force_n)) < 5.0,
      `Pass 3: plush nominal recovery (or Wave 35 delta_vs_nominal) invalid: ${JSON.stringify(plushRecovered)}`
    );

    await page.evaluate(() => window.__ARENA_SIM__.resetSoftContactBench());
    const plushReset = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'plush_obstacle_contact_bench' &&
        Number(sc.step_count) === 0 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.length === 0 &&
        sc.all_finite === true,
      'plush_obstacle_contact_bench reset'
    );
    assert(
      plushReset.delta_vs_nominal &&
        plushReset.delta_vs_nominal.has_delta === false &&
        plushReset.nominal_reference &&
        Number(plushReset.nominal_reference.peak_force_n) > 1.0,
      `Pass 3: Wave 35 plush reset nominal_reference/delta_vs_nominal invalid: ${JSON.stringify(plushReset)}`
    );

    // Bench 3: drivetrain_traction_curb_bench (nominal -> mujoco_wheel_slip_limit -> reset)
    await page.evaluate(() => window.__ARENA_SIM__.openSoftContactBench('drivetrain_traction_curb_bench'));
    await waitForSoftState(
      (sc) => sc.bench_id === 'drivetrain_traction_curb_bench' && sc.backend === 'wasm_worker' && Number(sc.step_count) === 0,
      'drivetrain_traction_curb_bench init'
    );
    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        { approach_speed_m_s: 0.30, surface_mu: 0.35, curb_height_mm: 0.0, max_torque_mode: false },
        450,
        true
      )
    );
    const driveNom = await waitForSoftState(
      (sc) => sc.bench_id === 'drivetrain_traction_curb_bench' && Number(sc.step_count) >= 450,
      'drivetrain_traction_curb_bench nominal'
    );
    assert(
      driveNom.all_finite === true &&
        Number(driveNom.displacement_mm) > 30.0 &&
        Number(driveNom.slip_ratio) < 0.35 &&
        Array.isArray(driveNom.active_hazards) &&
        driveNom.active_hazards.length === 0,
      `Pass 3: drivetrain nominal invalid: ${JSON.stringify(driveNom)}`
    );

    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        { approach_speed_m_s: 1.20, surface_mu: 0.25, curb_height_mm: 0.0, max_torque_mode: true },
        450,
        true
      )
    );
    const driveSlip = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'drivetrain_traction_curb_bench' &&
        Number(sc.step_count) >= 450 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.includes('mujoco_wheel_slip_limit'),
      'drivetrain_traction_curb_bench mujoco_wheel_slip_limit'
    );
    assert(
      driveSlip.all_finite === true && Number(driveSlip.slip_ratio) >= 0.35,
      `Pass 3: drivetrain slip invalid: ${JSON.stringify(driveSlip)}`
    );

    await page.evaluate(() => window.__ARENA_SIM__.resetSoftContactBench());
    const driveReset = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'drivetrain_traction_curb_bench' &&
        Number(sc.step_count) === 0 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.length === 0 &&
        sc.all_finite === true,
      'drivetrain_traction_curb_bench reset'
    );

    // Bench 4: flat_floor_tire_acquisition_bench (nominal -> mujoco_tire_push_away -> mujoco_scoop_floor_bind -> reset)
    await page.evaluate(() => window.__ARENA_SIM__.openSoftContactBench('flat_floor_tire_acquisition_bench'));
    await waitForSoftState(
      (sc) =>
        sc.bench_id === 'flat_floor_tire_acquisition_bench' &&
        sc.backend === 'wasm_worker' &&
        Number(sc.step_count) === 0,
      'flat_floor_tire_acquisition_bench init'
    );
    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        {
          lift_force_n: 8.0,
          gate_force_n: 4.0,
          gate_stroke_mm: 54.0,
          lateral_offset_mm: 0.0,
          approach_speed_m_s: 0.22,
          surface_mu: 0.65,
          curb_height_mm: 0.0,
        },
        450,
        true
      )
    );
    const flatNom = await waitForSoftState(
      (sc) => sc.bench_id === 'flat_floor_tire_acquisition_bench' && Number(sc.step_count) >= 450,
      'flat_floor_tire_acquisition_bench nominal'
    );
    assert(
      flatNom.all_finite === true &&
        Number(flatNom.displacement_mm) >= 12.0 &&
        Array.isArray(flatNom.active_hazards) &&
        flatNom.active_hazards.length === 0,
      `Pass 3: flat_floor_tire_acquisition_bench nominal invalid: ${JSON.stringify(flatNom)}`
    );

    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        {
          lift_force_n: 8.0,
          gate_force_n: 4.0,
          gate_stroke_mm: 54.0,
          lateral_offset_mm: 0.0,
          approach_speed_m_s: 0.55,
          surface_mu: 0.15,
          curb_height_mm: 0.0,
        },
        450,
        true
      )
    );
    const flatPushAway = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'flat_floor_tire_acquisition_bench' &&
        Number(sc.step_count) >= 450 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.includes('mujoco_tire_push_away'),
      'flat_floor_tire_acquisition_bench mujoco_tire_push_away'
    );
    assert(flatPushAway.all_finite === true, `Pass 3: flat_floor push_away non-finite: ${JSON.stringify(flatPushAway)}`);

    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        {
          lift_force_n: 8.0,
          gate_force_n: 4.0,
          gate_stroke_mm: 54.0,
          lateral_offset_mm: 0.0,
          approach_speed_m_s: 0.22,
          surface_mu: 0.65,
          curb_height_mm: 4.0,
        },
        450,
        true
      )
    );
    const flatFloorBind = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'flat_floor_tire_acquisition_bench' &&
        Number(sc.step_count) >= 450 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.includes('mujoco_scoop_floor_bind'),
      'flat_floor_tire_acquisition_bench mujoco_scoop_floor_bind'
    );
    assert(flatFloorBind.all_finite === true, `Pass 3: flat_floor floor_bind non-finite: ${JSON.stringify(flatFloorBind)}`);

    await page.evaluate(() => window.__ARENA_SIM__.resetSoftContactBench());
    const flatReset = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'flat_floor_tire_acquisition_bench' &&
        Number(sc.step_count) === 0 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.length === 0 &&
        sc.all_finite === true,
      'flat_floor_tire_acquisition_bench reset'
    );

    // Live browser WASM tire_mass_g / tire_ground_mu override sync + resetBench(robotParams) verification
    await page.evaluate(() => window.__ARENA_SIM__.stepSoftContactBench({}, 25, false));
    const flatBaseRest = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'flat_floor_tire_acquisition_bench' &&
        sc.backend === 'wasm_worker' &&
        Number(sc.step_count) >= 25,
      'flat_floor_tire_acquisition_bench baseline 78g rest'
    );
    await page.evaluate(() => {
      window.__ARENA_SIM__.setTireMassG(156.0);
      window.__ARENA_SIM__.setTireGroundMu(0.85);
      window.__ARENA_SIM__.resetSoftContactBench();
    });
    await waitForSoftState(
      (sc) =>
        sc.bench_id === 'flat_floor_tire_acquisition_bench' &&
        Number(sc.step_count) === 0 &&
        sc.all_finite === true,
      'flat_floor_tire_acquisition_bench 156g reset'
    );
    await page.evaluate(() => window.__ARENA_SIM__.stepSoftContactBench({}, 25, false));
    const flatHeavyRest = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'flat_floor_tire_acquisition_bench' &&
        sc.backend === 'wasm_worker' &&
        Number(sc.step_count) >= 25,
      'flat_floor_tire_acquisition_bench heavy 156g rest'
    );
    assert(
      flatBaseRest.all_finite === true &&
        flatHeavyRest.all_finite === true &&
        Number(flatBaseRest.contact_force_n) > 0.4 &&
        Number(flatHeavyRest.contact_force_n) > Number(flatBaseRest.contact_force_n) * 1.65,
      `Pass 3: WASM tire_mass_g override did not scale live MuJoCo resting contact force (78g=${flatBaseRest.contact_force_n}N, 156g=${flatHeavyRest.contact_force_n}N)`
    );
    await page.evaluate(() => {
      window.__ARENA_SIM__.setTireMassG(78.0);
      window.__ARENA_SIM__.setTireGroundMu(0.65);
      window.__ARENA_SIM__.resetSoftContactBench();
    });
    await waitForSoftState(
      (sc) =>
        sc.bench_id === 'flat_floor_tire_acquisition_bench' &&
        Number(sc.step_count) === 0 &&
        sc.all_finite === true,
      'flat_floor_tire_acquisition_bench restore 78g reset'
    );

    // Bench 5: bore_mandrel_fork_bench (nominal -> mujoco_mandrel_bore_miss -> mujoco_shoe_overclamp_jam -> reset)
    await page.evaluate(() => window.__ARENA_SIM__.openSoftContactBench('bore_mandrel_fork_bench'));
    await waitForSoftState(
      (sc) =>
        sc.bench_id === 'bore_mandrel_fork_bench' &&
        sc.backend === 'wasm_worker' &&
        Number(sc.step_count) === 0,
      'bore_mandrel_fork_bench init'
    );
    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        {
          lift_force_n: 10.0,
          gate_force_n: 6.0,
          gate_stroke_mm: 54.0,
          lateral_offset_mm: 0.0,
          surface_mu: 0.65,
        },
        450,
        true
      )
    );
    const mandrelNom = await waitForSoftState(
      (sc) => sc.bench_id === 'bore_mandrel_fork_bench' && Number(sc.step_count) >= 450,
      'bore_mandrel_fork_bench nominal'
    );
    assert(
      mandrelNom.all_finite === true &&
        Number(mandrelNom.displacement_mm) >= 12.0 &&
        Array.isArray(mandrelNom.active_hazards) &&
        mandrelNom.active_hazards.length === 0,
      `Pass 3: bore_mandrel_fork_bench nominal invalid: ${JSON.stringify(mandrelNom)}`
    );

    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        {
          lift_force_n: 10.0,
          gate_force_n: 6.0,
          gate_stroke_mm: 54.0,
          lateral_offset_mm: 24.0,
          surface_mu: 0.65,
        },
        450,
        true
      )
    );
    const mandrelMiss = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'bore_mandrel_fork_bench' &&
        Number(sc.step_count) >= 450 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.includes('mujoco_mandrel_bore_miss'),
      'bore_mandrel_fork_bench mujoco_mandrel_bore_miss'
    );
    assert(mandrelMiss.all_finite === true, `Pass 3: bore_mandrel miss non-finite: ${JSON.stringify(mandrelMiss)}`);

    await page.evaluate(() =>
      window.__ARENA_SIM__.stepSoftContactBench(
        {
          lift_force_n: 10.0,
          gate_force_n: 30.0,
          gate_stroke_mm: 54.0,
          lateral_offset_mm: 0.0,
          surface_mu: 0.65,
        },
        450,
        true
      )
    );
    const mandrelOverclamp = await waitForSoftState(
      (sc) =>
        sc.bench_id === 'bore_mandrel_fork_bench' &&
        Number(sc.step_count) >= 450 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.includes('mujoco_shoe_overclamp_jam'),
      'bore_mandrel_fork_bench mujoco_shoe_overclamp_jam'
    );
    assert(mandrelOverclamp.all_finite === true, `Pass 3: bore_mandrel overclamp non-finite: ${JSON.stringify(mandrelOverclamp)}`);

    await page.evaluate(() => window.__ARENA_SIM__.resetSoftContactBench());
    await waitForSoftState(
      (sc) =>
        sc.bench_id === 'bore_mandrel_fork_bench' &&
        Number(sc.step_count) === 0 &&
        Array.isArray(sc.active_hazards) &&
        sc.active_hazards.length === 0 &&
        sc.all_finite === true,
      'bore_mandrel_fork_bench reset'
    );

    // Browser Virtual E02/E03 JSONL export + direct E02 JSONL auto-fit round-trip (importCaliperBenchJson & importE02TelemetryJsonl)
    const e02Res = await page.evaluate(() => {
      const e02 = window.__ARENA_SIM__.exportVirtualE02Jsonl();
      const e03 = window.__ARENA_SIM__.exportVirtualE03Jsonl();
      const fit = window.__ARENA_SIM__.fitAndApplyVirtualE02MotorCal(e02);
      const diagAfter = window.__ARENA_SIM__.getDiagnostics();
      window.__ARENA_SIM__.applyRobotPatch({ motor_id: 'pololu_4754_70to1' });
      const benchE02 = window.__ARENA_SIM__.importCaliperBenchJson(e02);
      const diagBenchE02 = window.__ARENA_SIM__.getDiagnostics();
      window.__ARENA_SIM__.applyRobotPatch({ motor_id: 'pololu_4754_70to1' });
      const directE02 = window.__ARENA_SIM__.importE02TelemetryJsonl(e02);
      const diagDirectE02 = window.__ARENA_SIM__.getDiagnostics();
      window.__ARENA_SIM__.applyRobotPatch({ motor_id: 'pololu_4754_70to1' });
      return {
        e02Len: typeof e02 === 'string' ? e02.length : 0,
        e02HasBench: typeof e02 === 'string' && e02.includes('"mode":"BENCH"'),
        e03Len: typeof e03 === 'string' ? e03.length : 0,
        e03HasDrive: typeof e03 === 'string' && e03.includes('"mode":"DRIVE"'),
        fitOk: Boolean(fit && fit.ok),
        kL: Number(diagAfter && diagAfter.robot_config ? diagAfter.robot_config.k_rpm_per_duty_l : 0),
        kR: Number(diagAfter && diagAfter.robot_config ? diagAfter.robot_config.k_rpm_per_duty_r : 0),
        benchE02Ok: Boolean(benchE02 && benchE02.ok && benchE02.source_kind === 'e02_telemetry_jsonl'),
        benchE02KL: Number(diagBenchE02 && diagBenchE02.robot_config ? diagBenchE02.robot_config.k_rpm_per_duty_l : 0),
        directE02Ok: Boolean(directE02 && directE02.ok),
        directE02KR: Number(diagDirectE02 && diagDirectE02.robot_config ? diagDirectE02.robot_config.k_rpm_per_duty_r : 0),
      };
    });
    assert(
      e02Res.e02Len > 200 &&
        e02Res.e02HasBench &&
        e02Res.e03Len > 200 &&
        e02Res.e03HasDrive &&
        e02Res.fitOk &&
        e02Res.kL > 100.0 &&
        e02Res.kR > 100.0 &&
        e02Res.benchE02Ok &&
        e02Res.benchE02KL > 100.0 &&
        e02Res.directE02Ok &&
        e02Res.directE02KR > 100.0,
      `Pass 3: browser Virtual E02/E03 export & L/R auto-fit invalid: ${JSON.stringify(e02Res)}`
    );

    // Interactive desktop <-> narrow <-> desktop viewport resize thrashing with SideDrawer open
    await page.setViewportSize({ width: 480, height: 840 });
    await waitFrames(page, 250);
    await page.setViewportSize({ width: 1280, height: 720 });
    await waitFrames(page, 250);

    await page.evaluate(() => window.__ARENA_SIM__.setActiveDrawer(''));

    // 9. arena-sim/save/1 round-trip + corrupt-save atomic rollback + Run Telemetry JSON export
    const savedJson = await page.evaluate(() => window.__ARENA_SIM__.exportSaveJson());
    const parsedSave = JSON.parse(savedJson);
    assert(
      parsedSave &&
        parsedSave.schema === 'arena-sim/save/1' &&
        parsedSave.world_id === 'world-ccw-line-sq-adv-align' &&
        parsedSave.robot_config &&
        parsedSave.robot_config.chassis_id === 'round_10in' &&
        Array.isArray(parsedSave.items),
      `Pass 3: exportSaveJson schema/fields invalid: ${JSON.stringify(parsedSave && {
        schema: parsedSave.schema,
        world_id: parsedSave.world_id,
      })}`
    );

    // Mutate state away before testing corrupt saves + valid restore
    await page.evaluate(() => {
      window.__ARENA_SIM__.setWorld('world-cw-line-sq-adv-align', 107);
      window.__ARENA_SIM__.applyRobotPatch({ chassis_id: 'square_10in', mechanism_id: 'fork_and_54mm_gate' });
      window.__ARENA_SIM__.setVisualTier('tier0');
    });

    for (const badSave of [
      '{corrupt_json',
      JSON.stringify({ schema: 'arena-sim/save/99', world_id: 'world-ccw-line-sq-adv-align', items: [] }),
      JSON.stringify({ schema: 'arena-sim/save/1', world_id: 'nonexistent_world', items: [] }),
    ]) {
      const badImp = await page.evaluate((raw) => window.__ARENA_SIM__.importSaveJson(raw), badSave);
      const diagKeep = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
      assert(
        badImp &&
          badImp.ok === false &&
          diagKeep.world_id === 'world-cw-line-sq-adv-align' &&
          diagKeep.robot_config.chassis_id === 'square_10in' &&
          diagKeep.visual_tier === 'tier0',
        `Pass 3: corrupt save mutated state: ${JSON.stringify({ badImp, world_id: diagKeep.world_id })}`
      );
    }

    const goodImp = await page.evaluate((raw) => window.__ARENA_SIM__.importSaveJson(raw), savedJson);
    const diagRestored = await page.evaluate(() => window.__ARENA_SIM__.getDiagnostics());
    assert(
      goodImp &&
        goodImp.ok === true &&
        diagRestored.world_id === 'world-ccw-line-sq-adv-align' &&
        diagRestored.robot_config.chassis_id === 'round_10in' &&
        diagRestored.robot_config.mechanism_id === 'compliant_roller_scoop' &&
        diagRestored.visual_tier === 'tier1',
      `Pass 3: valid save restore drifted state: ${JSON.stringify({
        goodImp,
        world_id: diagRestored.world_id,
        chassis_id: diagRestored.robot_config.chassis_id,
        visual_tier: diagRestored.visual_tier,
      })}`
    );

    const telemJson = await page.evaluate(() => window.__ARENA_SIM__.exportRunTelemetryJson());
    const ledgerCsv = await page.evaluate(() => window.__ARENA_SIM__.exportRunLedgerCsv());
    const ledgerMd = await page.evaluate(() => window.__ARENA_SIM__.exportRunLedgerMarkdown());
    const parsedTelem = JSON.parse(telemJson);
    assert(
      typeof ledgerCsv === 'string' &&
        ledgerCsv.startsWith('run_num,world_id,obstacle_preset,seed,controller_mode,') &&
        ledgerCsv.includes(',provenance') &&
        typeof ledgerMd === 'string' &&
        ledgerMd.includes('Arena Sim Session Run Ledger') &&
        ledgerMd.includes('Not Physical Hardware'),
      `Pass 3: Wave 32/40 exportRunLedgerCsv/Markdown invalid: ${String(ledgerCsv).slice(0, 120)}`
    );
    const spRes = await page.evaluate(() => window.__ARENA_SIM__.stepPausedTicks(6));
    assert(
      spRes && spRes.ok === true && spRes.paused === true && Number(spRes.queued_ticks) === 6,
      `Pass 3: Wave 33 stepPausedTicks failed: ${JSON.stringify(spRes)}`
    );
    const wave34Res = await page.evaluate(() => {
      const demoOk = window.__ARENA_SIM__.applyDemoScenario('round_scoop_fpv');
      const syncedSearch = String(window.location.search || '');
      const dAfter = window.__ARENA_SIM__.getDiagnostics();
      const sbJson = window.__ARENA_SIM__.exportSoftContactJson();
      window.__ARENA_SIM__.applyUrlParams({
        world: 'world-ccw-line-sq-adv-align',
        seed: 100,
        obs: 'single_plush',
        ctrl: 'classical',
        profile: 'baseline_190',
        cam: 'orbit',
        speed: 1,
        paused: 1,
      });
      return { demoOk, syncedSearch, dAfter, sbJson };
    });
    const parsedSb = JSON.parse(wave34Res.sbJson);
    assert(
      wave34Res.demoOk &&
        wave34Res.demoOk.ok === true &&
        wave34Res.dAfter.camera_mode === 'onboard' &&
        wave34Res.dAfter.robot_config.chassis_id === 'round_10in' &&
        wave34Res.syncedSearch.includes('profile=round_scoop_202') &&
        wave34Res.syncedSearch.includes('cam=onboard') &&
        wave34Res.syncedSearch.includes('seed=102') &&
        parsedSb &&
        parsedSb.schema === 'arena-sim/soft-contact-snapshot/1' &&
        parsedSb.soft_contact_state &&
        typeof parsedSb.soft_contact_state === 'object',
      `Pass 3: Wave 34/36 applyDemoScenario/URL-sync/exportSoftContactJson failed: ${JSON.stringify({
        demoOk: wave34Res.demoOk,
        syncedSearch: wave34Res.syncedSearch,
        cam: wave34Res.dAfter && wave34Res.dAfter.camera_mode,
        schema: parsedSb && parsedSb.schema,
      })}`
    );

    // 10. Waves 47-50: Compact 8.5 in + rl_compact_8_5_policy, telemetry robotState & Browser Batch Sweep Lab,
    // FPV Reticle / Contact Heatmap / Workshop Viewpoints / Lighting Mood, and 1:1 Deck Drill SVG Export
    const w47to50Setup = await page.evaluate(() => {
      const demoC = window.__ARENA_SIM__.applyDemoScenario('compact_8_5_round');
      const rlC = window.__ARENA_SIM__.setController('rl_compact_8_5_policy');
      const stC = window.__ARENA_SIM__.stepTicks(45);
      const vpPit = window.__ARENA_SIM__.setOrbitViewpoint('pit_exchange');
      const moodDark = window.__ARENA_SIM__.setLightingMood('pit_contrast');
      const hmOn = window.__ARENA_SIM__.setOverlayFlags({ contact_heatmap: true });
      const drillSvg = window.__ARENA_SIM__.exportDeckDrillSvg();
      const wireSvg = window.__ARENA_SIM__.exportPico2WiringSvg();
      const repJson = window.__ARENA_SIM__.exportReplayJson();
      const badRep = window.__ARENA_SIM__.importReplayJson('{"schema":"arena-sim/replay/99","frames":[]}');
      const goodRep = window.__ARENA_SIM__.importReplayJson(repJson);
      window.__ARENA_SIM__.setReplayActive(false);
      const rs = window.__ARENA_SIM__.robotState || null;
      const diagC = window.__ARENA_SIM__.getDiagnostics();
      return { demoC, rlC, stC, vpPit, moodDark, hmOn, drillSvg, wireSvg, repJson, badRep, goodRep, rs, diagC };
    });
    assert(
      w47to50Setup &&
        w47to50Setup.demoC &&
        w47to50Setup.demoC.ok === true &&
        w47to50Setup.rlC &&
        w47to50Setup.rlC.ok === true &&
        w47to50Setup.stC &&
        w47to50Setup.stC.controller_mode === 'rl_compact_8_5_policy' &&
        w47to50Setup.stC.robot_config &&
        w47to50Setup.stC.robot_config.chassis_id === 'round_8_5in' &&
        w47to50Setup.stC.pose_in.every((n) => typeof n === 'number' && Number.isFinite(n)) &&
        w47to50Setup.vpPit &&
        w47to50Setup.vpPit.ok === true &&
        w47to50Setup.vpPit.orbit_viewpoint === 'pit_exchange' &&
        w47to50Setup.moodDark &&
        w47to50Setup.moodDark.ok === true &&
        w47to50Setup.moodDark.lighting_mood === 'pit_contrast' &&
        w47to50Setup.hmOn &&
        w47to50Setup.hmOn.overlay_flags &&
        w47to50Setup.hmOn.overlay_flags.contact_heatmap === true &&
        typeof w47to50Setup.drillSvg === 'string' &&
        w47to50Setup.drillSvg.includes('calibration_bar_100mm') &&
        w47to50Setup.drillSvg.includes('SYNTHETIC / UNMEASURED TEMPLATE') &&
        w47to50Setup.drillSvg.includes('round_8_5in') &&
        typeof w47to50Setup.wireSvg === 'string' &&
        w47to50Setup.wireSvg.includes('PROVISIONAL / UNVALIDATED') &&
        w47to50Setup.wireSvg.includes('GP6') &&
        w47to50Setup.wireSvg.includes('GP28') &&
        typeof w47to50Setup.repJson === 'string' &&
        w47to50Setup.repJson.includes('arena-sim/replay/1') &&
        w47to50Setup.badRep &&
        w47to50Setup.badRep.ok === false &&
        w47to50Setup.goodRep &&
        w47to50Setup.goodRep.ok === true &&
        w47to50Setup.diagC &&
        w47to50Setup.diagC.robot_state &&
        typeof w47to50Setup.diagC.robot_state.bus_v === 'number' &&
        typeof w47to50Setup.diagC.robot_state.current_a === 'number' &&
        typeof w47to50Setup.diagC.robot_state.slip_ratio === 'number',
      `Pass 3: Waves 47-50 compact/RL/viewpoint/lighting/heatmap/SVG/robot_state check failed: ${JSON.stringify({
        demoC: w47to50Setup && w47to50Setup.demoC,
        rlMode: w47to50Setup && w47to50Setup.stC && w47to50Setup.stC.controller_mode,
        vp: w47to50Setup && w47to50Setup.vpPit,
        mood: w47to50Setup && w47to50Setup.moodDark,
        rs: w47to50Setup && w47to50Setup.diagC && w47to50Setup.diagC.robot_state,
      })}`
    );

    // Wave v21/v22/v23: Unified browser file picker + drag-and-drop overlay + error toast + Escape cleanup + importAutoDetectFile round-trip
    const prevPausedForImport = await page.evaluate(() => {
      const d = window.__ARENA_SIM__.getDiagnostics();
      window.__ARENA_SIM__.setPaused(true);
      return Boolean(d && d.paused);
    });
    try {
      const autoImportRes = await page.evaluate(() => {
        const overlay = document.getElementById('drop-import-overlay');
        const errToast = document.getElementById('import-error-toast');
        const errToastText = document.getElementById('import-error-toast-text');
        const errToastClose = document.getElementById('import-error-toast-close');
        const srAlert = document.getElementById('import-sr-alert');
        const fileInput = document.getElementById('arena-file-input');
        const hasOpenPicker = typeof window.__ARENA_SIM_OPEN_FILE_PICKER__ === 'function';
        const saveSnap = window.__ARENA_SIM__.exportSaveJson();
        const repSnap = window.__ARENA_SIM__.exportReplayJson();
        const calSnap = window.__ARENA_SIM__.exportCaliperBenchJson();
        const e02Snap = window.__ARENA_SIM__.exportVirtualE02Jsonl();
        const e03Snap = window.__ARENA_SIM__.exportVirtualE03Jsonl();
        const mlogSnap = window.__ARENA_SIM__.exportMissionLogJsonl();
        const trackBefore = Number(window.__ARENA_SIM__.getDiagnostics().robot_config.track_mm);
        const rE02 = window.__ARENA_SIM__.importAutoDetectFile(e02Snap, 'bench-e02.jsonl');
        const rE03 = window.__ARENA_SIM__.importAutoDetectFile(e03Snap, 'floor-e03.jsonl');
        const trackAfterE03 = Number(window.__ARENA_SIM__.getDiagnostics().robot_config.track_mm);
        const spinYaw = Number(rE03 && rE03.spin_net_yaw_deg ? rE03.spin_net_yaw_deg : 360);
        const refYaw = Math.abs(spinYaw) > 90.0 ? spinYaw * 0.9 : 324.0;
        const rE03Ref = window.__ARENA_SIM__.importE03DriveJsonl(e03Snap, {
          reference_yaw_deg: refYaw,
          apply_suggested_track: false,
        });
        const e03AnalysisAfterImport = window.__ARENA_SIM__.virtualE03Analysis || null;
        const e03DiagOk = Boolean(
          e03AnalysisAfterImport &&
            e03AnalysisAfterImport.ok === true &&
            !Object.prototype.hasOwnProperty.call(e03AnalysisAfterImport, 'robot_config') &&
            typeof e03AnalysisAfterImport.suggested_track_mm === 'number' &&
            Math.abs(Number(e03AnalysisAfterImport.suggested_track_mm) - trackBefore) > 5.0
        );
        const rCal = window.__ARENA_SIM__.importAutoDetectFile(calSnap, 'caliper.json');
        const rRep = window.__ARENA_SIM__.importAutoDetectFile(repSnap, 'run-replay.json');
        window.__ARENA_SIM__.setReplayActive(false);
        const rMlog = window.__ARENA_SIM__.importAutoDetectFile(mlogSnap, 'mission-1.jsonl');
        window.__ARENA_SIM__.setReplayActive(false);
        const rSave = window.__ARENA_SIM__.importAutoDetectFile(saveSnap, 'arena-save.json');
        const rBad = window.__ARENA_SIM__.importAutoDetectFile('{not_valid_json', 'corrupt.json', { suppressErrorToast: true });
        const oversizedStr = ' '.repeat(10 * 1024 * 1024 + 16);
        const rDirectBig = window.__ARENA_SIM__.importAutoDetectFile(
          oversizedStr,
          'dir/a\tb_' + 'x'.repeat(70) + '.json',
          { suppressErrorToast: true }
        );
        const rDirectBigOverride = window.__ARENA_SIM__.importAutoDetectFile(
          oversizedStr,
          'big.json',
          { suppressErrorToast: true, oversized_bytes: 0 }
        );
        const rGenericBig = window.__ARENA_SIM__.importSaveJson(oversizedStr);
        // 4 MiB string of NULs is <= 10 MiB raw, but escapes to 24 MiB JSON (> MAX_BRIDGE_JSON_CHARS)
        const rSerializedBig = window.__ARENA_SIM__.importSaveJson('\u0000'.repeat(4 * 1024 * 1024));
        // Escape key cleanup check when drop overlay becomes visible
        let escHidOverlay = false;
        if (overlay) {
          try {
            overlay.hidden = false;
            overlay.inert = false;
            window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape', bubbles: true, cancelable: true }));
            escHidOverlay = overlay.hidden === true && overlay.inert === true;
          } finally {
            overlay.hidden = true;
            overlay.inert = true;
          }
        }
        return {
          overlayHidden: Boolean(overlay && overlay.hidden === true && overlay.inert === true),
          errToastReady: Boolean(
            errToast &&
              errToast.hidden === true &&
              errToast.inert === true &&
              errToast.getAttribute('role') === 'region' &&
              errToast.getAttribute('aria-label') === 'Import error' &&
              !errToast.hasAttribute('aria-live') &&
              !errToast.hasAttribute('aria-atomic') &&
              errToastText &&
              errToastText.textContent === '' &&
              errToastClose &&
              srAlert &&
              srAlert.getAttribute('role') === 'alert' &&
              srAlert.getAttribute('aria-live') === 'assertive' &&
              srAlert.getAttribute('aria-atomic') === 'true' &&
              srAlert.textContent === ''
          ),
          escHidOverlay,
          fileInputReady: Boolean(fileInput && fileInput.type === 'file' && fileInput.hidden === true),
          hasOpenPicker,
          rE02Ok: Boolean(rE02 && rE02.ok && rE02.detected_kind === 'e02_telemetry_jsonl' && rE02.filename === 'bench-e02.jsonl'),
          rE03Ok: Boolean(
            rE03 &&
              rE03.ok &&
              rE03.detected_kind === 'e03_drive_jsonl' &&
              typeof rE03.detected_kind_label === 'string' &&
              rE03.detected_kind_label.length > 0 &&
              rE03.filename === 'floor-e03.jsonl' &&
              Number(rE03.straight_distance_m) > 0.5 &&
              Math.abs(Number(rE03.spin_net_yaw_deg)) > 180.0
          ),
          rE03NoMutate: Math.abs(trackAfterE03 - trackBefore) < 0.01,
          rE03SugOk: Boolean(
            rE03Ref &&
              rE03Ref.ok &&
              typeof rE03Ref.suggested_track_mm === 'number' &&
              Math.abs(Number(rE03Ref.suggested_track_mm) - trackBefore) > 5.0 &&
              rE03Ref.applied_suggested_track === false
          ),
          e03DiagOk,
          rCalOk: Boolean(rCal && rCal.ok && rCal.detected_kind === 'caliper_or_motor_bench'),
          rRepOk: Boolean(rRep && rRep.ok && rRep.detected_kind === 'arena_sim_replay'),
          rMlogOk: Boolean(rMlog && rMlog.ok && rMlog.detected_kind === 'mission_log_v1'),
          rSaveOk: Boolean(rSave && rSave.ok && rSave.detected_kind === 'arena_sim_save'),
          rBadRejected: Boolean(rBad && rBad.ok === false),
          rDirectBigOk: Boolean(
            rDirectBig &&
              rDirectBig.ok === false &&
              rDirectBig.detected_kind === 'oversized' &&
              rDirectBig.detected_kind_label === 'Oversized File' &&
              typeof rDirectBig.filename === 'string' &&
              rDirectBig.filename.length > 0 &&
              rDirectBig.filename.length <= 64 &&
              !rDirectBig.filename.includes('/') &&
              !rDirectBig.filename.includes('\t')
          ),
          rDirectBigOverrideOk: Boolean(
            rDirectBigOverride &&
              rDirectBigOverride.ok === false &&
              rDirectBigOverride.detected_kind === 'oversized'
          ),
          rGenericBigOk: Boolean(
            rGenericBig &&
              rGenericBig.ok === false &&
              typeof rGenericBig.error === 'string' &&
              rGenericBig.error.includes('10 MiB')
          ),
          rSerializedBigOk: Boolean(
            rSerializedBig &&
              rSerializedBig.ok === false &&
              typeof rSerializedBig.error === 'string' &&
              rSerializedBig.error.includes('10 MiB')
          ),
        };
      });
      await page.evaluate(() => window.__ARENA_SIM__.setPaused(true));
      assert(
        autoImportRes.overlayHidden &&
          autoImportRes.errToastReady &&
          autoImportRes.escHidOverlay &&
          autoImportRes.fileInputReady &&
          autoImportRes.hasOpenPicker &&
          autoImportRes.rE02Ok &&
          autoImportRes.rE03Ok &&
          autoImportRes.rE03NoMutate &&
          autoImportRes.rE03SugOk &&
          autoImportRes.e03DiagOk &&
          autoImportRes.rCalOk &&
          autoImportRes.rRepOk &&
          autoImportRes.rMlogOk &&
          autoImportRes.rSaveOk &&
          autoImportRes.rBadRejected &&
          autoImportRes.rDirectBigOk &&
          autoImportRes.rDirectBigOverrideOk &&
          autoImportRes.rGenericBigOk &&
          autoImportRes.rSerializedBigOk,
        `Pass 3: browser smart file picker / E03 / error toast / importAutoDetectFile check failed: ${JSON.stringify(autoImportRes)}`
      );

      // Wave v23: Real #arena-file-input setInputFiles E2E checks
      await page.setInputFiles('#arena-file-input', {
        name: 'corrupt-input.json',
        mimeType: 'application/json',
        buffer: Buffer.from('{corrupt_json', 'utf8'),
      });
      const corruptToastHandle = await page.waitForFunction(() => {
        const el = document.getElementById('import-error-toast');
        const btn = document.getElementById('import-error-toast-close');
        const txt = document.getElementById('import-error-toast-text');
        const srA = document.getElementById('import-sr-alert');
        if (
          !el || el.hidden !== false || el.inert !== false || !btn ||
          !txt || txt.textContent.trim().length === 0 ||
          !srA || srA.textContent !== txt.textContent
        ) {
          return null;
        }
        btn.focus();
        if (document.activeElement !== btn) return null;
        return { hidden: el.hidden, inert: el.inert, text: txt.textContent, srAlert: srA.textContent };
      }, { polling: 50, timeout: 10000 });
      const corruptToastState = await corruptToastHandle.jsonValue();
      assert(
        corruptToastState &&
          corruptToastState.hidden === false &&
          corruptToastState.inert === false &&
          corruptToastState.text.trim().length > 0 &&
          corruptToastState.text.length <= 240 &&
          corruptToastState.srAlert === corruptToastState.text,
        `Pass 3: setInputFiles corrupt JSON did not show accessible #import-error-toast: ${JSON.stringify(corruptToastState)}`
      );
      await page.click('#import-error-toast-close');
      await page.waitForFunction(() => {
        const el = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        const srA = document.getElementById('import-sr-alert');
        return Boolean(
          el && el.hidden === true && el.inert === true &&
          txt && txt.textContent === '' &&
          (!srA || srA.textContent === '')
        );
      }, { polling: 50, timeout: 4000 });

      // >240-char error clamping + hover pause (>5s hover stays visible, unhover auto-dismisses)
      await page.mouse.move(0, 0);
      const longWorldPayload = JSON.stringify({
        schema: 'arena-sim/save/1',
        world_id: 'bad_' + 'w'.repeat(260),
        items: [],
      });
      await page.setInputFiles('#arena-file-input', {
        name: 'long-world-id.json',
        mimeType: 'application/json',
        buffer: Buffer.from(longWorldPayload, 'utf8'),
      });
      const toastBoxHandle = await page.waitForFunction(() => {
        const el = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        const btn = document.getElementById('import-error-toast-close');
        if (!el || el.hidden !== false || el.inert !== false || !txt || txt.textContent.trim().length === 0 || !btn) return null;
        btn.focus();
        if (document.activeElement !== btn) return null;
        const r = el.getBoundingClientRect();
        if (!(r.width > 0 && r.height > 0)) return null;
        return { x: r.left, y: r.top, width: r.width, height: r.height };
      }, { polling: 50, timeout: 10000 });
      const toastBox = await toastBoxHandle.jsonValue();
      assert(
        toastBox && toastBox.width > 0 && toastBox.height > 0,
        `Pass 3: #import-error-toast has invalid boundingBox before hover pause test: ${JSON.stringify(toastBox)}`
      );
      await page.mouse.move(toastBox.x + toastBox.width / 2, toastBox.y + toastBox.height / 2);
      const longErrState = await page.evaluate(() => {
        const el = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        const btn = document.getElementById('import-error-toast-close');
        const srA = document.getElementById('import-sr-alert');
        if (btn && document.activeElement === btn) {
          btn.blur();
        }
        return el && txt
          ? {
              hidden: el.hidden,
              text: txt.textContent,
              srAlert: srA ? srA.textContent : '',
              hovered: el.matches(':hover'),
              focusedWithin: el.matches(':focus-within'),
            }
          : null;
      });
      assert(
        longErrState &&
          longErrState.hidden === false &&
          longErrState.hovered === true &&
          longErrState.focusedWithin === false &&
          longErrState.text.length === 240 &&
          longErrState.text.endsWith('...') &&
          longErrState.srAlert === longErrState.text,
        `Pass 3: >240-char error clamping check failed: ${JSON.stringify(longErrState)}`
      );
      await page.waitForTimeout(5300);
      const hoveredToastState = await page.evaluate(() => {
        const el = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        return el && txt
          ? { hidden: el.hidden, inert: el.inert, textLen: txt.textContent.length, focusedWithin: el.matches(':focus-within') }
          : null;
      });
      assert(
        hoveredToastState &&
          hoveredToastState.hidden === false &&
          hoveredToastState.inert === false &&
          hoveredToastState.focusedWithin === false &&
          hoveredToastState.textLen === 240,
        `Pass 3: #import-error-toast did not stay visible during >5s hover pause: ${JSON.stringify(hoveredToastState)}`
      );
      await page.mouse.move(0, 0);
      await page.waitForFunction(() => {
        const el = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        return Boolean(el && el.hidden === true && el.inert === true && txt && txt.textContent === '');
      }, { polling: 50, timeout: 9000 });

      // Real keyboard Tab / Shift+Tab navigation (WCAG 2.1.2 non-trapping): #canvas -> #import-error-toast-close -> Shift+Tab -> #canvas
      await page.evaluate(() => {
        const canvas = document.getElementById('canvas');
        if (canvas && typeof canvas.focus === 'function') canvas.focus();
      });
      await page.setInputFiles('#arena-file-input', {
        name: 'close-focus.json',
        mimeType: 'application/json',
        buffer: Buffer.from('{corrupt_close', 'utf8'),
      });
      const tabToastBoxHandle = await page.waitForFunction(() => {
        const el = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        const btn = document.getElementById('import-error-toast-close');
        if (!el || el.hidden !== false || el.inert !== false || !txt || txt.textContent.trim().length === 0 || !btn) return null;
        btn.focus();
        if (document.activeElement !== btn) return null;
        const r = el.getBoundingClientRect();
        if (!(r.width > 0 && r.height > 0)) return null;
        return { x: r.left, y: r.top, width: r.width, height: r.height };
      }, { polling: 50, timeout: 10000 });
      const tabToastBox = await tabToastBoxHandle.jsonValue();
      try {
        await page.mouse.move(tabToastBox.x + tabToastBox.width / 2, tabToastBox.y + tabToastBox.height / 2);
        await page.evaluate(() => {
          const canvas = document.getElementById('canvas');
          if (canvas && typeof canvas.focus === 'function') canvas.focus();
        });
        await page.keyboard.press('Tab');
        const tabToClose = await page.evaluate(() => document.activeElement === document.getElementById('import-error-toast-close'));
        assert(tabToClose === true, 'Pass 3: keyboard Tab from #canvas did not focus #import-error-toast-close');
        await page.keyboard.press('Shift+Tab');
        const shiftTabBackToCanvas = await page.evaluate(() => document.activeElement === document.getElementById('canvas'));
        assert(shiftTabBackToCanvas === true, 'Pass 3: keyboard Shift+Tab from #import-error-toast-close did not return focus to #canvas');
        await page.keyboard.press('Tab');
        const tabToCloseAgain = await page.evaluate(() => document.activeElement === document.getElementById('import-error-toast-close'));
        assert(tabToCloseAgain === true, 'Pass 3: second keyboard Tab did not re-focus #import-error-toast-close');
        // Verify forward Tab from #import-error-toast-close leaves the toast onto the next DOM element (WCAG 2.1.2 non-trapping)
        await page.evaluate(() => {
          const toast = document.getElementById('import-error-toast');
          const sentinel = document.createElement('button');
          sentinel.id = 'arena-tab-sentinel';
          sentinel.type = 'button';
          sentinel.textContent = 'Sentinel';
          if (toast && toast.parentNode) {
            toast.parentNode.insertBefore(sentinel, toast.nextSibling);
          }
        });
        try {
          await page.keyboard.press('Tab');
          const tabEscapedToast = await page.evaluate(() => document.activeElement === document.getElementById('arena-tab-sentinel'));
          assert(tabEscapedToast === true, 'Pass 3: forward Tab from #import-error-toast-close was trapped instead of advancing to next focusable element');
          await page.keyboard.press('Shift+Tab');
          const shiftTabReturnedClose = await page.evaluate(() => document.activeElement === document.getElementById('import-error-toast-close'));
          assert(shiftTabReturnedClose === true, 'Pass 3: Shift+Tab from sentinel did not return focus to #import-error-toast-close');
        } finally {
          await page.evaluate(() => {
            const sentinel = document.getElementById('arena-tab-sentinel');
            if (sentinel) sentinel.remove();
          });
        }
        await page.click('#import-error-toast-close');
      } finally {
        await page.mouse.move(0, 0);
      }
      const afterCloseFocus = await page.evaluate(() => {
        const el = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        const srA = document.getElementById('import-sr-alert');
        const canvas = document.getElementById('canvas');
        return {
          hidden: Boolean(el && el.hidden === true && el.inert === true),
          textEmpty: Boolean(txt && txt.textContent === ''),
          srAlertEmpty: Boolean(!srA || srA.textContent === ''),
          canvasFocused: Boolean(canvas && document.activeElement === canvas),
        };
      });
      assert(
        afterCloseFocus.hidden && afterCloseFocus.textEmpty && afterCloseFocus.srAlertEmpty && afterCloseFocus.canvasFocused,
        `Pass 3: #import-error-toast close button focus return failed: ${JSON.stringify(afterCloseFocus)}`
      );

      // Escape stops propagation without leaking to Godot canvas listeners
      await page.evaluate(() => {
        window.__ARENA_SIM_ESC_LEAKED__ = false;
        window.__ARENA_SIM_ESC_PROBE__ = (ev) => {
          if (ev.key === 'Escape') window.__ARENA_SIM_ESC_LEAKED__ = true;
        };
        window.addEventListener('keydown', window.__ARENA_SIM_ESC_PROBE__);
      });
      try {
        await page.setInputFiles('#arena-file-input', {
          name: 'esc-stop-prop.json',
          mimeType: 'application/json',
          buffer: Buffer.from('{corrupt_esc', 'utf8'),
        });
        const escFocusHandle = await page.waitForFunction(() => {
          const el = document.getElementById('import-error-toast');
          const txt = document.getElementById('import-error-toast-text');
          const btn = document.getElementById('import-error-toast-close');
          if (!el || el.hidden !== false || el.inert !== false || !txt || txt.textContent.trim().length === 0 || !btn) {
            return null;
          }
          btn.focus();
          return (el.hidden === false && document.activeElement === btn) ? true : null;
        }, { polling: 50, timeout: 10000 });
        const escFocused = await escFocusHandle.jsonValue();
        assert(escFocused === true, 'Pass 3: #import-error-toast-close could not be focused before Escape test');
        await page.keyboard.press('Escape');
        const escToastRes = await page.evaluate(() => {
          const el = document.getElementById('import-error-toast');
          const txt = document.getElementById('import-error-toast-text');
          return {
            hidden: Boolean(el && el.hidden === true && el.inert === true),
            textEmpty: Boolean(txt && txt.textContent === ''),
            leaked: Boolean(window.__ARENA_SIM_ESC_LEAKED__),
          };
        });
        assert(
          escToastRes.hidden && escToastRes.textEmpty && !escToastRes.leaked,
          `Pass 3: Escape dismissing #import-error-toast leaked or failed to hide: ${JSON.stringify(escToastRes)}`
        );
      } finally {
        await page.evaluate(() => {
          if (window.__ARENA_SIM_ESC_PROBE__) {
            window.removeEventListener('keydown', window.__ARENA_SIM_ESC_PROBE__);
            delete window.__ARENA_SIM_ESC_PROBE__;
          }
          delete window.__ARENA_SIM_ESC_LEAKED__;
        });
      }

      // Oversized file error paused via focusin, then deterministically cleared by valid save import (not 5s timer)
      await page.setInputFiles('#arena-file-input', {
        name: 'oversized.json',
        mimeType: 'application/json',
        buffer: Buffer.alloc(10 * 1024 * 1024 + 64, 0x20),
      });
      const oversizeHandle = await page.waitForFunction(() => {
        const el = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        const btn = document.getElementById('import-error-toast-close');
        if (!el || el.hidden !== false || el.inert !== false || !txt || txt.textContent.trim().length === 0 || !btn) return null;
        btn.focus();
        if (document.activeElement !== btn) return null;
        return { hidden: el.hidden, inert: el.inert, text: txt.textContent };
      }, { polling: 50, timeout: 10000 });
      const oversizeToastState = await oversizeHandle.jsonValue();
      assert(
        oversizeToastState &&
          oversizeToastState.hidden === false &&
          oversizeToastState.inert === false &&
          oversizeToastState.text.includes('10 MiB') &&
          oversizeToastState.text.includes('oversized.json'),
        `Pass 3: setInputFiles >10 MiB did not show filename & 10 MiB limit in #import-error-toast: ${JSON.stringify(oversizeToastState)}`
      );

      const validSaveJson = await page.evaluate(() => window.__ARENA_SIM__.exportSaveJson());
      await page.setInputFiles('#arena-file-input', {
        name: 'valid-save.json',
        mimeType: 'application/json',
        buffer: Buffer.from(validSaveJson, 'utf8'),
      });
      await page.waitForFunction(() => {
        const sr = document.getElementById('import-sr-announcer');
        return Boolean(sr && sr.textContent.includes('valid-save.json'));
      }, { polling: 50, timeout: 10000 });
      const srState = await page.evaluate(() => {
        const toast = document.getElementById('import-error-toast');
        const txt = document.getElementById('import-error-toast-text');
        const srA = document.getElementById('import-sr-alert');
        const sr = document.getElementById('import-sr-announcer');
        return sr
          ? {
              toastHidden: Boolean(toast && toast.hidden === true && toast.inert === true),
              toastEmpty: Boolean(txt && txt.textContent === ''),
              srAlertEmpty: Boolean(!srA || srA.textContent === ''),
              role: sr.getAttribute('role'),
              ariaLive: sr.getAttribute('aria-live'),
              ariaAtomic: sr.getAttribute('aria-atomic'),
              text: sr.textContent,
            }
          : null;
      });
      assert(
        srState &&
          srState.toastHidden &&
          srState.toastEmpty &&
          srState.srAlertEmpty &&
          srState.role === 'status' &&
          srState.ariaLive === 'polite' &&
          srState.ariaAtomic === 'true' &&
          srState.text.includes('valid-save.json'),
        `Pass 3: valid setInputFiles did not clear paused error toast and announce via #import-sr-announcer: ${JSON.stringify(srState)}`
      );

      // Faulted E03 import shows amber .is-warning toast + aria-label="Import warning" + prioritized structured WARN/Swap Parts
      const faultedE03Jsonl = await page.evaluate(() => {
        const raw = window.__ARENA_SIM__.exportVirtualE03Jsonl();
        const lines = raw.split('\n').filter((l) => l.trim().length > 0);
        const firstDriveIdx = lines.findIndex((l) => JSON.parse(l).mode === 'DRIVE');
        if (firstDriveIdx >= 0) {
          const rec = JSON.parse(lines[firstDriveIdx]);
          rec.estop = true;
          rec.stop_reason = 'ESTOP_PRESSED';
          lines[firstDriveIdx] = JSON.stringify(rec);
        }
        if (lines.length > 5) {
          const gapIdx = Math.max(firstDriveIdx + 2, 3);
          for (let j = gapIdx; j < lines.length; j += 1) {
            const r = JSON.parse(lines[j]);
            r.seq = Number(r.seq || 0) + 5;
            lines[j] = JSON.stringify(r);
          }
        }
        return lines.join('\n') + '\n';
      });
      await page.setInputFiles('#arena-file-input', {
        name: 'faulted-e03.jsonl',
        mimeType: 'application/x-ndjson',
        buffer: Buffer.from(faultedE03Jsonl, 'utf8'),
      });
      const faultedE03Handle = await page.waitForFunction(() => {
        const el = document.getElementById('import-error-toast');
        const btn = document.getElementById('import-error-toast-close');
        const txt = document.getElementById('import-error-toast-text');
        const sr = document.getElementById('import-sr-announcer');
        const srA = document.getElementById('import-sr-alert');
        if (
          !el || el.hidden !== false || el.inert !== false || !btn ||
          !txt || txt.textContent.trim().length === 0 ||
          !srA || srA.textContent !== txt.textContent
        ) {
          return null;
        }
        btn.focus();
        return {
          closeFocused: document.activeElement === btn,
          isWarningClass: el.classList.contains('is-warning'),
          toastAriaLabel: el.getAttribute('aria-label'),
          closeAriaLabel: btn.getAttribute('aria-label'),
          toastText: txt.textContent,
          srAlert: srA.textContent,
          srAnnouncer: sr ? sr.textContent : '',
        };
      }, { polling: 50, timeout: 10000 });
      const faultedE03State = await faultedE03Handle.jsonValue();
      assert(
        faultedE03State.closeFocused &&
          faultedE03State.isWarningClass === true &&
          faultedE03State.toastAriaLabel === 'Import warning' &&
          faultedE03State.closeAriaLabel === 'Dismiss import warning' &&
          faultedE03State.toastText.includes('faulted-e03.jsonl') &&
          faultedE03State.toastText.includes('Swap Parts → Bench Fit Editor: WARN:') &&
          faultedE03State.toastText.includes('seq_gaps=1') &&
          faultedE03State.toastText.includes('estop=true') &&
          faultedE03State.toastText.includes('ESTOP_PRESSED') &&
          faultedE03State.srAlert === faultedE03State.toastText &&
          faultedE03State.srAnnouncer.includes('valid-save.json') &&
          !faultedE03State.srAnnouncer.includes('faulted-e03.jsonl'),
        `Pass 3: faulted E03 import warning/alert/SR check failed: ${JSON.stringify(faultedE03State)}`
      );
      await page.click('#import-error-toast-close');
      const afterWarnClose = await page.evaluate(() => {
        const el = document.getElementById('import-error-toast');
        const btn = document.getElementById('import-error-toast-close');
        return {
          hidden: Boolean(el && el.hidden === true && el.inert === true),
          isWarningClass: Boolean(el && el.classList.contains('is-warning')),
          toastAriaLabel: el ? el.getAttribute('aria-label') : null,
          closeAriaLabel: btn ? btn.getAttribute('aria-label') : null,
        };
      });
      assert(
        afterWarnClose.hidden &&
          afterWarnClose.isWarningClass === false &&
          afterWarnClose.toastAriaLabel === 'Import error' &&
          afterWarnClose.closeAriaLabel === 'Dismiss import error',
        `Pass 3: dismissing faulted E03 warning did not reset toast aria-label/class: ${JSON.stringify(afterWarnClose)}`
      );

      // The explicit JS bridge opt-in must not bypass the telemetry warnings.
      const faultedE03Apply = await page.evaluate((jsonl) => {
        const sim = window.__ARENA_SIM__;
        const trackBefore = Number(sim.getDiagnostics().robot_config.track_mm);
        const spinYaw = Number(sim.virtualE03Analysis && sim.virtualE03Analysis.spin_net_yaw_deg);
        const result = sim.importE03DriveJsonl(jsonl, {
          referenceYawDeg: spinYaw * 1.08,
          applySuggestedTrack: true,
          notifyUi: false,
        });
        return {
          ok: Boolean(result && result.ok === true),
          flagged: Boolean(result && result.has_fault_or_gap === true),
          applyRequested: Boolean(result && result.apply_requested === true),
          applied: Boolean(result && result.applied_suggested_track === true),
          reason: result ? result.track_apply_reason : null,
          reportedReason: sim.virtualE03Analysis ? sim.virtualE03Analysis.track_apply_reason : null,
          candidate: result ? Number(result.suggested_track_mm) : NaN,
          trackBefore,
          trackAfter: Number(sim.getDiagnostics().robot_config.track_mm),
        };
      }, faultedE03Jsonl);
      assert(
        faultedE03Apply.ok === true &&
          faultedE03Apply.flagged === true &&
          faultedE03Apply.applyRequested === true &&
          faultedE03Apply.applied === false &&
          faultedE03Apply.reason === 'fault_or_gap' &&
          faultedE03Apply.reportedReason === 'fault_or_gap' &&
          Number.isFinite(faultedE03Apply.candidate) &&
          faultedE03Apply.candidate >= 120 && faultedE03Apply.candidate <= 260 &&
          Math.abs(faultedE03Apply.candidate - faultedE03Apply.trackBefore) > 5 &&
          Math.abs(faultedE03Apply.trackAfter - faultedE03Apply.trackBefore) < 0.001,
        `Pass 3: faulted E03 bridge import did not leave the track unchanged: ${JSON.stringify(faultedE03Apply)}`
      );

      // Drag overlay state machine: nested dragenter/dragleave, pointermove recovery, null edge leave, blur, drop
      const dragOverlayCheck = await (async () => {
        try {
          const step1 = await page.evaluate(() => {
            const overlay = document.getElementById('drop-import-overlay');
            const dt = new DataTransfer();
            dt.items.add(new File(['{}'], 'drag.json', { type: 'application/json' }));
            window.dispatchEvent(new DragEvent('dragenter', { bubbles: true, cancelable: true, dataTransfer: dt }));
            const visibleAfterEnter = Boolean(overlay && overlay.hidden === false && overlay.inert === false);
            window.dispatchEvent(new DragEvent('dragend', { bubbles: true, cancelable: true }));
            const hiddenAfterEnd = Boolean(overlay && overlay.hidden === true && overlay.inert === true);
            window.dispatchEvent(new DragEvent('dragenter', { bubbles: true, cancelable: true, dataTransfer: dt }));
            const visibleBeforeEsc = Boolean(overlay && overlay.hidden === false && overlay.inert === false);
            return { visibleAfterEnter, hiddenAfterEnd, visibleBeforeEsc };
          });
          await page.keyboard.press('Escape');
          const step2 = await page.evaluate((savePayload) => {
            const overlay = document.getElementById('drop-import-overlay');
            const hiddenAfterEsc = Boolean(overlay && overlay.hidden === true && overlay.inert === true);
            const dt = new DataTransfer();
            dt.items.add(new File(['{}'], 'drag2.json', { type: 'application/json' }));
            // Nested dragenter (depth=2) -> first body dragleave stays visible -> second hides
            window.dispatchEvent(new DragEvent('dragenter', { bubbles: true, cancelable: true, dataTransfer: dt }));
            window.dispatchEvent(new DragEvent('dragenter', { bubbles: true, cancelable: true, dataTransfer: dt }));
            const visibleAfterNestedEnter = Boolean(overlay && overlay.hidden === false && overlay.inert === false);
            window.dispatchEvent(new DragEvent('dragleave', { bubbles: true, cancelable: true, relatedTarget: document.body }));
            const visibleAfterFirstNestedLeave = Boolean(overlay && overlay.hidden === false && overlay.inert === false);
            window.dispatchEvent(new DragEvent('dragleave', { bubbles: true, cancelable: true, relatedTarget: document.body }));
            const hiddenAfterSecondNestedLeave = Boolean(overlay && overlay.hidden === true && overlay.inert === true);

            // Inside-viewport null-relatedTarget leave keeps overlay visible; pointermove clears stuck overlay
            window.dispatchEvent(new DragEvent('dragenter', { bubbles: true, cancelable: true, dataTransfer: dt }));
            window.dispatchEvent(
              new DragEvent('dragleave', {
                bubbles: true,
                cancelable: true,
                relatedTarget: null,
                clientX: Math.max(10, Math.floor(window.innerWidth / 2)),
                clientY: Math.max(10, Math.floor(window.innerHeight / 2)),
              })
            );
            const visibleAfterInsideNullLeave = Boolean(overlay && overlay.hidden === false && overlay.inert === false);
            window.dispatchEvent(new PointerEvent('pointermove', { bubbles: true }));
            const hiddenAfterPointerMove = Boolean(overlay && overlay.hidden === true && overlay.inert === true);

            // Edge null-relatedTarget leave hides overlay
            window.dispatchEvent(new DragEvent('dragenter', { bubbles: true, cancelable: true, dataTransfer: dt }));
            window.dispatchEvent(
              new DragEvent('dragleave', {
                bubbles: true,
                cancelable: true,
                relatedTarget: null,
                clientX: -1,
                clientY: -1,
              })
            );
            const hiddenAfterEdgeNullLeave = Boolean(overlay && overlay.hidden === true && overlay.inert === true);

            window.dispatchEvent(new DragEvent('dragenter', { bubbles: true, cancelable: true, dataTransfer: dt }));
            window.dispatchEvent(new Event('blur'));
            const hiddenAfterBlur = Boolean(overlay && overlay.hidden === true && overlay.inert === true);

            const dtDrop = new DataTransfer();
            dtDrop.items.add(new File([savePayload], 'drop-save.json', { type: 'application/json' }));
            window.dispatchEvent(new DragEvent('dragenter', { bubbles: true, cancelable: true, dataTransfer: dtDrop }));
            window.dispatchEvent(new DragEvent('drop', { bubbles: true, cancelable: true, dataTransfer: dtDrop }));
            const hiddenAfterDrop = Boolean(overlay && overlay.hidden === true && overlay.inert === true);

            return {
              hiddenAfterEsc,
              visibleAfterNestedEnter,
              visibleAfterFirstNestedLeave,
              hiddenAfterSecondNestedLeave,
              visibleAfterInsideNullLeave,
              hiddenAfterPointerMove,
              hiddenAfterEdgeNullLeave,
              hiddenAfterBlur,
              hiddenAfterDrop,
            };
          }, validSaveJson);
          await page.waitForFunction(() => {
            const sr = document.getElementById('import-sr-announcer');
            return Boolean(sr && sr.textContent.includes('drop-save.json'));
          }, { polling: 50, timeout: 10000 });
          return { ...step1, ...step2 };
        } finally {
          await page.evaluate(() => {
            const overlay = document.getElementById('drop-import-overlay');
            if (overlay) {
              overlay.hidden = true;
              overlay.inert = true;
            }
            window.dispatchEvent(new Event('blur'));
          });
        }
      })();
      assert(
        dragOverlayCheck.visibleAfterEnter &&
          dragOverlayCheck.hiddenAfterEnd &&
          dragOverlayCheck.visibleBeforeEsc &&
          dragOverlayCheck.hiddenAfterEsc &&
          dragOverlayCheck.visibleAfterNestedEnter &&
          dragOverlayCheck.visibleAfterFirstNestedLeave &&
          dragOverlayCheck.hiddenAfterSecondNestedLeave &&
          dragOverlayCheck.visibleAfterInsideNullLeave &&
          dragOverlayCheck.hiddenAfterPointerMove &&
          dragOverlayCheck.hiddenAfterEdgeNullLeave &&
          dragOverlayCheck.hiddenAfterBlur &&
          dragOverlayCheck.hiddenAfterDrop,
        `Pass 3: drag overlay state machine check failed: ${JSON.stringify(dragOverlayCheck)}`
      );

      // Concurrency guard (importInFlight) + file.text() rejection recovery
      try {
        await page.evaluate(() => {
          window.__ARENA_SIM_ORIG_FILE_TEXT__ = File.prototype.text;
          window.__ARENA_SIM_REJECT_SLOW_READ__ = null;
          File.prototype.text = function () {
            if (this && this.name === 'slow-in-flight.json') {
              return new Promise((_, reject) => {
                window.__ARENA_SIM_REJECT_SLOW_READ__ = reject;
              });
            }
            return window.__ARENA_SIM_ORIG_FILE_TEXT__.call(this);
          };
          const dt1 = new DataTransfer();
          dt1.items.add(new File(['{}'], 'slow-in-flight.json', { type: 'application/json' }));
          window.dispatchEvent(new DragEvent('drop', { bubbles: true, cancelable: true, dataTransfer: dt1 }));
          const dt2 = new DataTransfer();
          dt2.items.add(new File(['{}'], 'concurrent-second.json', { type: 'application/json' }));
          window.dispatchEvent(new DragEvent('drop', { bubbles: true, cancelable: true, dataTransfer: dt2 }));
        });
        await page.waitForFunction(() => {
          const el = document.getElementById('import-error-toast');
          const txt = document.getElementById('import-error-toast-text');
          return Boolean(el && !el.hidden && txt && txt.textContent.includes('Import already in progress.'));
        }, { polling: 50, timeout: 10000 });
        await page.evaluate(() => {
          if (typeof window.__ARENA_SIM_REJECT_SLOW_READ__ === 'function') {
            window.__ARENA_SIM_REJECT_SLOW_READ__(new Error('simulated read failure'));
          }
        });
        await page.waitForFunction(() => {
          const el = document.getElementById('import-error-toast');
          const txt = document.getElementById('import-error-toast-text');
          return Boolean(el && !el.hidden && txt && txt.textContent.includes('Could not read file: simulated read failure'));
        }, { polling: 50, timeout: 10000 });
      } finally {
        await page.evaluate(() => {
          if (window.__ARENA_SIM_ORIG_FILE_TEXT__) {
            File.prototype.text = window.__ARENA_SIM_ORIG_FILE_TEXT__;
            delete window.__ARENA_SIM_ORIG_FILE_TEXT__;
          }
          delete window.__ARENA_SIM_REJECT_SLOW_READ__;
        });
      }
      await page.setInputFiles('#arena-file-input', {
        name: 'after-read-fail.json',
        mimeType: 'application/json',
        buffer: Buffer.from(validSaveJson, 'utf8'),
      });
      await page.waitForFunction(() => {
        const el = document.getElementById('import-error-toast');
        const sr = document.getElementById('import-sr-announcer');
        return Boolean(el && el.hidden === true && sr && sr.textContent.includes('after-read-fail.json'));
      }, { polling: 50, timeout: 10000 });
    } finally {
      await page.evaluate((wasPaused) => {
        window.__ARENA_SIM__.setPaused(wasPaused);
      }, prevPausedForImport);
    }

    // Wave 48: non-blocking frame-budgeted Browser Batch Sweep Lab (2 seeds) + CSV/MD export
    const batchStart = await page.evaluate(() =>
      window.__ARENA_SIM__.startBatchSweep([100, 101], 'nominal', 'e2e_compact')
    );
    assert(
      batchStart &&
        batchStart.ok === true &&
        batchStart.state &&
        batchStart.state.active === true &&
        Number(batchStart.state.total) === 2,
      `Pass 3: Wave 48 startBatchSweep failed: ${JSON.stringify(batchStart)}`
    );
    await waitFrames(page, 250);
    const batchDeadline = Date.now() + 90000;
    let batchState = null;
    while (Date.now() < batchDeadline) {
      await page.evaluate(() => window.__ARENA_SIM__.stepBatchSweepBudget(1200));
      batchState = await page.evaluate(() => window.__ARENA_SIM__.getBatchSweepState());
      if (batchState && batchState.active === false && Number(batchState.completed) === 2) {
        break;
      }
      await page.waitForTimeout(30);
    }
    assert(
      batchState &&
        batchState.active === false &&
        Number(batchState.completed) === 2 &&
        Number(batchState.total) === 2 &&
        batchState.summary &&
        Number(batchState.summary.done) >= 1,
      `Pass 3: Wave 48 Browser Batch Sweep did not complete cleanly: ${JSON.stringify(batchState)}`
    );
    const batchExports = await page.evaluate(() => ({
      csv: window.__ARENA_SIM__.exportBatchSweepCsv(),
      md: window.__ARENA_SIM__.exportBatchSweepMarkdown(),
    }));
    assert(
      typeof batchExports.csv === 'string' &&
        batchExports.csv.startsWith('seed,world_id,obstacle_preset,controller_mode,chassis_id,track_mm,noise_profile,') &&
        batchExports.csv.includes('100,') &&
        batchExports.csv.includes('101,') &&
        typeof batchExports.md === 'string' &&
        batchExports.md.startsWith('### Browser 80 Hz (4x substepped 2.5D, 20 Hz control) Fast-Kinematics Multi-Seed Sweep') &&
        batchExports.md.includes('Not Physical Hardware'),
      `Pass 3: Wave 48 Batch Sweep CSV/MD export invalid: ${JSON.stringify({
        csvHead: String(batchExports.csv).slice(0, 120),
        mdHead: String(batchExports.md).slice(0, 180),
      })}`
    );

    // Capture Wave 47-55 visual showcase (compact 8.5 in + pit_contrast + PiP FPV Reticle + 2D Tactical Minimap)
    const hudVis = await page.evaluate(() => ({
      pip: window.__ARENA_SIM__.setPipFpvEnabled(true),
      mm: window.__ARENA_SIM__.setMinimapEnabled(true),
    }));
    assert(
      hudVis.pip && hudVis.pip.pip_fpv_enabled === true && hudVis.mm && hudVis.mm.minimap_enabled === true,
      `Pass 3: PiP FPV / Tactical Minimap enable failed: ${JSON.stringify(hudVis)}`
    );
    await waitFrames(page, 400);
    const prePitToast = await page.evaluate(() => {
      const el = document.getElementById('import-error-toast');
      const txt = document.getElementById('import-error-toast-text');
      return el && txt ? { hidden: el.hidden, inert: el.inert, text: txt.textContent } : null;
    });
    assert(
      prePitToast && prePitToast.hidden === true && prePitToast.inert === true && prePitToast.text === '',
      `Pass 3: #import-error-toast must be hidden and empty before 07-compact-8-5-pit-wall.png: ${JSON.stringify(prePitToast)}`
    );
    const compactPitShot = await captureAndVerify(page, opts.shotsDir, '07-compact-8-5-pit-wall.png');
    assert(!compactPitShot.buf.equals(tier1ArenaShot.buf), 'Pass 3: compact 8.5 in pit-wall shot must differ from default');

    // Wave 59: Browser Paired-CRN A/B Controller Duel & Live RL Policy Inspector
    await page.evaluate(() => {
      window.__ARENA_SIM__.setPipFpvEnabled(false);
      window.__ARENA_SIM__.setMinimapEnabled(false);
      window.__ARENA_SIM__.setOrbitViewpoint('overview');
      window.__ARENA_SIM__.setController('rl_compact_8_5_policy');
      window.__ARENA_SIM__.stepTicks(60);
      window.__ARENA_SIM__.setActiveDrawer('save_rl');
    });
    await waitFrames(page, 350);
    const rlInspState = await page.evaluate(() => {
      const st = window.__ARENA_SIM__.getState() || {};
      return st.policy_inspection || st.policyInspection || {};
    });
    assert(
      rlInspState.is_rl_active === true &&
        rlInspState.arch === 'linear' &&
        Array.isArray(rlInspState.obs) &&
        rlInspState.obs.length === 18 &&
        Array.isArray(rlInspState.top_v_contrib) &&
        rlInspState.top_v_contrib.length === 3,
      `Pass 3: Wave 59 policyInspection invalid: ${JSON.stringify(rlInspState)}`
    );
    const rlInspectorShot = await captureAndVerify(page, opts.shotsDir, '08-rl-inspector.png');
    assert(!rlInspectorShot.buf.equals(compactPitShot.buf), 'Pass 3: Wave 59 RL inspector shot must differ from pit-wall shot');

    // Wave v16/v17/v18: verify promoted rl_mlp_sensed_pico2_policy (rl-policy/2 MLP-6),
    // live analytical MLP Jacobian bars, ?ctrl=rl_mlp_sensed_pico2_policy share-URL round-trip,
    // 10-entry vs 11-entry opt-in RL Pico 2 Flash Bundle ZIP, and Virtual Bench Preflight
    const mlpCheck = await page.evaluate(() => {
      const setRes = window.__ARENA_SIM__.setController('rl_mlp_sensed_pico2_policy');
      window.__ARENA_SIM__.stepTicks(60);
      const st = window.__ARENA_SIM__.getState() || {};
      const insp = st.policy_inspection || st.policyInspection || {};
      const shareQ = String(window.__ARENA_SIM__.getShareQuery() || '');
      const urlRes = window.__ARENA_SIM__.applyUrlParams({ ctrl: 'rl_mlp_sensed_pico2_policy' });
      const zip10B64 = String(window.__ARENA_SIM__.exportPico2FlashBundleZipBase64(false) || '');
      const zip11B64 = String(window.__ARENA_SIM__.exportPico2FlashBundleZipBase64(true) || '');
      const preflightRes = window.__ARENA_SIM__.runVirtualBenchPreflight({});
      const diagAfterPreflight = window.__ARENA_SIM__.getState() || {};
      window.__ARENA_SIM__.setController('rl_compact_8_5_policy');
      return { setRes, insp, shareQ, urlRes, zip10B64, zip11B64, preflightRes, diagPf: diagAfterPreflight.virtualPreflight || diagAfterPreflight.virtual_preflight || null };
    });
    const listZipEntries = (b64) => {
      const buf = Buffer.from(b64, 'base64');
      const names = [];
      let off = 0;
      while (off + 30 <= buf.length) {
        if (buf.readUInt32LE(off) !== 0x04034b50) break;
        const compSz = buf.readUInt32LE(off + 18);
        const nameLen = buf.readUInt16LE(off + 26);
        const extraLen = buf.readUInt16LE(off + 28);
        const name = buf.subarray(off + 30, off + 30 + nameLen).toString('utf8');
        names.push(name);
        off += 30 + nameLen + extraLen + compSz;
      }
      return names;
    };
    const zip10Names = listZipEntries(mlpCheck.zip10B64);
    const zip11Names = listZipEntries(mlpCheck.zip11B64);
    assert(
      mlpCheck &&
        mlpCheck.setRes &&
        mlpCheck.setRes.ok === true &&
        mlpCheck.insp &&
        mlpCheck.insp.is_rl_active === true &&
        mlpCheck.insp.arch === 'mlp' &&
        Number(mlpCheck.insp.hidden_dim) === 6 &&
        Array.isArray(mlpCheck.insp.hidden_activations) &&
        mlpCheck.insp.hidden_activations.length === 6 &&
        Array.isArray(mlpCheck.insp.top_v_contrib) &&
        mlpCheck.insp.top_v_contrib.length === 3 &&
        Array.isArray(mlpCheck.insp.top_w_contrib) &&
        mlpCheck.insp.top_w_contrib.length === 3 &&
        mlpCheck.shareQ.includes('ctrl=rl_mlp_sensed_pico2_policy') &&
        mlpCheck.urlRes &&
        Array.isArray(mlpCheck.urlRes.applied) &&
        mlpCheck.urlRes.applied.includes('ctrl=rl_mlp_sensed_pico2_policy') &&
        zip10Names.length === 10 &&
        !zip10Names.includes('rl_policy_sim_export.py') &&
        zip11Names.length === 11 &&
        zip11Names.includes('rl_policy_sim_export.py') &&
        mlpCheck.preflightRes &&
        mlpCheck.preflightRes.ok === true &&
        Array.isArray(mlpCheck.preflightRes.passed) &&
        mlpCheck.preflightRes.passed.length === 6 &&
        mlpCheck.preflightRes.checks &&
        mlpCheck.preflightRes.checks.rl_policy &&
        mlpCheck.preflightRes.checks.rl_policy.arch === 'mlp' &&
        mlpCheck.diagPf &&
        mlpCheck.diagPf.ok === true &&
        Array.isArray(mlpCheck.diagPf.passed) &&
        mlpCheck.diagPf.passed.length === 6 &&
        mlpCheck.insp.top_v_contrib.some((row) => Math.abs(Number(row && row.contrib || 0)) > 1e-6),
      `Pass 3: Wave v17/v18/v19 rl_mlp_sensed_pico2_policy & Flash Bundle/Preflight E2E check failed: ${JSON.stringify({
        setRes: mlpCheck.setRes,
        insp: mlpCheck.insp,
        shareQ: mlpCheck.shareQ,
        urlRes: mlpCheck.urlRes,
        zip10Count: zip10Names.length,
        zip11Count: zip11Names.length,
        preflightRes: mlpCheck.preflightRes,
      })}`
    );

    const duelStart = await page.evaluate(() =>
      window.__ARENA_SIM__.startBatchDuel('classical', 'rl_compact_8_5_policy', [100, 101], 'nominal', 'E2E Duel')
    );
    assert(duelStart && duelStart.ok === true, `Pass 3: Wave 59 startBatchDuel failed: ${JSON.stringify(duelStart)}`);
    await waitFrames(page, 250);
    let duelState = null;
    const duelDeadline = Date.now() + 90000;
    while (Date.now() < duelDeadline) {
      await page.evaluate(() => window.__ARENA_SIM__.stepBatchSweepBudget(1200));
      duelState = await page.evaluate(() => window.__ARENA_SIM__.getBatchDuelState());
      if (duelState && !duelState.active && Number(duelState.completed_pairs || 0) >= 2) {
        break;
      }
      await page.waitForTimeout(30);
    }
    assert(
      duelState &&
        duelState.active === false &&
        duelState.is_duel === true &&
        Number(duelState.completed_pairs || 0) === 2 &&
        Number(duelState.wins_b || 0) + Number(duelState.ties || 0) + Number(duelState.losses_b || 0) === 2,
      `Pass 3: Wave 59 paired-CRN A/B duel did not complete cleanly: ${JSON.stringify(duelState)}`
    );
    const duelMd = await page.evaluate(() => window.__ARENA_SIM__.exportBatchDuelMarkdown());
    assert(
      typeof duelMd === 'string' &&
        duelMd.includes('Paired-CRN Controller Duel') &&
        duelMd.includes('rl_compact_8_5_policy'),
      `Pass 3: Wave 59 duel Markdown invalid: ${String(duelMd).slice(0, 140)}`
    );

    // Wave 60: Browser-native binary STL deck export & canonical schemas/mission-log-v1.json JSONL export
    const w60Exports = await page.evaluate(() => {
      const stlB64 = String(window.__ARENA_SIM__.exportDeckStlBase64() || '');
      window.__ARENA_SIM__.setController('classical');
      window.__ARENA_SIM__.stepTicks(36);
      const mlog = String(window.__ARENA_SIM__.exportMissionLogJsonl() || '');
      return { stlB64, mlog };
    });
    const stlBuf = Buffer.from(w60Exports.stlB64, 'base64');
    assert(stlBuf.length >= 84, `Pass 3: Wave 60 binary STL buffer too short (${stlBuf.length})`);
    const stlTriCount = stlBuf.readUInt32LE(80);
    const stlHeader = stlBuf.subarray(0, 80).toString('ascii');
    assert(
      stlTriCount > 500 &&
        stlBuf.length === 84 + 50 * stlTriCount &&
        stlHeader.includes('SYNTHETIC/UNMEASURED'),
      `Pass 3: Wave 60 binary STL malformed (tris=${stlTriCount}, len=${stlBuf.length}, hdr=${stlHeader.slice(0, 48)})`
    );
    const mlogLines = w60Exports.mlog.trim().split('\n').filter(Boolean);
    assert(mlogLines.length >= 2, `Pass 3: Wave 60 mission-log-v1 JSONL missing records (${mlogLines.length} lines)`);
    const mlogHdr = JSON.parse(mlogLines[0]);
    const mlogRec0 = JSON.parse(mlogLines[1]);
    assert(
      mlogHdr.v === 1 &&
        mlogHdr.log === 'mission' &&
        mlogHdr.sensing === 'full' &&
        mlogRec0.v === 1 &&
        mlogRec0.seq === 0 &&
        Array.isArray(mlogRec0.white) &&
        mlogRec0.white.length === 8 &&
        Array.isArray(mlogRec0.tof) &&
        mlogRec0.tof.length === 4 &&
        Array.isArray(mlogRec0.enc) &&
        mlogRec0.enc.length === 2,
      `Pass 3: Wave 60 mission-log-v1 JSONL schema check failed: ${JSON.stringify({ mlogHdr, mlogRec0 })}`
    );

    // Wave 63-65: ReplayTimelineBar + mission-log-v1 3D EKF import, 3-part browser STL pack & caliper-bench/1 export
    const w63 = await page.evaluate(() => {
      const synthMlog = [
        JSON.stringify({ v: 1, log: 'mission', sensing: 'full', start_pose: [20.0, 39.0, 0.0] }),
        JSON.stringify({ v: 1, seq: 0, t_s: 0.0, enc: [0, 0], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: {} }),
        JSON.stringify({ v: 1, seq: 1, t_s: 0.05, enc: [14, 14], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { flag_up: true } }),
        JSON.stringify({ v: 1, seq: 2, t_s: 0.1, enc: [16, 16], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { checker_crossing: true } }),
        JSON.stringify({ v: 1, seq: 3, t_s: 0.15, enc: [16, 16], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { checker_crossing: true } }),
        JSON.stringify({ v: 1, seq: 4, t_s: 0.2, enc: [16, 16], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { checker_crossing: true } }),
        JSON.stringify({ v: 1, seq: 5, t_s: 0.25, enc: [12, 12], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { at_pit_box: true } }),
        JSON.stringify({ v: 1, seq: 6, t_s: 0.3, enc: [0, 0], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { exchange_done: true } }),
        JSON.stringify({ v: 1, seq: 7, t_s: 0.35, enc: [14, 14], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { checker_crossing: true } }),
        JSON.stringify({ v: 1, seq: 8, t_s: 0.4, enc: [14, 14], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { checker_crossing: true } }),
        JSON.stringify({ v: 1, seq: 9, t_s: 0.45, enc: [8, 8], gyro: 0.0, white: [false, false, false, false, false, false, false, false], changes: [], tof: [null, null, null, null], obs: { in_assigned_box: true } }),
      ].join('\n') + '\n';
      window.__ARENA_SIM__.setActiveDrawer('');
      const impRes = window.__ARENA_SIM__.importMissionLogJsonl(synthMlog);
      const jmpRes = window.__ARENA_SIM__.jumpReplayEvent(1);
      const repDiag = window.__ARENA_SIM__.getState() || {};
      return { impRes, jmpRes, repDiag };
    });
    assert(
      w63.impRes &&
        w63.impRes.ok === true &&
        w63.impRes.source_schema === 'mission-log-v1' &&
        w63.impRes.final_phase === 'DONE' &&
        Number(w63.impRes.laps || 0) === 3 &&
        w63.jmpRes &&
        w63.jmpRes.ok === true &&
        Number(w63.jmpRes.replay_index || 0) > 0 &&
        w63.repDiag.replay_active === true &&
        Array.isArray(w63.repDiag.replay_markers) &&
        w63.repDiag.replay_markers.length >= 5,
      `Pass 3: Wave 63 mission-log-v1 3D EKF replay import / ReplayTimelineBar failed: ${JSON.stringify({
        impRes: w63.impRes,
        jmpRes: w63.jmpRes,
        replayActive: w63.repDiag.replay_active,
        markers: (w63.repDiag.replay_markers || []).length,
      })}`
    );
    await waitFrames(page, 300);
    const replayTimelineShot = await captureAndVerify(page, opts.shotsDir, '09-replay-timeline.png');
    assert(!replayTimelineShot.buf.equals(rlInspectorShot.buf), 'Pass 3: Wave 63 replay timeline shot must differ from RL inspector shot');

    const w64to65 = await page.evaluate(() => {
      window.__ARENA_SIM__.setReplayActive(false);
      const riserB64 = String(window.__ARENA_SIM__.exportCasterRiserStlBase64() || '');
      const scoopB64 = String(window.__ARENA_SIM__.exportScoopBracketStlBase64() || '');
      const benchExp = String(window.__ARENA_SIM__.exportCaliperBenchJson() || '');
      const benchImp = window.__ARENA_SIM__.importCaliperBenchJson(benchExp);
      return { riserB64, scoopB64, benchExp, benchImp };
    });
    const w63to65 = { ...w63, ...w64to65 };

    const riserBuf = Buffer.from(w63to65.riserB64, 'base64');
    const scoopBuf = Buffer.from(w63to65.scoopB64, 'base64');
    const riserTris = riserBuf.length >= 84 ? riserBuf.readUInt32LE(80) : 0;
    const scoopTris = scoopBuf.length >= 84 ? scoopBuf.readUInt32LE(80) : 0;
    assert(
      riserTris >= 150 &&
        riserBuf.length === 84 + 50 * riserTris &&
        riserBuf.subarray(0, 80).toString('ascii').includes('SYNTHETIC/UNMEASURED') &&
        scoopTris >= 200 &&
        scoopBuf.length === 84 + 50 * scoopTris &&
        scoopBuf.subarray(0, 80).toString('ascii').includes('SYNTHETIC/UNMEASURED'),
      `Pass 3: Wave 64 3-part browser STL check failed (riserTris=${riserTris}, scoopTris=${scoopTris})`
    );
    const benchParsed65 = JSON.parse(w63to65.benchExp);
    assert(
      benchParsed65.schema === 'caliper-bench/1' &&
        benchParsed65.robot &&
        benchParsed65.obstacle &&
        w63to65.benchImp &&
        w63to65.benchImp.ok === true,
      `Pass 3: Wave 65 caliper-bench/1 export/re-import round-trip failed: ${JSON.stringify(w63to65.benchImp)}`
    );

    // Wave 68-70: Live proximity clearance margins, 9-file PKZIP fabrication pack & in-browser 20 Hz CEM RL trainer
    const w68to69 = await page.evaluate(() => {
      window.__ARENA_SIM__.applyDemoScenario('compact_8_5_round');
      window.__ARENA_SIM__.setPaused(true);
      window.__ARENA_SIM__.stepTicks(240);
      const st = window.__ARENA_SIM__.getState() || {};
      const cm = st.clearance_margins || st.clearanceMargins || {};
      const dxf = String(window.__ARENA_SIM__.exportDeckDxf() || '');
      const fitJson = String(window.__ARENA_SIM__.exportDeckFitReportJson() || '');
      const zipB64 = String(window.__ARENA_SIM__.exportFabricationZipBase64() || '');
      return { cm, dxf, fitJson, zipB64 };
    });
    assert(
      w68to69.cm &&
        typeof w68to69.cm.cur_wall_in === 'number' &&
        w68to69.cm.cur_wall_in >= 0 &&
        typeof w68to69.cm.min_wall_in === 'number' &&
        w68to69.cm.min_wall_in >= 0,
      `Pass 3: Wave 68 clearanceMargins missing or unset after driving: ${JSON.stringify(w68to69.cm)}`
    );
    assert(
      w68to69.dxf.includes('$INSUNITS') && w68to69.dxf.includes('POLYLINE') && w68to69.dxf.includes('CIRCLE'),
      `Pass 3: Wave 69 exportDeckDxf malformed`
    );
    const fitRep69 = JSON.parse(w68to69.fitJson);
    assert(
      fitRep69.schema === 'arena-sim/compact-deck-fit/1' &&
        fitRep69.all_checks_pass === true &&
        fitRep69.r01 &&
        fitRep69.r01.max_start_cube_12in_pass === true &&
        fitRep69.r01.min_base_10x10x3_status === 'QA01_COMPACT_STUDY' &&
        fitRep69.d_shaft &&
        typeof fitRep69.d_shaft.d_shaft_conflict_note === 'string' &&
        fitRep69.d_shaft.d_shaft_conflict_note.includes('16 mm'),
      `Pass 3: Wave 69 exportDeckFitReportJson invalid: ${JSON.stringify(fitRep69)}`
    );
    const zipBuf69 = Buffer.from(w68to69.zipB64, 'base64');
    assert(
      zipBuf69.length > 40000 &&
        zipBuf69[0] === 0x50 &&
        zipBuf69[1] === 0x4b &&
        zipBuf69[2] === 0x03 &&
        zipBuf69[3] === 0x04,
      `Pass 3: Wave 69 fabrication ZIP invalid (len=${zipBuf69.length})`
    );
    for (const fname of [
      'deck.stl',
      'rear_caster_riser.stl',
      'scoop_mount_bracket.stl',
      'deck_drill_template.svg',
      'pico2_wiring_pinout.svg',
      'deck_2d.dxf',
      'compact_deck_fit_report.json',
      'config_sim_export.py',
      'pico2_bench_checklist.md',
    ]) {
      assert(zipBuf69.includes(Buffer.from(fname, 'utf8')), `Pass 3: Wave 69 ZIP missing entry '${fname}'`);
    }

    // Wave 78: Reference Ghost Run Comparison & Split-Delta Overlay (genuinely pin Classical baseline -> compare diverging live RL trajectory)
    const w78Pin = await page.evaluate(() => {
      const visBefore = window.__ARENA_SIM__.setReferenceGhostVisible(true);
      // Explicitly switch to classical first so pinned reference truly diverges from RL compact 8.5 in
      window.__ARENA_SIM__.setController('classical');
      window.__ARENA_SIM__.setPaused(true);
      window.__ARENA_SIM__.stepTicks(960);
      const pinRes = window.__ARENA_SIM__.pinReferenceGhost('Classical Baseline');
      window.__ARENA_SIM__.setController('rl_compact_8_5_policy');
      window.__ARENA_SIM__.setPaused(true);
      window.__ARENA_SIM__.setLightingMood('studio_bright');
      window.__ARENA_SIM__.setOrbitViewpoint('overview');
      window.__ARENA_SIM__.setMinimapEnabled(true);
      window.__ARENA_SIM__.setOverlayFlags({
        driven_trail: true,
        planned_path: true,
        ekf_ghost: false,
        contact_heatmap: false,
        reference_ghost: true,
      });
      window.__ARENA_SIM__.stepTicks(840);
      window.__ARENA_SIM__.setActiveDrawer('world');
      const cmp = window.__ARENA_SIM__.getReferenceGhostComparison();
      const st = window.__ARENA_SIM__.getState() || {};
      return { visBefore, pinRes, cmp, st };
    });
    assert(
      w78Pin &&
        w78Pin.visBefore &&
        w78Pin.visBefore.ok === false &&
        w78Pin.pinRes &&
        w78Pin.pinRes.ok === true &&
        w78Pin.pinRes.label === 'Classical Baseline' &&
        w78Pin.cmp &&
        w78Pin.cmp.pinned === true &&
        w78Pin.cmp.visible === true &&
        w78Pin.cmp.label === 'Classical Baseline' &&
        w78Pin.cmp.scenario_mismatch === false &&
        Number.isFinite(Number(w78Pin.cmp.score_delta)) &&
        Number.isFinite(Number(w78Pin.cmp.time_delta_s)) &&
        Number.isFinite(Number(w78Pin.cmp.contact_count_delta)) &&
        Number.isFinite(Number(w78Pin.cmp.spatial_gap_in)) &&
        Number(w78Pin.cmp.spatial_gap_in) > 0.5 &&
        w78Pin.cmp.has_wall_clearance_delta === true &&
        Number.isFinite(Number(w78Pin.cmp.min_wall_delta_in)) &&
        Array.isArray(w78Pin.cmp.ghost_pose_in) &&
        w78Pin.cmp.ghost_pose_in.length === 3 &&
        w78Pin.cmp.ghost_pose_in.every((n) => typeof n === 'number' && Number.isFinite(n)) &&
        Number(w78Pin.cmp.trail_point_count || 0) >= 2 &&
        w78Pin.st.reference_ghost_pinned === true &&
        w78Pin.st.reference_ghost_visible === true &&
        w78Pin.st.overlay_flags &&
        w78Pin.st.overlay_flags.reference_ghost === true,
      `Pass 3: Wave 78 reference ghost pin & live split-delta comparison failed: ${JSON.stringify({
        visBefore: w78Pin && w78Pin.visBefore,
        pinRes: w78Pin && w78Pin.pinRes,
        cmp: w78Pin && w78Pin.cmp,
      })}`
    );
    // Scroll the World & Run drawer so the Reference Ghost Comparison & Split-Delta card header & readout are visible
    await waitFrames(page, 200);
    await page.mouse.move(1060, 420);
    await page.mouse.wheel(0, 680);
    await waitFrames(page, 300);
    const refGhostShot = await captureAndVerify(page, opts.shotsDir, '12-reference-ghost-compare.png');
    assert(!refGhostShot.buf.equals(tier1ArenaShot.buf), 'Pass 3: Wave 78 reference ghost comparison shot must differ from default');

    // Wave 81b: verify cross-seed scenario_mismatch warning & replay scrubbing with reference ghost + clean live exit
    const w78EdgeChecks = await page.evaluate(() => {
      window.__ARENA_SIM__.setWorld('world-ccw-line-sq-adv-align', 102);
      const misCmp = window.__ARENA_SIM__.getReferenceGhostComparison();
      window.__ARENA_SIM__.setWorld('world-ccw-line-sq-adv-align', 100);
      const legJson = JSON.stringify({
        schema: 'arena-sim/replay/1',
        meta: { world_id: 'world-ccw-line-sq-adv-align', seed: 100, controller_mode: 'classical', chassis_id: 'round_8_5in' },
        frames: [
          { time_s: 0.0, pose_in: [19.5, 39.0, 0.0], phase: 'WAIT_START', laps: 0, score_total: 0, wall_contact: false },
          { time_s: 0.5, pose_in: [32.0, 28.0, -0.4], phase: 'ENTER', laps: 0, score_total: 35, wall_contact: true },
          { time_s: 1.0, pose_in: [50.0, 12.0, 0.0], phase: 'LAP', laps: 1, score_total: 110, wall_contact: false },
        ],
      });
      window.__ARENA_SIM__.importReplayJson(legJson);
      window.__ARENA_SIM__.scrubReplayIndex(1);
      const scrubCmp = window.__ARENA_SIM__.getReferenceGhostComparison();
      window.__ARENA_SIM__.setReplayActive(false);
      const afterExitCmp = window.__ARENA_SIM__.getReferenceGhostComparison();
      return { misCmp, scrubCmp, afterExitCmp };
    });
    assert(
      w78EdgeChecks &&
        w78EdgeChecks.misCmp &&
        w78EdgeChecks.misCmp.scenario_mismatch === true &&
        w78EdgeChecks.misCmp.seed_mismatch === true &&
        w78EdgeChecks.scrubCmp &&
        w78EdgeChecks.scrubCmp.has_wall_clearance_delta === false &&
        Number(w78EdgeChecks.scrubCmp.cur_wall_contacts) === 1 &&
        w78EdgeChecks.afterExitCmp &&
        Number(w78EdgeChecks.afterExitCmp.cur_wall_contacts) === 0,
      `Pass 3: Wave 81b reference ghost mismatch / replay-scrub / live-restore check failed: ${JSON.stringify(w78EdgeChecks)}`
    );

    const w78Cleanup = await page.evaluate(() => {
      window.__ARENA_SIM__.setMinimapEnabled(false);
      const hideRes = window.__ARENA_SIM__.setReferenceGhostVisible(false);
      const showRes = window.__ARENA_SIM__.setReferenceGhostVisible(true);
      const clearRes = window.__ARENA_SIM__.clearReferenceGhost();
      const stAfter = window.__ARENA_SIM__.getState() || {};
      return { hideRes, showRes, clearRes, stAfter };
    });
    assert(
      w78Cleanup &&
        w78Cleanup.hideRes &&
        w78Cleanup.hideRes.ok === true &&
        w78Cleanup.hideRes.reference_ghost_visible === false &&
        w78Cleanup.hideRes.reference_ghost_pinned === true &&
        w78Cleanup.showRes &&
        w78Cleanup.showRes.ok === true &&
        w78Cleanup.showRes.reference_ghost_visible === true &&
        w78Cleanup.clearRes &&
        w78Cleanup.clearRes.ok === true &&
        w78Cleanup.stAfter.reference_ghost_pinned === false &&
        w78Cleanup.stAfter.reference_ghost_visible === false,
      `Pass 3: Wave 78 reference ghost toggle/clear cleanup failed: ${JSON.stringify(w78Cleanup)}`
    );

    // Wave 70/74/79: Configurable In-Browser CEM Presets, Strict Held-Out Eval Guard, Multi-Seed Snapshots & Duels
    const cemGuards = await page.evaluate(() => {
      window.__ARENA_SIM__.setActiveDrawer('save_rl');
      const st0 = window.__ARENA_SIM__.getBrowserCemState() || {};
      const badPreset = window.__ARENA_SIM__.startBrowserCemPreset('unknown_preset_xyz', 42);
      const badEval100 = window.__ARENA_SIM__.startBrowserCemTrain(1, 3, [100], 42);
      const badEval119 = window.__ARENA_SIM__.startBrowserCemTrain(1, 3, [0, 119], 42);
      const badEval5th = window.__ARENA_SIM__.startBrowserCemTrain(1, 3, [0, 1, 2, 3, 100], 42);
      const multiPreset = window.__ARENA_SIM__.startBrowserCemPreset('multi_seed_gen', 42);
      const multiState = window.__ARENA_SIM__.getBrowserCemState() || {};
      window.__ARENA_SIM__.cancelBrowserCemTrain();
      return { st0, badPreset, badEval100, badEval119, badEval5th, multiPreset, multiState };
    });
    assert(
      cemGuards &&
        Array.isArray(cemGuards.st0.available_presets) &&
        cemGuards.st0.available_presets.length >= 3 &&
        cemGuards.badPreset &&
        cemGuards.badPreset.ok === false &&
        cemGuards.badEval100 &&
        cemGuards.badEval100.ok === false &&
        cemGuards.badEval119 &&
        cemGuards.badEval119.ok === false &&
        cemGuards.badEval5th &&
        cemGuards.badEval5th.ok === false &&
        cemGuards.multiPreset &&
        cemGuards.multiPreset.ok === true &&
        cemGuards.multiState.preset_id === 'multi_seed_gen' &&
        Array.isArray(cemGuards.multiState.train_seeds) &&
        cemGuards.multiState.train_seeds.join(',') === '0,1,2,3',
      `Pass 3: Wave 79 CEM preset/eval-seed guard check failed: ${JSON.stringify(cemGuards)}`
    );

    // Snapshot #1: multi-seed generalization loop across disjoint train seeds [0, 1] (1 gen x 3 pop = 6 evals, SwiftShader-safe;
    // full 4-seed [0,1,2,3] preset is already verified via startBrowserCemPreset above and completed natively in test_custom_rl_policy_import.gd)
    const cemStart1 = await page.evaluate(() => window.__ARENA_SIM__.startBrowserCemTrain(1, 3, [0, 1], 77));
    assert(cemStart1 && cemStart1.ok === true, `Pass 3: Wave 79 multi-seed startBrowserCemTrain #1 failed: ${JSON.stringify(cemStart1)}`);
    let cemState1 = null;
    await waitFrames(page, 250);
    const cemDeadline1 = Date.now() + 180000;
    while (Date.now() < cemDeadline1) {
      cemState1 = await page.evaluate(() => window.__ARENA_SIM__.stepBrowserCemBudget(1600));
      if (cemState1 && !cemState1.active && cemState1.finished === true) {
        break;
      }
      await page.waitForTimeout(20);
    }
    assert(
      cemState1 &&
        cemState1.finished === true &&
        cemState1.has_policy === true &&
        Array.isArray(cemState1.train_seeds) &&
        cemState1.train_seeds.join(',') === '0,1',
      `Pass 3: Wave 79 multi-seed CEM trainer #1 did not finish cleanly: ${JSON.stringify(cemState1)}`
    );

    // Snapshot #2: 2-gen x 3-pop on [0] so the live CEM curve chart displays a 2-generation progression
    const cemStart = await page.evaluate(() => window.__ARENA_SIM__.startBrowserCemTrain(2, 3, [0], 42));
    assert(cemStart && cemStart.ok === true, `Pass 3: Wave 70/79 startBrowserCemTrain #2 failed: ${JSON.stringify(cemStart)}`);
    let cemState = null;
    const cemDeadline = Date.now() + 180000;
    while (Date.now() < cemDeadline) {
      cemState = await page.evaluate(() => window.__ARENA_SIM__.stepBrowserCemBudget(1600));
      if (cemState && !cemState.active && cemState.finished === true) {
        break;
      }
      await page.waitForTimeout(20);
    }
    assert(
      cemState &&
        cemState.finished === true &&
        cemState.has_policy === true &&
        Number(cemState.best_score || 0) > 100 &&
        Array.isArray(cemState.history) &&
        cemState.history.length === 2,
      `Pass 3: Wave 70/79 browser CEM trainer #2 did not finish cleanly: ${JSON.stringify(cemState)}`
    );

    const cemSnapsCheck = await page.evaluate(() => {
      const snaps = window.__ARENA_SIM__.listBrowserCemSnapshots() || [];
      const id0 = snaps.length >= 1 ? String(snaps[0].policy_id || '') : '';
      const id1 = snaps.length >= 2 ? String(snaps[1].policy_id || '') : '';
      const sel0 = id0 ? window.__ARENA_SIM__.selectBrowserCemSnapshot(id0, true) : null;
      const modeAfter0 = (window.__ARENA_SIM__.getState() || {}).custom_policy_meta || {};
      const sel1 = id1 ? window.__ARENA_SIM__.selectBrowserCemSnapshot(id1, true) : null;
      const badOverlap = (id0 && id1) ? window.__ARENA_SIM__.duelBrowserCemSnapshots(id0, id1, [1, 100], 'nominal') : null;
      return { snaps, id0, id1, sel0, modeAfter0, sel1, badOverlap };
    });
    assert(
      cemSnapsCheck &&
        Array.isArray(cemSnapsCheck.snaps) &&
        cemSnapsCheck.snaps.length >= 2 &&
        cemSnapsCheck.id0 &&
        cemSnapsCheck.id1 &&
        cemSnapsCheck.id0 !== cemSnapsCheck.id1 &&
        cemSnapsCheck.sel0 &&
        cemSnapsCheck.sel0.ok === true &&
        cemSnapsCheck.modeAfter0.policy_id === cemSnapsCheck.id0 &&
        cemSnapsCheck.sel1 &&
        cemSnapsCheck.sel1.ok === true &&
        cemSnapsCheck.badOverlap &&
        cemSnapsCheck.badOverlap.ok === false,
      `Pass 3: Wave 79 in-session CEM policy snapshots switch/guard failed: ${JSON.stringify({
        count: cemSnapsCheck && cemSnapsCheck.snaps && cemSnapsCheck.snaps.length,
        id0: cemSnapsCheck && cemSnapsCheck.id0,
        id1: cemSnapsCheck && cemSnapsCheck.id1,
        badOverlap: cemSnapsCheck && cemSnapsCheck.badOverlap,
      })}`
    );

    // Wave 79: Held-out paired-CRN snapshot-vs-snapshot duel on unseen seeds [100, 101]
    const snapDuelStart = await page.evaluate(
      ({ a, b }) => window.__ARENA_SIM__.duelBrowserCemSnapshots(a, b, [100, 101], 'nominal'),
      { a: cemSnapsCheck.id0, b: cemSnapsCheck.id1 }
    );
    assert(snapDuelStart && snapDuelStart.ok === true, `Pass 3: Wave 79 duelBrowserCemSnapshots failed: ${JSON.stringify(snapDuelStart)}`);
    let snapDuelState = null;
    const snapDuelDeadline = Date.now() + 90000;
    while (Date.now() < snapDuelDeadline) {
      await page.evaluate(() => window.__ARENA_SIM__.stepBatchSweepBudget(1400));
      snapDuelState = await page.evaluate(() => window.__ARENA_SIM__.getBatchDuelState());
      if (snapDuelState && !snapDuelState.active && Number(snapDuelState.completed_pairs || 0) >= 2) {
        break;
      }
      await page.waitForTimeout(25);
    }
    assert(
      snapDuelState &&
        snapDuelState.active === false &&
        Number(snapDuelState.completed_pairs || 0) === 2 &&
        Array.isArray(snapDuelState.pairs) &&
        snapDuelState.pairs.length === 2 &&
        Number(snapDuelState.pairs[0].seed) === 100 &&
        Number(snapDuelState.pairs[1].seed) === 101,
      `Pass 3: Wave 79 snapshot-vs-snapshot duel did not complete cleanly: ${JSON.stringify(snapDuelState)}`
    );

    const cemLoaded = await page.evaluate(() => {
      const polJson = String(window.__ARENA_SIM__.exportBrowserCemPolicyJson() || '');
      const loadRes = window.__ARENA_SIM__.loadBrowserCemPolicy();
      window.__ARENA_SIM__.setOverlayFlags({ ekf_ghost: true, planned_path: true, driven_trail: true });
      window.__ARENA_SIM__.stepTicks(140);
      const st = window.__ARENA_SIM__.getState() || {};
      return {
        polJson,
        loadRes,
        mode: st.controller_mode,
        insp: st.policy_inspection || {},
        ekfTrailPts: Number(st.ekf_trail_points || 0),
        pathChevrons: Number(st.planned_path_chevrons || 0),
      };
    });
    const cemPolParsed = JSON.parse(cemLoaded.polJson);
    assert(
      cemPolParsed.schema === 'rl-policy/1' &&
        Array.isArray(cemPolParsed.weights) &&
        cemPolParsed.weights.length === 38 &&
        cemLoaded.loadRes &&
        cemLoaded.loadRes.ok === true &&
        cemLoaded.mode === 'custom_rl_policy' &&
        cemLoaded.insp.is_rl_active === true,
      `Pass 3: Wave 70/79 loadBrowserCemPolicy / inspector check failed: ${JSON.stringify({
        loadRes: cemLoaded.loadRes,
        mode: cemLoaded.mode,
        inspActive: cemLoaded.insp && cemLoaded.insp.is_rl_active,
      })}`
    );
    assert(
      cemLoaded.pathChevrons > 0 && cemLoaded.ekfTrailPts >= 2,
      `Pass 3: Wave 73 curvature chevrons / EKF ghost trail check failed: ${JSON.stringify({
        pathChevrons: cemLoaded.pathChevrons,
        ekfTrailPts: cemLoaded.ekfTrailPts,
      })}`
    );

    // Wave 74/79: Held-out paired-CRN A/B eval duel (Browser CEM vs Classical on unseen seeds 100-101) with per-seed readout
    const cemDuelStart = await page.evaluate(() =>
      window.__ARENA_SIM__.duelBrowserCemVsClassical([100, 101], 'nominal')
    );
    assert(
      cemDuelStart &&
        cemDuelStart.ok === true &&
        String(cemDuelStart.policy_id || '').includes('browser_cem_'),
      `Pass 3: Wave 74/79 duelBrowserCemVsClassical failed: ${JSON.stringify(cemDuelStart)}`
    );
    let cemDuelState = null;
    const cemDuelDeadline = Date.now() + 90000;
    while (Date.now() < cemDuelDeadline) {
      await page.evaluate(() => window.__ARENA_SIM__.stepBatchSweepBudget(1400));
      cemDuelState = await page.evaluate(() => window.__ARENA_SIM__.getBatchDuelState());
      if (cemDuelState && !cemDuelState.active && Number(cemDuelState.completed_pairs || 0) >= 2) {
        break;
      }
      await page.waitForTimeout(25);
    }
    assert(
      cemDuelState &&
        cemDuelState.active === false &&
        cemDuelState.controller_a === 'classical' &&
        cemDuelState.controller_b === 'custom_rl_policy' &&
        Number(cemDuelState.completed_pairs || 0) === 2 &&
        Array.isArray(cemDuelState.pairs) &&
        cemDuelState.pairs.length === 2 &&
        Number(cemDuelState.wins_b || 0) + Number(cemDuelState.ties || 0) + Number(cemDuelState.losses_b || 0) === 2,
      `Pass 3: Wave 74/79 held-out Browser CEM vs Classical duel did not complete cleanly: ${JSON.stringify(cemDuelState)}`
    );
    await page.evaluate(() => {
      window.__ARENA_SIM__.setOverlayFlags({ ekf_ghost: true, planned_path: true, driven_trail: true });
      window.__ARENA_SIM__.stepTicks(100);
    });
    // Scroll Save & RL drawer slightly so preset selector, CEM curve, per-seed duel readout & snapshot controls are all visible
    await waitFrames(page, 200);
    await page.mouse.move(1060, 480);
    await page.mouse.wheel(0, 210);
    await waitFrames(page, 300);
    const cemTrainerShot = await captureAndVerify(page, opts.shotsDir, '10-browser-rl-trainer.png');
    assert(!cemTrainerShot.buf.equals(rlInspectorShot.buf), 'Pass 3: Wave 74/79 browser RL trainer + fitness curve shot must differ from Wave 59 RL inspector shot');

    // Wave 75/80: Live 2D Parametric CAD Deck Blueprint preview, click-to-measure, physical footprint overlays & tolerance checks
    const bpRound = await page.evaluate(() => {
      window.__ARENA_SIM__.setActiveDrawer('assembly');
      window.__ARENA_SIM__.setOrbitViewpoint('overview');
      return window.__ARENA_SIM__.getDeckBlueprintSummary();
    });
    assert(
      bpRound &&
        bpRound.chassis_id === 'round_8_5in' &&
        bpRound.chassis_shape === 'round' &&
        bpRound.all_checks_pass === true &&
        Number(bpRound.calibration_bar_mm || 0) === 100 &&
        Number(bpRound.hole_count || 0) >= 12 &&
        bpRound.measure_mode === false &&
        bpRound.show_wheel_sweep === true &&
        bpRound.show_motor_bodies === false &&
        bpRound.show_sizing_box === false &&
        bpRound.tolerance_checks &&
        bpRound.tolerance_checks.overall_status === 'PASS' &&
        Number(bpRound.tolerance_checks.motor_gap_mm || 0) >= 8.0 &&
        Number(bpRound.tolerance_checks.sizing_box_margin_mm || 0) >= 0.0 &&
        String(bpRound.synthetic_notice || '').includes('SYNTHETIC'),
      `Pass 3: Wave 75/80 round_8_5in blueprint summary invalid: ${JSON.stringify(bpRound)}`
    );

    // Wave 75 real browser pointer interaction: hover E-stop hole, click-select, toggle grid on empty canvas, and wheel scroll passthrough
    await waitFrames(page, 250);
    const bpLayout = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpLayout &&
        Array.isArray(bpLayout.sample_hole_global_pos) &&
        bpLayout.sample_hole_global_pos.length === 2 &&
        Array.isArray(bpLayout.sample_hole_b_global_pos) &&
        bpLayout.sample_hole_b_global_pos.length === 2 &&
        Array.isArray(bpLayout.canvas_global_rect) &&
        bpLayout.canvas_global_rect.length === 4 &&
        Array.isArray(bpLayout.viewport_size) &&
        bpLayout.viewport_size.length === 2,
      `Pass 3: Wave 75/80 blueprint interaction geometry missing: ${JSON.stringify(bpLayout)}`
    );
    const cBoxBp = await page.locator('canvas').boundingBox();
    assert(cBoxBp && cBoxBp.width > 100 && cBoxBp.height > 100, 'Pass 3: canvas bounding box missing for blueprint interaction');
    const sxBp = cBoxBp.width / Math.max(1, Number(bpLayout.viewport_size[0]));
    const syBp = cBoxBp.height / Math.max(1, Number(bpLayout.viewport_size[1]));
    const holeCssX = cBoxBp.x + Number(bpLayout.sample_hole_global_pos[0]) * sxBp;
    const holeCssY = cBoxBp.y + Number(bpLayout.sample_hole_global_pos[1]) * syBp;
    await page.mouse.move(holeCssX, holeCssY);
    await waitFrames(page, 180);
    const bpHover = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpHover && Number(bpHover.hovered_hole_index) === Number(bpLayout.sample_hole_index),
      `Pass 3: Wave 75 real browser hover failed to hit hole ${bpLayout.sample_hole_index}: ${JSON.stringify(bpHover)}`
    );
    await page.mouse.click(holeCssX, holeCssY);
    await waitFrames(page, 180);
    const bpSelected = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpSelected && Number(bpSelected.selected_hole_index) === Number(bpLayout.sample_hole_index),
      `Pass 3: Wave 75 real browser click failed to select hole ${bpLayout.sample_hole_index}: ${JSON.stringify(bpSelected)}`
    );
    const emptyCvCssX = cBoxBp.x + (Number(bpLayout.canvas_global_rect[0]) + 14.0) * sxBp;
    const emptyCvCssY = cBoxBp.y + (Number(bpLayout.canvas_global_rect[1]) + 22.0) * syBp;
    await page.mouse.click(emptyCvCssX, emptyCvCssY);
    await waitFrames(page, 150);
    const bpGridOff = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpGridOff && bpGridOff.show_grid === false && Number(bpGridOff.selected_hole_index) === -1,
      `Pass 3: Wave 75 real browser empty-canvas click did not toggle grid off: ${JSON.stringify(bpGridOff)}`
    );
    await page.mouse.click(emptyCvCssX, emptyCvCssY);
    await waitFrames(page, 150);
    const bpGridOn = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpGridOn && bpGridOn.show_grid === true,
      `Pass 3: Wave 75 real browser second click did not restore grid on: ${JSON.stringify(bpGridOn)}`
    );

    // Wave 80 real browser click-to-measure (hole A -> hole B) + physical footprint overlays (wheel sweep, motor bodies, 254 mm sizing box)
    const bpOptsOn = await page.evaluate(() =>
      window.__ARENA_SIM__.setDeckBlueprintOptions({
        measure_mode: true,
        show_wheel_sweep: true,
        show_motor_bodies: true,
        show_sizing_box: true,
      })
    );
    assert(
      bpOptsOn &&
        bpOptsOn.ok === true &&
        bpOptsOn.summary &&
        bpOptsOn.summary.measure_mode === true &&
        bpOptsOn.summary.show_motor_bodies === true &&
        bpOptsOn.summary.show_sizing_box === true,
      `Pass 3: Wave 80 setDeckBlueprintOptions failed: ${JSON.stringify(bpOptsOn)}`
    );
    await waitFrames(page, 200);
    const bpLayoutMeas = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    const sxMeas = cBoxBp.width / Math.max(1, Number(bpLayoutMeas.viewport_size[0]));
    const syMeas = cBoxBp.height / Math.max(1, Number(bpLayoutMeas.viewport_size[1]));
    const measACssX = cBoxBp.x + Number(bpLayoutMeas.sample_hole_global_pos[0]) * sxMeas;
    const measACssY = cBoxBp.y + Number(bpLayoutMeas.sample_hole_global_pos[1]) * syMeas;
    const measBCssX = cBoxBp.x + Number(bpLayoutMeas.sample_hole_b_global_pos[0]) * sxMeas;
    const measBCssY = cBoxBp.y + Number(bpLayoutMeas.sample_hole_b_global_pos[1]) * syMeas;
    // Wave 81b: real-mouse point-to-point (empty canvas) must measure without toggling grid
    const pt1CssX = cBoxBp.x + (Number(bpLayoutMeas.canvas_global_rect[0]) + 16) * sxMeas;
    const pt1CssY = cBoxBp.y + (Number(bpLayoutMeas.canvas_global_rect[1]) + 26) * syMeas;
    const pt2CssX = cBoxBp.x + (Number(bpLayoutMeas.canvas_global_rect[0]) + Number(bpLayoutMeas.canvas_global_rect[2]) - 16) * sxMeas;
    const pt2CssY = pt1CssY;
    await page.mouse.click(pt1CssX, pt1CssY);
    await waitFrames(page, 100);
    await page.mouse.click(pt2CssX, pt2CssY);
    await waitFrames(page, 160);
    const bpPtMeasured = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpPtMeasured &&
        bpPtMeasured.show_grid === true &&
        bpPtMeasured.measurement &&
        bpPtMeasured.measurement.active === true &&
        bpPtMeasured.measurement.kind === 'point_to_point' &&
        Number(bpPtMeasured.measurement.center_dist_mm) > 20.0,
      `Pass 3: Wave 81b real-mouse point-to-point measurement failed: ${JSON.stringify(bpPtMeasured && bpPtMeasured.measurement)}`
    );
    // Same-hole double-click guard + real-mouse hole-to-hole measurement
    await page.mouse.click(measACssX, measACssY);
    await waitFrames(page, 120);
    await page.mouse.click(measACssX, measACssY);
    await waitFrames(page, 120);
    const bpSameHole = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpSameHole && bpSameHole.measurement && bpSameHole.measurement.active === false && bpSameHole.measurement.has_a === true,
      `Pass 3: Wave 81b same-hole double-click guard failed: ${JSON.stringify(bpSameHole && bpSameHole.measurement)}`
    );
    await page.mouse.move(measBCssX, measBCssY);
    await waitFrames(page, 120);
    await page.mouse.click(measBCssX, measBCssY);
    await waitFrames(page, 250);
    const bpMeasured = await page.evaluate(() => window.__ARENA_SIM__.getDeckBlueprintSummary());
    assert(
      bpMeasured &&
        bpMeasured.measurement &&
        bpMeasured.measurement.active === true &&
        bpMeasured.measurement.kind === 'hole_to_hole' &&
        Number(bpMeasured.measurement.hole_a_index) === Number(bpLayoutMeas.sample_hole_index) &&
        Number(bpMeasured.measurement.hole_b_index) === Number(bpLayoutMeas.sample_hole_b_index) &&
        Number(bpMeasured.measurement.center_dist_mm) > 5.0 &&
        bpMeasured.measurement.has_ligament === true &&
        Number(bpMeasured.measurement.ligament_mm) < Number(bpMeasured.measurement.center_dist_mm),
      `Pass 3: Wave 80 real browser click-to-measure failed: ${JSON.stringify(bpMeasured && bpMeasured.measurement)}`
    );
    const blueprintShot = await captureAndVerify(page, opts.shotsDir, '11-deck-blueprint.png');
    assert(!blueprintShot.buf.equals(cemTrainerShot.buf), 'Pass 3: Wave 75/80 2D deck blueprint shot must differ from RL trainer shot');
    // Verify wheel scroll passthrough over the blueprint canvas without breaking interactive state
    await page.mouse.move(measBCssX, measBCssY);
    await page.mouse.wheel(0, 180);
    await waitFrames(page, 120);

    const bpMeasApi = await page.evaluate(() => {
      const clr = window.__ARENA_SIM__.clearDeckBlueprintMeasurement();
      const apiM = window.__ARENA_SIM__.measureDeckBlueprintHoles(0, 1);
      window.__ARENA_SIM__.clearDeckBlueprintMeasurement();
      const rst = window.__ARENA_SIM__.setDeckBlueprintOptions({
        measure_mode: false,
        show_wheel_sweep: true,
        show_motor_bodies: false,
        show_sizing_box: false,
      });
      return { clr, apiM, rst };
    });
    assert(
      bpMeasApi &&
        bpMeasApi.clr &&
        bpMeasApi.clr.ok === true &&
        bpMeasApi.apiM &&
        bpMeasApi.apiM.ok === true &&
        bpMeasApi.apiM.measurement &&
        bpMeasApi.apiM.measurement.active === true &&
        bpMeasApi.rst &&
        bpMeasApi.rst.ok === true &&
        bpMeasApi.rst.summary &&
        bpMeasApi.rst.summary.measure_mode === false &&
        bpMeasApi.rst.summary.show_motor_bodies === false &&
        bpMeasApi.rst.summary.show_sizing_box === false,
      `Pass 3: Wave 80 blueprint measurement bridge API / restore failed: ${JSON.stringify(bpMeasApi)}`
    );

    // Wave 73 legacy replay JSON (without ekf_pose_in) + ekf_ghost toggle during replay + Exit Live restoration
    const legacyRepCheck = await page.evaluate(() => {
      const liveBefore = Number((window.__ARENA_SIM__.getState() || {}).driven_trail_points || 0);
      const legacyJson = JSON.stringify({
        schema: 'arena-sim/replay/1',
        frames: [
          { time_s: 0.0, pose_in: [20.0, 39.0, 0.0], phase: 'ENTER', laps: 0, score_total: 10 },
          { time_s: 0.5, pose_in: [32.0, 39.0, 0.0], phase: 'LAP', laps: 0, score_total: 35 },
        ],
      });
      const imp = window.__ARENA_SIM__.importReplayJson(legacyJson);
      window.__ARENA_SIM__.setOverlayFlags({ ekf_ghost: false });
      window.__ARENA_SIM__.scrubReplayIndex(1);
      const during = window.__ARENA_SIM__.getState() || {};
      window.__ARENA_SIM__.setReplayActive(false);
      window.__ARENA_SIM__.setOverlayFlags({ ekf_ghost: true });
      const after = window.__ARENA_SIM__.getState() || {};
      return {
        imp,
        liveBefore,
        duringEkfTrail: Number(during.ekf_trail_points || 0),
        duringEkfPoseX: Number((during.ekf_pose_in || [0])[0]),
        afterDrivenTrail: Number(after.driven_trail_points || 0),
        afterReplayActive: Boolean(after.replay_active),
      };
    });
    assert(
      legacyRepCheck &&
        legacyRepCheck.imp &&
        legacyRepCheck.imp.ok === true &&
        legacyRepCheck.duringEkfTrail >= 2 &&
        Math.abs(legacyRepCheck.duringEkfPoseX - 32.0) < 0.25 &&
        legacyRepCheck.afterReplayActive === false &&
        legacyRepCheck.afterDrivenTrail === legacyRepCheck.liveBefore,
      `Pass 3: Wave 73 legacy replay JSON / EKF toggle / Exit Live restore failed: ${JSON.stringify(legacyRepCheck)}`
    );

    // Verify blueprint refreshes dynamically when switching back to square_10in baseline @ 190 mm
    const bpSquare = await page.evaluate(() => {
      window.__ARENA_SIM__.applyUrlParams({
        world: 'world-ccw-line-sq-adv-align',
        seed: 100,
        obs: 'single_plush',
        ctrl: 'classical',
        profile: 'baseline_190',
        cam: 'orbit',
        speed: 1,
        paused: 1,
      });
      return window.__ARENA_SIM__.getDeckBlueprintSummary();
    });
    assert(
      bpSquare &&
        bpSquare.chassis_id === 'square_10in' &&
        Math.abs(Number(bpSquare.track_mm || 0) - 190.0) < 0.25 &&
        bpSquare.all_checks_pass === false,
      `Pass 3: Wave 75 dynamic square_10in blueprint refresh invalid: ${JSON.stringify(bpSquare)}`
    );

    // Restore clean baseline defaults after Waves 47-75 checks
    await page.evaluate(() => {
      window.__ARENA_SIM__.setActiveDrawer('');
      window.__ARENA_SIM__.setPipFpvEnabled(false);
      window.__ARENA_SIM__.setMinimapEnabled(false);
      window.__ARENA_SIM__.setOverlayFlags({ contact_heatmap: false });
      window.__ARENA_SIM__.setLightingMood('studio_bright');
      window.__ARENA_SIM__.setOrbitViewpoint('overview');
    });

    assert(
      parsedTelem &&
        parsedTelem.schema === 'arena-sim/telemetry/1' &&
        /^[0-9a-f]{64}$/.test(String(parsedTelem.catalog_sha256 || '')) &&
        /^[0-9a-f]{64}$/.test(String(parsedTelem.robot_config_sha256 || '')) &&
        parsedTelem.score_breakdown &&
        typeof parsedTelem.score_breakdown === 'object' &&
        parsedTelem.ekf_errors &&
        typeof parsedTelem.ekf_errors === 'object' &&
        parsedTelem.soft_contact_state &&
        typeof parsedTelem.soft_contact_state === 'object' &&
        String(parsedTelem.provenance_notice || '').toLowerCase().includes('not'),
      `Pass 3: Run Telemetry JSON invalid: ${JSON.stringify(parsedTelem && {
        schema: parsedTelem.schema,
        catalog_sha256: parsedTelem.catalog_sha256,
        robot_config_sha256: parsedTelem.robot_config_sha256,
      })}`
    );

    guards.assertClean('Pass 3 (Desktop COOP/COEP MT)');

    return {
      pass: '3_Desktop_COOP_COEP_MT',
      navigationCount: navCount,
      boot,
      canvasBox,
      tier1BootLoadedCount: diag0.tier1_loaded_count,
      tier1AllLoadedCount: diagBuild.tier1_loaded_count,
      tier0Verified: diagT0.visual_tier === 'tier0' && !tier0Buf.equals(tier1ArenaShot.buf),
      tier0Stats,
      worldsVerified: [
        'world-ccw-line-sq-adv-align',
        'world-ccw-line-sq-adv-small',
        'world-cw-line-sq-adv-align',
        'world-ccw-line-sq-enf-align',
      ],
      partSwapGates: {
        chassisId: diagSwapped.robot_config.chassis_id,
        motorId: diagSwapped.robot_config.motor_id,
        mechanismId: diagSwapped.robot_config.mechanism_id,
        totalMassKg: diagSwapped.gates.total_mass_kg,
        sizingBoxPass: diagSwapped.gates.sizing_box_pass,
        motorGapMm: diagSwapped.gates.motor_gap_mm,
        motorGapPass: diagSwapped.gates.motor_gap_pass,
      },
      buildMode: {
        itemCount: diagBuild.build_item_count,
        clearanceWarnings: diagBuild.clearance_warnings.length,
      },
      autonomousStepping: {
        physicalExchangeTicks: stepPhys.sim_ticks,
        physicalExchangePhase: stepPhys.phase,
        timedParityTicks: stepTimed.sim_ticks,
        customRlPolicyId: diagRlOk.custom_policy_meta.policy_id,
      },
      mujocoWasmBenches: {
        lazyBeforeOpen: preBenchWorker.bridgeStarted === false && preBenchWorker.diagStarted === false,
        workerStartedAfterOpen,
        tire: {
          nominalDisplacementMm: tireNom.displacement_mm,
          stallHazards: tireStall.active_hazards,
          pinchHazards: tirePinch.active_hazards,
          pinchPeakForceN: tirePinch.peak_force_n,
          resetClean: tireReset.step_count === 0 && tireReset.all_finite,
        },
        plush: {
          nominalDisplacementMm: plushNom.displacement_mm,
          overloadHazards: plushOverload.active_hazards,
          overloadPeakForceN: plushOverload.peak_force_n,
          resetClean: plushReset.step_count === 0 && plushReset.all_finite,
        },
        drivetrain: {
          nominalDisplacementMm: driveNom.displacement_mm,
          nominalSlipRatio: driveNom.slip_ratio,
          slipHazards: driveSlip.active_hazards,
          slipRatioOverload: driveSlip.slip_ratio,
          resetClean: driveReset.step_count === 0 && driveReset.all_finite,
        },
        flatFloor: {
          nominalDisplacementMm: flatNom.displacement_mm,
          pushAwayHazards: flatPushAway.active_hazards,
          floorBindHazards: flatFloorBind.active_hazards,
          resetClean: flatReset.step_count === 0 && flatReset.all_finite,
        },
      },
      saveAndTelemetry: {
        saveSchema: parsedSave.schema,
        telemetrySchema: parsedTelem.schema,
        restoredWorld: diagRestored.world_id,
        restoredChassis: diagRestored.robot_config.chassis_id,
      },
      screenshots: {
        desktopMtArena: tier1ArenaShot.stats,
        explodedAssembly: explodedShot.stats,
        onboardCam: onboardShot.stats,
        buildModeSwap: buildShot.stats,
        mujocoSoftContact: mujocoShot.stats,
        compactPitWall: compactPitShot.stats,
        rlInspector: rlInspectorShot.stats,
        replayTimeline: replayTimelineShot.stats,
        browserRlTrainer: cemTrainerShot.stats,
        deckBlueprint: blueprintShot.stats,
        referenceGhostCompare: refGhostShot.stats,
      },
      waves78to80: {
        referenceGhostLabel: w78Pin.cmp.label,
        referenceGhostTrailPoints: w78Pin.cmp.trail_point_count,
        referenceGhostScoreDelta: w78Pin.cmp.score_delta,
        referenceGhostMinWallDeltaIn: w78Pin.cmp.min_wall_delta_in,
        cemPresetCount: cemGuards.st0.available_presets.length,
        cemSnapshotCount: cemSnapsCheck.snaps.length,
        cemSnapshotDuelPairs: snapDuelState.completed_pairs,
        cemVsClassicalPairs: cemDuelState.completed_pairs,
        blueprintMeasureKind: bpMeasured.measurement.kind,
        blueprintCenterDistMm: bpMeasured.measurement.center_dist_mm,
        blueprintLigamentMm: bpMeasured.measurement.ligament_mm,
        blueprintToleranceStatus: bpRound.tolerance_checks.overall_status,
      },
      waves47to55: {
        compactChassis: w47to50Setup.stC.robot_config.chassis_id,
        compactRlMode: w47to50Setup.stC.controller_mode,
        batchCompleted: batchState.completed,
        batchDoneCount: batchState.summary.done,
        batchMeanScore: batchState.summary.mean_pts,
        drillSvgBytes: w47to50Setup.drillSvg.length,
        wiringSvgBytes: w47to50Setup.wireSvg.length,
        replayImportOk: Boolean(w47to50Setup.goodRep && w47to50Setup.goodRep.ok),
      },
      waves58to60: {
        policyInspectionArch: rlInspState.arch,
        policyInspectionObsCount: rlInspState.obs.length,
        duelCompletedPairs: duelState.completed_pairs,
        duelWinsB: duelState.wins_b,
        duelTies: duelState.ties,
        duelLossesB: duelState.losses_b,
        stlTriCount,
        stlBytes: stlBuf.length,
        missionLogLines: mlogLines.length,
      },
      waves63to65: {
        missionLogImportPhase: w63to65.impRes.final_phase,
        missionLogImportLaps: w63to65.impRes.laps,
        replayMarkerCount: w63to65.repDiag.replay_markers.length,
        riserStlTris: riserTris,
        scoopBracketStlTris: scoopTris,
        caliperBenchRoundTripOk: Boolean(w63to65.benchImp && w63to65.benchImp.ok),
      },
      errors: guards.counts(),
    };
  } finally {
    await context.close();
  }
}

async function main() {
  const opts = parseArgs(process.argv.slice(2));
  const entryHtml = path.join(opts.distDir, 'index.html');
  assert(fs.existsSync(entryHtml), `Missing web bundle entrypoint: ${entryHtml}`);
  assert(fs.existsSync(path.join(opts.distDir, '.nojekyll')), `Missing .nojekyll in ${opts.distDir}`);

  for (const required of [
    'coi-serviceworker.js',
    'mujoco-worker.js',
    'build-manifest.json',
    'vendor/mujoco/mujoco.js',
    'vendor/mujoco/mujoco.wasm',
    'shared/index.pck',
    'st/index.html',
    'st/index.js',
    'st/index.wasm',
    'mt/index.html',
    'mt/index.js',
    'mt/index.wasm',
  ]) {
    const p = path.join(opts.distDir, required);
    assert(fs.existsSync(p) && fs.statSync(p).size > 0, `Missing or empty web artifact: ${p}`);
  }

  for (const dupPck of ['st/index.pck', 'mt/index.pck']) {
    const dupPath = path.join(opts.distDir, dupPck);
    assert(
      !fs.existsSync(dupPath),
      `Duplicate pack must not exist (shared/index.pck deduplication): ${dupPath}`
    );
  }

  const sharedPckSize = fs.statSync(path.join(opts.distDir, 'shared/index.pck')).size;
  const manifest = JSON.parse(fs.readFileSync(path.join(opts.distDir, 'build-manifest.json'), 'utf8'));
  assert(
    manifest &&
      manifest.sharedPack === './shared/index.pck' &&
      typeof manifest.manifestHash === 'string' &&
      /^[0-9a-f]{64}$/.test(manifest.manifestHash) &&
      Array.isArray(manifest.precacheUrls) &&
      manifest.precacheUrls.includes('./shared/index.pck') &&
      manifest.st &&
      manifest.st.fileSizes &&
      Number(manifest.st.fileSizes['./shared/index.pck']) === sharedPckSize &&
      !('./st/index.pck' in manifest.st.fileSizes) &&
      manifest.mt &&
      manifest.mt.fileSizes &&
      Number(manifest.mt.fileSizes['./shared/index.pck']) === sharedPckSize &&
      !('./mt/index.pck' in manifest.mt.fileSizes),
    `Invalid build-manifest.json shared pack metadata: ${JSON.stringify(manifest)}`
  );

  const stDirFiles = fs.readdirSync(path.join(opts.distDir, 'st'));
  assert(
    !stDirFiles.some((f) => f.endsWith('.worker.js')),
    `Unexpected .worker.js in Web_ST directory: ${stDirFiles.join(', ')}`
  );

  const pw = resolvePlaywright();
  const executablePath = resolveChromiumExecutable(pw);
  const plainServer = await startStaticServer(opts.distDir, { coopCoep: false });
  const isolatedServer = await startStaticServer(opts.distDir, { coopCoep: true });

  let browser;
  try {
    browser = await pw.chromium.launch({
      headless: true,
      executablePath,
      args: [
        '--no-sandbox',
        '--disable-setuid-sandbox',
        '--disable-dev-shm-usage',
        '--use-gl=angle',
        '--use-angle=swiftshader',
        '--enable-unsafe-swiftshader',
        '--enable-webgl',
        '--ignore-gpu-blocklist',
      ],
    });

    const pass1 = await runPass1_iOSSafariST(browser, plainServer.port, opts);
    const pass2 = await runPass2_PlainHttpDesktopCoiGuard(browser, plainServer.port, opts);
    const pass3 = await runPass3_IsolatedDesktopMT(browser, isolatedServer.port, opts);

    console.log(
      JSON.stringify(
        {
          status: 'ok',
          distDir: opts.distDir,
          shotsDir: opts.shotsDir,
          passes: { pass1, pass2, pass3 },
        },
        null,
        2
      )
    );
  } finally {
    if (browser) {
      await browser.close();
    }
    await new Promise((resolve) => plainServer.server.close(resolve));
    await new Promise((resolve) => isolatedServer.server.close(resolve));
  }
}

main().catch((err) => {
  console.error(`ERROR: ${err.stack || err.message}`);
  process.exit(1);
});
