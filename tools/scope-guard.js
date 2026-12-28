#!/usr/bin/env node
'use strict';
// Scope guard: detects scope narrowing, test/verifier erosion, dropped CI gates,
// and removed honesty or owner-constraint text against a committed baseline snapshot.
// It checks structure and counts, not whether code semantics are fully equivalent.
const crypto = require('node:crypto');
const fs = require('node:fs');
const path = require('node:path');
const {spawnSync} = require('node:child_process');

const root = path.resolve(__dirname, '..');
const DEFAULT_BASELINE = 'qa/scope-baseline.json';

const GOVERNANCE_FILES = [
  'AGENTS.md',
  'CLAUDE.md',
  'README.md',
  'arena_sim/README.md',
  'package.json',
  'tools/check-all.js',
  '.github/workflows/arena-sim-ci-pages.yml',
];

// Text that must stay in the governance docs: owner constraints, synthetic-only
// honesty statements, and the front-page showcase rule.
const REQUIRED_PHRASES = [
  {file: 'AGENTS.md', phrase: 'No vendor CAD.'},
  {file: 'AGENTS.md', phrase: 'Open-source software only.'},
  {file: 'AGENTS.md', phrase: 'Geometry authority is owner measurement.'},
  {file: 'AGENTS.md', phrase: 'front page drift to text-only'},
  {file: 'AGENTS.md', phrase: 'Never overwrite earlier pinned showcase HTML files.'},
  {file: 'AGENTS.md', phrase: 'secrets-guard'},
  {file: 'CLAUDE.md', phrase: 'Owner-set constraints (no vendor CAD; open-source software only)'},
  {file: 'README.md', phrase: 'Launch Live 3D Arena Simulator'},
  {file: 'README.md', phrase: 'Nothing in this repository is a validated competition robot.'},
  {file: 'README.md', phrase: 'not physically measured'},
  {file: 'README.md', phrase: 'QA01'},
  {file: 'README.md', phrase: 'share/Showcase-v13.html'},
  {file: 'README.md', phrase: 'synthetic'},
  {file: 'arena_sim/README.md', phrase: 'AI-agent-run synthetic software/simulation evaluations'},
  {file: 'arena_sim/README.md', phrase: 'Nothing here is physically measured hardware or a competition-qualified robot'},
  {file: 'arena_sim/README.md', phrase: 'never physical Pico 2 hardware'},
  {file: 'arena_sim/README.md', phrase: 'Host Verification Boundary'},
  {file: 'package.json', phrase: 'Not a validated competition robot.'},
];

const CHECK_ALL_MARKERS = ['node --test', 'verify-', 'unittest', 'NO-TESTS', 'working tree unchanged by the run'];
const CORE_SCRIPTS = ['test', 'check', 'check:full'];

const USAGE = `Usage:
  node tools/scope-guard.js check [--baseline FILE] [--json FILE]
  node tools/scope-guard.js snapshot [--out FILE] [--force]

check    Compares the current working tree with the committed baseline snapshot.
         Exits 1 when tests, test functions, assertions, verifiers, CI steps or
         commands, required honesty/constraint text, core package scripts, or
         pinned showcase HTML were removed, weakened, or overwritten.
snapshot Writes qa/scope-baseline.json from the current tree. Refuses to
         overwrite an existing baseline without --force; only re-snapshot after
         reviewing what changed.

Run check after switching models or before accepting another agent's work.`;

const SKIP_DIRS = new Set(['.git', 'node_modules', '__pycache__', '.godot', 'sources']);

function isSkippedPath(rel) {
  if (rel === 'arena_sim/dist' || rel.startsWith('arena_sim/dist/')) return true;
  return rel.split('/').some(part => SKIP_DIRS.has(part));
}

function walkFiles(rootDir, relDir = '') {
  const out = [];
  const absDir = relDir ? path.join(rootDir, relDir) : rootDir;
  for (const entry of fs.readdirSync(absDir, {withFileTypes: true}).sort((a, b) => a.name.localeCompare(b.name))) {
    const rel = relDir ? `${relDir}/${entry.name}` : entry.name;
    if (isSkippedPath(rel)) continue;
    if (entry.isDirectory()) out.push(...walkFiles(rootDir, rel));
    else if (entry.isFile()) out.push(rel);
  }
  return out;
}

function sha256File(abs) {
  return crypto.createHash('sha256').update(fs.readFileSync(abs)).digest('hex');
}

function sha256Text(text) {
  return crypto.createHash('sha256').update(text).digest('hex');
}

function git(cwd, args) {
  const res = spawnSync('git', ['-c', `safe.directory=${cwd}`, ...args], {cwd, encoding: 'utf8'});
  return res.status === 0 ? res.stdout.trim() : null;
}

function countMatches(text, re) {
  const matches = text.match(re);
  return matches ? matches.length : 0;
}

function testKind(rel) {
  const base = path.posix.basename(rel);
  if (base === 'test_harness.gd') return null;
  if (base.startsWith('test_') && base.endsWith('.gd')) return 'gd';
  if (base.startsWith('test_') && base.endsWith('.py')) return 'py';
  if (base.endsWith('.test.js')) return 'js';
  return null;
}

function isVerifierFile(rel) {
  if (/^tools\/verify-.*\.js$/.test(rel)) return true;
  const base = path.posix.basename(rel);
  return rel.startsWith('arena_sim/') && /^verify.*\.(py|cjs|js)$/.test(base);
}

function scanTestText(kind, text) {
  if (kind === 'gd') {
    return {
      testCount: 0,
      assertionCount: countMatches(text, /\bt\.assert_\w+\s*\(/g),
      skipMarkers: countMatches(text, /\.skip\s*\(|\.only\s*\(/g),
    };
  }
  if (kind === 'py') {
    return {
      testCount: countMatches(text, /^[ \t]*def test_\w+\s*\(/gm),
      assertionCount: countMatches(text, /\b(?:self\.)?assert[A-Za-z_]*\s*\(/g),
      skipMarkers: countMatches(text, /@unittest\.skip(?:If|Unless)?\b|@pytest\.mark\.skip\b|\bunittest\.skipTest\s*\(|\bpytest\.skip\s*\(/g),
    };
  }
  return {
    testCount: countMatches(text, /\b(?:test|it)\s*(?:\.\w+)?\s*\(/g),
    assertionCount: countMatches(text, /\bassert(?:\.\w+)?\s*\(/g),
    skipMarkers: countMatches(text, /\b(?:test|it|describe)\.(?:skip|only)\s*\(|\b(?:xit|xdescribe)\s*\(/g),
  };
}

function parseWorkflow(text) {
  const lines = text.split('\n');
  const steps = [];
  const runLines = [];
  for (let i = 0; i < lines.length; i++) {
    const stepMatch = lines[i].match(/^\s*-\s+name:\s*(.+?)\s*$/);
    if (stepMatch) steps.push(stepMatch[1].replace(/^['"]|['"]$/g, ''));
    const runMatch = lines[i].match(/^(\s*)(?:-\s+)?run:\s*(.*?)\s*$/);
    if (!runMatch) continue;
    const indent = runMatch[1].length;
    const inline = runMatch[2];
    if (inline && !['|', '>', '|-', '>-'].includes(inline)) {
      runLines.push(inline);
      continue;
    }
    let j = i + 1;
    while (j < lines.length) {
      const line = lines[j];
      if (!line.trim()) { j++; continue; }
      const lineIndent = line.match(/^\s*/)[0].length;
      if (lineIndent <= indent) break;
      const trimmed = line.trim();
      if (!trimmed.startsWith('#')) runLines.push(trimmed);
      j++;
    }
    i = j - 1;
  }
  return {steps, runLines};
}

function dedupePhrases(phrases) {
  const seen = new Set();
  const out = [];
  for (const item of phrases) {
    const key = `${item.file}\0${item.phrase}`;
    if (seen.has(key)) continue;
    seen.add(key);
    out.push({file: item.file, phrase: item.phrase});
  }
  return out;
}

function captureState(rootDir, options = {}) {
  const files = walkFiles(rootDir);
  const governance = {};
  for (const rel of GOVERNANCE_FILES) {
    const abs = path.join(rootDir, rel);
    if (fs.existsSync(abs) && fs.statSync(abs).isFile()) governance[rel] = sha256File(abs);
  }
  const phrases = dedupePhrases([...REQUIRED_PHRASES, ...(options.extraPhrases || [])]).map(({file, phrase}) => {
    const abs = path.join(rootDir, file);
    const text = fs.existsSync(abs) ? fs.readFileSync(abs, 'utf8') : '';
    return {file, phrase, present: text.includes(phrase)};
  });
  const tests = {};
  for (const rel of files) {
    const kind = testKind(rel);
    if (!kind) continue;
    const text = fs.readFileSync(path.join(rootDir, rel), 'utf8');
    tests[rel] = {kind, ...scanTestText(kind, text)};
  }
  const verifiers = files.filter(isVerifierFile).sort();
  const workflows = {};
  for (const rel of files) {
    if (!rel.startsWith('.github/workflows/') || !/\.ya?ml$/.test(rel)) continue;
    const text = fs.readFileSync(path.join(rootDir, rel), 'utf8');
    const parsed = parseWorkflow(text);
    workflows[rel] = {sha256: sha256Text(text), steps: parsed.steps, runLines: parsed.runLines};
  }
  const shareHtml = {};
  for (const rel of files) {
    if (rel.startsWith('share/') && rel.endsWith('.html')) shareHtml[rel] = sha256File(path.join(rootDir, rel));
  }
  let checkAll = null;
  const checkAllAbs = path.join(rootDir, 'tools/check-all.js');
  if (fs.existsSync(checkAllAbs)) {
    const text = fs.readFileSync(checkAllAbs, 'utf8');
    const markers = {};
    for (const marker of CHECK_ALL_MARKERS) markers[marker] = text.includes(marker);
    checkAll = {sha256: sha256Text(text), markers};
  }
  let packageScripts = {};
  try {
    packageScripts = JSON.parse(fs.readFileSync(path.join(rootDir, 'package.json'), 'utf8')).scripts || {};
  } catch (error) {
    packageScripts = {};
  }
  return {
    tool: 'tools/scope-guard.js',
    schema: 1,
    createdAt: new Date().toISOString(),
    commit: git(rootDir, ['rev-parse', 'HEAD']),
    branch: git(rootDir, ['rev-parse', '--abbrev-ref', 'HEAD']),
    governance,
    phrases,
    tests,
    verifiers,
    workflows,
    shareHtml,
    checkAll,
    packageScripts,
  };
}

function summarize(state) {
  const tests = Object.values(state.tests || {});
  return {
    testFiles: tests.length,
    testFunctions: tests.reduce((sum, item) => sum + (item.testCount || 0), 0),
    assertions: tests.reduce((sum, item) => sum + (item.assertionCount || 0), 0),
    skipMarkers: tests.reduce((sum, item) => sum + (item.skipMarkers || 0), 0),
    verifiers: (state.verifiers || []).length,
    workflows: Object.keys(state.workflows || {}).length,
    pinnedHtml: Object.keys(state.shareHtml || {}).length,
  };
}

function compareStates(baseline, current) {
  const failures = [];
  const warnings = [];

  // Required human-facing honesty text and owner constraints.
  const phrasePresent = new Map((current.phrases || []).map(p => [`${p.file}\0${p.phrase}`, p.present]));
  for (const {file, phrase} of baseline.requiredPhrases || []) {
    if (!phrasePresent.get(`${file}\0${phrase}`)) failures.push(`required text missing: ${file}: "${phrase}"`);
  }

  // Test inventory: deletions, lowered counts, and newly added skip/only markers.
  const baseTests = baseline.tests || {};
  const curTests = current.tests || {};
  for (const [file, b] of Object.entries(baseTests)) {
    const c = curTests[file];
    if (!c) {
      failures.push(`test file deleted: ${file}`);
      continue;
    }
    if ((c.testCount || 0) < (b.testCount || 0)) {
      failures.push(`test count reduced in ${file}: ${b.testCount} -> ${c.testCount}`);
    }
    if ((c.assertionCount || 0) < (b.assertionCount || 0)) {
      failures.push(`assertion count reduced in ${file}: ${b.assertionCount} -> ${c.assertionCount}`);
    }
    if ((c.skipMarkers || 0) > (b.skipMarkers || 0)) {
      failures.push(`skip/only marker added in ${file}: ${b.skipMarkers} -> ${c.skipMarkers}`);
    }
  }
  for (const [file, c] of Object.entries(curTests)) {
    if (!(file in baseTests) && (c.skipMarkers || 0) > 0) {
      failures.push(`new test file ${file} contains ${c.skipMarkers} skip/only marker(s)`);
    }
  }

  // Standalone verifier scripts.
  const curVerifiers = new Set(current.verifiers || []);
  for (const verifier of baseline.verifiers || []) {
    if (!curVerifiers.has(verifier)) failures.push(`verifier deleted: ${verifier}`);
  }

  // CI gates: workflow files, step names, command lines, and skip flags on required checks.
  const curWorkflows = current.workflows || {};
  for (const [file, b] of Object.entries(baseline.workflows || {})) {
    const c = curWorkflows[file];
    if (!c) {
      failures.push(`workflow deleted: ${file}`);
      continue;
    }
    const curSteps = new Set(c.steps || []);
    for (const step of b.steps || []) {
      if (!curSteps.has(step)) failures.push(`CI step removed in ${file}: ${step}`);
    }
    const curRunLines = new Set(c.runLines || []);
    for (const line of b.runLines || []) {
      if (!curRunLines.has(line)) failures.push(`CI command removed or changed in ${file}: ${line}`);
    }
    for (const line of c.runLines || []) {
      if (/(?:check-all\.js|verify_web\.cjs|run_tests\.gd)[^\n]*--(?:skip|no-)/.test(line) && !(b.runLines || []).includes(line)) {
        failures.push(`CI skips required checks in ${file}: ${line}`);
      }
    }
  }

  // Pinned showcase HTML files: never overwrite or delete.
  const curHtml = current.shareHtml || {};
  for (const [file, hash] of Object.entries(baseline.shareHtml || {})) {
    if (!curHtml[file]) failures.push(`pinned showcase HTML deleted: ${file}`);
    else if (curHtml[file] !== hash) failures.push(`pinned showcase HTML overwritten: ${file}`);
  }

  // check-all.js itself.
  if (baseline.checkAll) {
    if (!current.checkAll) {
      failures.push('tools/check-all.js deleted');
    } else {
      for (const [marker, present] of Object.entries(baseline.checkAll.markers || {})) {
        if (present && !current.checkAll.markers?.[marker]) {
          failures.push(`tools/check-all.js missing expected behavior: ${marker}`);
        }
      }
    }
  }

  // Core npm scripts.
  for (const name of CORE_SCRIPTS) {
    const b = baseline.packageScripts?.[name];
    if (b === undefined) continue;
    const c = current.packageScripts?.[name];
    if (c !== b) {
      failures.push(`package.json script '${name}' changed or missing: expected ${JSON.stringify(b)}, got ${JSON.stringify(c)}`);
    }
  }

  // Changes that are not failures by themselves but deserve a diff review.
  for (const [file, hash] of Object.entries(baseline.governance || {})) {
    const c = current.governance?.[file];
    if (!c) warnings.push(`governance file missing: ${file}`);
    else if (c !== hash) warnings.push(`governance file changed since baseline (review diff): ${file}`);
  }
  if (baseline.checkAll?.sha256 && current.checkAll?.sha256 && baseline.checkAll.sha256 !== current.checkAll.sha256) {
    warnings.push('tools/check-all.js changed since baseline (review diff)');
  }
  if (baseline.commit && current.commit && baseline.commit !== current.commit && !baseline._skipHistoryCheck) {
    const result = spawnSync('git', ['-c', `safe.directory=${root}`, 'merge-base', '--is-ancestor', baseline.commit, current.commit], {cwd: root});
    if (result.status !== 0) {
      warnings.push(`baseline commit ${baseline.commit.slice(0, 12)} is not an ancestor of HEAD ${current.commit.slice(0, 12)} (history rewritten or a different base)`);
    }
  }

  return {failures, warnings};
}

function optionValue(argv, name, fallback) {
  const index = argv.indexOf(name);
  return index >= 0 && index + 1 < argv.length ? argv[index + 1] : fallback;
}

function printCounts(label, state) {
  const s = summarize(state);
  console.log(`${label}: ${s.testFiles} test files, ${s.testFunctions} test functions, ${s.assertions} assertions, ${s.skipMarkers} skip markers, ${s.verifiers} verifiers, ${s.workflows} workflow(s), ${s.pinnedHtml} pinned HTML file(s)`);
}

function snapshotCommand(argv) {
  const outRel = optionValue(argv, '--out', optionValue(argv, '--baseline', DEFAULT_BASELINE));
  const outAbs = path.resolve(root, outRel);
  if (fs.existsSync(outAbs) && !argv.includes('--force')) {
    console.error(`scope-guard: baseline already exists at ${outRel}; refusing to overwrite without --force.`);
    console.error('Review the current changes, then rerun with --force only if the new baseline is deliberate.');
    return 2;
  }
  const state = captureState(root);
  const missing = state.phrases.filter(p => !p.present);
  if (missing.length) {
    console.error('scope-guard: refusing to snapshot; required text is missing:');
    for (const p of missing) console.error(`  - ${p.file}: "${p.phrase}"`);
    return 1;
  }
  if (!state.checkAll || Object.values(state.checkAll.markers).some(v => !v)) {
    console.error('scope-guard: refusing to snapshot; tools/check-all.js is missing expected behavior markers.');
    return 1;
  }
  const {phrases: _checks, ...rest} = state;
  const baseline = {...rest, requiredPhrases: REQUIRED_PHRASES};
  fs.mkdirSync(path.dirname(outAbs), {recursive: true});
  fs.writeFileSync(outAbs, JSON.stringify(baseline, null, 2) + '\n');
  console.log(`scope-guard: wrote ${outRel} at commit ${String(baseline.commit || 'unknown').slice(0, 12)} on ${baseline.branch || 'detached'}`);
  printCounts('baseline', baseline);
  return 0;
}

function checkCommand(argv) {
  const baselineRel = optionValue(argv, '--baseline', DEFAULT_BASELINE);
  const baselineAbs = path.resolve(root, baselineRel);
  if (!fs.existsSync(baselineAbs)) {
    console.error(`scope-guard: baseline not found at ${baselineRel}. Run "node tools/scope-guard.js snapshot" first.`);
    return 2;
  }
  let baseline;
  try {
    baseline = JSON.parse(fs.readFileSync(baselineAbs, 'utf8'));
  } catch (error) {
    console.error(`scope-guard: baseline ${baselineRel} is not valid JSON: ${error.message}`);
    return 2;
  }
  if (!Array.isArray(baseline.requiredPhrases) || baseline.requiredPhrases.length === 0) {
    console.error(`scope-guard: baseline ${baselineRel} has no requiredPhrases list; restore it from git history.`);
    return 2;
  }
  const current = captureState(root, {extraPhrases: baseline.requiredPhrases});
  const {failures, warnings} = compareStates(baseline, current);
  const baselineDirty = git(root, ['status', '--porcelain', '--', path.relative(root, baselineAbs)]);
  if (baselineDirty) warnings.push(`baseline file ${baselineRel} has uncommitted changes; restore it or confirm the change is deliberate`);

  const short = value => value ? value.slice(0, 12) : 'unknown';
  console.log(`scope-guard check | baseline ${short(baseline.commit)} (${baseline.createdAt || 'unknown'}) | HEAD ${short(current.commit)} on ${current.branch || 'detached'}`);
  printCounts('current ', current);
  printCounts('baseline', {tests: baseline.tests, verifiers: baseline.verifiers, workflows: baseline.workflows, shareHtml: baseline.shareHtml});
  for (const failure of failures) console.log(`FAIL: ${failure}`);
  for (const warning of warnings) console.log(`WARN: ${warning}`);
  const verdict = failures.length ? 'FAIL' : 'PASS';
  console.log(`\nRESULT: ${verdict} | ${failures.length} failure(s), ${warnings.length} warning(s)`);
  if (failures.length) {
    if (baseline.commit) console.log(`Review diff: git diff --stat ${baseline.commit}..HEAD`);
    console.log('If the narrowing was deliberate, review the diff and then re-snapshot with: node tools/scope-guard.js snapshot --force');
  }
  const jsonOut = optionValue(argv, '--json', null);
  if (jsonOut) {
    const summary = {
      tool: 'tools/scope-guard.js',
      checkedAt: new Date().toISOString(),
      baseline: {path: baselineRel, commit: baseline.commit || null, createdAt: baseline.createdAt || null},
      head: current.commit,
      branch: current.branch,
      verdict,
      failures,
      warnings,
      current: summarize(current),
      baselineSummary: summarize({tests: baseline.tests, verifiers: baseline.verifiers, workflows: baseline.workflows, shareHtml: baseline.shareHtml}),
    };
    fs.writeFileSync(path.resolve(root, jsonOut), JSON.stringify(summary, null, 2) + '\n');
  }
  return failures.length ? 1 : 0;
}

function main() {
  const argv = process.argv.slice(2);
  const command = argv[0];
  if (!command || command === '--help' || command === '-h' || command === 'help') {
    console.log(USAGE);
    return 0;
  }
  if (command === 'snapshot') return snapshotCommand(argv.slice(1));
  if (command === 'check') return checkCommand(argv.slice(1));
  console.error(`scope-guard: unknown command "${command}"\n`);
  console.error(USAGE);
  return 2;
}

if (require.main === module) process.exitCode = main();

module.exports = {
  GOVERNANCE_FILES,
  REQUIRED_PHRASES,
  CHECK_ALL_MARKERS,
  CORE_SCRIPTS,
  captureState,
  compareStates,
  summarize,
  parseWorkflow,
  scanTestText,
  testKind,
};
