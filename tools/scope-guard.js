#!/usr/bin/env node
'use strict';
// Scope guard: detects scope narrowing, test/verifier erosion, rewritten or
// weakened assertions, removed fail-closed source guards, dropped CI gates,
// and removed honesty or owner-constraint text against a committed baseline snapshot.
// It fingerprints assertions, required source markers, and every protected code,
// test, verifier, CI, and config file, so arbitrary semantic weakening or dead-code
// wrapping also fails until the change is reviewed and deliberately re-snapshotted.
// The audit command runs the static check plus the full Node/verifier/Python and
// Godot test gates, then re-checks that the tests did not alter protected files.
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
  'tools/scope-guard.js',
  '.github/workflows/arena-sim-ci-pages.yml',
  'arena_sim/project/tests/test_harness.gd',
  'arena_sim/project/tests/run_tests.gd',
  'firmware/host_tests/fakes.py',
  'firmware/host_tests/sensor_fakes.py',
  'firmware/host_tests/plant_hal.py',
  'firmware/host_tests/route_follow.py',
  'firmware/host_tests/full_mission.py',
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
const CRITICAL_INFRA_FILES = new Set([
  'tools/scope-guard.js',
  'tools/check-all.js',
  'arena_sim/project/tests/test_harness.gd',
  'arena_sim/project/tests/run_tests.gd',
]);

// Fail-closed source lines and test-harness behavior that must not be weakened.
// Occurrence counts are captured in the baseline so deleting one guard fails.
const REQUIRED_MARKERS = [
  {file: 'arena_sim/project/sim_core/sim_import_guards.gd', marker: 'const MAX_IMPORT_BYTES := 10 * 1024 * 1024'},
  {file: 'arena_sim/project/scripts/runtime/main_export_facade.gd', marker: 'var has_fault_or_gap := estop_trig or not stop_reasons.is_empty() or stop_reason_overflow > 0 or seq_gaps > 0'},
  {file: 'arena_sim/project/scripts/runtime/main_export_facade.gd', marker: 'track_apply_reason = "fault_or_gap"'},
  {file: 'arena_sim/project/scripts/runtime/main_export_facade.gd', marker: 'SimImportGuards.MAX_IMPORT_BYTES'},
  {file: 'arena_sim/project/sim_core/hardware_bridge_bench.gd', marker: 'if cur_seq != next_seq:'},
  {file: 'arena_sim/project/sim_core/hardware_bridge_bench.gd', marker: 'if stop_reason_overflow > 0:'},
  {file: 'arena_sim/tools/compare_bench_telemetry.py', marker: 'if cur_seq != next_seq:'},
  {file: 'arena_sim/tools/compare_bench_telemetry.py', marker: 'next_seq = 0'},
  {file: 'arena_sim/tools/pico2_bundle_cli.py', marker: 'MAX_ZIP_ENTRY_BYTES = 1 * 1024 * 1024'},
  {file: 'arena_sim/tools/pico2_bundle_cli.py', marker: 'MAX_ZIP_TOTAL_BYTES = 10 * 1024 * 1024'},
  {file: 'arena_sim/tools/pico2_bundle_cli.py', marker: 'if stage_dir.is_symlink():'},
  {file: 'firmware/pico2/telemetry.py', marker: 'self.seq0 += 1'},
  {file: 'firmware/pico2/telemetry.py', marker: '"seq": self.seq0 + n'},
  {file: 'tools/telemetry_schema.py', marker: 'if not (_is_int(record["seq"]) and record["seq"] >= 0):'},
  {file: 'tools/telemetry_schema.py', marker: 'if record["stop_reason"] not in STOPS:'},
  {file: 'arena_sim/project/tests/test_harness.gd', marker: 'assertions_failed += 1'},
  {file: 'arena_sim/project/tests/test_harness.gd', marker: 'failures.append(msg)'},
  {file: 'arena_sim/project/tests/test_harness.gd', marker: 'fail("assert_'},
  {file: 'arena_sim/project/tests/test_harness.gd', marker: 'if not _values_equal(a, b):'},
  {file: 'arena_sim/project/tests/test_harness.gd', marker: 'if absf(a - b) <= eps:'},
  {file: 'arena_sim/project/tests/run_tests.gd', marker: 'var all_test_files := _discover_test_files()'},
  {file: 'arena_sim/project/tests/run_tests.gd', marker: 'await suite.run(harness)'},
  {file: 'arena_sim/project/tests/run_tests.gd', marker: 'total_failed += harness.assertions_failed'},
  {file: 'arena_sim/project/tests/run_tests.gd', marker: 'if suites_failed > 0 or total_failed > 0:'},
  {file: 'tools/scope-guard.js', marker: 'assertion changed or removed in '},
  {file: 'tools/scope-guard.js', marker: 'required source guard marker missing or reduced in '},
];

const USAGE = `Usage:
  node tools/scope-guard.js check [--baseline FILE] [--json FILE]
  node tools/scope-guard.js snapshot [--out FILE] [--force]
  node tools/scope-guard.js audit [--baseline FILE] [--json FILE] [--dry-run] [--skip-godot]

check    Compares the current working tree with the committed baseline snapshot.
         Exits 1 when protected code, test, verifier, CI, or config files were
         added, removed, or changed since the baseline; when tests, test
         functions, assertion fingerprints, verifiers, critical source guards,
         CI steps or commands, required honesty/constraint text, core package
         scripts, or pinned showcase HTML were removed, rewritten, weakened, or
         overwritten; or when the baseline file itself is dirty or has rewritten
         history. Changed docs and binary assets remain warnings.
snapshot Writes qa/scope-baseline.json from the current tree. Refuses to
         overwrite an existing baseline without --force; only re-snapshot after
         reviewing what changed.
audit    Runs the static check, then tools/check-all.js (Node tests, verifiers,
         Python suites), then the Godot arena-sim test suite, then the static
         check again. Exits 1 if any step fails. --dry-run prints the commands
         without running them; --skip-godot skips the Godot suite explicitly.

Run audit after switching models or before accepting another agent's work.`;

const CODE_EXTENSIONS = new Set([
  '.gd', '.gdshader', '.tscn', '.tres', '.godot',
  '.py', '.js', '.cjs', '.mjs', '.ts',
  '.sh', '.bash', '.ps1', '.bat', '.cmd',
  '.yml', '.yaml', '.toml', '.cfg', '.ini',
]);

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

function isCodeFile(rel) {
  if (rel === DEFAULT_BASELINE) return false;
  if (CODE_EXTENSIONS.has(path.posix.extname(rel).toLowerCase())) return true;
  if (!rel.includes('/') && rel.endsWith('.json')) return true;
  if (rel.startsWith('schemas/') && rel.endsWith('.json')) return true;
  if (/(^|\/)(tests?|fixtures?)\/.*\.json$/.test(rel)) return true;
  return false;
}

function skipQuoted(text, start, kind) {
  const quote = text[start];
  const triple = kind !== 'js' && (quote === '"' || quote === "'") && text.startsWith(quote.repeat(3), start);
  let i = start + (triple ? 3 : 1);
  while (i < text.length) {
    if (text[i] === '\\') { i += 2; continue; }
    if (triple) {
      if (text.startsWith(quote.repeat(3), i)) return i + 3;
      i++;
    } else {
      if (text[i] === quote) return i + 1;
      if (text[i] === '\n' && quote !== '`') return i;
      i++;
    }
  }
  return i;
}

const JS_REGEX_PREFIX = new Set(['(', '[', '{', ',', ';', ':', '=', '!', '?', '&', '|', '+', '-', '*', '%', '^', '~', '<', '>']);
const JS_REGEX_KEYWORDS = new Set(['return', 'typeof', 'case', 'throw', 'else', 'in', 'of', 'new', 'delete', 'void', 'yield', 'await']);

function canStartJsRegex(text, slashIndex) {
  let i = slashIndex - 1;
  while (i >= 0 && /\s/.test(text[i])) i--;
  if (i < 0) return true;
  const ch = text[i];
  if (JS_REGEX_PREFIX.has(ch)) return true;
  if (/[A-Za-z_$]/.test(ch)) {
    let start = i;
    while (start > 0 && /[\w$]/.test(text[start - 1])) start--;
    return JS_REGEX_KEYWORDS.has(text.slice(start, i + 1));
  }
  return false;
}

function skipJsRegex(text, start) {
  let i = start + 1;
  let inClass = false;
  while (i < text.length) {
    const ch = text[i];
    if (ch === '\\') { i += 2; continue; }
    if (ch === '\n') return start + 1;
    if (ch === '[') inClass = true;
    else if (ch === ']') inClass = false;
    else if (ch === '/' && !inClass) {
      i++;
      while (i < text.length && /[a-z]/i.test(text[i])) i++;
      return i;
    }
    i++;
  }
  return i;
}

// Replaces string and comment contents with spaces so token discovery ignores
// assertions mentioned in comments or docstrings, while preserving positions.
function maskStringsAndComments(text, kind) {
  const chars = text.split('');
  const blank = (from, to) => {
    for (let k = from; k < to; k++) if (chars[k] !== '\n') chars[k] = ' ';
  };
  let i = 0;
  while (i < text.length) {
    const ch = text[i];
    if (ch === '"' || ch === "'" || (kind === 'js' && ch === '`')) {
      const end = Math.max(skipQuoted(text, i, kind), i + 1);
      blank(i, end);
      i = end;
      continue;
    }
    if (kind === 'js' && ch === '/' && text[i + 1] === '/') {
      const start = i;
      while (i < text.length && text[i] !== '\n') i++;
      blank(start, i);
      continue;
    }
    if (kind === 'js' && ch === '/' && text[i + 1] === '*') {
      const start = i;
      i += 2;
      while (i < text.length && !(text[i] === '*' && text[i + 1] === '/')) i++;
      i = Math.min(text.length, i + 2);
      blank(start, i);
      continue;
    }
    if (kind === 'js' && ch === '/' && canStartJsRegex(text, i)) {
      const start = i;
      i = Math.max(skipJsRegex(text, i), i + 1);
      blank(start, i);
      continue;
    }
    if (kind !== 'js' && ch === '#') {
      const start = i;
      while (i < text.length && text[i] !== '\n') i++;
      blank(start, i);
      continue;
    }
    i++;
  }
  return chars.join('');
}

function findCallEnd(text, openIndex, kind) {
  let depth = 0;
  let i = openIndex;
  while (i < text.length) {
    const ch = text[i];
    if (ch === '"' || ch === "'" || (kind === 'js' && ch === '`')) {
      i = Math.max(skipQuoted(text, i, kind), i + 1);
      continue;
    }
    if (kind === 'js' && ch === '/' && text[i + 1] === '/') {
      while (i < text.length && text[i] !== '\n') i++;
      continue;
    }
    if (kind === 'js' && ch === '/' && text[i + 1] === '*') {
      i += 2;
      while (i < text.length && !(text[i] === '*' && text[i + 1] === '/')) i++;
      i = Math.min(text.length, i + 2);
      continue;
    }
    if (kind === 'js' && ch === '/' && canStartJsRegex(text, i)) {
      i = Math.max(skipJsRegex(text, i), i + 1);
      continue;
    }
    if (kind !== 'js' && ch === '#') {
      while (i < text.length && text[i] !== '\n') i++;
      continue;
    }
    if (ch === '(') depth++;
    else if (ch === ')') {
      depth--;
      if (depth === 0) return i + 1;
    }
    i++;
  }
  return text.length;
}

// Fingerprints each assertion call after whitespace normalization. The baseline
// stores the call texts, so replacing assert_eq with assert_true or relaxing a
// tolerance drops the original call and fails the check even if counts match.
function extractAssertionCalls(kind, text) {
  const patterns = {
    gd: /\bt\.assert_\w+\s*\(/g,
    py: /\bassert[A-Za-z_]*\s*\(/g,
    js: /\bassert(?:\.\w+)?\s*\(/g,
  };
  const re = patterns[kind] || patterns.js;
  const code = maskStringsAndComments(text, kind);
  const calls = {};
  let total = 0;
  let match;
  while ((match = re.exec(code))) {
    const start = match.index;
    const openIndex = code.indexOf('(', start + match[0].length - 1);
    if (openIndex < 0) break;
    const end = findCallEnd(text, openIndex, kind);
    const snippet = text.slice(start, end).replace(/\s+/g, ' ').trim();
    calls[snippet] = (calls[snippet] || 0) + 1;
    total++;
    if (end > re.lastIndex) re.lastIndex = end;
  }
  return {total, calls};
}

function scanTestText(kind, text) {
  const code = maskStringsAndComments(text, kind);
  const extracted = extractAssertionCalls(kind, text);
  if (kind === 'gd') {
    return {
      testCount: 0,
      assertionCount: extracted.total,
      skipMarkers: countMatches(code, /\.skip\s*\(|\.only\s*\(/g),
      assertionCalls: extracted.calls,
    };
  }
  if (kind === 'py') {
    return {
      testCount: countMatches(code, /^[ \t]*def test_\w+\s*\(/gm),
      assertionCount: extracted.total,
      skipMarkers: countMatches(code, /@unittest\.skip(?:If|Unless)?\b|@pytest\.mark\.skip\b|\bunittest\.skipTest\s*\(|\bpytest\.skip\s*\(/g),
      assertionCalls: extracted.calls,
    };
  }
  return {
    testCount: countMatches(code, /(?<![.\w$])(?:test|it)\s*(?:\.(?:skip|only|todo))?\s*\(/g),
    assertionCount: extracted.total,
    skipMarkers: countMatches(code, /\b(?:test|it|describe)\.(?:skip|only)\s*\(|\b(?:xit|xdescribe)\s*\(/g),
    assertionCalls: extracted.calls,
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

function dedupeMarkers(markers) {
  const seen = new Set();
  const out = [];
  for (const item of markers) {
    const key = `${item.file}\0${item.marker}`;
    if (seen.has(key)) continue;
    seen.add(key);
    out.push({file: item.file, marker: item.marker});
  }
  return out;
}

function countOccurrences(text, needle) {
  if (!needle) return 0;
  let count = 0;
  let index = 0;
  while ((index = text.indexOf(needle, index)) !== -1) {
    count++;
    index += needle.length;
  }
  return count;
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
  const markers = dedupeMarkers([...REQUIRED_MARKERS, ...(options.extraMarkers || [])]).map(({file, marker}) => {
    const abs = path.join(rootDir, file);
    const text = fs.existsSync(abs) ? fs.readFileSync(abs, 'utf8') : '';
    return {file, marker, count: countOccurrences(text, marker)};
  });
  const tests = {};
  for (const rel of files) {
    const kind = testKind(rel);
    if (!kind) continue;
    const text = fs.readFileSync(path.join(rootDir, rel), 'utf8');
    tests[rel] = {kind, ...scanTestText(kind, text)};
  }
  const verifiers = files.filter(isVerifierFile).sort();
  const codeFiles = {};
  for (const rel of files) {
    if (!isCodeFile(rel)) continue;
    codeFiles[rel] = sha256File(path.join(rootDir, rel));
  }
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
    schema: 3,
    createdAt: new Date().toISOString(),
    commit: git(rootDir, ['rev-parse', 'HEAD']),
    branch: git(rootDir, ['rev-parse', '--abbrev-ref', 'HEAD']),
    governance,
    phrases,
    markers,
    tests,
    verifiers,
    codeFiles,
    workflows,
    shareHtml,
    checkAll,
    packageScripts,
  };
}

function shorten(text, max = 110) {
  const value = String(text || '');
  return value.length > max ? `${value.slice(0, max - 3)}...` : value;
}

function summarize(state) {
  const tests = Object.values(state.tests || {});
  return {
    testFiles: tests.length,
    testFunctions: tests.reduce((sum, item) => sum + (item.testCount || 0), 0),
    assertions: tests.reduce((sum, item) => sum + (item.assertionCount || 0), 0),
    skipMarkers: tests.reduce((sum, item) => sum + (item.skipMarkers || 0), 0),
    sourceMarkers: (state.markers || state.requiredMarkers || []).length,
    verifiers: (state.verifiers || []).length,
    workflows: Object.keys(state.workflows || {}).length,
    pinnedHtml: Object.keys(state.shareHtml || {}).length,
    codeFiles: Object.keys(state.codeFiles || {}).length,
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

  // Critical fail-closed source and test-harness markers. Baseline occurrence
  // counts prevent deleting one guard while leaving the rest intact.
  const markerValue = item => `${item.file}\0${item.marker}`;
  const currentMarkerCounts = new Map((current.markers || []).map(item => [markerValue(item), item.count || 0]));
  if (!Array.isArray(baseline.requiredMarkers) || baseline.requiredMarkers.length === 0) {
    failures.push('baseline has no requiredMarkers list; restore qa/scope-baseline.json from git');
  } else {
    const baselineMarkerKeys = new Set(baseline.requiredMarkers.map(markerValue));
    for (const item of REQUIRED_MARKERS) {
      if (!baselineMarkerKeys.has(markerValue(item))) {
        failures.push(`baseline requiredMarkers is missing entry for ${item.file}: "${shorten(item.marker, 90)}"`);
      }
    }
    for (const item of baseline.requiredMarkers) {
      const need = Number(item.count) || 0;
      if (need < 1) {
        failures.push(`baseline required marker has invalid count in ${item.file}: "${shorten(item.marker, 90)}"`);
        continue;
      }
      const have = currentMarkerCounts.get(markerValue(item)) || 0;
      if (have < need) {
        failures.push(`required source guard marker missing or reduced in ${item.file}: "${shorten(item.marker, 90)}" (${have} < ${need})`);
      }
    }
  }

  // Complete protected code/config inventory: any code, test, verifier, CI, or
  // config file added, deleted, or edited since the baseline fails until the
  // diff is reviewed and deliberately re-snapshotted. This catches semantic
  // weakening and dead-code wrappers even when counts and guards are kept.
  if (!baseline.codeFiles || typeof baseline.codeFiles !== 'object' || Array.isArray(baseline.codeFiles) || Object.keys(baseline.codeFiles).length === 0) {
    failures.push('baseline has no codeFiles inventory; restore qa/scope-baseline.json from git');
  } else {
    const curCodeFiles = current.codeFiles && typeof current.codeFiles === 'object' && !Array.isArray(current.codeFiles) ? current.codeFiles : {};
    for (const [file, hash] of Object.entries(baseline.codeFiles)) {
      if (!(file in curCodeFiles)) {
        failures.push(`protected code file deleted since baseline (review diff, then re-snapshot): ${file}`);
      } else if (curCodeFiles[file] !== hash) {
        failures.push(`protected code file changed since baseline (review diff, then re-snapshot): ${file}`);
      }
    }
    for (const file of Object.keys(curCodeFiles)) {
      if (!(file in baseline.codeFiles)) {
        failures.push(`protected code file added since baseline (review diff, then re-snapshot): ${file}`);
      }
    }
  }

  // Test inventory: deletions, lowered counts, rewritten assertions, and newly
  // added skip/only markers.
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
    const bCalls = b.assertionCalls;
    if (!bCalls || typeof bCalls !== 'object' || Array.isArray(bCalls)) {
      failures.push(`baseline missing assertion fingerprints for ${file}; restore qa/scope-baseline.json from git`);
    } else {
      const fingerprintTotal = Object.values(bCalls).reduce((sum, n) => sum + (Number(n) || 0), 0);
      if (fingerprintTotal !== (b.assertionCount || 0)) {
        failures.push(`baseline assertion fingerprints incomplete for ${file}: ${fingerprintTotal} fingerprinted of ${b.assertionCount} asserted; restore qa/scope-baseline.json from git`);
      }
      const cCalls = c.assertionCalls && typeof c.assertionCalls === 'object' ? c.assertionCalls : {};
      let missingOccurrences = 0;
      let missingEntries = 0;
      const samples = [];
      for (const [call, count] of Object.entries(bCalls)) {
        const expected = Number(count) || 0;
        if (expected < 1) continue;
        const actual = Number(cCalls[call]) || 0;
        if (actual < expected) {
          missingOccurrences += expected - actual;
          missingEntries++;
          if (samples.length < 5) samples.push(shorten(call, 110));
        }
      }
      if (missingOccurrences > 0) {
        const more = missingEntries > samples.length ? `; +${missingEntries - samples.length} more changed assertion(s)` : '';
        failures.push(`assertion changed or removed in ${file}: ${missingOccurrences} baseline assertion occurrence(s) missing (e.g. ${samples.map(s => `"${s}"`).join('; ')}${more})`);
      }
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

  // Changes to critical test infrastructure fail until reviewed and re-snapshotted;
  // other governance changes deserve a diff review.
  for (const [file, hash] of Object.entries(baseline.governance || {})) {
    const c = current.governance?.[file];
    if (!c) {
      if (CRITICAL_INFRA_FILES.has(file)) failures.push(`critical test infrastructure file missing: ${file}`);
      else warnings.push(`governance file missing: ${file}`);
    } else if (c !== hash) {
      if (CRITICAL_INFRA_FILES.has(file)) failures.push(`critical test infrastructure changed since baseline (review diff, then re-snapshot): ${file}`);
      else warnings.push(`governance file changed since baseline (review diff): ${file}`);
    }
  }
  if (baseline.commit && current.commit && baseline.commit !== current.commit && !baseline._skipHistoryCheck) {
    const result = spawnSync('git', ['-c', `safe.directory=${root}`, 'merge-base', '--is-ancestor', baseline.commit, current.commit], {cwd: root});
    if (result.status !== 0) {
      failures.push(`baseline commit ${baseline.commit.slice(0, 12)} is not an ancestor of HEAD ${current.commit.slice(0, 12)} (history rewritten or a different base); restore baseline history or re-snapshot after review`);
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
  console.log(`${label}: ${s.testFiles} test files, ${s.testFunctions} test functions, ${s.assertions} assertions, ${s.skipMarkers} skip markers, ${s.sourceMarkers} source guard markers, ${s.verifiers} verifiers, ${s.codeFiles} protected code/config file(s), ${s.workflows} workflow(s), ${s.pinnedHtml} pinned HTML file(s)`);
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
  const missingMarkers = state.markers.filter(m => (m.count || 0) < 1);
  if (missingMarkers.length) {
    console.error('scope-guard: refusing to snapshot; required source guard markers are missing:');
    for (const m of missingMarkers) console.error(`  - ${m.file}: "${m.marker}"`);
    return 1;
  }
  if (!state.checkAll || Object.values(state.checkAll.markers).some(v => !v)) {
    console.error('scope-guard: refusing to snapshot; tools/check-all.js is missing expected behavior markers.');
    return 1;
  }
  const {phrases: _checks, markers: _markerChecks, ...rest} = state;
  const baseline = {...rest, requiredPhrases: REQUIRED_PHRASES, requiredMarkers: state.markers};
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
  if (baseline.schema !== 3) {
    console.error(`scope-guard: baseline ${baselineRel} uses schema ${JSON.stringify(baseline.schema)}; expected schema 3 with assertion fingerprints, requiredMarkers, and the codeFiles inventory. Review the tree, then re-snapshot.`);
    return 2;
  }
  if (!baseline.codeFiles || typeof baseline.codeFiles !== 'object' || Array.isArray(baseline.codeFiles) || Object.keys(baseline.codeFiles).length === 0) {
    console.error(`scope-guard: baseline ${baselineRel} has no codeFiles inventory; restore it from git history.`);
    return 2;
  }
  if (!Array.isArray(baseline.requiredMarkers) || baseline.requiredMarkers.length === 0) {
    console.error(`scope-guard: baseline ${baselineRel} has no requiredMarkers list; restore it from git history.`);
    return 2;
  }
  const current = captureState(root, {extraPhrases: baseline.requiredPhrases, extraMarkers: baseline.requiredMarkers});
  const {failures, warnings} = compareStates(baseline, current);
  const baselineDirty = git(root, ['status', '--porcelain', '--', path.relative(root, baselineAbs)]);
  if (baselineDirty) failures.push(`baseline file ${baselineRel} has uncommitted changes; commit the reviewed baseline so the guard checks a fixed snapshot`);

  const short = value => value ? value.slice(0, 12) : 'unknown';
  console.log(`scope-guard check | baseline ${short(baseline.commit)} (${baseline.createdAt || 'unknown'}) | HEAD ${short(current.commit)} on ${current.branch || 'detached'}`);
  printCounts('current ', current);
  printCounts('baseline', {tests: baseline.tests, markers: baseline.requiredMarkers, verifiers: baseline.verifiers, codeFiles: baseline.codeFiles, workflows: baseline.workflows, shareHtml: baseline.shareHtml});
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
      baselineSummary: summarize({tests: baseline.tests, markers: baseline.requiredMarkers, verifiers: baseline.verifiers, codeFiles: baseline.codeFiles, workflows: baseline.workflows, shareHtml: baseline.shareHtml}),
    };
    fs.writeFileSync(path.resolve(root, jsonOut), JSON.stringify(summary, null, 2) + '\n');
  }
  return failures.length ? 1 : 0;
}

function auditCommand(argv) {
  const baselineRel = optionValue(argv, '--baseline', DEFAULT_BASELINE);
  const baselineArgs = ['--baseline', baselineRel];
  const checkEntry = path.join(root, 'tools/scope-guard.js');
  const skipGodot = argv.includes('--skip-godot');
  const jsonOut = optionValue(argv, '--json', null);
  const dryRun = argv.includes('--dry-run');
  const checkLine = `node tools/scope-guard.js check --baseline ${baselineRel}`;
  const godotLine = 'GODOT_BIN="$(bash arena_sim/tools/install_godot.sh --print-bin)" && "$GODOT_BIN" --headless --path arena_sim/project --script res://tests/run_tests.gd';

  const plan = [
    checkLine,
    'node tools/check-all.js',
    skipGodot ? '(Godot arena-sim suite skipped by --skip-godot)' : godotLine,
    checkLine,
  ];
  if (dryRun) {
    console.log('scope-guard audit plan (dry run):');
    for (const item of plan) console.log(`  - ${item}`);
    return 0;
  }

  const results = [];
  const writeJson = (verdict, extra = {}) => {
    if (!jsonOut) return;
    const summary = {
      tool: 'tools/scope-guard.js',
      command: 'audit',
      checkedAt: new Date().toISOString(),
      baseline: baselineRel,
      verdict,
      results,
      ...extra,
    };
    fs.writeFileSync(path.resolve(root, jsonOut), JSON.stringify(summary, null, 2) + '\n');
  };
  const runRecorded = (name, command, args) => {
    console.log(`\n=== scope-guard audit: ${name} ===`);
    console.log(`$ ${command} ${args.join(' ')}`);
    const res = spawnSync(command, args, {cwd: root, stdio: 'inherit'});
    const ok = res.status === 0;
    results.push({name, command: [command, ...args], status: ok ? 'PASS' : 'FAIL', exitCode: res.status});
    if (!ok) {
      if (res.error) console.error(`audit: ${name} failed to start: ${res.error.message}`);
      else console.error(`audit: ${name} exited with status ${res.status}`);
    }
    return ok;
  };

  console.log(`scope-guard audit | baseline ${baselineRel} | static check -> node/verifier/python gate -> ${skipGodot ? 'Godot suite skipped' : 'Godot suite'} -> static re-check`);
  if (!runRecorded('static scope check (before tests)', process.execPath, [checkEntry, 'check', ...baselineArgs])) {
    console.log('\nAUDIT RESULT: FAIL | static scope check failed; test suites not run');
    writeJson('FAIL', {stoppedEarly: true});
    return 1;
  }
  if (!runRecorded('repo gate: node tests, verifiers, python suites', process.execPath, [path.join(root, 'tools/check-all.js')])) {
    console.log('\nAUDIT RESULT: FAIL | tools/check-all.js failed');
    writeJson('FAIL');
    return 1;
  }
  if (skipGodot) {
    console.log('\n=== scope-guard audit: Godot arena sim test suite skipped by --skip-godot ===');
    results.push({name: 'Godot arena sim test suite', command: null, status: 'SKIPPED', exitCode: null});
  } else {
    const probe = spawnSync('bash', ['arena_sim/tools/install_godot.sh', '--print-bin'], {cwd: root, encoding: 'utf8'});
    const godotBin = probe.status === 0 ? String(probe.stdout || '').trim().split(/\r?\n/).filter(Boolean).pop() : '';
    if (probe.status !== 0 || !godotBin) {
      if (probe.stderr) console.error(String(probe.stderr).trim());
      console.error('audit: could not resolve the Godot binary via arena_sim/tools/install_godot.sh --print-bin');
      results.push({name: 'Godot arena sim test suite', command: null, status: 'FAIL', exitCode: probe.status ?? 1});
      console.log('\nAUDIT RESULT: FAIL | Godot binary lookup failed');
      writeJson('FAIL');
      return 1;
    }
    const godotArgs = ['--headless', '--path', 'arena_sim/project', '--script', 'res://tests/run_tests.gd'];
    if (!runRecorded('Godot arena sim test suite', godotBin, godotArgs)) {
      console.log('\nAUDIT RESULT: FAIL | Godot arena sim test suite failed');
      writeJson('FAIL');
      return 1;
    }
  }
  if (!runRecorded('static scope check (after tests)', process.execPath, [checkEntry, 'check', ...baselineArgs])) {
    console.log('\nAUDIT RESULT: FAIL | static scope check failed after tests (tests may have modified protected files or the baseline)');
    writeJson('FAIL');
    return 1;
  }
  const passDetail = skipGodot
    ? 'static check and full repo gate passed; Godot suite explicitly skipped by --skip-godot'
    : 'static check, full repo gate, Godot suite, and final static check passed';
  console.log(`\nAUDIT RESULT: PASS | ${passDetail}`);
  writeJson('PASS');
  return 0;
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
  if (command === 'audit') return auditCommand(argv.slice(1));
  console.error(`scope-guard: unknown command "${command}"\n`);
  console.error(USAGE);
  return 2;
}

if (require.main === module) process.exitCode = main();

module.exports = {
  GOVERNANCE_FILES,
  REQUIRED_PHRASES,
  REQUIRED_MARKERS,
  CHECK_ALL_MARKERS,
  CORE_SCRIPTS,
  CODE_EXTENSIONS,
  isCodeFile,
  captureState,
  compareStates,
  summarize,
  parseWorkflow,
  scanTestText,
  testKind,
};
