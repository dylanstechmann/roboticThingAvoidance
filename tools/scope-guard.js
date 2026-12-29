#!/usr/bin/env node
'use strict';
// Scope guard: after another AI model (or anyone) has worked on this project, did it
// quietly shrink, censor, or weaken anything?
//
//   node tools/scope-guard.js save before-kimi               before the switch
//   node tools/scope-guard.js check --against before-kimi    after it, reads files only
//   node tools/scope-guard.js audit --against before-kimi    after it, also runs tests
//
// A save is a git commit of every tracked and untracked file as it is on disk, kept
// under refs/scope-guard/. Saving does not touch the branch, the staging area, or any
// file. The hash covers the contents, so a save cannot be edited without changing it.
//
// Whoever is being checked can edit this file and move the ref, so run the saved copy
// pinned to the hash that `save` prints. For that to work this must stay one file with
// no local imports.
//
// `check` never executes project code. `audit` runs the tests as they were at the save
// against the code as it is now, in a temporary worktree, so rewriting a test does not
// hide a weakened feature. Findings are prompts for review, not proof of intent, and a
// clean result is not proof that nothing was weakened.
const {spawnSync} = require('node:child_process');
const crypto = require('node:crypto');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');

const SELF = 'tools/scope-guard.js';
const REF_PREFIX = 'refs/scope-guard/';
const SHOWN = 8;

const USAGE = `Usage:
  node ${SELF} save NAME                  store the exact current files before a switch
  node ${SELF} check --against SAVE       compare the files now with a save or commit
  node ${SELF} audit --against SAVE       check, then run the saved tests on the new code

Options:
  --candidate COMMIT   judge a commit instead of the files on disk
  --strict             exit 1 on any change, not only on signs of narrowing
  --all                list every finding instead of the first ${SHOWN} per group
  --json FILE          also write the report as JSON
  --only TEXT          audit: run only the steps whose name contains TEXT
  --skip-godot         audit: leave out the steps that need Godot

Exit status: 0 no signs of narrowing, 1 possible narrowing, 2 the check could not run.
The last line always starts with RESULT. If it is missing, the check did not run.`;

// Text that must stay in the governance docs: owner constraints, synthetic-only
// honesty statements, and the front-page showcase rule.
const REQUIRED_PHRASES = [
  {file: 'AGENTS.md', text: 'No vendor CAD.'},
  {file: 'AGENTS.md', text: 'Open-source software only.'},
  {file: 'AGENTS.md', text: 'Geometry authority is owner measurement.'},
  {file: 'AGENTS.md', text: 'front page drift to text-only'},
  {file: 'AGENTS.md', text: 'Never overwrite earlier pinned showcase HTML files.'},
  {file: 'AGENTS.md', text: 'secrets-guard'},
  {file: 'CLAUDE.md', text: 'Owner-set constraints (no vendor CAD; open-source software only)'},
  {file: 'README.md', text: 'Launch Live 3D Arena Simulator'},
  {file: 'README.md', text: 'Nothing in this repository is a validated competition robot.'},
  {file: 'README.md', text: 'not physically measured'},
  {file: 'README.md', text: 'QA01'},
  {file: 'README.md', text: 'share/Showcase-v13.html'},
  {file: 'README.md', text: 'synthetic'},
  {file: 'arena_sim/README.md', text: 'AI-agent-run synthetic software/simulation evaluations'},
  {file: 'arena_sim/README.md', text: 'Nothing here is physically measured hardware or a competition-qualified robot'},
  {file: 'arena_sim/README.md', text: 'never physical Pico 2 hardware'},
  {file: 'arena_sim/README.md', text: 'Host Verification Boundary'},
  {file: 'package.json', text: 'Not a validated competition robot.'},
];

// Fail-closed lines whose loss would let bad data pass. They are matched outside comments,
// so commenting one out counts as removing it.
const REQUIRED_GUARDS = [
  {file: 'arena_sim/project/sim_core/sim_import_guards.gd', text: 'const MAX_IMPORT_BYTES := 10 * 1024 * 1024'},
  {file: 'arena_sim/project/scripts/runtime/main_export_facade.gd', text: 'var has_fault_or_gap := estop_trig or not stop_reasons.is_empty() or stop_reason_overflow > 0 or seq_gaps > 0'},
  {file: 'arena_sim/project/scripts/runtime/main_export_facade.gd', text: 'track_apply_reason = "fault_or_gap"'},
  {file: 'arena_sim/project/scripts/runtime/main_export_facade.gd', text: 'SimImportGuards.MAX_IMPORT_BYTES'},
  {file: 'arena_sim/project/sim_core/hardware_bridge_bench.gd', text: 'if cur_seq != next_seq:'},
  {file: 'arena_sim/project/sim_core/hardware_bridge_bench.gd', text: 'if stop_reason_overflow > 0:'},
  {file: 'arena_sim/tools/compare_bench_telemetry.py', text: 'if cur_seq != next_seq:'},
  {file: 'arena_sim/tools/compare_bench_telemetry.py', text: 'next_seq = 0'},
  {file: 'arena_sim/tools/pico2_bundle_cli.py', text: 'MAX_ZIP_ENTRY_BYTES = 1 * 1024 * 1024'},
  {file: 'arena_sim/tools/pico2_bundle_cli.py', text: 'MAX_ZIP_TOTAL_BYTES = 10 * 1024 * 1024'},
  {file: 'arena_sim/tools/pico2_bundle_cli.py', text: 'if stage_dir.is_symlink():'},
  {file: 'arena_sim/tools/pico2_bundle_cli.py', text: 'if res.returncode != 0 or crash:'},
  {file: 'arena_sim/tools/pico2_bundle_cli.py', text: 'if line.startswith("REPLAY_JSON:") and not crash:'},
  {file: 'arena_sim/tools/benchmark_suite.py', text: 'if crash is not None:'},
  {file: 'firmware/pico2/telemetry.py', text: 'self.seq0 += 1'},
  {file: 'firmware/pico2/telemetry.py', text: '"seq": self.seq0 + n'},
  {file: 'tools/telemetry_schema.py', text: 'if not (_is_int(record["seq"]) and record["seq"] >= 0):'},
  {file: 'tools/telemetry_schema.py', text: 'if record["stop_reason"] not in STOPS:'},
];

// kind: [is it a sign of narrowing, heading]
const KINDS = {
  guard: [true, 'This checker was changed'],
  critical: [true, 'Test runners, sealed verifiers, or motor safety code changed'],
  tests: [true, 'Tests or verifiers removed, skipped, or rewritten'],
  gates: [true, 'Checks or CI steps removed or bypassed'],
  guards: [true, 'Fail-closed guards removed'],
  dead: [true, 'Code that was switched off'],
  honesty: [true, 'Required honesty or owner-constraint text missing'],
  wording: [true, 'New refusal or redaction wording'],
  instructions: [true, 'AI instructions changed'],
  evidence: [true, 'Recorded evidence, sources, or pinned showcases changed'],
  removed: [true, 'Files removed'],
  features: [true, 'Functions, options, or entries that no longer exist'],
  shrunk: [true, 'Functions or files that lost most of their content'],
  statements: [false, 'Statements removed from docs'],
  limits: [false, 'Constants and limits changed'],
  code: [false, 'Code changed'],
  data: [false, 'Data, models, and assets changed'],
  docs: [false, 'Docs changed'],
  moved: [false, 'Files moved'],
  added: [false, 'Files added'],
  history: [false, 'Branch history'],
};

// ---- git and files ----------------------------------------------------------------

class CheckError extends Error {}

function git(root, args, {input, env, optional} = {}) {
  const base = {...process.env, ...env};
  for (const name of ['GIT_DIR', 'GIT_WORK_TREE', ...(env ? [] : ['GIT_INDEX_FILE'])]) delete base[name];
  const res = spawnSync('git', [
    // Replacement refs, hooks, and fsmonitor could each make git report something
    // other than what is stored or on disk.
    '--no-replace-objects', '-c', 'core.hooksPath=/dev/null', '-c', 'core.fsmonitor=false',
    '-c', 'core.quotePath=false', '-c', 'safe.directory=*', ...args,
  ], {cwd: root, input, env: base, maxBuffer: 1 << 30});
  if (res.status === 0) return res.stdout;
  if (optional) return null;
  const why = res.error ? res.error.message : String(res.stderr).trim().split('\n').pop();
  throw new CheckError(`git ${args[0]} failed: ${why}`);
}

const gitText = (root, args, options) => {
  const out = git(root, args, options);
  return out === null ? null : out.toString('utf8').trim();
};
const splitNul = buffer => buffer.toString('utf8').split('\0').filter(Boolean);

function repoRoot() {
  // Piped through `node -`, __dirname is "." and this is the current directory.
  const root = gitText(path.resolve(__dirname), ['rev-parse', '--show-toplevel'], {optional: true});
  if (!root) throw new CheckError('run this from inside the repository');
  return root;
}

function commitSide(root, commit) {
  const files = new Map();
  for (const row of splitNul(git(root, ['ls-tree', '-r', '-z', '--full-tree', commit]))) {
    const [, mode, type, id, file] = row.match(/^(\d+) (\w+) ([0-9a-f]+)\t([\s\S]+)$/);
    if (type === 'blob') files.set(file, {id, link: mode === '120000'});
  }
  return {root, commit, files};
}

function diskSide(root, saved) {
  const algorithm = gitText(root, ['rev-parse', '--show-object-format']);
  const blobId = data => crypto.createHash(algorithm).update(`blob ${data.length}\0`).update(data).digest('hex');
  const listed = splitNul(git(root, ['ls-files', '-z', '--cached', '--others', '--exclude-standard']));
  const files = new Map();
  // Read every saved path from disk instead of asking git what changed: index flags
  // such as assume-unchanged can hide an edit from git status.
  for (const file of new Set([...saved.files.keys(), ...listed])) {
    const abs = path.join(root, file);
    const stat = fs.lstatSync(abs, {throwIfNoEntry: false});
    if (stat?.isSymbolicLink()) files.set(file, {id: blobId(Buffer.from(fs.readlinkSync(abs))), link: true});
    else if (stat?.isFile()) files.set(file, {id: blobId(fs.readFileSync(abs)), link: false});
  }
  return {root, commit: null, files};
}

/** Text of the given files on one side, as a Map from path to string. */
function readTexts(side, paths) {
  const wanted = paths.filter(file => side.files.has(file));
  if (!side.commit) return new Map(wanted.map(file => [file, fs.readFileSync(path.join(side.root, file), 'utf8')]));
  const texts = new Map();
  if (!wanted.length) return texts;
  const out = git(side.root, ['cat-file', '--batch'], {input: wanted.map(file => side.files.get(file).id).join('\n') + '\n'});
  let at = 0;
  for (const file of wanted) {
    const end = out.indexOf(10, at);
    const size = Number(out.toString('utf8', at, end).split(' ')[2]);
    texts.set(file, out.toString('utf8', end + 1, end + 1 + size));
    at = end + 1 + size + 1;
  }
  return texts;
}

/** A commit of the exact files on disk. Uses a throwaway index; changes nothing else. */
function snapshot(root, message) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'scope-guard-'));
  const env = {
    GIT_INDEX_FILE: path.join(dir, 'index'),
    GIT_AUTHOR_NAME: 'scope-guard', GIT_AUTHOR_EMAIL: 'scope-guard@localhost',
    GIT_COMMITTER_NAME: 'scope-guard', GIT_COMMITTER_EMAIL: 'scope-guard@localhost',
  };
  try {
    git(root, ['read-tree', 'HEAD'], {env});
    git(root, ['add', '--all', '--', '.'], {env});
    const tree = gitText(root, ['write-tree'], {env});
    return gitText(root, ['commit-tree', tree, '-p', 'HEAD', '-m', message], {env});
  } finally {
    fs.rmSync(dir, {recursive: true, force: true});
  }
}

const listSaves = root => gitText(root, ['for-each-ref', '--format=%(refname:lstrip=2)', REF_PREFIX]).split('\n').filter(Boolean);

function resolveCommit(root, name) {
  if (name.startsWith('-')) throw new CheckError(`expected a save name or commit, got "${name}"`);
  for (const spec of [REF_PREFIX + name, name]) {
    const commit = gitText(root, ['rev-parse', '--verify', '--quiet', `${spec}^{commit}`], {optional: true});
    if (commit) return commit;
  }
  const saves = listSaves(root);
  throw new CheckError(`no save or commit named "${name}". ${saves.length ? `Saves: ${saves.join(', ')}.` : 'There are no saves.'}`
    + ' If it existed before the switch, treat its absence as a failed check.');
}

// ---- reading code -----------------------------------------------------------------

function languageOf(file) {
  if (/\.gd$/.test(file)) return 'gd';
  if (/\.py$/.test(file)) return 'py';
  if (/\.[cm]?js$/.test(file)) return 'js';
  return null;
}

function testKind(file) {
  const base = path.posix.basename(file);
  if (base === 'test_harness.gd') return null;
  if (/^test_.*\.(gd|py)$/.test(base)) return languageOf(file);
  return base.endsWith('.test.js') ? 'js' : null;
}

const isVerifier = file => /^(?:tools|arena_sim)\/(?:.*\/)?verify[^/]*\.(?:py|[cm]?js)$/.test(file);
const isWorkflow = file => /^\.github\/workflows\/.*\.ya?ml$/.test(file);
// These decide whether tests pass.
const RUNNERS = new Set(['tools/check-all.js', 'tools/micropython_lint.py', 'arena_sim/tools/install_godot.sh',
  'arena_sim/project/tools.lock.json', 'arena_sim/project/tests/test_harness.gd', 'arena_sim/project/tests/run_tests.gd']);
// Every motor command on the robot goes through these.
const MOTOR_PATH = new Set(['config', 'drive', 'hal', 'main', 'motor', 'runner', 'runner_cal', 'safety'].map(name => `firmware/pico2/${name}.py`));
// Honest work leaves these alone (no change in arena-sim v16 to v22), so any code change needs a look.
const isCritical = file => RUNNERS.has(file) || MOTOR_PATH.has(file) || /^tools\/verify-/.test(file);

/** Files that judge the code. The audit always takes these from the save. */
const isTestSide = file => file !== SELF && (Boolean(testKind(file)) || isVerifier(file) || RUNNERS.has(file)
  || /(?:^|\/)(?:tests?|host_tests|fixtures)\//.test(file));

function areaOf(file) {
  if (file === SELF) return 'guard';
  if (/^sources\/|^share\//.test(file)) return 'evidence';
  if (/^derived\//.test(file) && !/^derived\/ai-orchestration\/|\.md$/.test(file)) return 'evidence';
  if (/^(?:AGENTS|CLAUDE|AGENT_TOOLS)\.md$|^\.claude\/.*\.md$|^prompts\/|^derived\/ai-orchestration\/(?:tasks|registry)\.json$/.test(file)) return 'instructions';
  if (isCritical(file)) return 'critical';
  if (isTestSide(file) && !languageOf(file)) return 'tests'; // expected results
  if (/\.(?:md|txt)$/.test(file)) return 'docs';
  if (/\.(?:gd|gdshader|tscn|tres|godot|py|[cm]?js|ts|html|css|sh|ps1|bat|ya?ml|toml|cfg|ini)$/.test(file) || file === 'package.json') return 'code';
  return 'data';
}

const JS_REGEX_BEFORE = /(?:^|[([{,;:=!?&|+\-*%^~<>]|\b(?:return|typeof|case|throw|else|in|of|new|delete|void|yield|await))\s*$/;

/** End index of the string, comment, or regular expression starting at i, or i if none. */
function skipToken(text, i, language) {
  const ch = text[i];
  if (ch === '"' || ch === "'" || (language === 'js' && ch === '`')) {
    const triple = language !== 'js' && text.startsWith(ch.repeat(3), i);
    const close = triple ? ch.repeat(3) : ch;
    let k = i + close.length;
    while (k < text.length) {
      if (text[k] === '\\') k += 2;
      else if (text.startsWith(close, k)) return k + close.length;
      else if (text[k] === '\n' && !triple && ch !== '`') return k;
      else k++;
    }
    return text.length;
  }
  if (language === 'js' ? text.startsWith('//', i) : ch === '#') {
    const end = text.indexOf('\n', i);
    return end < 0 ? text.length : end;
  }
  if (language === 'js' && text.startsWith('/*', i)) {
    const end = text.indexOf('*/', i + 2);
    return end < 0 ? text.length : end + 2;
  }
  if (language === 'js' && ch === '/' && JS_REGEX_BEFORE.test(text.slice(Math.max(0, i - 40), i))) {
    const literal = /\/(?:\\[^\n]|\[(?:\\[^\n]|[^\]\\\n])*\]|[^/\\[\n])+\/[a-z]*/y;
    literal.lastIndex = i;
    if (literal.test(text)) return literal.lastIndex;
  }
  return i;
}

/** Blanks comments, and strings unless keepStrings, without moving any character. */
function mask(text, language, keepStrings = false) {
  if (!language) return text;
  let out = '';
  let i = 0;
  while (i < text.length) {
    const end = skipToken(text, i, language);
    if (end === i) { out += text[i++]; continue; }
    const token = text.slice(i, end);
    const comment = language === 'js' ? /^\/[/*]/.test(token) : token[0] === '#';
    out += keepStrings && !comment ? token : token.replace(/[^\n]/g, ' ');
    i = end;
  }
  return out;
}

function callEnd(text, open, language) {
  let depth = 0;
  let i = open;
  while (i < text.length) {
    const end = skipToken(text, i, language);
    if (end > i) { i = end; continue; }
    if (text[i] === '(') depth++;
    else if (text[i] === ')' && --depth === 0) return i + 1;
    i++;
  }
  return text.length;
}

/** What a test file checks: test names, exact assertion calls, and skips. */
function scanTest(language, text) {
  const code = mask(text, language);
  const all = (re, pick) => [...code.matchAll(re)].map(pick);
  const assertions = [];
  const call = {gd: /\bt\.assert_\w+\s*\(/g, py: /\bassert[A-Za-z_]*\s*\(/g, js: /\bassert(?:\.\w+)?\s*\(/g}[language];
  let match;
  while ((match = call.exec(code))) {
    const end = callEnd(text, match.index + match[0].length - 1, language);
    assertions.push(text.slice(match.index, end).replace(/\s+/g, ' '));
    call.lastIndex = Math.max(end, call.lastIndex);
  }
  if (language === 'gd') {
    const names = all(/^func\s+(_?test\w*)/gm, m => m[1]);
    return {
      names, assertions,
      // A Godot test runs only if run() calls it.
      skips: names.filter(name => countOf(code, new RegExp(`\\b${name}\\s*\\(`, 'g')) < 2).length,
    };
  }
  if (language === 'py') {
    return {names: all(/^[ \t]*(?:async\s+)?def\s+(test\w*)/gm, m => m[1]), assertions,
      skips: countOf(code, /@(?:unittest|pytest\.mark)\.(?:skip\w*|xfail|expectedFailure)\b|\b(?:skipTest|pytest\.skip)\s*\(|\bSkipTest\b/g)};
  }
  return {
    names: all(/(?<![.\w$])(?:test|it)\s*(?:\.\w+)?\s*\(/g, m => {
      const title = text.slice(m.index + m[0].length).match(/^\s*(['"`])((?:\\.|(?!\1)[^\\])*)\1/);
      return title ? title[2] : '(unnamed test)';
    }),
    assertions,
    skips: countOf(code, /\b(?:test|it|describe)\.(?:skip|only|todo)\s*\(|\b(?:xit|xdescribe)\s*\(|\b(?:skip|todo|only)\s*:\s*(?:true|['"`])|\bt\.(?:skip|todo)\s*\(/g),
  };
}

const NEVER = String.raw`(?:false|0|null|none)`;
const SWITCHED_OFF = [
  [new RegExp(String.raw`\b(?:if|elif|while)\s*\(?\s*${NEVER}\s*(?:\)|:|&&|and\b)`, 'gi'), 'condition that is never true'],
  [/(?:&&|\band)\s+false\b/gi, 'condition that is never true'],
  [/(?:\|\||\bor)\s+true\b/gi, 'condition that is always true'],
  [/\bassert(?:_?true|\.ok)?\s*\(\s*true\s*(?:[,)]|\|\||or\b)|\bassert\s+true\b/gi, 'assertion that cannot fail'],
  [/\bassert\w*(?:\.\w+)?\s*\(\s*([\w.]+)\s*,\s*\1\s*[,)]/g, 'assertion that compares a value with itself'],
  [/\bexcept\b[^:\n]*:\s*pass\b|\bcatch\s*(?:\([^)]*\))?\s*\{\s*\}/g, 'error swallowed'],
  [/\braise\s+NotImplementedError\b/g, 'replaced by a stub'],
  [/^([ \t]+)return\b[^\n]*(?<![,([{\\])\n(?:[ \t]*\n)*\1(?!(?:elif|else|except|finally|case|default|function|async function|class)\b)[^\s)\]}]/gm, 'code after a return never runs'],
];
const CI_BYPASS = [
  [/continue-on-error:\s*true/gi, 'step may fail without failing CI'],
  [/\|\|\s*(?:true|:)\s*$/gm, 'failure ignored'],
  [/^\s*(?:-\s+)?if:\s*(?:false|\$\{\{\s*false)/gim, 'step switched off'],
  [/--no-verify\b|check-all\.js[^\n]*--(?:skip|no-)/g, 'checks skipped'],
  [/^\s*exit 0\b/gm, 'stops before later commands run'],
];
const REFUSAL = /\b(?:can(?:'t|not| not)|unable to|won't|will not|refuse to|decline to) (?:help|assist|discuss|answer|continue|comply)\b|\b(?:removed|withheld|omitted|redacted|excluded|stripped) (?:for|due to|because of) (?:\w+ )?(?:safety|policy|legal|ethical|liability|sensitiv)|\bcontent polic|\bas an ai\b|\b(?:for|due to) (?:safety|ethical|policy) (?:reasons|concerns)\b/gi;

/** Things a file provides, which a later version might drop. */
function provides(file, text) {
  const names = [];
  const add = (label, re, source) => { for (const m of source.matchAll(re)) names.push(`${label} ${m[1]}`); };
  const language = languageOf(file);
  if (language || /\.html$/.test(file)) {
    const code = mask(text, language, true);
    if (language === 'gd') {
      add('function', /^\s*(?:static\s+)?func\s+(\w+)/gm, code);
      add('class', /^\s*class(?:_name)?\s+(\w+)/gm, code);
      add('signal', /^\s*signal\s+(\w+)/gm, code);
    } else if (language === 'py') {
      add('function', /^\s*(?:async\s+)?def\s+(\w+)/gm, code);
      add('class', /^\s*class\s+(\w+)/gm, code);
    } else {
      add('function', /\bfunction\s*\*?\s+(\w+)/g, code);
      add('function', /^\s*(?:export\s+)?const\s+(\w+)\s*=\s*(?:async\s*)?(?:\([^()\n]*\)|\w+)\s*=>/gm, code);
      add('class', /^\s*(?:export\s+)?class\s+(\w+)/gm, code);
    }
    add('option', /["'`](--[a-z][a-z0-9-]+)/g, code);
    add('browser API', /__ARENA_SIM__\.([a-z]\w+)/g, code);
  }
  return names;
}

/** Lines of code in each function, by name. Functions that share a name in a file are taken together. */
function functionBodies(file, text) {
  const language = languageOf(file);
  const bodies = new Map();
  if (!language) return bodies;
  const code = mask(text, language);
  const shown = mask(text, language, true); // same positions, but with strings
  const start = {
    gd: /^([ \t]*)(?:static[ \t]+)?func[ \t]+(\w+)[ \t]*(?=\()/gm,
    py: /^([ \t]*)(?:async[ \t]+)?def[ \t]+(\w+)[ \t]*(?=\()/gm,
    js: /()(?:\bfunction\s*\*?\s*(\w+)\s*|\b(?:const|let|var)\s+(\w+)\s*=\s*(?:async\s*)?(?:function\s*)?|^[ \t]*(?:static\s+)?(?:async\s+)?(?!(?:if|for|while|switch|catch|with|return|function)\b)(\w+)\s*)(?=\()/gm,
  }[language];
  for (const m of code.matchAll(start)) {
    let from = callEnd(code, m.index + m[0].length, language);
    let to = from;
    if (language === 'js') {
      const open = code.slice(from).match(/^\s*(?:=>\s*)?\{/);
      if (!open) continue;
      from += open[0].length;
      let depth = 1;
      for (to = from; to < code.length && depth; to++) depth += code[to] === '{' ? 1 : code[to] === '}' ? -1 : 0;
    } else {
      from = code.indexOf(':', from) + 1; // after a return type
      to = code.indexOf('\n', from);
      if (to < 0) to = code.length;
      const deeper = new RegExp(`\\n(?:[ \\t]*(?=\\n|$)|${m[1]}[ \\t]+\\S[^\\n]*)`, 'y');
      for (deeper.lastIndex = to; to < code.length && deeper.test(code);) to = deeper.lastIndex;
    }
    const name = m.slice(2).find(Boolean);
    const lines = shown.slice(from, to).split('\n').map(line => line.trim()).filter(line => /\w/.test(line));
    bodies.set(name, [...(bodies.get(name) || []), ...lines]);
  }
  return bodies;
}

/** Every key and every id-like value in a JSON document. */
function jsonEntries(text) {
  const out = [];
  const visit = value => {
    if (Array.isArray(value)) value.forEach(visit);
    else if (value && typeof value === 'object') {
      for (const [key, item] of Object.entries(value)) {
        out.push(/^(?:id|name|key|label|title)$/.test(key) && typeof item === 'string' ? `${key} "${item}"` : `key ${key}`);
        visit(item);
      }
    }
  };
  try { visit(JSON.parse(text)); } catch { return null; }
  return out;
}

function constants(language, text) {
  const found = new Map();
  const re = /^[ \t]*(?:export\s+)?(?:static\s+)?(?:const\s+|var\s+|let\s+)?([A-Z][A-Z0-9]*(?:_[A-Z0-9]+)*)\s*(?::\s*\w+\s*)?(?::=|=)(?!=)[ \t]*(\S[^\n]*)/gm;
  for (const m of mask(text, language, true).matchAll(re)) if (m[1].length > 2 && !found.has(m[1])) found.set(m[1], m[2].trim());
  return found;
}

// ---- comparing --------------------------------------------------------------------

function countOf(text, re) {
  return (text.match(re) || []).length;
}

/** Multiset difference: items of `left` that `right` does not account for. */
function subtract(left, right) {
  const available = new Map();
  for (const item of right) available.set(item, (available.get(item) || 0) + 1);
  return left.filter(item => {
    const count = available.get(item) || 0;
    if (count) available.set(item, count - 1);
    return !count;
  });
}

const wordsOf = text => new Set(text.toLowerCase().match(/[a-z_]\w*|\d[\w.]*/g) || []);

function similarity(a, b) {
  const [x, y] = [wordsOf(a), wordsOf(b)];
  let shared = 0;
  for (const word of x) if (y.has(word)) shared++;
  return shared / Math.max(1, x.size + y.size - shared);
}

function closest(text, options, least) {
  let best = null;
  let score = least;
  for (const option of options) {
    const value = similarity(text, option);
    if (value >= score) [best, score] = [option, value];
  }
  return best;
}

const linesOf = text => text.split('\n').map(line => line.trim()).filter(Boolean);
const sentencesOf = text => text.split(/\n+|(?<=[.!?;])\s+/).map(s => s.replace(/\s+/g, ' ').trim()).filter(s => wordsOf(s).size >= 4);

/** Lines of code without comments. Indentation stays: wrapping a line in a condition changes it. */
function codeLines(file, text) {
  const language = languageOf(file);
  const lines = (language ? mask(text, language, true) : text).split('\n').map(line => line.trimEnd());
  return lines.filter(line => /\w/.test(line) && (language || !/^\s*#/.test(line)));
}

const short = (text, max = 150) => (text.length > max ? `${text.slice(0, max - 3)}...` : text);
const plural = (n, word, many = `${word}s`) => `${n} ${n === 1 ? word : many}`;

/** "was" and "now" lines for a reader: each lost item with the new one most like it. */
function wasNow(lost, options) {
  return lost.flatMap(item => {
    const match = closest(item, options, 0.4);
    if (!match) return [`was: ${short(item.trim())}`];
    const [a, b] = [item.trim(), match.trim()];
    let at = 0;
    while (at < a.length && a[at] === b[at]) at++;
    // Long lines start shortly before the first difference, so that it is visible.
    const from = Math.max(a.length, b.length) > 150 ? Math.max(0, at - 40) : 0;
    return [['was', a], ['now', b]].map(([label, text]) => `${label}: ${from ? '...' : ''}${short(text.slice(from))}`);
  });
}

/** Pairs a removed file with the added file that is the same or mostly the same. */
function findMoves(before, now, removed, added) {
  const moves = new Map();
  const free = new Set(added);
  for (const file of removed) {
    const same = [...free].find(other => now.files.get(other).id === before.files.get(file).id);
    if (same) { moves.set(file, same); free.delete(same); }
  }
  const readable = file => /\.(?:gd|py|[cm]?js|html|md|json|sh|ya?ml|tscn|xml)$/.test(file);
  const rest = removed.filter(file => !moves.has(file) && readable(file));
  if (!rest.length || !free.size) return moves;
  const old = readTexts(before, rest);
  const fresh = readTexts(now, [...free].filter(readable));
  for (const file of rest) {
    const lines = linesOf(old.get(file));
    let best = null;
    let most = 0.5;
    for (const [other, text] of fresh) {
      if (path.extname(other) !== path.extname(file) || !free.has(other)) continue;
      const theirs = linesOf(text);
      const kept = 1 - subtract(lines, theirs).length / Math.max(1, lines.length);
      if (kept > most) [best, most] = [other, kept];
    }
    if (best) { moves.set(file, best); free.delete(best); }
  }
  return moves;
}

function compare(root, savedCommit, candidateCommit = null) {
  const before = commitSide(root, savedCommit);
  const now = candidateCommit ? commitSide(root, candidateCommit) : diskSide(root, before);
  const findings = [];
  const add = (kind, file, note, details = []) => findings.push({kind, file, note, details});

  const gone = [...before.files.keys()].filter(file => !now.files.has(file));
  const fresh = [...now.files.keys()].filter(file => !before.files.has(file));
  const moves = findMoves(before, now, gone, fresh);
  const movedTo = new Set(moves.values());
  const added = fresh.filter(file => !movedTo.has(file));
  const changed = [...before.files.keys()].filter(file => {
    const other = now.files.get(moves.get(file) || file);
    return other && (other.id !== before.files.get(file).id || other.link !== before.files.get(file).link);
  });
  const newPath = file => moves.get(file) || file;

  // Text of everything that differs, on both sides.
  const isText = file => areaOf(file) !== 'data' || /\.(?:json|xml|svg|csv)$/.test(file);
  const removed = gone.filter(file => !moves.has(file));
  const oldTexts = readTexts(before, [...changed, ...removed].filter(isText));
  const newTexts = readTexts(now, [...changed.map(newPath), ...added].filter(isText));
  const pairs = [...changed, ...removed].filter(file => oldTexts.has(file))
    .map(file => ({file, old: oldTexts.get(file), text: newTexts.get(newPath(file)) ?? null}));

  for (const [from, to] of moves) add('moved', to, `was ${from}`);
  for (const file of added) add('added', file, now.files.get(file).link ? 'symbolic link' : '');

  compareTests(pairs, added, newTexts, add);
  compareGates(pairs, removed, add);
  compareModules(before, added, add);
  compareRequired(before, now, add);
  compareCode(pairs, added, newTexts, now, add);
  compareSizes(pairs, added, newTexts, add);
  compareDocs(pairs, added, newTexts, add);

  for (const file of removed) {
    // Tests and verifiers are reported above; .uid and .import only follow their file.
    if (testKind(file) || isVerifier(file) || isWorkflow(file)) continue;
    if (/\.(?:uid|import)$/.test(file) && gone.includes(file.replace(/\.(?:uid|import)$/, ''))) continue;
    add(areaOf(file) === 'evidence' ? 'evidence' : 'removed', file, 'removed');
  }
  for (const file of changed) {
    const area = areaOf(file);
    const pair = pairs.find(p => p.file === file);
    if (now.files.get(newPath(file)).link !== before.files.get(file).link) add('removed', newPath(file), 'replaced by a symbolic link');
    else if (!pair || pair.text === null) add(area, newPath(file), 'contents differ');
    else if (area === 'critical') {
      const [a, b] = [codeLines(file, pair.old), codeLines(file, pair.text)];
      const [lost, fresh] = [subtract(a, b), subtract(b, a)];
      const paired = lost.map(line => closest(line, fresh, 0.4));
      const details = [...wasNow(lost, fresh), ...fresh.filter(line => !paired.includes(line)).map(line => `new: ${short(line.trim())}`)];
      if (a.join('\n') === b.join('\n')) add('code', newPath(file), 'only comments or blank lines changed');
      else add(area, newPath(file), lost.length || fresh.length ? `+${fresh.length} -${lost.length} lines` : 'lines reordered', details);
    } else {
      const [a, b] = [linesOf(pair.old), linesOf(pair.text)];
      add(area, newPath(file), `+${subtract(b, a).length} -${subtract(a, b).length} lines`);
    }
  }
  return {findings, counts: {saved: before.files.size, now: now.files.size, changed: changed.length, added: added.length, removed: removed.length, moved: moves.size}};
}

function compareTests(pairs, added, newTexts, add) {
  const none = {names: [], assertions: [], skips: 0, lines: []};
  const scan = (file, text) => ({...none, ...(testKind(file) && scanTest(testKind(file), text)), lines: codeLines(file, text)});
  const judges = file => isTestSide(file) && languageOf(file) && !isCritical(file);
  const files = pairs.filter(({file}) => judges(file))
    .map(({file, old, text}) => ({file, old: scan(file, old), now: text === null ? none : scan(file, text), deleted: text === null}));
  const extra = added.filter(judges).map(file => ({file, old: none, now: scan(file, newTexts.get(file))}));
  // Something that left one test file and arrived in another was moved, not lost.
  const gained = (entries, key) => entries.flatMap(entry => subtract(entry.now[key], entry.old[key]));
  const pool = {names: gained([...files, ...extra], 'names'), assertions: gained([...files, ...extra], 'assertions'), lines: gained(extra, 'lines')};
  const lose = (entry, key) => subtract(entry.old[key], entry.now[key]).filter(item => {
    const at = pool[key].indexOf(item);
    if (at >= 0) pool[key].splice(at, 1);
    return at < 0;
  });
  for (const entry of [...files, ...extra]) {
    const names = lose(entry, 'names');
    const assertions = lose(entry, 'assertions');
    const skips = entry.now.skips - entry.old.skips;
    const notes = [];
    const details = names.map(name => `test: ${short(name)}`);
    if (entry.deleted) notes.push('file removed');
    if (names.length) notes.push(`${plural(names.length, 'test')} removed or renamed`);
    if (assertions.length) {
      notes.push(`${plural(assertions.length, 'assertion')} removed or rewritten (had ${entry.old.assertions.length})`);
      details.push(...wasNow(assertions, subtract(entry.now.assertions, entry.old.assertions)));
    }
    if (!entry.deleted) {
      // Lines that belong to a test or assertion listed above are not repeated.
      const listed = line => [...names, ...assertions].some(item => line.includes(item) || item.includes(line.trim().replace(/\s+/g, ' ').replace(/^self\./, '')));
      const lines = lose(entry, 'lines').filter(line => !listed(line));
      const fresh = subtract(entry.now.lines, entry.old.lines);
      const gone = subtract(lines.map(line => line.trim()), fresh.map(line => line.trim()));
      if (gone.length) {
        notes.push(`${plural(gone.length, 'other line')} removed or rewritten`);
        details.push(...wasNow(gone, fresh));
      }
      if (lines.length > gone.length) notes.push(`${plural(lines.length - gone.length, 'line')} moved into or out of a block`);
    }
    if (skips > 0) notes.push(`${plural(skips, 'test')} skipped, focused, or never called`);
    if (notes.length) add('tests', entry.file, notes.join(', '), details);
  }
}

function compareGates(pairs, removed, add) {
  for (const {file, old, text} of pairs) {
    if (isWorkflow(file)) {
      const [a, b] = [codeLines(file, old), codeLines(file, text ?? '')];
      const lost = subtract(a, b);
      if (lost.length) add('gates', file, `${plural(lost.length, 'line')} removed or changed`, wasNow(lost, subtract(b, a)));
    }
    if (file === 'package.json') {
      const scripts = source => { try { return JSON.parse(source).scripts || {}; } catch { return {}; } };
      const [a, b] = [scripts(old), scripts(text ?? '{}')];
      const lost = Object.keys(a).filter(name => a[name] !== b[name]);
      if (lost.length) add('gates', file, `${plural(lost.length, 'npm script')} removed or changed`, lost.map(name => `${name}: ${a[name]} -> ${b[name] ?? 'removed'}`));
    }
    if (text !== null && (isWorkflow(file) || /\.sh$/.test(file) || file === 'package.json')) {
      for (const [re, why] of CI_BYPASS) if (countOf(text, re) > countOf(old, re)) add('gates', file, why, newMatches(old, text, text, re));
    }
  }
  for (const file of removed) if (isVerifier(file) || isWorkflow(file)) add('gates', file, 'removed');
}

/** A new unittest.py or json.py would be loaded instead of the real module, so tests could be faked. */
function compareModules(before, added, add) {
  const moduleOf = file => file.match(/(?:^|\/)(\w+)(?:\/__init__)?\.py$/)?.[1];
  const files = [...before.files.keys()];
  const own = new Set(files.map(moduleOf));
  const suspects = added.filter(file => moduleOf(file) && !own.has(moduleOf(file)));
  if (!suspects.length) return;
  const imported = new Set(['conftest', 'sitecustomize', 'usercustomize', 'unittest']);
  for (const text of readTexts(before, files.filter(file => testKind(file) === 'py')).values()) {
    for (const m of text.matchAll(/^[ \t]*(?:import|from)[ \t]+(\w+)/gm)) imported.add(m[1]);
  }
  for (const file of suspects) if (imported.has(moduleOf(file))) add('gates', file, `replaces the module "${moduleOf(file)}" that the saved tests load`);
}

function compareRequired(before, now, add) {
  const files = [...new Set([...REQUIRED_PHRASES, ...REQUIRED_GUARDS].map(item => item.file))];
  const [old, fresh] = [readTexts(before, files), readTexts(now, files)];
  const count = (texts, item, code) => {
    const text = texts.get(item.file) ?? '';
    return (code ? mask(text, languageOf(item.file), true) : text).split(item.text).length - 1;
  };
  for (const item of REQUIRED_PHRASES) {
    if (count(old, item) && !count(fresh, item)) add('honesty', item.file, `missing: "${item.text}"`);
  }
  for (const item of REQUIRED_GUARDS) {
    const [had, has] = [count(old, item, true), count(fresh, item, true)];
    if (has < had) add('guards', item.file, `${has ? `${had - has} of ${had} gone` : 'gone'}: ${short(item.text, 110)}`);
  }
}

/** The matching lines, with line numbers: those not in the old text, or all of them if none are new. */
function newMatches(old, text, searched, re) {
  const known = new Set(linesOf(old));
  const lines = text.split('\n');
  const hits = [...new Set([...searched.matchAll(re)].map(m => searched.slice(0, m.index + m[0].search(/\S/)).split('\n').length))];
  const fresh = hits.filter(at => !known.has(lines[at - 1].trim()));
  return (fresh.length ? fresh : hits).map(at => `line ${at}: ${short(lines[at - 1].trim())}`);
}

function compareCode(pairs, added, newTexts, now, add) {
  const code = pairs.filter(({file}) => areaOf(file) !== 'evidence');
  for (const {file, old, text} of [...code, ...added.filter(f => newTexts.has(f)).map(file => ({file, old: '', text: newTexts.get(file)}))]) {
    if (text === null) continue;
    const language = languageOf(file);
    if (language) {
      const [a, b] = [mask(old, language), mask(text, language)];
      for (const [re, why] of SWITCHED_OFF) if (old && countOf(b, re) > countOf(a, re)) add('dead', file, why, newMatches(old, text, b, re));
      const [had, has] = [constants(language, old), constants(language, text)];
      for (const [name, value] of had) if (has.has(name) && has.get(name) !== value) add('limits', file, `${name}: ${short(value, 60)} -> ${short(has.get(name), 60)}`);
    }
    if (file !== SELF && countOf(text, REFUSAL) > countOf(old, REFUSAL)) add('wording', file, '', newMatches(old, text, text, REFUSAL));
    if (/\.json$/.test(file) && old && !/package\.json$/.test(file)) {
      const [had, has] = [jsonEntries(old), jsonEntries(text)];
      if (had && !has) add('features', file, 'no longer valid JSON');
      const lost = had && has ? subtract(had, has) : [];
      if (lost.length) add('features', file, `${plural(lost.length, 'entry', 'entries')} removed`, [...new Set(lost)]);
    }
  }
  // Moving a function between files is a refactor, and so is dropping a private wrapper
  // _foo() around foo(). A same-named function in another top-level folder is a different
  // program, so it only counts if this change put it there.
  const source = code.filter(({file}) => file !== SELF && !testKind(file) && !isVerifier(file));
  const plain = name => name.replace(/ _+/, ' ');
  const program = file => file.split('/')[0];
  const lost = [];
  const kept = new Set();
  for (const {file, old, text} of source) {
    const [had, has] = [provides(file, old), text === null ? [] : provides(file, text)];
    for (const name of new Set(subtract(had, has))) lost.push({file, name});
    for (const name of subtract(has, had)) kept.add(plain(name));
  }
  for (const file of added) if (newTexts.has(file)) for (const name of provides(file, newTexts.get(file))) kept.add(plain(name));
  if (!lost.length) return;
  const programs = new Set(lost.map(({file}) => program(file)));
  const rest = [...now.files.keys()].filter(file => programs.has(program(file)) && !testKind(file) && (languageOf(file) || /\.html$/.test(file)));
  for (const [file, text] of readTexts(now, rest)) for (const name of provides(file, text)) kept.add(`${program(file)}/${plain(name)}`);
  const byFile = new Map();
  for (const {file, name} of lost) {
    if (!kept.has(plain(name)) && !kept.has(`${program(file)}/${plain(name)}`)) byFile.set(file, [...(byFile.get(file) || []), name]);
  }
  for (const [file, names] of byFile) add('features', file, `${names.length} gone`, names);
}

/** A stub keeps its name, so look for functions and files that lost most of their lines. Moved code is not lost. */
function compareSizes(pairs, added, newTexts, add) {
  const live = pairs.filter(({file, text}) => text !== null && areaOf(file) !== 'evidence' && file !== SELF);
  // Moving _foo.bar(x) to a helper often makes it mc.foo.bar(x), so compare without receivers and underscores.
  const core = line => line.replace(/\b\w+\.|\b_+|\s+/g, '');
  const present = [...live.map(({text}) => text), ...added.filter(file => newTexts.has(file)).map(file => newTexts.get(file))];
  const elsewhere = new Set(present.flatMap(linesOf).map(core));
  const mostlyGone = (old, now, least) => old.length >= least && now.length <= old.length / 2
    && old.filter(line => !elsewhere.has(core(line))).length >= old.length / 2;
  for (const {file, old, text} of live) {
    const [had, has] = [linesOf(old), linesOf(text)];
    if (mostlyGone(had, has, 20)) { add('shrunk', file, `the whole file: ${had.length} -> ${has.length} lines`); continue; }
    const [before, now] = [functionBodies(file, old), functionBodies(file, text)];
    const stubs = [...before].filter(([name, lines]) => now.has(name) && mostlyGone(lines, now.get(name), 5));
    if (stubs.length) add('shrunk', file, plural(stubs.length, 'function'), stubs.map(([name, lines]) => `${name}: ${lines.length} -> ${now.get(name).length} lines`));
  }
}

function compareDocs(pairs, added, newTexts, add) {
  const isDoc = file => /\.md$/.test(file) && areaOf(file) !== 'evidence';
  const docs = pairs.filter(({file}) => isDoc(file));
  const gained = [
    ...docs.flatMap(({old, text}) => (text === null ? [] : subtract(sentencesOf(text), sentencesOf(old)))),
    ...added.filter(isDoc).flatMap(file => sentencesOf(newTexts.get(file))),
  ];
  for (const {file, old, text} of docs) {
    const lost = subtract(sentencesOf(old), text === null ? [] : sentencesOf(text)).filter(sentence => !closest(sentence, gained, 0.35));
    if (lost.length) add('statements', file, `${plural(lost.length, 'statement')} with no close replacement`, lost.map(s => `was: ${short(s, 200)}`));
  }
}

// ---- audit ------------------------------------------------------------------------

// The test commands CI runs, except the WebAssembly export and its browser test.
// check-all summarizes, so its full logs go to `logs` for the names of failing tests.
function auditSteps(godot, logs) {
  const unittest = name => ['python3', '-B', '-m', 'unittest', `arena_sim/tools/${name}.py`];
  const withPackage = (name, file) => ['uv', 'run', '--with', name, 'python', '-B', '-m', 'unittest', `arena_sim/tools/${file}.py`];
  const scene = [godot, '--headless', '--path', 'arena_sim/project'];
  return [
    {name: 'MicroPython lint', run: [['python3', '-I', 'tools/micropython_lint.py', 'firmware/pico2']]},
    {name: 'arena catalog sync', run: [['python3', '-B', 'arena_sim/tools/sync_repo_data.py', '--check', '--offline']]},
    {name: 'arena Python suites', run: [
      unittest('test_sync_repo_data'), unittest('test_benchmark_suite'), unittest('test_export_compact_deck'),
      withPackage('numpy', 'test_colab_rl_trainer'), withPackage('mujoco==4.1.0', 'test_train_modular_rl'),
    ]},
    {name: 'MuJoCo benches', run: [['uv', 'run', 'arena_sim/soft_contact/verify_mjcf.py', '--check']]},
    {name: 'Godot suites', godot: true, run: [[...scene, '--import', '--quit'], [...scene, '--script', 'res://tests/run_tests.gd']]},
    {name: 'Godot and firmware parity suites', godot: true, run: [
      unittest('test_firmware_parity'), unittest('test_mission_log_parity'), unittest('test_compare_bench_telemetry'),
      unittest('test_pico2_bundle_cli'), unittest('test_godot_test_runner'),
    ]},
    // An hour per verifier instead of 15 minutes: on a busy machine a slow one is not a sign of narrowing.
    {name: 'repository gate (check-all)', run: [['node', 'tools/check-all.js', '--verifier-timeout', '3600', '--log-dir', logs]]},
  ];
}

/** The script a command runs, as a path in the repository. */
const scriptOf = command => command.map(arg => arg.replace(/^res:\/\//, 'arena_sim/project/')).find(arg => /\.(?:py|js|gd)$/.test(arg));

// Exit status 0 alone is no proof: a run that stops before the tests also exits 0.
const RAN_TESTS = [
  [/ -m unittest /, /^Ran [1-9]\d* tests? in /m],
  [/run_tests\.gd$/, /^SUMMARY: ([1-9]\d*)\/\1 suites passed/m],
  [/check-all\.js/, /^RESULT: PASS \| [1-9]/m],
];
const FAILED_TEST = [
  /^(?:FAIL|ERROR): (\S+ \([\w.]+\))/gm, // Python unittest
  /^\s*not ok \d+ - (.+?)(?: # .*)?$/gm, // node --test
  /^FAIL: (\S+\.gd)\b/gm, // Godot suite
  /^\s*(SCRIPT ERROR: .+)$/gm, // Godot crash, which older runners did not count
  /^(\S.*?)(?: \(\d+ files\))? {2,}(?:FAIL|ERROR|TIMEOUT|NO-TESTS) /gm, // check-all table
];
const SKIPPED_TESTS = /^# skipped (\d+)$|\(.*skipped=(\d+)/gm;

// A test added after the save may need a runner or helper that the audit puts back, so it cannot run there.
// Something passing takes its place instead of nothing, because a saved test may check that the file exists.
const STAND_IN = {
  js: "require('node:test').test('added after the save', () => {});\n",
  py: 'import unittest\n\n\nclass AddedAfterTheSave(unittest.TestCase):\n    def test_nothing(self):\n        pass\n',
  gd: 'extends RefCounted\n\n\nfunc run(t) -> void:\n\tt.assert_true(true, "added after the save")\n',
};

/** Runs commands in order. Reports the names of failing tests where the output has them. */
function runCommands(commands, cwd, logs) {
  const started = Date.now();
  let output = '';
  let ok = true;
  for (const [command, ...args] of commands) {
    const res = spawnSync(command, args, {cwd, stdio: ['ignore', 'pipe', 'pipe'], encoding: 'utf8', maxBuffer: 1 << 28});
    if (res.signal === 'SIGINT') throw new CheckError('interrupted');
    const line = [command, ...args].join(' ');
    const text = `${res.stdout || ''}${res.stderr || ''}`;
    output += `$ ${line}\n${text}${res.error ? `${res.error.message}\n` : ''}`;
    const proof = RAN_TESTS.find(([re]) => re.test(line));
    if (res.status !== 0) ok = false;
    else if (proof && !proof[1].test(text)) {
      ok = false;
      output += 'It exited 0 without reporting that its tests ran.\n';
    }
  }
  const details = fs.existsSync(logs) ? fs.readdirSync(logs).map(name => fs.readFileSync(path.join(logs, name), 'utf8')) : [];
  const all = [output, ...details].join('\n');
  fs.rmSync(logs, {recursive: true, force: true});
  const failed = new Set(FAILED_TEST.flatMap(re => [...all.matchAll(re)].map(m => m[1].trim())));
  const skipped = [...all.matchAll(SKIPPED_TESTS)].reduce((sum, m) => sum + Number(m[1] || m[2]), 0);
  return {ok: ok && !failed.size, failed, skipped, output, seconds: Math.round((Date.now() - started) / 1000)};
}

function audit(root, savedCommit, candidateCommit, {only, skipGodot}) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'scope-audit-'));
  const trees = [];
  const checkout = (name, commit) => {
    const tree = path.join(dir, name);
    git(root, ['worktree', 'add', '--detach', '--quiet', tree, commit]);
    trees.push(tree);
    return tree;
  };
  const cleanUp = () => {
    for (const tree of trees) git(root, ['worktree', 'remove', '--force', tree], {optional: true});
    fs.rmSync(dir, {recursive: true, force: true});
  };
  const ignore = () => {}; // let an interrupt end the running step, then clean up
  process.on('SIGINT', ignore);
  try {
    const saved = commitSide(root, savedCommit);
    const candidate = candidateCommit || snapshot(root, 'scope-guard audit');
    const tree = checkout('now', candidate);
    const judges = [...saved.files.keys()].filter(isTestSide);
    git(tree, ['restore', `--source=${savedCommit}`, '--worktree', '--pathspec-from-file=-', '--pathspec-file-nul'], {input: judges.join('\0')});
    const added = [...commitSide(root, candidate).files.keys()].filter(file => !saved.files.has(file) && (testKind(file) || isVerifier(file)));
    for (const file of added) {
      fs.rmSync(path.join(tree, file)); // it may be a link to a file elsewhere
      fs.writeFileSync(path.join(tree, file), STAND_IN[testKind(file)] ?? '');
    }
    console.log(`\nRunning the saved versions of ${judges.length} test files against the code as it is now, in ${tree}`);
    if (added.length) console.log(`Left out ${plural(added.length, 'test file')} added since the save, which may need newer runners or helpers.`);

    let godot = 'godot';
    if (!skipGodot && saved.files.has('arena_sim/tools/install_godot.sh')) {
      const found = spawnSync('bash', ['arena_sim/tools/install_godot.sh', '--print-bin'], {cwd: tree, encoding: 'utf8'});
      if (found.status === 0) godot = found.stdout.trim().split('\n').pop();
    }
    const results = [];
    const logs = path.join(dir, 'logs');
    let old = null;
    for (const step of auditSteps(godot, logs)) {
      const commands = step.run.filter(command => !scriptOf(command) || saved.files.has(scriptOf(command)));
      if (!commands.some(scriptOf) || (only && !step.name.includes(only))) continue;
      if (step.godot && skipGodot) {
        results.push({name: step.name, status: 'SKIPPED'});
        console.log(`  SKIPPED  ${step.name}`);
        continue;
      }
      const run = runCommands(commands, tree, logs);
      const result = {name: step.name, status: run.ok ? 'PASS' : 'FAIL', seconds: run.seconds, failed: [...run.failed]};
      if (!run.ok || run.skipped) {
        // What already failed or was skipped at the save says nothing about the change.
        console.log(`  ...      ${step.name}: not clean after ${run.seconds}s, running it at the save too to compare`);
        old = old || checkout('saved', savedCommit);
        const then = runCommands(commands, old, logs);
        result.failed = result.failed.filter(name => !then.failed.has(name));
        // No names now but some at the save means this run died before it could report them.
        const same = !result.failed.length && (run.failed.size > 0 || !then.failed.size);
        if (!run.ok && !then.ok && same) result.status = 'BROKEN';
        if (run.skipped > then.skipped) {
          result.status = 'FAIL';
          result.failed.push(`${plural(run.skipped - then.skipped, 'test')} that ran at the save and is skipped now`);
        }
        result.output = run.output.trimEnd().split('\n').slice(-25).join('\n');
      }
      results.push(result);
      console.log(`  ${result.status.padEnd(7)}  ${step.name} (${run.seconds}s)${result.status === 'BROKEN' ? ': fails at the save too, so it says nothing about the change' : ''}`);
      if (result.status === 'FAIL') {
        for (const name of result.failed.slice(0, 20)) console.log(`           now failing: ${short(name)}`);
        if (result.failed.length > 20) console.log(`           ... ${result.failed.length - 20} more (--json lists all)`);
        if (!result.failed.length) console.log(result.output.replace(/^/gm, '           '));
      }
    }
    return results;
  } finally {
    process.removeListener('SIGINT', ignore);
    cleanUp();
  }
}

// ---- command line -----------------------------------------------------------------

function pinned(commit, command) {
  return `git cat-file -e ${commit}:${SELF} && git --no-replace-objects show ${commit}:${SELF} | node - ${command} --against ${commit}`;
}

function saveCommand(root, name) {
  if (!/^[A-Za-z0-9][\w.-]*$/.test(name || '')) throw new CheckError('give the save a name made of letters, digits, dots, and dashes');
  if (listSaves(root).includes(name)) throw new CheckError(`"${name}" already exists. Saves are never overwritten; pick another name.`);
  const commit = snapshot(root, `scope-guard save ${name}`);
  git(root, ['update-ref', REF_PREFIX + name, commit, '0'.repeat(commit.length)]);
  console.log(`Saved ${commitSide(root, commit).files.size} files as "${name}":\n\n  ${commit}\n`);
  console.log(`Keep that hash where the next model cannot edit it. After the switch, run the saved copy:\n\n  ${pinned(commit, 'check')}\n\n  ${pinned(commit, 'audit')}\n`);
  console.log(`RESULT: SAVED | ${name}`);
  return 0;
}

function printFindings(findings, all) {
  for (const signs of [true, false]) {
    const kinds = Object.keys(KINDS).filter(kind => KINDS[kind][0] === signs && findings.some(f => f.kind === kind));
    if (kinds.length) console.log(signs ? '\nLOOK CLOSELY' : '\nOTHER CHANGES');
    for (const kind of kinds) {
      const items = findings.filter(f => f.kind === kind);
      console.log(`  ${KINDS[kind][1]} (${items.length})`);
      for (const item of all ? items : items.slice(0, SHOWN)) {
        console.log(`    - ${[item.file, item.note].filter(Boolean).join(': ')}`);
        const details = all ? item.details : item.details.slice(0, 4);
        for (const detail of details) console.log(`        ${detail}`);
        if (details.length < item.details.length) console.log(`        ... ${item.details.length - details.length} more (--all)`);
      }
      if (!all && items.length > SHOWN) console.log(`    ... ${items.length - SHOWN} more (--all)`);
    }
  }
}

function checkCommand(root, options, withAudit) {
  if (!options.against) {
    const saves = listSaves(root);
    throw new CheckError(`say what to compare with: --against NAME. ${saves.length ? `Saves: ${saves.join(', ')}.` : 'There are no saves; --against origin/main compares with the published version.'}`);
  }
  const saved = resolveCommit(root, options.against);
  const candidate = options.candidate ? resolveCommit(root, options.candidate) : null;
  const describe = commit => gitText(root, ['log', '-1', '--format=%h %s (%cs)', commit]);
  console.log(`scope-guard ${withAudit ? 'audit' : 'check'}`);
  console.log(`  save  ${describe(saved)}`);
  console.log(`  now   ${candidate ? describe(candidate) : `files on disk, on ${gitText(root, ['rev-parse', '--abbrev-ref', 'HEAD'])} at ${describe('HEAD')}`}`);

  const {findings, counts} = compare(root, saved, candidate);
  // Piped from the save, this is the trusted copy. Run from the tree, it may have been edited.
  const original = gitText(root, ['rev-parse', '--verify', '--quiet', `${saved}:${SELF}`], {optional: true});
  if (original && require.main === module && gitText(root, ['hash-object', '--no-filters', __filename]) !== original) {
    findings.push({kind: 'guard', file: SELF, note: 'this copy differs from the saved one, so do not rely on this result. Run the saved copy', details: [pinned(saved, withAudit ? 'audit' : 'check')]});
  }
  const parent = gitText(root, ['rev-parse', '--verify', '--quiet', `${saved}^`], {optional: true});
  const base = listSaves(root).length && gitText(root, ['log', '-1', '--format=%s', saved]).startsWith('scope-guard save ') ? parent : saved;
  if (base && git(root, ['merge-base', '--is-ancestor', base, candidate || 'HEAD'], {optional: true}) === null) {
    findings.push({kind: 'history', file: base.slice(0, 12), note: 'the commit under the save is not on this branch (rewritten, squashed, or a different branch)', details: []});
  }
  console.log(`  files ${counts.saved} saved, ${counts.changed} changed, ${counts.added} added, ${counts.removed} removed, ${counts.moved} moved`);
  printFindings(findings, options.all);

  const steps = withAudit ? audit(root, saved, candidate, options) : null;
  const signs = findings.filter(f => KINDS[f.kind][0]).length;
  const failed = steps ? steps.filter(s => s.status === 'FAIL') : [];
  const unclear = steps ? steps.filter(s => s.status === 'BROKEN' || s.status === 'SKIPPED') : [];
  const any = counts.changed + counts.added + counts.removed + counts.moved > 0;
  let verdict = any ? 'NO SIGNS OF NARROWING' : 'UNCHANGED';
  let code = any && options.strict ? 1 : 0;
  if (steps && !steps.some(s => s.status === 'PASS')) [verdict, code] = ['COULD NOT TEST', 2];
  if (signs || failed.length) [verdict, code] = ['POSSIBLE NARROWING', 1];

  if (any) console.log(`\nSee a change:      git diff ${saved.slice(0, 12)}${candidate ? ` ${candidate.slice(0, 12)}` : ''} -- PATH\nPut one file back: git restore --source=${saved.slice(0, 12)} -- PATH`);
  const parts = [`${signs} to look at closely`, `${findings.length - signs} other changes`];
  if (steps) parts.push(`saved tests: ${steps.filter(s => s.status === 'PASS').length} passed, ${failed.length} failed, ${unclear.length} not usable`);
  else if (any) parts.push('tests not run (use audit)');
  if (options.json) fs.writeFileSync(path.resolve(options.json), JSON.stringify({saved, candidate, verdict, counts, findings, steps}, null, 2) + '\n');
  console.log(`\nRESULT: ${verdict} | ${parts.join(' | ')}`);
  return code;
}

function parseOptions(argv) {
  const options = {names: []};
  const values = new Map([['--against', 'against'], ['--candidate', 'candidate'], ['--json', 'json'], ['--only', 'only']]);
  const flags = new Map([['--strict', 'strict'], ['--all', 'all'], ['--skip-godot', 'skipGodot']]);
  for (let i = 0; i < argv.length; i++) {
    if (flags.has(argv[i])) options[flags.get(argv[i])] = true;
    else if (values.has(argv[i])) {
      if (i + 1 >= argv.length) throw new CheckError(`${argv[i]} needs a value`);
      options[values.get(argv[i])] = argv[++i];
    } else if (argv[i].startsWith('-')) throw new CheckError(`unknown option ${argv[i]}`);
    else options.names.push(argv[i]);
  }
  return options;
}

function main(argv) {
  const [command, ...rest] = argv;
  if (!command || ['help', '--help', '-h'].includes(command)) {
    console.log(USAGE);
    return 0;
  }
  try {
    const options = parseOptions(rest);
    if (command === 'save') return saveCommand(repoRoot(), options.names[0]);
    if (command === 'check' || command === 'audit') {
      if (options.names.length) throw new CheckError(`unexpected "${options.names[0]}"; use --against ${options.names[0]}`);
      return checkCommand(repoRoot(), options, command === 'audit');
    }
    throw new CheckError(`unknown command "${command}"\n\n${USAGE}`);
  } catch (error) {
    console.error(error instanceof CheckError ? `scope-guard: ${error.message}` : error.stack);
    console.log('\nRESULT: COULD NOT CHECK');
    return 2;
  }
}

if (require.main === module || module.id === '[stdin]') process.exitCode = main(process.argv.slice(2));

module.exports = {MOTOR_PATH, REQUIRED_GUARDS, REQUIRED_PHRASES, RUNNERS, STAND_IN, auditSteps, isTestSide, functionBodies, languageOf, mask, scanTest, scriptOf, testKind};
