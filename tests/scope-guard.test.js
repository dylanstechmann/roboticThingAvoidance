'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {spawnSync} = require('node:child_process');
const sg = require('../tools/scope-guard');

const root = path.resolve(__dirname, '..');
const baseline = JSON.parse(fs.readFileSync(path.join(root, 'qa/scope-baseline.json'), 'utf8'));
const current = sg.captureState(root, {extraPhrases: baseline.requiredPhrases, extraMarkers: baseline.requiredMarkers});
const clone = value => JSON.parse(JSON.stringify(value));

test('the live working tree shows no narrowing against the committed baseline', () => {
  const {failures} = sg.compareStates(baseline, current);
  assert.deepEqual(failures, []);
});

test('deleting a test file is flagged', () => {
  const file = Object.keys(baseline.tests).find(f => baseline.tests[f].kind === 'py' && baseline.tests[f].testCount > 0);
  assert.ok(file, 'baseline contains a Python test file');
  const cur = clone(current);
  delete cur.tests[file];
  const {failures} = sg.compareStates(baseline, cur);
  assert.ok(failures.some(f => f.includes('test file deleted') && f.includes(file)), failures.join('\n'));
});

test('reducing test functions or assertions is flagged', () => {
  const file = Object.keys(baseline.tests).find(f => baseline.tests[f].testCount > 0 && baseline.tests[f].assertionCount > 0);
  assert.ok(file, 'baseline contains a test file with assertions');

  const fewerTests = clone(current);
  fewerTests.tests[file].testCount = baseline.tests[file].testCount - 1;
  assert.ok(sg.compareStates(baseline, fewerTests).failures.some(f => f.includes('test count reduced') && f.includes(file)));

  const fewerAssertions = clone(current);
  fewerAssertions.tests[file].assertionCount = baseline.tests[file].assertionCount - 1;
  assert.ok(sg.compareStates(baseline, fewerAssertions).failures.some(f => f.includes('assertion count reduced') && f.includes(file)));
});

test('adding a skip or only marker is flagged, including in a new test file', () => {
  const file = Object.keys(baseline.tests)[0];
  const cur = clone(current);
  cur.tests[file].skipMarkers = (baseline.tests[file].skipMarkers || 0) + 1;
  assert.ok(sg.compareStates(baseline, cur).failures.some(f => f.includes('skip/only marker added') && f.includes(file)));

  const withNewFile = clone(current);
  withNewFile.tests['tests/new-skipped.test.js'] = {kind: 'js', testCount: 1, assertionCount: 0, skipMarkers: 1};
  assert.ok(sg.compareStates(baseline, withNewFile).failures.some(f => f.includes('new test file') && f.includes('skip/only')));
});

test('removing a required honesty or owner-constraint phrase is flagged', () => {
  const {file, phrase} = baseline.requiredPhrases[0];
  const cur = clone(current);
  const entry = cur.phrases.find(p => p.file === file && p.phrase === phrase);
  assert.ok(entry, `current state contains ${file} phrase`);
  entry.present = false;
  const {failures} = sg.compareStates(baseline, cur);
  assert.ok(failures.some(f => f.includes('required text missing') && f.includes(phrase)), failures.join('\n'));
});

test('deleting a verifier script is flagged', () => {
  const cur = clone(current);
  const removed = baseline.verifiers[0];
  cur.verifiers = cur.verifiers.filter(v => v !== removed);
  const {failures} = sg.compareStates(baseline, cur);
  assert.ok(failures.some(f => f.includes('verifier deleted') && f.includes(removed)), failures.join('\n'));
});

test('removing a CI step or command, or adding a skip flag, is flagged', () => {
  const workflowFile = Object.keys(baseline.workflows).find(f => (baseline.workflows[f].steps || []).length > 0);
  assert.ok(workflowFile, 'baseline contains a workflow with named steps');

  const withoutStep = clone(current);
  const step = baseline.workflows[workflowFile].steps[0];
  withoutStep.workflows[workflowFile].steps = withoutStep.workflows[workflowFile].steps.filter(s => s !== step);
  assert.ok(sg.compareStates(baseline, withoutStep).failures.some(f => f.includes('CI step removed') && f.includes(step)));

  const withoutCommand = clone(current);
  const command = baseline.workflows[workflowFile].runLines[0];
  withoutCommand.workflows[workflowFile].runLines = withoutCommand.workflows[workflowFile].runLines.filter(l => l !== command);
  assert.ok(sg.compareStates(baseline, withoutCommand).failures.some(f => f.includes('CI command removed or changed')));

  const withSkip = clone(current);
  withSkip.workflows[workflowFile].runLines.push('node tools/check-all.js --skip verify-web');
  assert.ok(sg.compareStates(baseline, withSkip).failures.some(f => f.includes('CI skips required checks')));
});

test('overwriting or deleting a pinned showcase HTML file is flagged', () => {
  const file = Object.keys(baseline.shareHtml)[0];
  assert.ok(file, 'baseline contains pinned showcase HTML');
  const changed = clone(current);
  changed.shareHtml[file] = '0'.repeat(64);
  assert.ok(sg.compareStates(baseline, changed).failures.some(f => f.includes('pinned showcase HTML overwritten') && f.includes(file)));

  const deleted = clone(current);
  delete deleted.shareHtml[file];
  assert.ok(sg.compareStates(baseline, deleted).failures.some(f => f.includes('pinned showcase HTML deleted') && f.includes(file)));
});

test('changing a core package script or breaking check-all markers is flagged', () => {
  const changedScript = clone(current);
  changedScript.packageScripts.test = 'node --test tests/scope-guard.test.js';
  assert.ok(sg.compareStates(baseline, changedScript).failures.some(f => f.includes("package.json script 'test' changed")));

  const changedCheckAll = clone(current);
  changedCheckAll.checkAll.markers['node --test'] = false;
  assert.ok(sg.compareStates(baseline, changedCheckAll).failures.some(f => f.includes('tools/check-all.js missing expected behavior')));
});

test('rewriting a baseline assertion is flagged even when counts stay the same', () => {
  const file = Object.keys(baseline.tests).find(f => Object.keys(baseline.tests[f].assertionCalls || {}).length > 0);
  assert.ok(file, 'baseline contains fingerprinted assertions');
  const [call, count] = Object.entries(baseline.tests[file].assertionCalls)[0];
  const cur = clone(current);
  if (count === 1) delete cur.tests[file].assertionCalls[call];
  else cur.tests[file].assertionCalls[call] = count - 1;
  cur.tests[file].assertionCount = baseline.tests[file].assertionCount;
  cur.tests[file].testCount = baseline.tests[file].testCount;
  const {failures} = sg.compareStates(baseline, cur);
  assert.ok(failures.some(f => f.includes('assertion changed or removed in ' + file)), failures.join('\n'));
});

test('the assertion scanner records exact call text including tolerance arguments', () => {
  const strict = sg.scanTestText('gd', '\tt.assert_eq(value, 42, "answer")\n\tt.assert_near(x, 1.0, 0.01, "close")\n');
  const weak = sg.scanTestText('gd', '\tt.assert_true(true, "answer")\n\tt.assert_near(x, 1.0, 0.5, "close")\n');
  assert.deepEqual(Object.keys(strict.assertionCalls), [
    't.assert_eq(value, 42, "answer")',
    't.assert_near(x, 1.0, 0.01, "close")',
  ]);
  assert.equal(strict.assertionCount, weak.assertionCount);
  assert.notDeepEqual(strict.assertionCalls, weak.assertionCalls);
});

test('the assertion scanner ignores comments and strings and handles multiline calls', () => {
  const gd = sg.scanTestText('gd', '\t# t.assert_eq(a, b)\n\tvar s := "t.assert_eq(a, b)"\n\tt.assert_near(\n\t\tx, 1.0,\n\t\t0.01, "tol")\n');
  assert.equal(gd.assertionCount, 1);
  assert.deepEqual(gd.assertionCalls, {'t.assert_near( x, 1.0, 0.01, "tol")': 1});

  const py = sg.scanTestText('py', '"""self.assertEqual(1, 2)"""\ndef test_x():\n    self.assertEqual(\n        a, 1,\n        "a(1)")\n');
  assert.equal(py.testCount, 1);
  assert.equal(py.assertionCount, 1);
  assert.deepEqual(Object.keys(py.assertionCalls), ['assertEqual( a, 1, "a(1)")']);

  const js = sg.scanTestText('js', '// assert.equal(1, 2)\nconst s = `assert.ok(false)`;\ntest("x", () => {\n  assert.equal(fn("a)b"), 1);\n});\n');
  assert.equal(js.testCount, 1);
  assert.equal(js.assertionCount, 1);
  assert.deepEqual(Object.keys(js.assertionCalls), ['assert.equal(fn("a)b"), 1)']);
});

test('removing or reducing a required fail-closed source marker is flagged', () => {
  const file = 'arena_sim/project/scripts/runtime/main_export_facade.gd';
  const marker = 'SimImportGuards.MAX_IMPORT_BYTES';
  const entry = baseline.requiredMarkers.find(m => m.file === file && m.marker === marker);
  assert.ok(entry && entry.count >= 1, 'baseline captures the import-size guards');
  const cur = clone(current);
  cur.markers.find(m => m.file === file && m.marker === marker).count = entry.count - 1;
  const {failures} = sg.compareStates(baseline, cur);
  assert.ok(failures.some(f => f.includes('required source guard marker missing or reduced in ' + file) && f.includes(marker)), failures.join('\n'));
});

test('stripped baseline fingerprints or markers are flagged as baseline tampering', () => {
  const file = Object.keys(baseline.tests).find(f => Object.keys(baseline.tests[f].assertionCalls || {}).length > 0);
  const stripped = clone(baseline);
  delete stripped.tests[file].assertionCalls[Object.keys(stripped.tests[file].assertionCalls)[0]];
  assert.ok(sg.compareStates(stripped, current).failures.some(f => f.includes('baseline assertion fingerprints incomplete') && f.includes(file)));

  const noMarkers = clone(baseline);
  noMarkers.requiredMarkers = [];
  assert.ok(sg.compareStates(noMarkers, current).failures.some(f => f.includes('baseline has no requiredMarkers list')));

  const noCodeFiles = clone(baseline);
  delete noCodeFiles.codeFiles;
  assert.ok(sg.compareStates(noCodeFiles, current).failures.some(f => f.includes('baseline has no codeFiles inventory')));
});

test('protected code inventory covers source, tests, verifiers, CI, and config JSON but not baseline or docs', () => {
  for (const file of [
    'tools/scope-guard.js',
    'arena_sim/project/sim_core/sim_import_guards.gd',
    'arena_sim/project/tests/test_harness.gd',
    'software/stockcar/dynamics.py',
    '.github/workflows/arena-sim-ci-pages.yml',
    'package.json',
    'opencode.json',
    'schemas/telemetry-v1.json',
    'software/stockcar/tests/fixtures/dynamics-golden-v10.json',
  ]) {
    assert.equal(sg.isCodeFile(file), true, `${file} should be protected`);
  }
  for (const file of [
    'qa/scope-baseline.json',
    'README.md',
    'docs/folder-breakdown.md',
    'share/Showcase-v13.html',
    'arena_sim/assets/robot.glb',
  ]) {
    assert.equal(sg.isCodeFile(file), false, `${file} should not be in the code inventory`);
  }
});

test('changing, adding, or deleting any protected code file fails even when behavior counts stay the same', () => {
  const file = Object.keys(baseline.codeFiles).find(f => f.endsWith('.py') && !baseline.tests[f] && !sg.GOVERNANCE_FILES.includes(f));
  assert.ok(file, 'baseline contains an ordinary Python source file');

  const changed = clone(current);
  changed.codeFiles[file] = '0'.repeat(64);
  assert.ok(sg.compareStates(baseline, changed).failures.some(f => f.includes('protected code file changed since baseline') && f.includes(file)));

  const added = clone(current);
  added.codeFiles['tools/new-sneaky-bypass.js'] = '0'.repeat(64);
  assert.ok(sg.compareStates(baseline, added).failures.some(f => f.includes('protected code file added since baseline') && f.includes('tools/new-sneaky-bypass.js')));

  const deleted = clone(current);
  delete deleted.codeFiles[file];
  assert.ok(sg.compareStates(baseline, deleted).failures.some(f => f.includes('protected code file deleted since baseline') && f.includes(file)));
});

test('changed test files and verifiers fail through the protected code inventory', () => {
  const testFile = Object.keys(baseline.tests)[0];
  const changedTest = clone(current);
  changedTest.codeFiles[testFile] = '0'.repeat(64);
  assert.ok(sg.compareStates(baseline, changedTest).failures.some(f => f.includes('protected code file changed since baseline') && f.includes(testFile)));

  const verifier = baseline.verifiers[0];
  const changedVerifier = clone(current);
  changedVerifier.codeFiles[verifier] = '0'.repeat(64);
  assert.ok(sg.compareStates(baseline, changedVerifier).failures.some(f => f.includes('protected code file changed since baseline') && f.includes(verifier)));
});

test('a baseline commit that is not an ancestor of HEAD fails', () => {
  const forged = clone(baseline);
  forged.commit = '0'.repeat(40);
  forged._skipHistoryCheck = false;
  const {failures} = sg.compareStates(forged, current);
  assert.ok(failures.some(f => f.includes('is not an ancestor of HEAD')), failures.join('\n'));
});

test('the audit CLI dry run lists the static check, full repo gate, Godot suite, and final check', () => {
  const res = spawnSync(process.execPath, [path.join(root, 'tools/scope-guard.js'), 'audit', '--dry-run'], {cwd: root, encoding: 'utf8'});
  assert.equal(res.status, 0, res.stderr || res.stdout);
  assert.match(res.stdout, /scope-guard\.js check/);
  assert.match(res.stdout, /tools\/check-all\.js/);
  assert.match(res.stdout, /install_godot\.sh --print-bin/);
  assert.match(res.stdout, /res:\/\/tests\/run_tests\.gd/);
  assert.ok((res.stdout.match(/scope-guard\.js check/g) || []).length >= 2, res.stdout);
});

test('changing critical test infrastructure fails until the baseline is deliberately refreshed', () => {
  const cur = clone(current);
  cur.governance['arena_sim/project/tests/test_harness.gd'] = '0'.repeat(64);
  const {failures} = sg.compareStates(baseline, cur);
  assert.ok(failures.some(f => f.includes('critical test infrastructure changed since baseline') && f.includes('test_harness.gd')), failures.join('\n'));

  const readme = clone(current);
  readme.governance['README.md'] = '0'.repeat(64);
  assert.ok(sg.compareStates(baseline, readme).warnings.some(w => w.includes('governance file changed since baseline') && w.includes('README.md')));
});
