'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const sg = require('../tools/scope-guard');

const root = path.resolve(__dirname, '..');
const baseline = JSON.parse(fs.readFileSync(path.join(root, 'qa/scope-baseline.json'), 'utf8'));
const current = sg.captureState(root, {extraPhrases: baseline.requiredPhrases});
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
