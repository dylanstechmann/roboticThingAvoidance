'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {execFileSync, spawnSync} = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const registry = require('../tools/dr-registry.js');

const root = path.resolve(__dirname, '..');
const tool = path.join(root, 'tools/dr-registry.js');
const sim = path.join(root, 'derived/dr-registry-v2/registry.json');
const v1 = path.join(root, 'derived/dr-registry-v1/registry.json');
const filters = {side: 'low', x: 60, kind: 'guide-plush', behavior: 'auto'};
function temporaryPhysical(t) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'dr-registry-v2-test-'));
  t.after(() => fs.rmSync(dir, {recursive: true, force: true}));
  const file = path.join(dir, 'physical.json');
  fs.writeFileSync(file, '[]\n');
  return file;
}
function cliQuery(t, detection, simPath = sim) {
  const args = [tool, 'query', '--side', 'low', '--x', '60', '--kind', 'guide-plush', '--behavior', 'auto',
    '--sim', simPath, '--physical', temporaryPhysical(t)];
  if (detection) args.push('--detection', detection);
  return JSON.parse(execFileSync(process.execPath, args, {encoding: 'utf8', maxBuffer: 16 * 1024 * 1024}));
}

test('DR registry v2 verifier passes', () => {
  const out = execFileSync(process.execPath, [path.join(root, 'tools/verify-dr-registry-v2.js')], {encoding: 'utf8'});
  assert.match(out, /Verified DR registry v2: 2560 unique entries \(1280 truth \+ 1280 sensed\)/);
});

test('API keeps truth and sensed in separate behavior groups', t => {
  const physical = temporaryPhysical(t);
  const result = registry.query(filters, sim, physical);
  assert.deepEqual(result.groups.map(g => [g.detection, g.recovery_behavior, g.matching_runs]),
    [['truth', 'auto', 160], ['sensed', 'auto', 160]]);
  assert.notEqual(result.groups[0].precedent_ids[0], result.groups[1].precedent_ids[0]);
  assert.deepEqual(registry.stats(sim, physical).sim_entries_by_detection, {truth: 1280, sensed: 1280});
});

test('CLI detection flags select exactly one evidence stream', t => {
  for (const detection of ['truth', 'sensed']) {
    const result = cliQuery(t, detection);
    assert.equal(result.filters.detection, detection);
    assert.equal(result.groups.length, 1);
    assert.equal(result.groups[0].detection, detection);
    assert.equal(result.groups[0].matching_runs, 160);
    const prefix = detection === 'truth' ? 'DR-sim-' : 'RS-sim-';
    assert.ok(result.groups[0].precedent_ids.every(id => id.startsWith(prefix)));
  }
});

test('invalid detection filters are rejected by API and CLI', t => {
  const physical = temporaryPhysical(t);
  assert.throws(() => registry.query({...filters, detection: 'both'}, sim, physical), /detection must be truth or sensed/);
  const result = spawnSync(process.execPath, [tool, 'query', '--side', 'low', '--x', '60', '--detection', 'both', '--physical', physical], {encoding: 'utf8'});
  assert.equal(result.status, 1);
  assert.match(result.stderr, /detection must be truth or sensed/);
});

test('explicit v1 sim path retains the original one-group query behavior', t => {
  const result = cliQuery(t, null, v1);
  assert.equal(result.groups.length, 1);
  assert.equal(result.groups[0].detection, 'truth');
  assert.equal(result.groups[0].recovery_behavior, 'auto');
  assert.equal(result.groups[0].matching_runs, 160);
});
