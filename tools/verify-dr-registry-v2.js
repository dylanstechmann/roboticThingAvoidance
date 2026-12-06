#!/usr/bin/env node
'use strict';
const assert = require('node:assert/strict');
const {execFileSync, spawnSync} = require('node:child_process');
const crypto = require('node:crypto');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const builder = require('./build-dr-registry-v2.js');
const registry = require('./dr-registry.js');

const root = path.resolve(__dirname, '..');
const dir = path.join(root, 'derived/dr-registry-v2');
const simPath = path.join(dir, 'registry.json');
const summaryPath = path.join(dir, 'summary.md');
const manifestPath = path.join(dir, 'manifest.json');
const v1Path = path.join(root, 'derived/dr-registry-v1/registry.json');
const sensedPath = path.join(root, 'derived/recovery-sensed-v1/rows.json');
const tool = path.join(root, 'tools/dr-registry.js');
const sha = data => crypto.createHash('sha256').update(data).digest('hex');
const readJson = file => JSON.parse(fs.readFileSync(file, 'utf8'));
const scenarios = ['low_mid', 'low_corner', 'high_mid', 'high_corner', 'low_mid_band', 'low_corner_band', 'high_mid_band', 'high_corner_band'];
const behaviors = ['lateral_shift', 'replan_lanes', 'stall_stop', 'auto'];
const poses = ['true_pose', 'ekf_pose'];

// buildPackage independently checks every upstream input/output seal before any comparison.
const built = builder.buildPackage(root);
const manifest = readJson(manifestPath);
assert.equal(manifest.access, 'computer-only');
assert.equal(manifest.sim_entry_count, 2560);
assert.deepEqual(manifest.counts_by_detection, {truth: 1280, sensed: 1280});
assert.match(manifest.note, /firmware/);
assert.match(manifest.note, /no read or write path/);
assert.deepEqual(manifest.input_hashes, built.manifest.input_hashes, 'all sealed input hashes, including the builder');
for (const [file, expected] of Object.entries(manifest.input_hashes)) {
  assert.equal(sha(fs.readFileSync(path.join(root, file))), expected, `input ${file} changed`);
}
for (const [file, expected] of Object.entries(manifest.output_hashes)) {
  assert.equal(sha(fs.readFileSync(path.join(dir, file))), expected, `output ${file} changed`);
}
assert.deepEqual(manifest.output_hashes, built.manifest.output_hashes);
assert.equal(fs.readFileSync(simPath, 'utf8'), built.registryText, 'in-memory registry rebuild is byte-identical');
assert.equal(fs.readFileSync(summaryPath, 'utf8'), built.summaryText, 'in-memory summary rebuild is byte-identical');
assert.match(fs.readFileSync(summaryPath, 'utf8'), /0\/640 passed and 640\/640 blocked in each detection stream/);

const rows = registry.loadEntries(simPath);
assert.equal(rows.length, 2560);
assert.equal(new Set(rows.map(row => row.entry_id)).size, 2560);
const expected = [];
for (const prefix of ['DR', 'RS']) for (const scenario of scenarios) for (const behavior of behaviors) for (const pose of poses) {
  for (let seed = 100; seed < 120; seed++) expected.push(`${prefix}-sim-${scenario}-${behavior}-${pose}-${seed}`);
}
assert.deepEqual(rows.map(row => row.entry_id).sort(), expected.sort(), 'complete 8 x 4 x 2 x 20 coverage for each stream');
const truth = rows.filter(row => row.detection === 'truth');
const sensed = rows.filter(row => row.detection === 'sensed');
assert.equal(truth.length, 1280);
assert.equal(sensed.length, 1280);
assert.ok(truth.every(row => row.entry_id.startsWith('DR-sim-') && row.source === 'sim:evaluate-recovery-v1'));
assert.ok(sensed.every(row => row.entry_id.startsWith('RS-sim-') && row.source === 'sim:evaluate-recovery-sensed-v1'));

const v1Rows = readJson(v1Path);
assert.deepEqual(truth, v1Rows, 'every v1 object is preserved unchanged and in order');
const truthById = new Map(v1Rows.map(row => [row.entry_id.replace(/^DR-sim-/, 'RS-sim-'), row]));
const sourceById = new Map(readJson(sensedPath).map(row => [row.entry_id, row]));
const preservedFields = ['world', 'detection', 'pose_mode', 'seed', 'outcome', 'blocker_passed',
  'blocker_pass_time_s', 'blocker_contact_frames', 'completion', 'contact_free', 'time_s',
  'replan_count', 'sensed_vehicles', 'confirm_status', 'source'];
for (const row of sensed) {
  const source = sourceById.get(row.entry_id);
  const canonical = truthById.get(row.entry_id);
  assert.ok(source && canonical, `source pair for ${row.entry_id}`);
  assert.equal(row.schema, 'dr-registry-v1');
  assert.equal(row.entry_kind, 'sim');
  assert.equal(row.recovery_behavior, source.behavior);
  assert.equal(row.stop_reason, null);
  for (const field of preservedFields) assert.deepEqual(row[field], source[field], `${row.entry_id} ${field}`);
  assert.deepEqual(row.route_segment, canonical.route_segment, `${row.entry_id} canonical route`);
  assert.deepEqual(row.blocking, canonical.blocking, `${row.entry_id} canonical blocking`);
}
for (const stream of [truth, sensed]) {
  const spanning = stream.filter(row => scenarios.slice(0, 4).some(s => row.entry_id.startsWith(`${row.detection === 'truth' ? 'DR' : 'RS'}-sim-${s}-`)));
  assert.equal(spanning.length, 640);
  assert.equal(spanning.filter(row => row.blocker_passed).length, 0);
  assert.equal(spanning.filter(row => row.outcome === 'blocked').length, 640);
}

const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'dr-registry-v2-'));
try {
  const physical = path.join(tmp, 'physical.json');
  fs.writeFileSync(physical, '[]\n');
  const filters = {side: 'low', x: 60, kind: 'guide-plush', behavior: 'auto'};
  const unfiltered = registry.query(filters, simPath, physical);
  assert.equal(unfiltered.groups.length, 2, 'truth and sensed are never pooled');
  assert.deepEqual(unfiltered.groups.map(group => [group.detection, group.recovery_behavior, group.matching_runs]),
    [['truth', 'auto', 160], ['sensed', 'auto', 160]]);
  for (const detection of ['truth', 'sensed']) {
    const queried = registry.query({...filters, detection}, simPath, physical);
    assert.equal(queried.groups.length, 1);
    assert.equal(queried.groups[0].detection, detection);
    assert.equal(queried.groups[0].matching_runs, 160);
    assert.ok(queried.groups[0].precedent_ids.every(id => id.startsWith(detection === 'truth' ? 'DR-sim-' : 'RS-sim-')));
    const cli = JSON.parse(execFileSync(process.execPath, [tool, 'query', '--side', 'low', '--x', '60', '--kind', 'guide-plush',
      '--behavior', 'auto', '--detection', detection, '--physical', physical], {encoding: 'utf8', maxBuffer: 16 * 1024 * 1024}));
    assert.deepEqual(cli.groups, queried.groups);
  }
  assert.throws(() => registry.query({...filters, detection: 'oracle'}, simPath, physical), /detection must be truth or sensed/);
  const invalid = spawnSync(process.execPath, [tool, 'query', '--side', 'low', '--x', '60', '--detection', 'oracle', '--physical', physical], {encoding: 'utf8'});
  assert.equal(invalid.status, 1);
  assert.match(invalid.stderr, /detection must be truth or sensed/);

  const stats = JSON.parse(execFileSync(process.execPath, [tool, 'stats', '--physical', physical], {encoding: 'utf8', maxBuffer: 16 * 1024 * 1024}));
  assert.equal(stats.sim_entries, 2560);
  assert.deepEqual(stats.sim_entries_by_detection, {truth: 1280, sensed: 1280});
  assert.equal(stats.behaviors.length, 8);
  const v1Stats = registry.stats(v1Path, physical);
  assert.deepEqual(v1Stats.sim_entries_by_detection, {truth: 1280, sensed: 0});
  const v1Query = registry.query(filters, v1Path, physical);
  assert.equal(v1Query.groups.length, 1, 'v1 API remains one auto group');
  assert.deepEqual([v1Query.groups[0].detection, v1Query.groups[0].matching_runs], ['truth', 160]);
  const v1Cli = JSON.parse(execFileSync(process.execPath, [tool, 'query', '--side', 'low', '--x', '60', '--behavior', 'auto',
    '--sim', v1Path, '--physical', physical], {encoding: 'utf8', maxBuffer: 16 * 1024 * 1024}));
  assert.equal(v1Cli.groups.length, 1);
  assert.equal(v1Cli.groups[0].detection, 'truth');

  const sample = {
    world: 'world-ccw-line-sq-adv-align', observed_at: '2026-11-15T12:00:00Z',
    route_segment: {phase: 'lap', side: 'low', x_center_in: 60, x_range_in: [44, 80]},
    blocking: {kind: 'guide-plush', footprint_in: [8.55, 8.2], yaw_deg: 0, spans_corridor: true},
    recovery_behavior: 'auto', observed: 'SYNTHETIC verifier fixture; not a physical trial or owner observation'
  };
  const input = path.join(tmp, 'observation.json');
  fs.writeFileSync(input, JSON.stringify(sample));
  const added = JSON.parse(execFileSync(process.execPath, [tool, 'add-physical', '--input', input, '--physical', physical], {encoding: 'utf8'}));
  assert.equal(added.entry_id, 'DR-phys-20261115-01');
  assert.equal(registry.query(filters, simPath, physical).physical_observations.length, 1);
  assert.equal(registry.query({...filters, detection: 'sensed'}, simPath, physical).physical_observations.length, 0);
  assert.equal(registry.loadEntries(physical, {physical: true})[0].observed, sample.observed);
  assert.equal(sha(fs.readFileSync(simPath)), manifest.output_hashes['registry.json'], 'physical append cannot mutate sim registry');
} finally {
  fs.rmSync(tmp, {recursive: true, force: true});
}
console.log('Verified DR registry v2: 2560 unique entries (1280 truth + 1280 sensed), byte-rebuild, sealed lineage, non-pooling filters, v1 compatibility, temporary physical round-trip.');
