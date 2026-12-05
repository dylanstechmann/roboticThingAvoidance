#!/usr/bin/env node
'use strict';
// Build the computer-only v2 DR registry without changing either sealed evidence stream.
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const fs = require('node:fs');
const path = require('node:path');

const ROOT = path.resolve(__dirname, '..');
const OUT_DIR = path.join(ROOT, 'derived/dr-registry-v2');
const BEHAVIORS = ['lateral_shift', 'replan_lanes', 'stall_stop', 'auto'];
const SCENARIOS = ['low_mid', 'low_corner', 'high_mid', 'high_corner',
  'low_mid_band', 'low_corner_band', 'high_mid_band', 'high_corner_band'];
const SPANNING = new Set(SCENARIOS.slice(0, 4));
const INPUT_FILES = [
  'tools/build-dr-registry-v2.js',
  'derived/dr-registry-v1/manifest.json',
  'derived/dr-registry-v1/registry.json',
  'derived/recovery-v1/manifest.json',
  'derived/recovery-sensed-v1/manifest.json',
  'derived/recovery-sensed-v1/rows.json',
];

const sha256 = data => crypto.createHash('sha256').update(data).digest('hex');
const readJson = file => JSON.parse(fs.readFileSync(file, 'utf8'));
const passed = row => row.outcome === 'recovered' || row.outcome === 'recovered_contact';

function verifyStudySeal(root, relativeManifest) {
  const manifestPath = path.join(root, relativeManifest);
  const manifest = readJson(manifestPath);
  for (const [file, expected] of Object.entries(manifest.input_hashes || {})) {
    assert.equal(sha256(fs.readFileSync(path.join(root, file))), expected, `stale upstream input ${file}`);
  }
  const dir = path.dirname(manifestPath);
  for (const [file, expected] of Object.entries(manifest.output_hashes || {})) {
    assert.equal(sha256(fs.readFileSync(path.join(dir, file))), expected, `changed upstream output ${relativeManifest}: ${file}`);
  }
  return manifest;
}

function verifyUpstreamSeals(root = ROOT) {
  const drManifest = verifyStudySeal(root, 'derived/dr-registry-v1/manifest.json');
  assert.equal(drManifest.access, 'computer-only');
  assert.equal(drManifest.sim_entry_count, 1280);
  assert.match(drManifest.note, /no read or write path/);
  const registryPath = path.join(root, 'derived/dr-registry-v1/registry.json');
  assert.equal(sha256(fs.readFileSync(registryPath)), drManifest.registry_sha256, 'dr-registry-v1 registry seal');
  verifyStudySeal(root, 'derived/recovery-v1/manifest.json');
  verifyStudySeal(root, 'derived/recovery-sensed-v1/manifest.json');
}

function idParts(entryId, prefix) {
  const match = entryId.match(/^DR-sim-(.+)-(lateral_shift|replan_lanes|stall_stop|auto)-(true_pose|ekf_pose)-(\d+)$/);
  if (prefix === 'RS-sim-') {
    const sensed = entryId.match(/^RS-sim-(.+)-(lateral_shift|replan_lanes|stall_stop|auto)-(true_pose|ekf_pose)-(\d+)$/);
    if (!sensed) throw new Error(`invalid sensed entry_id ${entryId}`);
    return {scenario: sensed[1], behavior: sensed[2], pose_mode: sensed[3], seed: Number(sensed[4])};
  }
  if (!match) throw new Error(`invalid truth entry_id ${entryId}`);
  return {scenario: match[1], behavior: match[2], pose_mode: match[3], seed: Number(match[4])};
}

const keyOf = parts => `${parts.scenario}|${parts.behavior}|${parts.pose_mode}|${parts.seed}`;

function buildRows(truthRows, sensedRows) {
  assert.ok(Array.isArray(truthRows) && Array.isArray(sensedRows));
  assert.equal(truthRows.length, 1280, 'v1 truth row count');
  assert.equal(sensedRows.length, 1280, 'sensed source row count');
  const canonical = new Map();
  for (const row of truthRows) {
    assert.equal(row.schema, 'dr-registry-v1');
    assert.equal(row.entry_kind, 'sim');
    assert.equal(row.detection, 'truth');
    assert.equal(row.source, 'sim:evaluate-recovery-v1');
    const parts = idParts(row.entry_id, 'DR-sim-');
    assert.ok(SCENARIOS.includes(parts.scenario));
    const key = keyOf(parts);
    assert.ok(!canonical.has(key), `duplicate truth key ${key}`);
    canonical.set(key, row);
  }
  assert.equal(canonical.size, 1280);

  const sensed = sensedRows.map(row => {
    assert.equal(row.schema, 'recovery-sensed-v1');
    assert.equal(row.detection, 'sensed');
    assert.equal(row.source, 'sim:evaluate-recovery-sensed-v1');
    const parts = idParts(row.entry_id, 'RS-sim-');
    assert.equal(row.scenario, parts.scenario);
    assert.equal(row.behavior, parts.behavior);
    assert.equal(row.pose_mode, parts.pose_mode);
    assert.equal(row.seed, parts.seed);
    assert.ok(Number.isInteger(row.replan_count) && row.replan_count >= 0);
    assert.ok(['never', 'before_contact', 'after_contact'].includes(row.confirm_status));
    const truth = canonical.get(keyOf(parts));
    assert.ok(truth, `missing canonical truth row for ${row.entry_id}`);
    assert.equal(row.world, truth.world);
    assert.deepEqual(row.route_segment, truth.route_segment, `route mismatch ${row.entry_id}`);
    return {
      schema: 'dr-registry-v1',
      entry_kind: 'sim',
      entry_id: row.entry_id,
      world: row.world,
      route_segment: truth.route_segment,
      blocking: truth.blocking,
      detection: 'sensed',
      pose_mode: row.pose_mode,
      recovery_behavior: row.behavior,
      outcome: row.outcome,
      blocker_passed: row.blocker_passed,
      blocker_pass_time_s: row.blocker_pass_time_s,
      blocker_contact_frames: row.blocker_contact_frames,
      completion: row.completion,
      contact_free: row.contact_free,
      time_s: row.time_s,
      stop_reason: null,
      seed: row.seed,
      replan_count: row.replan_count,
      sensed_vehicles: row.sensed_vehicles,
      confirm_status: row.confirm_status,
      source: row.source,
    };
  });
  const rows = [...truthRows, ...sensed];
  assert.equal(new Set(rows.map(row => row.entry_id)).size, 2560);
  return rows;
}

function outcomeCount(rows, outcome) {
  return rows.filter(row => row.outcome === outcome).length;
}

function renderSummary(rows) {
  const lines = [
    '# DR registry v2',
    '',
    '2026-11-15. Agent-built, computer-only integration of the sealed oracle (`detection: "truth"`) and sensed (`detection: "sensed"`) recovery studies. The 1,280 `DR-sim-*` v1 entries are preserved unchanged; 1,280 `RS-sim-*` entries are transformed deterministically from `recovery-sensed-v1` and reuse the matching v1 route and blocker geometry.',
    '',
    'Oracle and sensed runs are **distinct evidence streams**. Queries and statistics group by `(detection, recovery_behavior)` and never pool them into a single success rate. In particular, sensed `stall_stop` is a blind default-lane baseline, not the same planning semantics as oracle `stall_stop`; side-by-side counts are descriptive, not a controlled firmware comparison.',
    '',
    '## Counts by detection and behavior',
    '',
    '| detection | recovery_behavior | runs | recovered | recovered_contact | blocked | stopped | incomplete |',
    '|---|---|---:|---:|---:|---:|---:|---:|',
  ];
  for (const detection of ['truth', 'sensed']) for (const behavior of BEHAVIORS) {
    const selected = rows.filter(row => row.detection === detection && row.recovery_behavior === behavior);
    lines.push(`| ${detection} | ${behavior} | ${selected.length} | ${outcomeCount(selected, 'recovered')} | ${outcomeCount(selected, 'recovered_contact')} | ${outcomeCount(selected, 'blocked')} | ${outcomeCount(selected, 'stopped')} | ${outcomeCount(selected, 'incomplete')} |`);
  }
  lines.push('',
    '## Scenario side-by-side',
    '',
    'Each scenario has 160 runs per detection stream (4 behaviors x 2 pose modes x 20 seeds). "Passed" is `recovered + recovered_contact`.',
    '',
    '| scenario | truth passed | sensed passed | truth blocked | sensed blocked |',
    '|---|---:|---:|---:|---:|');
  for (const scenario of SCENARIOS) {
    const selected = rows.filter(row => idParts(row.entry_id, row.detection === 'truth' ? 'DR-sim-' : 'RS-sim-').scenario === scenario);
    const truth = selected.filter(row => row.detection === 'truth');
    const sensed = selected.filter(row => row.detection === 'sensed');
    lines.push(`| ${scenario} | ${truth.filter(passed).length}/160 | ${sensed.filter(passed).length}/160 | ${outcomeCount(truth, 'blocked')}/160 | ${outcomeCount(sensed, 'blocked')}/160 |`);
  }
  for (const detection of ['truth', 'sensed']) {
    const spanning = rows.filter(row => row.detection === detection && SPANNING.has(idParts(row.entry_id, detection === 'truth' ? 'DR-sim-' : 'RS-sim-').scenario));
    assert.equal(spanning.length, 640);
    assert.equal(spanning.filter(passed).length, 0);
    assert.equal(outcomeCount(spanning, 'blocked'), 640);
  }
  lines.push('',
    'The negative corridor-spanning result is preserved: **0/640 passed and 640/640 blocked in each detection stream**. Sensing did not make a corridor-spanning guide-size blocker passable. These synthetic outcomes are not hardware or physical-trial evidence.',
    '',
    'Owner physical observations are not copied into this package. They remain append-only in `derived/dr-registry-v1/physical-observations.json`. The robot and firmware have no read or write path to either registry; this package has no firmware access path.',
    '');
  return lines.join('\n');
}

function buildPackage(root = ROOT) {
  verifyUpstreamSeals(root);
  const truthRows = readJson(path.join(root, 'derived/dr-registry-v1/registry.json'));
  const sensedRows = readJson(path.join(root, 'derived/recovery-sensed-v1/rows.json'));
  const rows = buildRows(truthRows, sensedRows);
  const registryText = JSON.stringify(rows, null, 1) + '\n';
  const summaryText = renderSummary(rows);
  const inputHashes = Object.fromEntries(INPUT_FILES.map(file => [file, sha256(fs.readFileSync(path.join(root, file)))]));
  const manifest = {
    date: '2026-11-15',
    schema: 'dr-registry-v2',
    access: 'computer-only',
    note: 'Agent-built integration of distinct oracle and sensed synthetic evidence streams. Owner observations stay only in derived/dr-registry-v1/physical-observations.json. The robot and firmware have no read or write path to this registry; there is no firmware access path.',
    sim_entry_count: 2560,
    counts_by_detection: {truth: 1280, sensed: 1280},
    input_hashes: inputHashes,
    output_hashes: {'registry.json': sha256(registryText), 'summary.md': sha256(summaryText)},
  };
  return {rows, registryText, summaryText, manifest};
}

function main() {
  const built = buildPackage(ROOT);
  fs.mkdirSync(OUT_DIR, {recursive: true});
  fs.writeFileSync(path.join(OUT_DIR, 'registry.json'), built.registryText);
  fs.writeFileSync(path.join(OUT_DIR, 'summary.md'), built.summaryText);
  fs.writeFileSync(path.join(OUT_DIR, 'manifest.json'), JSON.stringify(built.manifest, null, 2) + '\n');
  console.log('Built derived/dr-registry-v2: 2560 entries (1280 truth + 1280 sensed).');
}

if (require.main === module) main();
module.exports = {buildRows, renderSummary, buildPackage, verifyUpstreamSeals};
