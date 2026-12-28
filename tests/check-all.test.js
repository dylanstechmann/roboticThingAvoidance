'use strict';
// Runs the real check-all.js in a throwaway repository with a few small test files.
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {execFileSync, spawnSync} = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');

const PASSING = "require('node:test').test('works', () => {});\n";

function checkAll(files) {
  const repo = fs.mkdtempSync(path.join(os.tmpdir(), 'check-all-test-'));
  // `node --test` sets this for its children, and a nested `node --test` would then do nothing.
  const env = {...process.env};
  delete env.NODE_TEST_CONTEXT;
  try {
    fs.mkdirSync(path.join(repo, 'tests'));
    fs.mkdirSync(path.join(repo, 'tools'));
    fs.copyFileSync(path.join(__dirname, '..', 'tools', 'check-all.js'), path.join(repo, 'tools', 'check-all.js'));
    for (const [name, text] of Object.entries(files)) fs.writeFileSync(path.join(repo, 'tests', name), text);
    const git = (...args) => execFileSync('git', ['-c', 'user.name=t', '-c', 'user.email=t@example.invalid', ...args], {cwd: repo, env});
    git('init', '--quiet');
    git('add', '--all');
    git('commit', '--quiet', '-m', 'x');
    const res = spawnSync(process.execPath, ['tools/check-all.js', '--no-verifiers', '--no-python'], {cwd: repo, env, encoding: 'utf8'});
    return {code: res.status, out: res.stdout + res.stderr};
  } finally {
    fs.rmSync(repo, {recursive: true, force: true});
  }
}

test('passing tests pass, and a failing test fails', () => {
  const good = checkAll({'good.test.js': PASSING});
  assert.equal(good.code, 0, good.out);
  assert.match(good.out, /node --test \(1 files\) +PASS .* 1 pass, 0 fail/);
  const bad = checkAll({'good.test.js': PASSING, 'bad.test.js': "require('node:test').test('breaks', () => { throw new Error('x'); });\n"});
  assert.equal(bad.code, 1, bad.out);
  assert.match(bad.out, /node --test \(2 files\) +FAIL/);
});

test('a test file that exits early does not count as passed', () => {
  // Node reports such a file as one passing test, although its failing test never ran.
  const {code, out} = checkAll({
    'good.test.js': PASSING,
    'early.test.js': "const {test} = require('node:test');\nprocess.exit(0);\ntest('would fail', () => { throw new Error('x'); });\n",
  });
  assert.equal(code, 1, out);
  assert.match(out, /NO-TESTS .*tests did not run in tests\/early\.test\.js/);
});
