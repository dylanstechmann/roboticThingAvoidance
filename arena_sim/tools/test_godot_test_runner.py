"""The Godot test runner must fail when a test crashes, not only when an assertion fails.

Runs the real run_tests.gd and test_harness.gd in a throwaway project with tiny suites.
"""

from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
TESTS_DIR = TOOLS_DIR.parent / "project" / "tests"

# run_tests.gd frees the arena's procedural textures when it finishes.
ARENA_BUILDER_STUB = """class_name ArenaBuilder
extends RefCounted


static func clear_procedural_textures() -> void:
	pass
"""

PASSING = """extends RefCounted


func run(t: TestHarness) -> void:
	t.assert_true(true, "first")
	t.assert_true(true, "second")
"""

FAILING = PASSING.replace("t.assert_true(true, \"second\")", "t.assert_true(false, \"second\")")

# The call on null ends _test_a() before its assertion; _test_b() still runs.
CRASHING = """extends RefCounted


func run(t: TestHarness) -> void:
	_test_a(t)
	_test_b(t)


func _test_a(t: TestHarness) -> void:
	var missing: Variant = null
	missing.no_such_method()
	t.assert_true(false, "never reached")


func _test_b(t: TestHarness) -> void:
	t.assert_true(true, "still runs")
"""


def _godot_binary() -> str:
    found = subprocess.run(
        ["bash", str(TOOLS_DIR / "install_godot.sh"), "--print-bin"], capture_output=True, text=True, check=True
    )
    return found.stdout.strip().splitlines()[-1]


class GodotTestRunnerTests(unittest.TestCase):
    def run_suites(self, **suites: str) -> subprocess.CompletedProcess[str]:
        with tempfile.TemporaryDirectory(prefix="arena-runner-") as tmp:
            project = Path(tmp)
            tests = project / "tests"
            tests.mkdir()
            (project / "project.godot").write_text('config_version=5\n\n[application]\nconfig/name="runner test"\n')
            (project / "arena_builder.gd").write_text(ARENA_BUILDER_STUB)
            for name in ("run_tests.gd", "test_harness.gd"):
                shutil.copy(TESTS_DIR / name, tests / name)
            for name, source in suites.items():
                (tests / f"test_{name}.gd").write_text(source)
            scene = [_godot_binary(), "--headless", "--path", tmp]
            # The import registers class names such as TestHarness.
            subprocess.run([*scene, "--import", "--quit"], capture_output=True, text=True, timeout=180, check=True)
            return subprocess.run(
                [*scene, "--script", "res://tests/run_tests.gd"], capture_output=True, text=True, timeout=180
            )

    def test_passing_suites_exit_zero(self) -> None:
        res = self.run_suites(passing=PASSING)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("SUMMARY: 1/1 suites passed (2 assertions passed, 0 failed)", res.stdout)

    def test_a_failed_assertion_exits_nonzero(self) -> None:
        res = self.run_suites(failing=FAILING)
        self.assertEqual(res.returncode, 1, res.stdout + res.stderr)
        self.assertIn("FAIL: test_failing.gd (1 failed / 1 passed)", res.stderr)

    def test_a_crashed_test_fails_its_suite_and_names_the_error(self) -> None:
        res = self.run_suites(crashing=CRASHING, passing=PASSING)
        output = res.stdout + res.stderr
        self.assertEqual(res.returncode, 1, output)
        self.assertIn("FAIL: test_crashing.gd (1 failed / 1 passed)", output)
        self.assertIn("script error in _test_a (res://tests/test_crashing.gd:11)", output)
        self.assertIn("PASS: test_passing.gd (2 assertions)", output)
        self.assertIn("SUMMARY: 1/2 suites passed (3 assertions passed, 1 failed)", output)


if __name__ == "__main__":
    unittest.main()
