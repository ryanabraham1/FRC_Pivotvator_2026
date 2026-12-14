#!/usr/bin/env python3
"""Tests for tools/check/lint.py: each rule fires on the mistake and stays quiet on the fix.

    python3 tools/check/test_lint.py
"""

import json
import os
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lint  # noqa: E402

ARM_TEST = """#include <gtest/gtest.h>
TEST(ArmTest, Reaches) {
  EXPECT_NEAR(angle, 1.0, 0.01);
}
"""


class LintTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.root = self.dir.name
        self.old_root = lint.ROOT
        lint.ROOT = self.root
        os.environ.pop("NO_TEST_REASON", None)
        self.git("init", "-q", "-b", "main")
        self.git("config", "user.email", "t@example.com")
        self.git("config", "user.name", "t")
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST)
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 1; }\n")
        self.write("robot.mayhem.json", "{}\n")
        self.write(lint.GENERATED_HEADER, "// generated\n")
        self.write("tools/check/lint.py", "# the rules start applying to commits after this one\n")
        self.commit("base")
        self.base = self.git("rev-parse", "HEAD").strip()

    def tearDown(self):
        lint.ROOT = self.old_root
        self.dir.cleanup()

    def git(self, *args):
        return subprocess.run(["git", *args], cwd=self.root, capture_output=True, text=True,
                              check=True).stdout

    def write(self, path, text):
        full = os.path.join(self.root, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "w") as f:
            f.write(text)

    def commit(self, msg):
        self.git("add", "-A")
        self.git("commit", "-q", "-m", msg)

    def rules(self):
        errors, warnings = lint.run(self.base)
        tags = lambda xs: sorted({x.split("[", 1)[1].split("]", 1)[0] for x in xs})
        return tags(errors), tags(warnings)

    def test_clean_branch_passes(self):
        self.assertEqual(self.rules(), ([], []))

    def test_behavior_change_needs_a_test(self):
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 2; }\n")
        self.assertEqual(self.rules()[0], ["no-test"])
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST + "TEST(ArmTest, ReturnsTwo) {}\n")
        self.assertEqual(self.rules()[0], [])

    def test_editing_an_old_test_is_not_proof(self):
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 2; }\n")
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST.replace("1.0", "2.0"))
        self.assertIn("no-test", self.rules()[0])

    def test_a_scenario_is_proof(self):
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 2; }\n")
        self.write("tools/mayhem/scenarios.json", "[]\n")
        self.assertEqual(self.rules()[0], [])

    def test_signal_rates_go_through_register_signals(self):
        os.environ["NO_TEST_REASON"] = "signal setup"
        self.write("src/main/cpp/Arm.cpp", "void Arm() { BaseStatusSignal::SetUpdateFrequencyForAll(100_Hz, a); }\n")
        self.assertEqual(self.rules()[0], ["signal-rate"])
        self.write("src/main/cpp/Arm.cpp", "void Arm() { phoenix_util::RegisterSignals(100_Hz, {&a}); }\n")
        self.assertEqual(self.rules()[0], [])
        del os.environ["NO_TEST_REASON"]

    def test_a_button_held_for_a_state_is_named_held(self):
        machine = {"id": "Superstructure", "inputs": [
            {"key": "stationPressed", "name": "Left trigger pressed (coral station intake)"},
            {"key": "stationReleased", "name": "Left trigger released"}],
            "transitions": [{"from": "INTAKE", "to": "STOW", "condition": {"kind": "any", "conditions": [
                {"kind": "signal", "key": "hasCoral"}, {"kind": "signal", "key": "stationReleased"}]}}]}
        project = {"extensions": {"machines": [machine]}}
        self.write("robot.mayhem.json", json.dumps(project))
        self.commit("names")
        self.assertIn("held-input", self.rules()[0])
        machine["inputs"][0]["name"] = "Left trigger held (coral station intake)"
        self.write("robot.mayhem.json", json.dumps(project))
        self.commit("held")
        self.assertNotIn("held-input", self.rules()[0])

    def test_tool_suites_may_be_disabled(self):
        self.write("src/test/cpp/BehaviorTrace.cpp", "TEST(BehaviorTrace, DISABLED_EveryAuto) {}\n")
        self.assertEqual(self.rules()[0], [])
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST + "TEST(ArmTest, DISABLED_Off) {}\n")
        self.assertEqual(self.rules()[0], ["test-disabled"])

    def test_no_test_trailer_or_env_excuses_it(self):
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 2; }\n")
        os.environ["NO_TEST_REASON"] = "log wording"
        self.assertEqual(self.rules()[0], [])
        del os.environ["NO_TEST_REASON"]
        self.commit("tweak\n\nNo-Test: log message wording only")
        self.assertEqual(self.rules()[0], [])

    def test_each_commit_needs_its_own_test(self):
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST + "TEST(ArmTest, ReturnsTwo) {}\n")
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 2; }\n")
        self.commit("fix with test")
        self.assertEqual(self.rules()[0], [])
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 3; }\n")
        self.commit("untested tweak")
        errors = lint.run(self.base)[0]
        self.assertEqual(len(errors), 1)
        self.assertIn("Commit ", errors[0])

    def test_untested_uncommitted_work_is_caught_on_a_tested_branch(self):
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST + "TEST(ArmTest, ReturnsTwo) {}\n")
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 2; }\n")
        self.commit("fix with test")
        self.write("src/main/cpp/Arm.cpp", "int Arm() { return 3; }\n")
        errors = lint.run(self.base)[0]
        self.assertEqual(len(errors), 1)
        self.assertIn("uncommitted", errors[0])

    def test_comment_only_change_needs_no_test(self):
        self.write("src/main/cpp/Arm.cpp", "// the arm\nint Arm() { return 1; }\n")
        self.assertEqual(self.rules()[0], [])

    def test_disabling_a_test_is_an_error_unless_quarantined(self):
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST.replace("Reaches", "DISABLED_Reaches"))
        self.assertEqual(self.rules()[0], ["test-disabled"])
        self.write(lint.QUARANTINE, "ArmTest.DISABLED_Reaches  # flaky on CI, 2026-11-26\n")
        self.assertEqual(self.rules()[0], [])

    def test_gtest_skip_is_an_error(self):
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST.replace("{\n", "{\n  GTEST_SKIP();\n", 1))
        self.assertIn("test-disabled", self.rules()[0])

    def test_deleting_a_test_is_an_error_unless_explained(self):
        self.write("src/test/cpp/ArmTest.cpp", "#include <gtest/gtest.h>\n")
        self.assertEqual(self.rules()[0], ["test-deleted"])
        self.commit("drop\n\nRemoves-Test: ArmTest.Reaches the arm was removed")
        self.assertEqual(self.rules()[0], [])

    def test_deleting_a_whole_test_file_is_caught(self):
        os.remove(os.path.join(self.root, "src/test/cpp/ArmTest.cpp"))
        self.assertEqual(self.rules()[0], ["test-deleted"])

    def test_wall_clock_sleep_in_a_test_is_an_error(self):
        self.write("src/test/cpp/New.cpp", "TEST(A, B) { std::this_thread::sleep_for(1s); }\n")
        self.assertEqual(self.rules()[0], ["test-wall-clock"])

    def test_widening_a_tolerance_warns(self):
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST.replace("0.01", "0.5"))
        self.assertEqual(self.rules(), ([], ["test-loosened"]))

    def with_test(self):
        self.write("src/test/cpp/ArmTest.cpp", ARM_TEST + "TEST(ArmTest, New) {}\n")

    def test_a_comment_excusing_a_workaround_is_an_error(self):
        self.with_test()
        self.write("src/main/cpp/Arm.cpp",
                   "int Arm() {\n  // release later, in case it comes back\n  return 2;\n}\n")
        self.assertEqual(self.rules()[0], ["hedge-comment"])

    def test_plain_comments_are_fine(self):
        self.with_test()
        self.write("src/main/cpp/Arm.cpp", "// Gravity feedforward from the CAD masses.\nint Arm();\n")
        self.assertEqual(self.rules()[0], [])

    def test_a_timer_in_robot_code_is_an_error_unless_allowed(self):
        self.with_test()
        self.write("src/main/cpp/Arm.cpp", "void F() { if (m_timer.HasElapsed(0.3_s)) {} }\n")
        self.assertEqual(self.rules()[0], ["timer"])
        os.environ["LINT_ALLOW"] = "timer rules give 0.5 s"
        try:
            self.assertEqual(self.rules()[0], [])
        finally:
            del os.environ["LINT_ALLOW"]

    def test_robot_code_may_not_include_the_simulator(self):
        self.with_test()
        self.write("src/main/cpp/subsystems/arm/Joint.cpp", '#include "sim/PhysicsWorld.h"\n')
        self.assertEqual(self.rules()[0], ["import"])

    def test_sim_io_and_the_composition_root_may_include_the_simulator(self):
        self.with_test()
        self.write("src/main/cpp/subsystems/arm/JointIOSim.cpp", '#include "sim/PhysicsWorld.h"\n')
        self.write("src/main/cpp/RobotContainer.cpp", '#include "sim/PhysicsWorld.h"\n')
        self.assertEqual(self.rules()[0], [])


if __name__ == "__main__":
    unittest.main()
