#!/usr/bin/env python3
"""Repository rules that agents (and people) break, checked against the merge base.

Each rule is a correction we made once and do not want to make again. A rule only looks at what
this branch adds or removes relative to the base (new instances), so old code is cleaned up on its
own schedule. Every message says what to do instead, so whoever trips it fixes the cause rather
than working around the check.

    python3 tools/check/lint.py                 # against the merge base with main
    python3 tools/check/lint.py --base origin/main

Exit 1 on any error. Warnings are printed and do not fail.
Add a rule here (with a test in tools/check/test_lint.py) instead of another line in AGENTS.md.
"""

import argparse
import json
import os
import re
import subprocess
import sys
from typing import Dict, List, Optional, Set, Tuple

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
QUARANTINE = "tools/check/quarantine.txt"
GENERATED_HEADER = "src/main/include/commands/MayhemProject.h"
VENDORED_DIRS = ("src/main/include/mayhem/", "src/main/cpp/mayhem/")
TEST_DIR = "src/test/"
BEHAVIOR_PATHS = ("src/main/", "robot.mayhem.json", "src/main/deploy/")
PROOF_PATHS = (TEST_DIR, "tools/mayhem/scenarios.json")
# Disabled on purpose: tools that tools/verify.sh runs (--fuzz, --same-behavior), not checks.
TOOL_SUITES = ("FuzzTest", "BehaviorTrace")
TEST_DECL = re.compile(r"^\s*(?:TEST|TEST_F|TEST_P)\(\s*(\w+)\s*,\s*(\w+)\s*\)")
NUMBER = re.compile(r"-?\d+(?:\.\d+)?(?:e-?\d+)?")
HEDGE = re.compile(
    r"\b(just in case|in case it|workaround|work around|hack\w*|for some reason|not sure why|"
    r"band-?aid|quick fix|larger change|seems to fix)\b", re.I)
TIMER = re.compile(r"\bfrc::Timer\s+\w+|\.HasElapsed\(|\bfrc::Notifier\b|\bfrc::Wait\(|"
                   r"\bWaitCommand\b|\bsleep_for\b|\bsleep_until\b")
SIGNAL_RATE = re.compile(r"\bSetUpdateFrequency(ForAll)?\s*\(")
INCLUDE = re.compile(r'^\s*#\s*include\s+"([^"]+)"')
# Mayhem's "Go to state" (app/src/suite/core/review/livesim.ts, planToState) holds a button only
# when its input's name says so; otherwise it taps it.
HELD_NAME = re.compile(r"\bheld\b|\bwhile\b|\bhold", re.I)
ASSERTION = re.compile(r"\b(?:EXPECT|ASSERT)_(?:NEAR|LT|LE|GT|GE)\s*\(")


def git(*args: str, check: bool = True) -> str:
    out = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True)
    if check and out.returncode != 0:
        raise SystemExit("git %s failed: %s" % (" ".join(args), out.stderr.strip()))
    return out.stdout


def default_base() -> str:
    for ref in ("main", "origin/main"):
        mb = git("merge-base", ref, "HEAD", check=False).strip()
        if mb:
            return mb
    return "HEAD"


def resolve_base(ref: Optional[str]) -> str:
    """The commit this branch left ref at (so changes on ref since then are not counted)."""
    if not ref:
        return default_base()
    if ref == "HEAD":
        return ref
    return git("merge-base", ref, "HEAD", check=False).strip() or ref


class Diff:
    """What the working tree (committed or not, plus untracked files) changes relative to base."""

    def __init__(self, base: str, head: Optional[str] = None):
        """base..head, or base..working tree (with untracked files) when head is None."""
        self.base = base
        span = [base] if head is None else [base, head]
        names = git("diff", "--name-only", *span).split()
        untracked = [] if head else git("ls-files", "--others", "--exclude-standard").split()
        self.files: Set[str] = set(names) | set(untracked)
        self.untracked = set(untracked)
        self.added: Dict[str, List[Tuple[int, str]]] = {}
        self.removed: Dict[str, List[str]] = {}
        self.hunks: Dict[str, List[Tuple[List[str], List[str]]]] = {}
        self._parse(git("diff", "-U0", "--no-color", *span))
        for path in untracked:
            full = os.path.join(ROOT, path)
            if os.path.isfile(full) and path.endswith((".cpp", ".h", ".hpp", ".cc")):
                with open(full, errors="replace") as f:
                    lines = f.read().splitlines()
                self.added[path] = [(i + 1, l) for i, l in enumerate(lines)]

    def _parse(self, text: str) -> None:
        path = None
        line_no = 0
        minus: List[str] = []
        plus: List[str] = []

        def flush():
            if path and (minus or plus):
                self.hunks.setdefault(path, []).append((list(minus), list(plus)))
            minus.clear()
            plus.clear()

        for raw in text.splitlines():
            if raw.startswith("diff --git"):
                flush()
                path = None
            elif raw.startswith("--- "):
                path = None if raw[4:] == "/dev/null" else raw[6:]
            elif raw.startswith("+++ "):
                if raw[4:] != "/dev/null":
                    path = raw[6:]
            elif raw.startswith("@@"):
                flush()
                m = re.search(r"\+(\d+)", raw)
                line_no = int(m.group(1)) if m else 0
            elif path is None:
                continue
            elif raw.startswith("+"):
                self.added.setdefault(path, []).append((line_no, raw[1:]))
                plus.append(raw[1:])
                line_no += 1
            elif raw.startswith("-"):
                self.removed.setdefault(path, []).append(raw[1:])
                minus.append(raw[1:])
        flush()

    def touched(self, prefixes) -> List[str]:
        return sorted(f for f in self.files if f.startswith(prefixes) or f in prefixes)


def test_names_at(ref: Optional[str]) -> Set[str]:
    """Suite.Name of every TEST in src/test at ref (None: the working tree)."""
    names: Set[str] = set()
    if ref is None:
        for dirpath, _, files in os.walk(os.path.join(ROOT, TEST_DIR)):
            for name in files:
                with open(os.path.join(dirpath, name), errors="replace") as f:
                    names |= _decls(f.read())
    else:
        for path in git("ls-tree", "-r", "--name-only", ref, TEST_DIR).split():
            names |= _decls(git("show", "%s:%s" % (ref, path), check=False))
    return names


def _decls(text: str) -> Set[str]:
    out = set()
    for line in text.splitlines():
        m = TEST_DECL.match(line)
        if m:
            out.add("%s.%s" % (m.group(1), m.group(2).replace("DISABLED_", "")))
    return out


def quarantined() -> Set[str]:
    path = os.path.join(ROOT, QUARANTINE)
    if not os.path.exists(path):
        return set()
    out = set()
    with open(path) as f:
        for line in f:
            entry = line.split("#", 1)[0].strip()
            if entry:
                out.add(entry)
    return out


def commit_trailers(base: str, key: str) -> List[str]:
    log = git("log", "--format=%B", "%s..HEAD" % base, check=False)
    return [l.split(":", 1)[1].strip() for l in log.splitlines() if l.startswith(key + ":")]


COMMENT_LINE = re.compile(r"^\s*(//.*|/\*.*|\*.*|)$")


def comment_only(diff: "Diff", path: str) -> bool:
    if not path.endswith((".cpp", ".h", ".hpp", ".cc")):
        return False
    lines = [l for _, l in diff.added.get(path, [])] + diff.removed.get(path, [])
    return bool(lines) and all(COMMENT_LINE.match(l) for l in lines)


def work_units(base: str):
    """(label, Diff, excuses) for each commit since lint.py was added, then uncommitted work."""
    intro = git("log", "--diff-filter=A", "--format=%H", "-1", "--", "tools/check/lint.py",
                check=False).strip()
    if intro:
        for sha in reversed(git("rev-list", "%s..HEAD" % base, check=False).split()):
            if subprocess.run(["git", "merge-base", "--is-ancestor", intro, sha],
                              cwd=ROOT).returncode != 0:
                continue
            body = git("log", "-1", "--format=%B", sha)
            excuses = [l for l in body.splitlines() if l.startswith("No-Test:")]
            yield "Commit %s" % sha[:9], Diff(sha + "^", sha), excuses
    env = [os.environ["NO_TEST_REASON"]] if os.environ.get("NO_TEST_REASON") else []
    yield "The uncommitted work", Diff("HEAD"), env


def import_ban(path: str, header: str) -> Optional[str]:
    """Why robot-code file path may not include header, or None."""
    name = os.path.basename(path)
    layer = path.split("/")[3] if path.count("/") >= 4 else ""
    if header.startswith("sim/") and layer != "sim" and "Sim" not in name and name not in (
            "Robot.cpp", "RobotContainer.cpp", "Robot.h", "RobotContainer.h"):
        return ("the real robot must not depend on the simulator, and a fix that only works in the "
                "sim is not a fix. Put sim-only code behind the IO interface (a *IOSim class) or "
                "wire it in RobotContainer.")
    return None


def condition_keys(condition) -> Set[str]:
    """The input keys a transition's condition reads."""
    if isinstance(condition, dict):
        keys = {condition["key"]} if isinstance(condition.get("key"), str) else set()
        for c in condition.get("conditions", []):
            keys |= condition_keys(c)
        return keys
    return set()


def unheld_buttons(project: dict) -> List[Tuple[str, str, str]]:
    """(machine, key, name) of each "xPressed" input whose state is left on "xReleased" but whose
    name does not say it is held."""
    out = []
    for m in project.get("extensions", {}).get("machines", []):
        inputs = {i["key"]: i.get("name", "") for i in m.get("inputs", [])}
        read = set()
        for t in m.get("transitions", []):
            read |= condition_keys(t.get("condition"))
        for key in sorted(read):
            pressed = key[: -len("Released")] + "Pressed" if key.endswith("Released") else None
            if pressed in inputs and not HELD_NAME.search(inputs[pressed]):
                out.append((m.get("id", "?"), pressed, inputs[pressed]))
    return out


def run(base: str) -> Tuple[List[str], List[str]]:
    diff = Diff(base)
    errors: List[str] = []
    warnings: List[str] = []
    quarantine = quarantined()

    # T1: tests are not switched off to get a green run.
    for path, lines in diff.added.items():
        if not path.startswith(TEST_DIR):
            continue
        for no, line in lines:
            m = TEST_DECL.match(line)
            disabled = m and m.group(2).startswith("DISABLED_") and m.group(1) not in TOOL_SUITES
            if disabled or "GTEST_SKIP" in line:
                name = "%s.%s" % (m.group(1), m.group(2)) if m else line.strip()
                if not any(q in name for q in quarantine):
                    errors.append(
                        "%s:%d: [test-disabled] %s turns a test off. Fix the code so the test "
                        "passes. If the test is wrong, fix the test. If it really has to stay off, "
                        "add it to %s with the reason and the date, so it is reviewed."
                        % (path, no, name, QUARANTINE))

    # T2: tests are not deleted to get a green run.
    gone = test_names_at(base) - test_names_at(None)
    for name in sorted(gone):
        errors.append(
            "[test-deleted] %s exists on the base and not here. If the behavior it checks was "
            "removed on purpose, say so in a commit trailer 'Removes-Test: %s <why>'. If it was "
            "failing, fix the code instead." % (name, name))
    allowed = {t.split()[0] for t in commit_trailers(base, "Removes-Test") if t}
    errors = [e for e in errors if not any(
        e.startswith("[test-deleted] %s " % a) for a in allowed)]

    # T3: tests run on stepped sim time, not the wall clock.
    for path, lines in diff.added.items():
        if not path.startswith(TEST_DIR) or path.endswith("RobotHarness.h"):
            continue
        for no, line in lines:
            if "sleep_for" in line or "sleep_until" in line:
                errors.append(
                    "%s:%d: [test-wall-clock] A test sleeps on the wall clock. RobotHarness steps "
                    "simulated time: use harness.Step()/StepFor(), or StepWallClock() only for "
                    "Phoenix's own device sim. Sleeping makes the test slow and flaky." % (path, no))

    # T4: widened assertion bounds get a second look.
    for path, hunks in diff.hunks.items():
        if not path.startswith(TEST_DIR):
            continue
        for minus, plus in hunks:
            for old, new in zip(minus, plus):
                if not ASSERTION.search(old) or NUMBER.sub("#", old) != NUMBER.sub("#", new):
                    continue
                if NUMBER.findall(old) != NUMBER.findall(new):
                    warnings.append(
                        "%s: [test-loosened] An assertion's numbers changed:\n    - %s\n    + %s\n"
                        "  If the new number is right, put the physical reason in the commit "
                        "message. If it only makes the test pass, fix the code."
                        % (path, old.strip(), new.strip()))

    # Escapes for the rules below: a commit trailer "Lint-Allow: <rule> <why>", or
    # LINT_ALLOW="<rule> <why>" for uncommitted work. Both are visible in review.
    allow = " ".join(commit_trailers(base, "Lint-Allow") + [os.environ.get("LINT_ALLOW", "")])

    def flag(rule: str, text: str) -> None:
        if rule not in allow.split():
            errors.append(text + " (If it really is right: Lint-Allow: %s <why>.)" % rule)

    for path, lines in diff.added.items():
        if not path.startswith("src/") or path.startswith(VENDORED_DIRS) or path == GENERATED_HEADER:
            continue
        robot_code = path.startswith("src/main/")
        for no, line in lines:
            # Q1: a comment that excuses a workaround ("quick fixes considered harmful").
            comment = line.split("//", 1)[1] if "//" in line else (
                line.strip() if line.strip().startswith(("*", "/*")) else "")
            if comment and HEDGE.search(comment):
                flag("hedge-comment",
                     "%s:%d: [hedge-comment] This comment excuses a workaround (%r). Agents copy "
                     "workarounds and the comment that excuses them. Fix the cause instead. If a "
                     "real constraint is behind it, encode it as a test or a check and delete the "
                     "comment." % (path, no, HEDGE.search(comment).group(0)))
            # Q2: a time delay in robot code standing in for a measured condition.
            if robot_code and TIMER.search(line):
                flag("timer",
                     "%s:%d: [timer] '%s' waits on time instead of on what the robot measures. "
                     "Make the transition wait for the condition the delay stands in for (a "
                     "sensor, AtPosition(), a piece seen), as the Mayhem machines do. If it really "
                     "is a duration (score for 0.3 s), put it in robot.mayhem.json where the "
                     "review shows it." % (path, no, TIMER.search(line).group(0)))
            # Q3: a status signal's rate is set where it is registered for the loop's refresh.
            if robot_code and SIGNAL_RATE.search(line) and not path.endswith(
                    ("utils/PhoenixUtil.cpp", "utils/PhoenixUtil.h")):
                flag("signal-rate",
                     "%s:%d: [signal-rate] Set a status signal's rate with "
                     "phoenix_util::RegisterSignals(rate, {...}), which also refreshes it each "
                     "loop. A rate set on its own is easy to forget for one signal, and "
                     "OptimizeBusUtilization() then turns that signal off on the robot (the sim "
                     "does not show it)." % (path, no))
            # I1: robot code stays independent of the simulator.
            inc = INCLUDE.match(line)
            if robot_code and inc:
                why = import_ban(path, inc.group(1))
                if why:
                    flag("import", "%s:%d: [import] %s may not include \"%s\": %s"
                         % (path, no, path, inc.group(1), why))

    # M1: a button held to stay in a state is named as held, or the States panel taps it.
    try:
        with open(os.path.join(ROOT, "robot.mayhem.json")) as f:
            project = json.load(f)
    except (OSError, ValueError):
        project = {}
    for machine, key, name in unheld_buttons(project):
        flag("held-input",
             "robot.mayhem.json: [held-input] %s's input %s (%r) is left on its release, but its "
             "name does not say it is held, so Mayhem's Go to state taps it and the state exits "
             "at once. Name it as held, e.g. 'Left trigger held (coral station intake)'."
             % (machine, key, name))

    # B1: a behavior change comes with proof that it was needed, in the same piece of work: each
    # commit made since this rule was added, and the uncommitted work. (Older commits are exempt.)
    for unit, unit_diff, excuses in work_units(base):
        behavior = [f for f in unit_diff.touched(BEHAVIOR_PATHS)
                    if f != GENERATED_HEADER and not f.startswith(VENDORED_DIRS)
                    and not comment_only(unit_diff, f)]
        # Proof is a new or renamed TEST, or a scenario: editing a line in an old test is not.
        proof = any(TEST_DECL.match(l) for path in unit_diff.touched((TEST_DIR,))
                    for _, l in unit_diff.added.get(path, []))
        proof = proof or bool(unit_diff.touched(("tools/mayhem/scenarios.json",)))
        if behavior and not proof and not excuses:
            errors.append(
                "[no-test] %s changes robot behavior (%s) but no test or scenario. Write a test "
                "in src/test/cpp that fails without the change, then make it pass "
                "(tools/verify.sh --red-green proves it). If it is tuning that existing tests "
                "already cover, or no test can show it, commit with a trailer 'No-Test: <why, and "
                "which tests cover it>'."
                % (unit, ", ".join(behavior[:4] + (["..."] if len(behavior) > 4 else []))))

    return errors, warnings


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default=None, help="ref to compare against (default: merge base with main)")
    args = ap.parse_args()
    base = resolve_base(args.base)
    errors, warnings = run(base)
    for w in warnings:
        print("warning: " + w)
    for e in errors:
        print("error: " + e)
    if errors:
        print("lint: %d error(s) against %s" % (len(errors), base[:12]))
        return 1
    print("lint: ok against %s%s" % (base[:12], " (%d warning(s))" % len(warnings) if warnings else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
