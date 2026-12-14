#!/usr/bin/env python3
"""One command that says whether this branch is done: lint, format, Mayhem export, build, tests.

    tools/verify.sh                    # everything
    tools/verify.sh --fast             # lint + format only (seconds)
    tools/verify.sh --filter 'Arm*'    # only matching tests (gtest filter)
    tools/verify.sh --red-green        # also prove every new test fails on the base
    tools/verify.sh --same-behavior    # also prove the robot behaves exactly as on the base
    tools/verify.sh --fuzz 200         # also fuzz with a random driver; fails on NEW findings

The output is short on purpose: what failed and what to do next. The full log is in
build/verify/last.log and the machine-readable result in build/verify/last.json.

--red-green builds the base commit in build/verify/base-tree with this branch's src/test copied
over it and runs only the tests this branch adds. A new test that already passes on the base does
not show the change was needed (it does not reproduce the bug), so it fails verification.

--same-behavior is for refactors: it runs BehaviorTrace (every loop of every auto on both alliances
and of a scripted teleop session) on the base and on this branch, and fails on the first loop
where the robot does anything differently.
"""

import argparse
import json
import os
import platform
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lint  # noqa: E402

ROOT = lint.ROOT
OUT = os.path.join(ROOT, "build", "verify")
LOG = os.path.join(OUT, "last.log")


def log(text: str) -> None:
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(text if text.endswith("\n") else text + "\n")


def sh(cmd: List[str], cwd: str = ROOT, env: Optional[Dict[str, str]] = None) -> Tuple[int, str]:
    log("$ " + " ".join(cmd))
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, encoding="utf-8",
                       errors="replace", env={**os.environ, **(env or {})})
    out = p.stdout + p.stderr
    log(out)
    return p.returncode, out


def platform_name() -> str:
    if platform.system() == "Darwin":
        return "osxuniversal"
    if platform.system() == "Linux":
        return "linuxx86-64" if platform.machine() in ("x86_64", "AMD64") else "linuxarm64"
    return "windowsx86-64"


WINDOWS = platform.system() == "Windows"


def build_tests(tree: str) -> Tuple[Optional[str], str]:
    plat = platform_name()
    task = "installFrcUserProgramTest%sReleaseGoogleTestExe" % (plat[0].upper() + plat[1:])
    # VERIFY_GRADLE_WORKERS caps Gradle's parallel compiles (a machine shared with other builds).
    workers = os.environ.get("VERIFY_GRADLE_WORKERS")
    code, out = sh([os.path.join(tree, "gradlew.bat" if WINDOWS else "gradlew"), "-q", task,
                    *(["--max-workers=" + workers] if workers else [])], cwd=tree)
    # (On Windows the install puts the exe and its DLLs in lib/, next to a .bat launcher.)
    exe = os.path.join(tree, "build", "install", "frcUserProgramTest", plat, "release",
                       *(["lib", "frcUserProgramTest.exe"] if WINDOWS else ["frcUserProgramTest"]))
    if code != 0 or not os.path.exists(exe):
        return None, compile_errors(out)
    if platform.system() == "Darwin":
        # A relink in place leaves a stale code signature, and macOS then kills the binary the
        # moment it starts (exit 137, no output). Re-sign it ad hoc.
        sh(["codesign", "-f", "-s", "-", os.path.join(os.path.dirname(exe), "lib",
                                                     "frcUserProgramTest")])
    return exe, ""


def compile_errors(out: str) -> str:
    lines = [l for l in out.splitlines() if " error: " in l or l.startswith("error:")]
    return "\n".join(lines[:15]) or "\n".join(out.splitlines()[-25:])


def run_tests(exe: str, filt: str, tag: str, cwd: str = ROOT) -> Dict[str, Tuple[bool, str]]:
    """Runs the gtest binary; returns {Suite.Name/param: (passed, first failure message)}."""
    xml = os.path.join(OUT, "%s.xml" % tag)
    if os.path.exists(xml):
        os.remove(xml)
    sh([exe, "--gtest_filter=" + filt, "--gtest_output=xml:" + xml], cwd=cwd)
    results: Dict[str, Tuple[bool, str]] = {}
    if not os.path.exists(xml):
        return {"<test binary crashed>": (False, "no results written; see build/verify/last.log")}
    for case in ET.parse(xml).getroot().iter("testcase"):
        if case.get("status") == "notrun" or case.get("result") == "skipped":
            continue
        name = "%s.%s" % (case.get("classname"), case.get("name"))
        failure = case.find("failure")
        msg = ""
        if failure is not None:
            msg = (failure.get("message") or failure.text or "").strip().splitlines()
            msg = "\n      ".join(msg[:6])
        results[name] = (failure is None, msg)
    return results


def matches(decl: str, key: str) -> bool:
    """Whether gtest result key (Prefix/Suite.Name/Param) is an instance of TEST(Suite, Name)."""
    suite, name = decl.split(".", 1)
    key_suite, _, key_name = key.partition(".")
    return key_suite.split("/")[-1] == suite and key_name.split("/")[0] == name


def is_quarantined(name: str, quarantine) -> bool:
    return any(q in name for q in quarantine)


def checkout_base(base: str) -> Tuple[Optional[str], str]:
    """build/verify/base-tree at the base commit, clean. Kept between runs (its build/ is ignored
    by git), so rebuilds are incremental. Returns (tree, "") or (None, why)."""
    tree = os.path.join(OUT, "base-tree")
    if os.path.exists(os.path.join(tree, ".git")):
        code, out = sh(["git", "checkout", "-q", "-f", "--detach", base], cwd=tree)
        if code == 0:
            sh(["git", "clean", "-q", "-fd"], cwd=tree)
    else:
        shutil.rmtree(tree, ignore_errors=True)
        sh(["git", "worktree", "prune"])
        code, out = sh(["git", "worktree", "add", "--detach", tree, base])
    return (tree, "") if code == 0 else (None, out.strip())


TRACE_TEST = "src/test/cpp/BehaviorTrace.cpp"
TRACE_COLUMNS = ["run", "loop", "x", "y", "yaw", "|", "pivot", "extension", "wrist", "|",
                 "estimate x", "estimate y", "|", "goal", "arm phase", "rollers", "coral", "algae",
                 "points"]


def behavior_trace(exe: str, cwd: str, out_path: str) -> Optional[str]:
    """Runs BehaviorTrace (every auto, both alliances, and a teleop session) into out_path."""
    if os.path.exists(out_path):
        os.remove(out_path)
    code, out = sh([exe, "--gtest_also_run_disabled_tests", "--gtest_filter=BehaviorTrace.*"],
                   cwd=cwd, env={"BEHAVIOR_TRACE_OUT": out_path, "ROBOT_LOG_DIR": "none"})
    if code != 0 or not os.path.exists(out_path):
        return "the trace run failed (see build/verify/last.log)"
    return None


def same_behavior(base: str, head_exe: str) -> List[str]:
    """Diffs the robot's per-loop behavior trace on the base and on this branch."""
    tree, err = checkout_base(base)
    if tree is None:
        return ["[same-behavior] Could not check out the base: " + err]
    # The same tracer on both sides (the base may not have it, or have an older one).
    shutil.copy2(os.path.join(ROOT, TRACE_TEST), os.path.join(tree, TRACE_TEST))
    base_exe, err = build_tests(tree)
    if base_exe is None:
        return ["[same-behavior] The tracer does not compile on the base (it uses an API this "
                "branch changed). Keep BehaviorTrace.cpp to what both sides have:\n  " + err]
    head_trace = os.path.join(OUT, "trace-head.txt")
    base_trace = os.path.join(OUT, "trace-base.txt")
    for exe, cwd, path in ((head_exe, ROOT, head_trace), (base_exe, tree, base_trace)):
        why = behavior_trace(exe, cwd, path)
        if why:
            return ["[same-behavior] %s: %s" % ("this branch" if cwd == ROOT else "the base", why)]
    with open(base_trace) as f:
        before = f.read().splitlines()
    with open(head_trace) as f:
        after = f.read().splitlines()
    for i, (b, a) in enumerate(zip(before, after)):
        if a != b:
            bs, as_ = b.split(), a.split()
            # Run names have spaces; columns are counted from the end.
            cols = TRACE_COLUMNS[2:]
            changed = [cols[-1 - k] for k in range(min(len(cols), len(bs), len(as_)))
                       if bs[-1 - k] != as_[-1 - k]]
            return ["[same-behavior] The robot behaves differently from %s, first at trace line %d "
                    "(%s):\n    base: %s\n    here: %s\n  Full traces: %s, %s. If the change is "
                    "meant to change behavior, it is not a refactor: give it a test or scenario."
                    % (base[:12], i + 1, ", ".join(reversed(changed)) or "the run", b, a,
                       os.path.relpath(base_trace, ROOT), os.path.relpath(head_trace, ROOT))]
    if len(before) != len(after):
        return ["[same-behavior] The traces have different lengths (base %d lines, here %d)."
                % (len(before), len(after))]
    print("same-behavior: identical to %s (%d loops traced)" % (base[:12], len(after)))
    return []


def red_green(base: str, head_results: Dict[str, Tuple[bool, str]]) -> List[str]:
    new = sorted(lint.test_names_at(None) - lint.test_names_at(base))
    if not new:
        return ["[red-green] This branch adds no tests, so nothing shows the change was needed. "
                "Add a test that fails on the base."]
    tree, err = checkout_base(base)
    if tree is None:
        return ["[red-green] Could not check out the base: " + err]

    # Onto the base's own tests, copy only what the new tests need: the files that declare them,
    # files this branch adds, and changed test headers (harness helpers). Other changed test files
    # stay at the base, so their use of new code does not stop the base from compiling.
    changed = lint.Diff(base).touched((lint.TEST_DIR,))
    overlay = []
    for path in changed:
        full = os.path.join(ROOT, path)
        if not os.path.isfile(full):
            continue
        with open(full, errors="replace") as f:
            declares_new = bool(lint._decls(f.read()) & set(new))
        is_new = not lint.git("ls-tree", base, path).strip()
        if declares_new or is_new or path.endswith((".h", ".hpp")):
            overlay.append(path)
            os.makedirs(os.path.dirname(os.path.join(tree, path)), exist_ok=True)
            shutil.copy2(full, os.path.join(tree, path))
    log("red-green overlay: " + ", ".join(overlay))

    exe, err = build_tests(tree)
    problems = []
    if exe is None:
        print("red-green: the new tests do not compile on the base (they use code this "
              "branch adds), so they are red there. Check these are the errors you expect:\n  "
              + err.replace(tree + "/", "").replace("\n", "\n  "))
    else:
        filt = ":".join("*%s*" % n for n in new)
        base_results = run_tests(exe, filt, "base", cwd=tree)
        for n in new:
            ran = {k: v for k, v in base_results.items() if matches(n, k)}
            if ran and all(ok for ok, _ in ran.values()):
                problems.append(
                    "[red-green] %s already passes on the base (%s), so it does not show "
                    "what this branch fixes. Make it check the behavior that was wrong "
                    "before." % (n, base[:12]))
            else:
                print("red-green: %s fails on the base, as it should" % n)
    for n in new:
        ran = {k: v for k, v in head_results.items() if matches(n, k)}
        if ran and not all(ok for ok, _ in ran.values()):
            problems.append("[red-green] %s fails on this branch: make it pass." % n)
    return problems


CLANG_FORMAT_VERSION = "18.1.3"  # what CI's ubuntu-24.04 runs; other versions format differently


def clang_format() -> Optional[str]:
    """clang-format at CI's version: $CLANG_FORMAT, else a pip install under build/tools."""
    if os.environ.get("CLANG_FORMAT"):
        return os.environ["CLANG_FORMAT"]
    venv = os.path.join(ROOT, "build", "tools", "clang-format")
    bindir = os.path.join(venv, "Scripts" if WINDOWS else "bin")
    exe = os.path.join(bindir, "clang-format" + (".exe" if WINDOWS else ""))
    if not os.path.exists(exe):
        sh([sys.executable, "-m", "venv", venv])
        sh([os.path.join(bindir, "python"), "-m", "pip", "install", "-q",
            "clang-format==" + CLANG_FORMAT_VERSION])
    return exe if os.path.exists(exe) else None


def model_check(notes: List[str]) -> List[str]:
    """Mayhem's model check of the state machines; only problems this branch adds fail."""
    mayhem_dir = os.environ.get("MAYHEM_DIR", os.path.join(ROOT, "build", "mayhem-tools"))
    cli = os.path.join(mayhem_dir, "scripts", "mayhem.mjs")
    if not os.path.exists(cli):
        notes.append("model check skipped: no Mayhem checkout (run tools/mayhem/export.sh --check)")
        return []
    code, out = sh(["node", cli, "check", ROOT, "--base", "main", "--json"])
    try:
        result = json.loads(out[out.index("{"):])
    except ValueError:
        notes.append("model check skipped: this Mayhem has no 'check' yet. Use the Mayhem "
                     "check_machines tool, or set MAYHEM_DIR to a newer checkout.")
        return []
    for p in result.get("existing", []):
        notes.append("model check (already on main): %s" % p.get("text", p.get("id")))
    return ["[model-check] %s: %s%s. Replay it as a scenario that fails, then fix the transition "
            "in robot.mayhem.json." % (p.get("machine"), p.get("text", p.get("id")),
                                       " with inputs %s" % json.dumps(p["inputs"]) if p.get("inputs") else "")
            for p in result.get("new", [])]


FUZZ_KNOWN = "tools/check/fuzz-known.txt"


def fuzz(exe: str, seeds: int, seconds: int) -> List[str]:
    """Runs the random-driver fuzz test; writes build/verify/fuzz-report.md; returns NEW findings."""
    import re
    xml = os.path.join(OUT, "fuzz.xml")
    if os.path.exists(xml):
        os.remove(xml)
    sh([exe, "--gtest_also_run_disabled_tests", "--gtest_filter=FuzzTest.DISABLED_*",
        "--gtest_output=xml:" + xml], env={"FUZZ_SEEDS": str(seeds), "FUZZ_SECONDS": str(seconds)})
    if not os.path.exists(xml):
        return ["[fuzz] The fuzz run crashed; see build/verify/last.log"]
    findings: Dict[str, List[Tuple[str, str]]] = {}
    for failure in ET.parse(xml).getroot().iter("failure"):
        text = failure.get("message") or failure.text or ""
        m = re.search(r"Seed (\d+): \[([\w-]+)\] (.*)", text)
        if m:
            findings.setdefault(m.group(2), []).append((m.group(1), m.group(3).strip()))
    known = {l.split("#", 1)[0].strip() for l in open(os.path.join(ROOT, FUZZ_KNOWN))
             if l.split("#", 1)[0].strip()} if os.path.exists(os.path.join(ROOT, FUZZ_KNOWN)) else set()
    head = lint.git("rev-parse", "--short", "HEAD").strip()
    total = sum(len(v) for v in findings.values())
    new = sorted(k for k in findings if k not in known)
    lines = ["# Fuzz report", "",
             "Fuzzed %s (plus uncommitted work) with %d seeds of %d s of random driving. "
             "%d failing seeds in %d kinds. NEW: %d kinds. KNOWN (%s): %d kinds."
             % (head, seeds, seconds, total, len(findings), len(new), FUZZ_KNOWN,
                len(findings) - len(new)), ""]
    for kind in new + sorted(k for k in findings if k in known):
        runs = findings[kind]
        lines += ["## %s %s (%d seeds)" % ("NEW" if kind in new else "KNOWN", kind, len(runs)), "",
                  "First: seed %s: %s" % runs[0], "",
                  "Seeds: " + ", ".join(seed for seed, _ in runs), "",
                  "Replay: `FUZZ_SEED=%s FUZZ_SECONDS=%d %s --gtest_also_run_disabled_tests "
                  "--gtest_filter='FuzzTest.*'`" % (runs[0][0], seconds, os.path.relpath(exe, ROOT)),
                  ""]
    with open(os.path.join(OUT, "fuzz-report.md"), "w") as f:
        f.write("\n".join(lines))
    print("fuzz: %d failing seeds of %d; report: build/verify/fuzz-report.md" % (total, seeds))
    for kind in sorted(k for k in findings if k in known):
        print("fuzz: known: %s (%d seeds)" % (kind, len(findings[kind])))
    return ["[fuzz] NEW finding %s, e.g. seed %s: %s. Replay it, write a named test from the "
            "inputs that matter, and fix the robot (or, if it is not a bug, change the property "
            "in FuzzTest.cpp and say why)." % (k, findings[k][0][0], findings[k][0][1]) for k in new]


def lock_file(f, wait: bool) -> bool:
    """An exclusive lock on open file f (released when the process exits). False if taken and
    not waiting."""
    if WINDOWS:
        import msvcrt
        while True:
            try:
                msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
                return True
            except OSError:
                if not wait:
                    return False
                time.sleep(1)
    import fcntl
    try:
        fcntl.flock(f, fcntl.LOCK_EX | (0 if wait else fcntl.LOCK_NB))
        return True
    except OSError:
        return False


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--fast", action="store_true", help="lint and format only")
    ap.add_argument("--filter", default="*", help="gtest filter")
    ap.add_argument("--red-green", action="store_true")
    ap.add_argument("--same-behavior", action="store_true",
                    help="refactor: the per-loop behavior trace must match the base exactly")
    ap.add_argument("--base", default=None)
    ap.add_argument("--fuzz", type=int, default=0, metavar="SEEDS",
                    help="also run the random-driver fuzz test with this many seeds")
    ap.add_argument("--fuzz-seconds", type=int, default=30)
    args = ap.parse_args()

    os.makedirs(OUT, exist_ok=True)
    # One run per checkout at a time: two would relink the test binary under each other (macOS
    # kills a running binary that changes) and share build/verify/base-tree.
    lock = open(os.path.join(OUT, ".lock"), "w")
    if not lock_file(lock, wait=False):
        print("verify: another run in this checkout is going; waiting for it")
        lock_file(lock, wait=True)
    open(LOG, "w", encoding="utf-8").close()
    base = lint.resolve_base(args.base)
    started = time.time()
    problems: List[str] = []
    notes: List[str] = []

    errors, warnings = lint.run(base)
    problems += errors
    notes += warnings

    diff = lint.Diff(base)
    # Every C++ file, as CI checks them, with the clang-format version CI runs.
    cpp = sorted(os.path.relpath(os.path.join(d, f), ROOT)
                 for d, _, files in os.walk(os.path.join(ROOT, "src")) for f in files
                 if f.endswith((".cpp", ".h")))
    cpp = [f for f in cpp if f != lint.GENERATED_HEADER]
    cf = clang_format()
    if cf is None:
        notes.append("formatting not checked: could not install clang-format %s (pip). CI "
                     "checks it." % CLANG_FORMAT_VERSION)
    else:
        code, out = sh([cf, "--dry-run", "--Werror", *cpp])
        if code != 0:
            bad = sorted({l.split(":")[0] for l in out.splitlines() if ": error:" in l})
            problems.append("[format] Not clang-formatted: %s. Run: %s -i %s"
                            % (", ".join(bad), os.path.relpath(cf, ROOT), " ".join(bad)))

    mayhem_inputs = {"robot.mayhem.json", lint.GENERATED_HEADER, "docs/mayhem/vendor-snapshot.json"}
    if not args.fast and (diff.files & mayhem_inputs or diff.touched(lint.VENDORED_DIRS)):
        code, out = sh(["bash", os.path.join(ROOT, "tools", "mayhem", "export.sh"), "--check"])
        if code != 0:
            problems.append("[mayhem] robot.mayhem.json, the generated header and the vendored "
                            "headers disagree. Run tools/mayhem/export.sh.\n  "
                            + "\n  ".join(out.strip().splitlines()[-8:]))

    if not args.fast and diff.touched(("robot.mayhem.json", "tools/mayhem/machines.json")):
        problems += model_check(notes)

    results: Dict[str, Tuple[bool, str]] = {}
    quarantine = lint.quarantined()
    if not args.fast:
        exe, err = build_tests(ROOT)
        if exe is None:
            problems.append("[build] The test binary does not compile:\n  " + err.replace("\n", "\n  "))
        else:
            results = run_tests(exe, args.filter, "head")
            failed = [n for n, (ok, _) in results.items() if not ok]
            for n in failed:
                msg = results[n][1]
                if is_quarantined(n, quarantine):
                    notes.append("%s fails, and is quarantined in %s" % (n, lint.QUARANTINE))
                    continue
                alone = run_tests(exe, n, "alone") if len(results) > 1 else {}
                if alone and all(ok for ok, _ in alone.values()):
                    problems.append(
                        "[test-order] %s fails in the full run but passes alone: an earlier test "
                        "leaves state behind (sim clock, NetworkTables, statics) or this test "
                        "depends on it. Find what leaks; do not loosen the test.\n      %s"
                        % (n, msg))
                else:
                    problems.append("[test] %s\n      %s" % (n, msg))
            for q in sorted(quarantine):
                hits = [ok for n, (ok, _) in results.items() if q in n]
                if hits and all(hits):
                    notes.append("%s passes now: take it out of %s" % (q, lint.QUARANTINE))
            if args.red_green:
                problems += red_green(base, results)
            if args.same_behavior:
                problems += same_behavior(base, exe)
            if args.fuzz:
                problems += fuzz(exe, args.fuzz, args.fuzz_seconds)

    passed = sum(1 for ok, _ in results.values() if ok)
    summary = {
        "ok": not problems,
        "base": base,
        "problems": problems,
        "notes": notes,
        "tests_run": len(results),
        "tests_passed": passed,
        "seconds": round(time.time() - started, 1),
    }
    with open(os.path.join(OUT, "last.json"), "w") as f:
        json.dump(summary, f, indent=2)

    for n in notes:
        print("note: " + n)
    for p in problems:
        print("FAIL " + p)
    tests = " %d/%d tests passed," % (passed, len(results)) if results else ""
    print("verify: %s,%s %.0f s (log: build/verify/last.log)"
          % ("ok" if not problems else "%d problem(s)" % len(problems), tests, summary["seconds"]))
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
