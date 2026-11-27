#!/usr/bin/env python3
"""Claude Code Stop hook: the agent does not finish a turn while tools/verify.sh fails.

When the code changed since the last green run, this runs tools/verify.sh and, on failure, sends
the problems back to the agent as the reason it cannot stop yet, so it keeps fixing them. When the
uncommitted work changes robot code and adds tests, it also runs --red-green against HEAD, which
proves the new tests fail without the change.

It gives up after MAX_BLOCKS tries in a row and tells the user instead of looping forever.
Set VERIFY_GATE=off to turn it off for a session.
"""

import hashlib
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lint  # noqa: E402

ROOT = lint.ROOT
OUT = os.path.join(ROOT, "build", "verify")
MAX_BLOCKS = 4
CODE_PATHS = ("src/", "robot.mayhem.json", "tools/check/", "tools/mayhem/", "build.gradle",
              "vendordeps/")


def fingerprint() -> str:
    h = hashlib.sha256()
    h.update(lint.git("rev-parse", "HEAD").encode())
    h.update(lint.git("diff", "HEAD", "--", *CODE_PATHS).encode())
    for path in sorted(lint.git("ls-files", "--others", "--exclude-standard", "--",
                                *CODE_PATHS).split()):
        h.update(path.encode())
        with open(os.path.join(ROOT, path), "rb") as f:
            h.update(f.read())
    return h.hexdigest()


def read(path: str) -> str:
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ""


def write(path: str, text: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)


def main() -> int:
    if os.environ.get("VERIFY_GATE") == "off":
        return 0
    try:
        event = json.load(sys.stdin)
    except ValueError:
        event = {}
    session = "".join(c for c in str(event.get("session_id", "default")) if c.isalnum() or c == "-")
    blocks_file = os.path.join(OUT, "stop-blocks-%s" % session)
    stamp = os.path.join(OUT, "green.stamp")

    base = lint.default_base()
    if not lint.Diff(base).touched(CODE_PATHS):
        return 0  # nothing on this branch touches code
    fp = fingerprint()
    if read(stamp) == fp:
        return 0  # verified green already, nothing changed since

    uncommitted = lint.Diff("HEAD")
    new_tests = lint.test_names_at(None) - lint.test_names_at("HEAD")
    behavior = [f for f in uncommitted.touched(lint.BEHAVIOR_PATHS) if f != lint.GENERATED_HEADER]
    cmd = [sys.executable, os.path.join(ROOT, "tools", "check", "verify.py")]
    if new_tests and behavior:
        cmd += ["--red-green", "--base", "HEAD"]
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    report = (p.stdout + p.stderr).strip()

    if p.returncode == 0:
        write(stamp, fp)
        write(blocks_file, "0")
        return 0

    blocks = int(read(blocks_file) or 0) + 1
    if blocks > MAX_BLOCKS:
        write(blocks_file, "0")
        print(json.dumps({"systemMessage":
                          "tools/verify.sh still fails after %d fix attempts. The agent is "
                          "stopping so you can look:\n%s" % (MAX_BLOCKS, report[-3000:])}))
        return 0
    write(blocks_file, str(blocks))
    print(json.dumps({
        "decision": "block",
        "reason": "tools/verify.sh fails (attempt %d of %d), so this work is not done yet. Fix the "
                  "cause of each problem below. Do not weaken, skip or delete tests to get green, "
                  "and do not stop until verify passes. If a failure is outside this task and was "
                  "already there, say so to the user and quarantine nothing without asking.\n\n%s"
                  % (blocks, MAX_BLOCKS, report[-6000:]),
    }))
    return 0


if __name__ == "__main__":
    sys.exit(main())
