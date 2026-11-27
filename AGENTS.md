# Working on this repo (agents)

Done means `tools/verify.sh` passes. It runs the repo rules, formatting, the Mayhem export check,
the build and every test, and prints what to fix. In Claude Code a Stop hook runs it and keeps you
working until it passes (`.claude/settings.json`, `tools/check/stop_gate.py`).

The loop for any change to robot behavior:

1. **Red.** Write a test in `src/test/cpp` (or a scenario in `tools/mayhem/scenarios.json`) that
   shows the bug or the missing behavior. Run it (`tools/verify.sh --filter 'Suite.Name*'`) and
   watch it fail for the reason you expect.
2. **Green.** Change the code until it passes. Change the code, not the test.
3. **Prove it.** `tools/verify.sh --red-green` builds the base with your tests and fails if a new
   test already passed there (it did not reproduce anything).
   A refactor (nothing should behave differently) has no red test: run
   `tools/verify.sh --same-behavior` instead, which fails on the first loop where the robot
   does anything differently from the base (every auto, both alliances, a teleop session).
4. **Behavior.** Commit, then run Mayhem `verify_change` (base `main`; `refactor: true` for a
   refactor). It runs the behavior diff, the state-machine model check and the sim proof, and
   says what blocks review.

To hunt for bugs nobody wrote a test for: `tools/verify.sh --fuzz 200` drives the robot randomly
and checks its safety promises every loop. Turn a finding into a named test before fixing it.

When the user corrects you, or you catch the same mistake twice, add a rule to
`tools/check/lint.py` with a test in `tools/check/test_lint.py`. Do not add a paragraph here. Rule
messages say what to do instead, so read them and fix the cause.

Judgment calls the checks can't make:

- If a test fails and it isn't related to your task, tell the user. Don't fix it quietly, and
  don't add it to `tools/check/quarantine.txt` without asking.
- Only change a test's number (tolerance, time, position) when the physics says the old number was
  wrong. Give the reason in the commit message.
