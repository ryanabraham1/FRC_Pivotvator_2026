#!/usr/bin/env bash
# Is this branch done? Lint, format, Mayhem export, build and tests in one command.
# See tools/check/verify.py for the options (--fast, --filter, --red-green, --base).
exec python3 "$(cd "$(dirname "$0")" && pwd)/check/verify.py" "$@"
