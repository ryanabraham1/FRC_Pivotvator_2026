#!/usr/bin/env bash
# Claude Code PostToolUse hook: clang-format each C++ file the agent edits, with the version CI runs
# (tools/verify.sh installs it under build/tools), so formatting is never a review comment.
cf="$(cd "$(dirname "$0")/../.." && pwd)/build/tools/clang-format/bin/clang-format"
[[ -x "$cf" ]] || exit 0
file="$(python3 -c 'import json,sys; print(json.load(sys.stdin).get("tool_input",{}).get("file_path",""))')"
case "$file" in
  */src/main/include/commands/MayhemProject.h) exit 0 ;;  # generated, checked byte for byte
  */src/*.cpp|*/src/*.h) [[ -f "$file" ]] && "$cf" -i "$file" ;;
esac
exit 0
