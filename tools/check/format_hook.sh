#!/usr/bin/env bash
# Claude Code PostToolUse hook: clang-format each C++ file the agent edits, so formatting is never
# a review comment. Quietly does nothing without clang-format (CI still checks it).
command -v clang-format >/dev/null || exit 0
file="$(python3 -c 'import json,sys; print(json.load(sys.stdin).get("tool_input",{}).get("file_path",""))')"
case "$file" in
  */src/main/include/commands/MayhemProject.h) exit 0 ;;  # generated, checked byte for byte
  */src/*.cpp|*/src/*.h) [[ -f "$file" ]] && clang-format -i "$file" ;;
esac
exit 0
