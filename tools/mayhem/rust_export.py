#!/usr/bin/env python3
"""Generate crates/mayhem-project/src/lib.rs from robot.mayhem.json: the Rust twin of
src/main/include/commands/MayhemProject.h (Mayhem's C++ exporter, export-cpp.ts).

    python3 tools/mayhem/rust_export.py          # write crates/mayhem-project/src/lib.rs
    python3 tools/mayhem/rust_export.py --check  # exit 1 if lib.rs is stale

Same data as the C++ header, item for item: field size, start pose, every routine (nodes with
resolved constraints, markers, during actions, look-ahead `next`/`intermediate`, transitions and
their guards, signal keys, preview), the Autonomous manifest, and every extensions.machines graph
with its typed API. The numbers follow the exporter's rules (resolveNodeConstraints, autoNext,
isIntermediate, cppIdentifiers, canonical manifest JSON in ~2000-byte parts, JavaScript number
formatting), so `cargo test -p mayhem-project` can compare every value with the header.

One exception: the path previews. The exporter computes them with Mayhem's TypeScript path
simulator (runtime.ts simulate(), path mode), which is not ported; this script copies them from
MayhemProject.h, which `tools/mayhem/export.sh --check` keeps current in CI. So after editing
robot.mayhem.json run tools/mayhem/export.sh first, then this script. The script refuses a header
whose routines do not match the project (stale header).

Python 3 standard library only.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "robot.mayhem.json"
HEADER = ROOT / "src/main/include/commands/MayhemProject.h"
OUT = ROOT / "crates/mayhem-project/src/lib.rs"
REGENERATE = "python3 tools/mayhem/rust_export.py"
AUTONOMOUS_MACHINE = "Autonomous"

# export-cpp.ts CPP_KEYWORDS / CPP_MACROS / GENERATED_NAMES.
CPP_KEYWORDS = set(
    (
        "alignas alignof and and_eq asm auto bitand bitor bool break case catch char char8_t char16_t "
        "char32_t class compl concept const consteval constexpr constinit const_cast continue co_await "
        "co_return co_yield decltype default delete do double dynamic_cast else enum explicit export "
        "extern false float for friend goto if inline int long mutable namespace new noexcept not not_eq "
        "nullptr operator or or_eq private protected public register reinterpret_cast requires return "
        "short signed sizeof static static_assert static_cast struct switch template this thread_local "
        "throw true try typedef typeid typename union unsigned using virtual void volatile wchar_t while "
        "xor xor_eq std mayhem"
    ).split(" ")
)
CPP_MACROS = {"NULL", "EOF", "INFINITY", "NAN", "errno", "assert", "stdin", "stdout", "stderr"}
GENERATED_NAMES = {"startPose", "fieldLength", "fieldWidth", "routines", "machines", "autonomous"}
RUST_KEYWORDS = set(
    (
        "as break const continue crate else enum extern false fn for if impl in let loop match mod move "
        "mut pub ref return self Self static struct super trait true type unsafe use where while async "
        "await dyn abstract become box do final macro override priv typeof unsized virtual yield try gen"
    ).split(" ")
)
# Root items of the generated crate a machine alias must not shadow.
RUST_GENERATED_NAMES = {"autonomous", "generated", "mayhem", "std", "core", "alloc"}

# model.ts DEFAULT_CONSTRAINTS + PATH_DEFAULTS, in the C++ Constraints order.
DEFAULT_CONSTRAINTS = {
    "maxVelocity": 4.5,
    "maxAcceleration": 12,
    "maxAngularVelocity": (720 * math.pi) / 180,
    "maxAngularAcceleration": (1500 * math.pi) / 180,
    "translationKp": 5,
    "rotationKp": 3,
    "handoffRadius": 0.45,
    "crossTrackKp": 2,
    "minVelocity": 0,
    "anticipateSpeedCaps": False,
    "stopDeceleration": 0,
    "stopLag": 0,
}
CONSTRAINT_FIELDS = [
    ("maxVelocity", "max_velocity"),
    ("maxAcceleration", "max_acceleration"),
    ("maxAngularVelocity", "max_angular_velocity"),
    ("maxAngularAcceleration", "max_angular_acceleration"),
    ("translationKp", "translation_kp"),
    ("rotationKp", "rotation_kp"),
    ("handoffRadius", "handoff_radius"),
    ("crossTrackKp", "cross_track_kp"),
    ("minVelocity", "min_velocity"),
    ("anticipateSpeedCaps", "anticipate_speed_caps"),
    ("stopDeceleration", "stop_deceleration"),
    ("stopLag", "stop_lag"),
]


class ExportError(Exception):
    pass


# ---------------------------------------------------------------------------------------------
# JavaScript semantics the exporter relies on
# ---------------------------------------------------------------------------------------------


def is_number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def js_num(v) -> str:
    """`${v}` / JSON.stringify for a JavaScript number (ECMAScript Number::toString)."""
    if not is_number(v):
        raise ExportError(f"expected a number, got {v!r}")
    if isinstance(v, int):
        v = float(v) if abs(v) < 2**53 else v
        if isinstance(v, int):
            raise ExportError(f"integer {v} is not exactly representable")
    if math.isnan(v):
        return "NaN"
    if math.isinf(v):
        return "Infinity" if v > 0 else "-Infinity"
    if v == 0:
        return "0"  # also -0
    sign = "-" if v < 0 else ""
    text = repr(abs(v))  # shortest round-trip digits, like JavaScript
    mantissa, _, exponent = text.partition("e")
    whole, _, fraction = mantissa.partition(".")
    if fraction == "0":
        fraction = ""
    digits = whole + fraction
    n = len(whole) + (int(exponent) if exponent else 0)
    stripped = digits.lstrip("0")
    n -= len(digits) - len(stripped)
    digits = stripped.rstrip("0")
    k = len(digits)
    if k <= n <= 21:
        out = digits + "0" * (n - k)
    elif 0 < n <= 21:
        out = digits[:n] + "." + digits[n:]
    elif -6 < n <= 0:
        out = "0." + "0" * (-n) + digits
    else:
        e = n - 1
        exp = ("+" if e >= 0 else "-") + str(abs(e))
        out = digits[0] + ("." + digits[1:] if k > 1 else "") + "e" + exp
    return sign + out


def js_template(v) -> str:
    """`${v}` for the JSON values the exporter interpolates (numbers and booleans)."""
    if isinstance(v, bool):
        return "true" if v else "false"
    return js_num(v)


def js_sort_key(key: str):
    return key.encode("utf-16-be")


def canonical_json(value) -> str:
    """export-cpp.ts canonicalJson: JSON.stringify with object keys sorted."""
    if value is None:
        return "null"
    if isinstance(value, bool):
        return "true" if value else "false"
    if is_number(value):
        text = js_num(value)
        return "null" if text in ("NaN", "Infinity", "-Infinity") else text
    if isinstance(value, str):
        return json.dumps(value, ensure_ascii=False)
    if isinstance(value, list):
        return "[" + ",".join(canonical_json(v) for v in value) + "]"
    if isinstance(value, dict):
        keys = sorted(value.keys(), key=js_sort_key)
        # JavaScript objects list integer-like keys first, ascending.
        index = [k for k in keys if re.fullmatch(r"0|[1-9][0-9]*", k) and int(k) < 2**32 - 1]
        rest = [k for k in keys if k not in index]
        ordered = sorted(index, key=int) + rest
        return "{" + ",".join(json.dumps(k, ensure_ascii=False) + ":" + canonical_json(value[k]) for k in ordered) + "}"
    raise ExportError(f"cannot serialize {value!r}")


def manifest_parts(machine) -> list[str]:
    """A manifest as ~2 KB parts, split exactly where the C++ exporter splits it."""
    parts, part, size = [], "", 0
    for ch in canonical_json(machine):
        part += ch
        size += len(ch.encode("utf-8"))
        if size >= 2000:
            parts.append(part)
            part, size = "", 0
    if part:
        parts.append(part)
    return parts


def cpp_quoted(text: str) -> str:
    """export-cpp.ts quoted(): UTF-8 bytes, octal escapes outside printable ASCII."""
    out = []
    for c in text.encode("utf-8"):
        if c == 34:
            out.append('\\"')
        elif c == 92:
            out.append("\\\\")
        elif 32 <= c < 127:
            out.append(chr(c))
        else:
            out.append("\\" + format(c, "o").zfill(3))
    return '"' + "".join(out) + '"'


def cpp_identifiers(names: list[str]) -> list[str]:
    """export-cpp.ts cppIdentifiers."""
    used: set[str] = set()
    out = []
    for name in names:
        ident = re.sub(r"__+", "_", re.sub(r"[^A-Za-z0-9_]", "_", name))
        if not re.match(r"[A-Za-z]", ident):
            ident = "k" + ident
        if ident in CPP_KEYWORDS or ident in CPP_MACROS:
            ident += "_"
        unique, k = ident, 2
        while unique in used:
            unique = f"{ident}_{k}"
            k += 1
        used.add(unique)
        out.append(unique)
    return out


# ---------------------------------------------------------------------------------------------
# model.ts / runtime.ts rules
# ---------------------------------------------------------------------------------------------


def resolve_constraints(*layers) -> dict:
    out = dict(DEFAULT_CONSTRAINTS)
    for layer in layers:
        for key, value in (layer or {}).items():
            out[key] = value  # JSON has no `undefined`; null would not compile in C++ either
    return out


def resolve_node_constraints(project, routine, node) -> dict:
    inherited = resolve_constraints(project["robot"].get("constraints"), routine.get("constraints"))
    auto = node.get("generatedConstraints")
    layer = None
    if auto is not None:
        layer = dict(auto)
        if "maxVelocity" in auto:
            layer["maxVelocity"] = min(inherited["maxVelocity"], auto["maxVelocity"])
    return resolve_constraints(inherited, layer, node.get("constraints"))


def positive(v) -> bool:
    return is_number(v) and v > 0


def auto_next(routine, node):
    """runtime.ts autoNext: the pose step reached through a single unconditional exit."""
    goal = node.get("goal")
    if node["kind"] != "pose" or (goal and goal.get("stop")):
        return None
    out = [t for t in routine["transitions"] if t["from"] == node["id"] and not t.get("interrupt")]
    if len(out) != 1 or out[0]["condition"]["kind"] != "always":
        return None
    nxt = next((n for n in routine["nodes"] if n["id"] == out[0]["to"]), None)
    return nxt if nxt is not None and nxt["kind"] == "pose" and nxt.get("goal") else None


def is_intermediate(routine, node) -> bool:
    goal = node.get("goal")
    return (
        node["kind"] == "pose"
        and bool(goal)
        and not goal.get("stop")
        and (auto_next(routine, node) is not None or positive(goal.get("handoffRadius")))
    )


def condition_signals(c) -> list[str]:
    kind = c["kind"]
    if kind == "signal":
        return [c["key"]]
    if kind == "not":
        return condition_signals(c["condition"])
    if kind == "always":
        return []
    return [k for sub in c["conditions"] for k in condition_signals(sub)]


def autonomous_manifest(project):
    routines = project["routines"]
    if not routines:
        return None
    states: dict[str, dict] = {}
    for r in routines:
        for n in r["nodes"]:
            if n["id"] not in states:
                state = {"id": n["id"], "name": n.get("name") or n["id"]}
                if n.get("description"):
                    state["description"] = n["description"]
                if n.get("source"):
                    state["source"] = n["source"]
                states[n["id"]] = state
    return {
        "format": "mayhem-machine",
        "version": 1,
        "id": AUTONOMOUS_MACHINE,
        "name": AUTONOMOUS_MACHINE,
        "initial": routines[0]["initial"],
        "states": list(states.values()),
        "transitions": [{**t, "id": f"{r['id']}/{t['id']}"} for r in routines for t in r["transitions"]],
        "inputs": project["signals"],
    }


def project_machines(project) -> list[dict]:
    machines = (project.get("extensions") or {}).get("machines")
    if machines is None:
        return []
    if not isinstance(machines, list):
        raise ExportError("extensions.machines must be an array of mayhem-machine manifests.")
    seen = set()
    for i, m in enumerate(machines):
        if not isinstance(m, dict) or m.get("format") != "mayhem-machine" or m.get("version") != 1:
            raise ExportError(f"extensions.machines[{i}] is not a mayhem-machine manifest")
        if m["id"] in seen or m["id"] == AUTONOMOUS_MACHINE:
            raise ExportError(f"extensions.machines[{i}]: machine ID {m['id']} is not unique.")
        seen.add(m["id"])
    return machines


# ---------------------------------------------------------------------------------------------
# Rust spelling
# ---------------------------------------------------------------------------------------------


def rs_f64(v) -> str:
    """A Rust f64 literal with the value the C++ header's `${v}` parses to."""
    text = js_num(v)
    if text == "NaN":
        return "f64::NAN"
    if text in ("Infinity", "-Infinity"):
        return ("-" if text[0] == "-" else "") + "f64::INFINITY"
    if "." not in text and "e" not in text:
        text += ".0"
    return text


def rs_bool(v) -> str:
    return "true" if v else "false"


def rs_str(text: str) -> str:
    out = ['"']
    for ch in text:
        if ch == '"':
            out.append('\\"')
        elif ch == "\\":
            out.append("\\\\")
        elif ch == "\n":
            out.append("\\n")
        elif ch == "\r":
            out.append("\\r")
        elif ch == "\t":
            out.append("\\t")
        elif ord(ch) < 32 or ord(ch) == 127 or ch in "\u2028\u2029":
            out.append("\\u{%x}" % ord(ch))
        else:
            out.append(ch)
    out.append('"')
    return "".join(out)


def rs_comment(text: str) -> str:
    return re.sub(r"[\r\n\u2028\u2029]+", " ", text)


def rs_value(v) -> str:
    """mayhem::SignalValue{...} of a JSON value (its own type, as the C++ `literal` does)."""
    if isinstance(v, bool):
        return f"SignalValue::Bool({rs_bool(v)})"
    if is_number(v):
        return f"SignalValue::Number({rs_f64(v)})"
    if isinstance(v, str):
        return f"SignalValue::Str({rs_str(v)})"
    raise ExportError(f"unsupported signal value {v!r}")


def value_type(v) -> str:
    if isinstance(v, bool):
        return "boolean"
    if is_number(v):
        return "number"
    if isinstance(v, str):
        return "string"
    raise ExportError(f"unsupported value {v!r}")


def rs_op(op: str) -> str:
    return "CompareOp::" + ("Eq" if op == "eq" else "Gt" if op == "gt" else "Lt")


def rs_expression(c, h: str = "h") -> str:
    """export-cpp.ts expression(): an Option<bool> over the signals of `h`."""
    kind = c["kind"]
    if kind == "always":
        return "Some(true)"
    if kind == "signal":
        return f"compare({h}.signal({rs_str(c['key'])}), {rs_op(c['op'])}, {rs_value(c['value'])})"
    if kind == "not":
        return f"not({rs_expression(c['condition'], h)})"
    if kind in ("all", "any"):
        return f"{kind}(&[{', '.join(rs_expression(x, h) for x in c['conditions'])}])"
    raise ExportError(f"unknown condition kind {kind!r}")


def rs_guard_body(c, h: str = "h") -> str:
    # `std::optional<bool>{true}.value_or(false)` is `true`; written plainly for clippy.
    if c["kind"] == "always":
        return "true"
    return f"{rs_expression(c, h)}.unwrap_or(false)"


def snake(name: str) -> str:
    s = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", name)
    s = re.sub(r"([A-Z]+)([A-Z][a-z])", r"\1_\2", s)
    return re.sub(r"__+", "_", s.lower())


def upper_camel(name: str) -> str:
    out = []
    for part in name.split("_"):
        if not part:
            continue
        if not any(ch.islower() for ch in part):
            out.append(part[0].upper() + part[1:].lower())
        else:
            out.append(part[0].upper() + part[1:])
    return "".join(out) or "State"


def unique_names(names: list[str], fix) -> list[str]:
    used: set[str] = set()
    out = []
    for name in names:
        name = fix(name)
        unique, k = name, 2
        while unique in used:
            unique = f"{name}_{k}" if "_" in name or name.islower() else f"{name}{k}"
            k += 1
        used.add(unique)
        out.append(unique)
    return out


def field_names(keys: list[str]) -> list[str]:
    """Inputs field names: the C++ field name (cppIdentifiers) in snake_case."""

    def fix(ident: str) -> str:
        name = snake(ident)
        if not re.match(r"[a-z]", name):
            name = "k" + name
        return name + "_" if name in RUST_KEYWORDS else name

    return unique_names(cpp_identifiers(keys), fix)


def variant_names(ids: list[str]) -> list[str]:
    """State variants: the C++ enumerator (cppIdentifiers) in UpperCamelCase."""

    def fix(ident: str) -> str:
        name = upper_camel(ident)
        return name + "State" if name in RUST_KEYWORDS else name

    return unique_names(cpp_identifiers(ids), fix)


# ---------------------------------------------------------------------------------------------
# Previews from the C++ header
# ---------------------------------------------------------------------------------------------


def header_previews(header: str, project) -> list[list[tuple[str, str, str]]]:
    blocks = re.split(r"^namespace (routine_\d+) \{$", header, flags=re.M)
    by_name = {blocks[i]: blocks[i + 1] for i in range(1, len(blocks) - 1, 2)}
    previews = []
    for ri, r in enumerate(project["routines"]):
        block = by_name.get(f"routine_{ri}")
        stale = f"{HEADER.relative_to(ROOT)} does not match robot.mayhem.json (run tools/mayhem/export.sh first)"
        if block is None:
            raise ExportError(f"{stale}: no routine_{ri}")
        name = re.search(r"^inline constexpr std::string_view name = (.*);$", block, re.M)
        if not name or name.group(1) != cpp_quoted(r["name"]):
            raise ExportError(f"{stale}: routine_{ri} is not {r['name']!r}")
        nodes = re.search(r"^inline constexpr std::array<mayhem::AutoNode,(\d+)> nodes", block, re.M)
        if not nodes or int(nodes.group(1)) != len(r["nodes"]):
            raise ExportError(f"{stale}: routine_{ri} node count differs")
        match = re.search(r"^inline constexpr std::array<mayhem::Pose,(\d+)> preview = (?:\{\{(.*?)^\}\};|\{\};)$", block, re.M | re.S)
        if not match:
            raise ExportError(f"{stale}: routine_{ri} has no preview")
        poses = re.findall(r"\{([^{},]+),([^{},]+),([^{},]+)\}", match.group(2) or "")
        if len(poses) != int(match.group(1)):
            raise ExportError(f"routine_{ri} preview: expected {match.group(1)} poses, found {len(poses)}")
        previews.append(poses)
    if f"namespace routine_{len(project['routines'])} {{" in header:
        raise ExportError("MayhemProject.h has more routines than robot.mayhem.json (run tools/mayhem/export.sh first)")
    return previews


def rs_cpp_number(text: str) -> str:
    """A number as the C++ header spells it, as a Rust f64 literal with the same value."""
    if not re.fullmatch(r"-?[0-9]+(\.[0-9]+)?(e[+-]?[0-9]+)?", text):
        raise ExportError(f"unexpected preview number {text!r}")
    return rs_f64(float(text))


# ---------------------------------------------------------------------------------------------
# Rust output
# ---------------------------------------------------------------------------------------------


def rs_pose(p) -> str:
    return f"Pose {{ x: {rs_f64(p['x'])}, y: {rs_f64(p['y'])}, heading: {rs_f64(p['heading'])} }}"


def rs_marker(m) -> str:
    if m.get("kind") == "rotation":
        fields = [
            "kind: MarkerKind::Rotation",
            f"t: {rs_f64(m['t'])}",
            f"heading: {rs_f64(m['heading'])}",
            'key: ""',
            f"profiled: {js_template(nullish(m.get('profiled'), True))}",
            "trigger: MarkerTrigger::Progress",
            "distance: 0.0",
            "x: 0.0",
            "y: 0.0",
            "hold: false",
        ]
    else:
        trigger, distance, x, y = "Progress", 0, 0, 0
        if "distance" in m:
            at = m.get("at")
            trigger = "PointDistance" if at else "GoalDistance"
            distance = m["distance"]
            x = at.get("x", 0) if at else 0
            y = at.get("y", 0) if at else 0
        fields = [
            "kind: MarkerKind::Event",
            f"t: {rs_f64(m['t'])}",
            "heading: 0.0",
            f"key: {rs_str(m['key'])}",
            "profiled: true",
            f"trigger: MarkerTrigger::{trigger}",
            f"distance: {rs_f64(distance)}",
            f"x: {rs_f64(x)}",
            f"y: {rs_f64(y)}",
            f"hold: {rs_bool(m.get('hold'))}",
        ]
    return "PathMarker { " + ", ".join(fields) + " }"


HEADING_MODES = {"pointAt": "PointAt", "motion": "Motion", "free": "Free"}
NODE_KINDS = {"pose": "Pose", "finish": "Finish", "custom": "Custom"}


def nullish(v, default):
    return default if v is None else v


def rs_goal(g, markers: str) -> str:
    if not g:
        return "Goal::DEFAULT"
    return (
        "Goal { "
        f"pose: Pose {{ x: {rs_f64(g['x'])}, y: {rs_f64(g['y'])}, heading: {rs_f64(g['heading'])} }}, "
        f"translation_tolerance: {rs_f64(g['translationTolerance'])}, "
        f"rotation_tolerance: {rs_f64(g['rotationTolerance'])}, "
        f"velocity_tolerance: {rs_f64(g['velocityTolerance'])}, "
        f"settle_time: {rs_f64(g['settleTime'])}, "
        f"handoff_radius: {rs_f64(g['handoffRadius'])}, "
        f"heading_mode: HeadingMode::{HEADING_MODES.get(g.get('headingMode'), 'Fixed')}, "
        f"aim_x: {rs_f64(nullish(g.get('aimX'), 0))}, "
        f"aim_y: {rs_f64(nullish(g.get('aimY'), 0))}, "
        f"stop: {rs_bool(g.get('stop'))}, "
        f"projected_handoff: {js_template(nullish(g.get('projectedHandoff'), False))}, "
        f"profiled: {js_template(nullish(g.get('profiled'), True))}, "
        f"markers: Cow::Borrowed({markers}), "
        f"heading_offset: {rs_f64(nullish(g.get('headingOffset'), 0))} "
        "}"
    )


def rs_constraints(c) -> str:
    fields = []
    for key, name in CONSTRAINT_FIELDS:
        value = c[key]
        fields.append(f"{name}: {js_template(value) if isinstance(value, bool) else rs_f64(value)}")
    return "Constraints { " + ", ".join(fields) + " }"


def routine_items(project, routine, ri: int, preview) -> list[str]:
    r = routine
    start = r.get("start") or project["robot"]["start"]
    signal_keys = list(dict.fromkeys(k for t in r["transitions"] for k in condition_signals(t["condition"])))
    out = [
        f"/// Routine {ri}: {rs_comment(r['name'])} (`{rs_comment(r['id'])}`).",
        f"pub mod routine_{ri} {{",
        "    use super::*;",
        "    /// Chooser label.",
        f"    pub const NAME: &str = {rs_str(r['name'])};",
        "    /// Blue-origin start pose.",
        f"    pub const START_POSE: Pose = {rs_pose(start)};",
    ]
    for i, t in enumerate(r["transitions"]):
        body = rs_guard_body(t["condition"])
        param = "h" if "h." in body else "_h"
        out.append(f"    /// `{rs_comment(t['id'])}`: {rs_comment(t['from'])} -> {rs_comment(t['to'])}.")
        out.append(f"    pub fn guard_{i}({param}: &dyn RobotHooks) -> bool {{ {body} }}")
    for i, n in enumerate(r["nodes"]):
        markers = (n.get("goal") or {}).get("markers") or []
        if markers:
            out.append(f"    pub static MARKERS_{i}: [PathMarker; {len(markers)}] = [")
            out.extend(f"        {rs_marker(m)}," for m in markers)
            out.append("    ];")
        during = n.get("during") or []
        if during:
            out.append(f"    pub static DURING_{i}: [&str; {len(during)}] = [{', '.join(rs_str(d) for d in during)}];")
    out.append(f"    pub static NODES: [AutoNode; {len(r['nodes'])}] = [")
    for i, n in enumerate(r["nodes"]):
        g = n.get("goal")
        markers = f"&MARKERS_{i}" if (g or {}).get("markers") else "&[]"
        c = resolve_node_constraints(project, r, n)
        nxt = auto_next(r, n)
        next_index = r["nodes"].index(nxt) if nxt is not None else -1
        during = f"&DURING_{i}" if n.get("during") else "&[]"
        on_timeout = "Succeed" if n.get("onTimeout") == "succeed" else "Fail"
        out.append(
            "        AutoNode { "
            f"id: {rs_str(n['id'])}, kind: NodeKind::{NODE_KINDS.get(n['kind'], 'Action')}, "
            f"goal: {rs_goal(g, markers)}, timeout: {rs_f64(n['timeout'])}, "
            f"action: {rs_str(nullish(n.get('action'), ''))}, constraints: {rs_constraints(c)}, "
            f"during: {during}, next: {next_index}, intermediate: {rs_bool(is_intermediate(r, n))}, "
            f"on_timeout: TimeoutOutcome::{on_timeout} }},"
        )
    out.append("    ];")
    out.append(f"    pub static TRANSITIONS: [AutoTransition; {len(r['transitions'])}] = [")
    for i, t in enumerate(r["transitions"]):
        out.append(
            f"        AutoTransition {{ id: {rs_str(t['id'])}, from: {rs_str(t['from'])}, to: {rs_str(t['to'])}, "
            f"guard: Some(guard_{i}), interrupt: {rs_bool(t.get('interrupt'))} }},"
        )
    out.append("    ];")
    out.append("    /// Signal keys the guards read (AutoRunner::bind_signal / unbound).")
    out.append(f"    pub static SIGNAL_KEYS: [&str; {len(signal_keys)}] = [{', '.join(rs_str(k) for k in signal_keys)}];")
    out += [
        "    pub const ROUTINE: RoutineView<'static> = RoutineView {",
        f"        id: {rs_str(r['id'])},",
        f"        initial: {rs_str(r['initial'])},",
        "        nodes: Cow::Borrowed(&NODES),",
        "        transitions: &TRANSITIONS,",
        "        signals: &SIGNAL_KEYS,",
        "    };",
        "    /// Path preview: the editor's path-only playback, about every 0.1 m, blue origin",
        "    /// (mayhem::preview_path). Copied from MayhemProject.h (Mayhem's path simulator).",
        f"    pub static PREVIEW: [Pose; {len(preview)}] = [",
    ]
    for k in range(0, len(preview), 6):
        row = preview[k : k + 6]
        out.append("        " + " ".join(f"p({rs_cpp_number(x)}, {rs_cpp_number(y)}, {rs_cpp_number(h)})," for x, y, h in row))
    out += [
        "    ];",
        "    pub const INFO: RoutineInfo<'static> = RoutineInfo { name: NAME, routine: ROUTINE, start_pose: START_POSE, preview: &PREVIEW };",
        "}",
    ]
    return out


def rs_parts(name: str, parts: list[str], indent: str) -> list[str]:
    out = [f"{indent}pub static {name}: [&str; {len(parts)}] = ["]
    out.extend(f"{indent}    {rs_str(p)}," for p in parts)
    out.append(f"{indent}];")
    return out


def input_type(t: str) -> str:
    return "InputType::" + ("Boolean" if t == "boolean" else "Number" if t == "number" else "String")


def machine_items(m, mi: int) -> list[str]:
    out = [
        f"/// Machine {mi}: {rs_comment(m.get('name') or m['id'])} (`{rs_comment(m['id'])}`).",
        f"pub mod machine_{mi} {{",
        "    use super::*;",
        f"    pub const ID: &str = {rs_str(m['id'])};",
    ]
    for i, t in enumerate(m["transitions"]):
        body = rs_guard_body(t["condition"])
        param = "h" if "h." in body else "_h"
        out.append(f"    /// `{rs_comment(t['id'])}`: {rs_comment(t['from'])} -> {rs_comment(t['to'])}.")
        out.append(f"    pub fn guard_{i}({param}: &dyn SignalSource) -> bool {{ {body} }}")
        if t.get("except"):
            out.append(f"    pub static EXCEPT_{i}: [&str; {len(t['except'])}] = [{', '.join(rs_str(s) for s in t['except'])}];")
    out.append(f"    pub static STATES: [MachineState; {len(m['states'])}] = [")
    out.extend(f"        MachineState {{ id: {rs_str(s['id'])} }}," for s in m["states"])
    out.append("    ];")
    out.append(f"    pub static TRANSITIONS: [MachineTransition; {len(m['transitions'])}] = [")
    for i, t in enumerate(m["transitions"]):
        except_ = f"&EXCEPT_{i}" if t.get("except") else "&[]"
        out.append(
            f"        MachineTransition {{ id: {rs_str(t['id'])}, from: {rs_str(t['from'])}, to: {rs_str(t['to'])}, "
            f"guard: Some(guard_{i}), except: {except_} }},"
        )
    out.append("    ];")
    out.append("    /// Declared inputs: key, log channel (empty: Mayhem/States/<id>/inputs/<key>), type, one-shot")
    out.append("    /// event, initial value.")
    out.append(f"    pub static INPUTS: [MachineInput; {len(m['inputs'])}] = [")
    for i in m["inputs"]:
        out.append(
            f"        MachineInput {{ key: {rs_str(i['key'])}, channel: {rs_str(nullish(i.get('channel'), ''))}, "
            f"input_type: {input_type(i['type'])}, event: {rs_bool(i.get('event'))}, initial: {rs_value(i['initial'])} }},"
        )
    out.append("    ];")
    out += rs_parts("MANIFEST_PARTS", manifest_parts(m), "    ")
    out += [
        "    pub const MANIFEST: ManifestView<'static> = ManifestView { parts: &MANIFEST_PARTS };",
        "    pub static MACHINE: MachineView<'static> = MachineView {",
        "        id: ID,",
        f"        initial: {rs_str(m['initial'])},",
        "        states: &STATES,",
        "        transitions: &TRANSITIONS,",
        "        manifest: MANIFEST,",
        f"        priority_select: {rs_bool(m.get('selection') == 'priority')},",
        "        inputs: &INPUTS,",
        "    };",
    ]
    out += typed_machine(m)
    out.append("}")
    return out


def typed_machine(m) -> list[str]:
    """export-cpp.ts typedMachine(): State enum, Inputs struct, Def with typed guards."""
    variants = variant_names([s["id"] for s in m["states"]])
    declared = [i for i in m["inputs"] if i["key"] != "stateTime"]
    names = field_names([i["key"] for i in declared])
    fields = {i["key"]: (i, names[k]) for k, i in enumerate(declared)}
    rust_type = {"boolean": "bool", "number": "f64", "string": "String"}

    def typed(c) -> str:
        kind = c["kind"]
        if kind == "always":
            return "Some(true)"
        if kind == "not":
            return f"not({typed(c['condition'])})"
        if kind in ("all", "any"):
            return f"{kind}(&[{', '.join(typed(x) for x in c['conditions'])}])"
        field = fields.get(c["key"])
        actual_type = field[0]["type"] if field else "number"
        actual = "state_time" if not field else f"&inputs.{field[1]}" if actual_type == "string" else f"inputs.{field[1]}"
        wanted = c["value"]
        if value_type(wanted) != actual_type:
            raise ExportError(f"machine {m['id']}: {c['key']} ({actual_type}) compared with {wanted!r} (C++ CompareTyped does not compile)")
        literal = rs_bool(wanted) if actual_type == "boolean" else rs_f64(wanted) if actual_type == "number" else rs_str(wanted)
        fn = {"boolean": "compare_typed_bool", "number": "compare_typed_number", "string": "compare_typed_str"}[actual_type]
        return f"{fn}({actual}, {rs_op(c['op'])}, {literal})"

    def initial(i) -> str:
        v = i["initial"]
        if i["type"] == "string":
            if not isinstance(v, str):
                raise ExportError(f"machine {m['id']}: input {i['key']} initial {v!r} is not a string")
            return f"String::from({rs_str(v)})"
        if i["type"] == "boolean":
            if not isinstance(v, bool):
                raise ExportError(f"machine {m['id']}: input {i['key']} initial {v!r} is not a boolean")
            return rs_bool(v)
        return rs_f64(v)

    out = [
        "    /// Typed API: `TypedMachine<Def>` (alias Machine). A misspelled state or input does not compile.",
        "    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]",
        "    #[repr(i32)]",
        "    pub enum State {",
    ]
    for s, v in zip(m["states"], variants):
        out.append(f"        /// {rs_str(s['id'])}")
        out.append(f"        {v},")
    out += ["    }", "    /// This loop's inputs (the built-in `stateTime` is not one).", "    #[derive(Clone, Debug, PartialEq)]", "    pub struct Inputs {"]
    for i in declared:
        _, name = fields[i["key"]]
        note = " · ".join(
            x
            for x in [
                f'"{i["key"]}"' if name != i["key"] else "",
                i.get("name", "") if i.get("name", i["key"]) != i["key"] else "",
                i.get("category") or "",
                "event: reset after the first step of each loop" if i.get("event") else "",
            ]
            if x
        )
        if note:
            out.append(f"        /// {rs_comment(note)}")
        out.append(f"        pub {name}: {rust_type[i['type']]},")
    out += ["    }", "    #[allow(clippy::derivable_impls)] // the initial values are project data", "    impl Default for Inputs {", "        fn default() -> Self {", "            Inputs {"]
    out.extend(f"                {fields[i['key']][1]}: {initial(i)}," for i in declared)
    out += [
        "            }",
        "        }",
        "    }",
        "    impl Inputs {",
        "        /// Set the input called `key` from a value of its declared type (the inverse of",
        "        /// Def::signal). False when the key is unknown or the type differs.",
        "        pub fn set_signal(&mut self, key: &str, value: SignalValue<'_>) -> bool {",
        "            match (key, value) {",
    ]
    for i in declared:
        _, name = fields[i["key"]]
        variant, assign = {"boolean": ("Bool", "v"), "number": ("Number", "v"), "string": ("Str", "v.to_string()")}[i["type"]]
        out.append(f"                ({rs_str(i['key'])}, SignalValue::{variant}(v)) => {{ self.{name} = {assign}; true }}")
    out += [
        "                _ => false,",
        "            }",
        "        }",
        "    }",
        "    pub struct Def;",
        "    impl MachineDef for Def {",
        "        type State = State;",
        "        type Inputs = Inputs;",
        "        fn view() -> &'static MachineView<'static> {",
        "            &MACHINE",
        "        }",
        "        #[allow(unused_variables)]",
        "        fn guard(inputs: &Inputs, transition: usize, state_time: f64) -> bool {",
        "            match transition {",
    ]
    for k, t in enumerate(m["transitions"]):
        body = "true" if t["condition"]["kind"] == "always" else f"{typed(t['condition'])}.unwrap_or(false)"
        out.append(f"                {k} => {body},")
    out += [
        "                _ => false,",
        "            }",
        "        }",
        "        #[allow(unused_variables)]",
        "        fn signal<'i>(inputs: &'i Inputs, key: &str) -> SignalValue<'i> {",
        "            match key {",
    ]
    for i in declared:
        _, name = fields[i["key"]]
        value = {"boolean": f"SignalValue::Bool(inputs.{name})", "number": f"SignalValue::Number(inputs.{name})", "string": f"SignalValue::Str(&inputs.{name})"}[i["type"]]
        out.append(f"                {rs_str(i['key'])} => {value},")
    out += ["                _ => SignalValue::None,", "            }", "        }", "        #[allow(unused_variables)]", "        fn clear_events(inputs: &mut Inputs) {"]
    out.extend(f"            inputs.{fields[i['key']][1]} = {initial(i)};" for i in declared if i.get("event"))
    out += [
        "        }",
        "        fn state_from_index(index: usize) -> Option<State> {",
        f"            [{', '.join('State::' + v for v in variants)}].get(index).copied()",
        "        }",
        "        fn state_index(state: State) -> usize {",
        "            state as usize",
        "        }",
        "    }",
        "    pub type Machine = TypedMachine<Def>;",
    ]
    return out


def machine_alias(machine_id: str, used: set[str]) -> str | None:
    """export-cpp.ts machine alias rules, then the module name in snake_case."""
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", machine_id) or "__" in machine_id:
        return None
    if machine_id in CPP_KEYWORDS or machine_id in GENERATED_NAMES or re.fullmatch(r"(routine|machine)_\d+", machine_id):
        return None
    if machine_id in used:
        return None
    used.add(machine_id)
    alias = snake(machine_id)
    if alias in RUST_KEYWORDS or alias in RUST_GENERATED_NAMES or re.fullmatch(r"(routine|machine)_\d+", alias):
        return None
    return alias


def generate(project, header: str) -> str:
    if project.get("groups") or any(r.get("uses") for r in project["routines"]):
        raise ExportError("step groups (groups/uses) are not supported by rust_export.py yet")
    previews = header_previews(header, project)
    machines = project_machines(project)
    autonomous = autonomous_manifest(project)
    field = project["field"]
    out = [
        "//! robot.mayhem.json as Rust data: the routines, the Autonomous manifest and the state machines,",
        "//! the same data as src/main/include/commands/MayhemProject.h (Mayhem's C++ exporter).",
        "//!",
        "//! GENERATED by tools/mayhem/rust_export.py. Do not edit: change robot.mayhem.json, run",
        "//! tools/mayhem/export.sh (the C++ header; path previews come from it), then",
        f"//! `{REGENERATE}`.",
        f"//! `{REGENERATE} --check` fails when this file is stale.",
        "//! SI units, blue-origin coordinates. `tests/header_parity.rs` compares every value with the",
        "//! C++ header.",
        f"//! Project {rs_comment(project['id'])}.",
        "#![allow(clippy::approx_constant)] // headings such as 3.1416 are project data, not PI",
        "",
        "#[rustfmt::skip]",
        "mod generated {",
        "#![allow(unused_imports)]",
        "use mayhem::*;",
        "use std::borrow::Cow;",
        "",
        "const fn p(x: f64, y: f64, heading: f64) -> Pose {",
        "    Pose { x, y, heading }",
        "}",
        "",
        "/// Field size for mayhem::AllianceRoutine / flip_pose (project field width x height).",
        f"pub const FIELD_LENGTH: f64 = {rs_f64(field['width'])};",
        f"pub const FIELD_WIDTH: f64 = {rs_f64(field['height'])};",
        f"pub const START_POSE: Pose = {rs_pose(project['robot']['start'])};",
        "",
    ]
    for ri, r in enumerate(project["routines"]):
        out += routine_items(project, r, ri, previews[ri])
        out.append("")
    out.append("/// Every routine in project order: name (chooser label), routine, start pose, preview.")
    out.append(f"pub static ROUTINES: [RoutineInfo<'static>; {len(project['routines'])}] = [")
    out.extend(f"    routine_{ri}::INFO," for ri in range(len(project["routines"])))
    out.append("];")
    out.append("")
    if autonomous:
        out.append(f'/// All routines as one "{AUTONOMOUS_MACHINE}" mayhem-machine manifest; transition IDs are')
        out.append('/// "<routine>/<transition>".')
        out.append("pub mod autonomous {")
        out.append("    use super::*;")
        out += rs_parts("MANIFEST_PARTS", manifest_parts(autonomous), "    ")
        out.append("    pub const MANIFEST: ManifestView<'static> = ManifestView { parts: &MANIFEST_PARTS };")
        out.append("}")
        out.append("")
    used: set[str] = set()
    for mi, m in enumerate(machines):
        out += machine_items(m, mi)
        alias = machine_alias(m["id"], used)
        if alias:
            out.append(f"pub use machine_{mi} as {alias};")
        out.append("")
    out.append("/// Every extensions.machines graph in project order; run one with mayhem::StateMachine.")
    out.append(f"pub static MACHINES: [&MachineView<'static>; {len(machines)}] = [")
    out.extend(f"    &machine_{mi}::MACHINE," for mi in range(len(machines)))
    out.append("];")
    out.append("}")
    out.append("pub use generated::*;")
    out.append("")
    return "\n".join(out)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--check", action="store_true", help="exit 1 if the generated file is stale")
    parser.add_argument("--project", type=Path, default=PROJECT)
    parser.add_argument("--header", type=Path, default=HEADER)
    parser.add_argument("--out", type=Path, default=OUT)
    args = parser.parse_args()
    try:
        project = json.loads(args.project.read_text(encoding="utf-8"))
        code = generate(project, args.header.read_text(encoding="utf-8"))
    except (ExportError, KeyError, OSError, json.JSONDecodeError) as e:
        print(f"rust_export: {type(e).__name__ if isinstance(e, KeyError) else ''}{e}", file=sys.stderr)
        return 2
    if args.check:
        current = args.out.read_text(encoding="utf-8") if args.out.exists() else None
        if current != code:
            print(f"{args.out} is {'missing' if current is None else 'stale'}. Regenerate: {REGENERATE}", file=sys.stderr)
            return 1
        return 0
    args.out.write_text(code, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
