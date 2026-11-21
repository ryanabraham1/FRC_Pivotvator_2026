# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy>=1.26"]
# ///
"""Tag every part of the robot GLB with the arm stage it moves with, for cad-to-advantagescope.py.

    uv run tools/sim/tag_arm_stages.py "~/Downloads/00. Main Unconstrained.glb" build/sim/robot.tagged.glb

The elevator's stages reuse part names (the same WCP belt-in-tube block, hardstop and idler on the
fixed rails, stage 1 and the carriage), so a name regex cannot tell them apart. This appends
" [FIXED]", " [STAGE1]", " [CARRIAGE]" or " [EE]" to each mesh node's name, using the same rules
as the arm's mass model (src/main/include/subsystems/arm/ArmKinematics.h):
  - 03. Wrist Assembly: the wrist Kraken X44, its belt and pulleys and the cycloidal housings ride on
    the carriage; everything else (rollers, motors, all plates including the two cycloidal plates
    0301/0351) turns with the wrist as the end effector.
  - Assembly 1 <1> (the elevator): carriage tube, cable chain and the clamped belt are the carriage;
    "Stage 1" parts are stage 1; blocks, hardstops and idlers go by their distance from the centre
    line (|x| < 0.03 m carriage, < 0.06 m stage 1, else the fixed rails); the rest is the fixed stage.
Everything else (drivebase, pivot gearbox and towers) is the base and keeps its name.
"""
from __future__ import annotations

import json
import re
import struct
import sys
from pathlib import Path

import numpy as np


def read_glb(path: Path):
    data = path.read_bytes()
    _, _, _ = struct.unpack_from("<III", data, 0)
    jlen, _ = struct.unpack_from("<II", data, 12)
    gltf = json.loads(data[20:20 + jlen])
    blen, _ = struct.unpack_from("<II", data, 20 + jlen)
    binary = data[28 + jlen:28 + jlen + blen]
    return gltf, binary


def write_glb(path: Path, gltf: dict, binary: bytes):
    j = json.dumps(gltf, separators=(",", ":")).encode()
    j += b" " * ((4 - len(j) % 4) % 4)
    b = binary + b"\0" * ((4 - len(binary) % 4) % 4)
    out = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(j) + 8 + len(b))
    out += struct.pack("<II", len(j), 0x4E4F534A) + j + struct.pack("<II", len(b), 0x004E4942) + b
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(out)


def local(n):
    if "matrix" in n:
        return np.array(n["matrix"], dtype=float).reshape(4, 4).T
    m = np.eye(4)
    x, y, z, w = n.get("rotation", [0, 0, 0, 1])
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    m[:3, :3] = r * np.array(n.get("scale", [1, 1, 1]))
    m[:3, 3] = n.get("translation", [0, 0, 0])
    return m


WRIST_ON_CARRIAGE = re.compile(r"12t Aluminum Pulley|60T 5M|36t Aluminum Pulley|Cycloidal Housing|Cycloidal Bore|Hex Adapter|15T Spline")
CARRIAGE = re.compile(r"Carriage Tube|FR Upper Igus|FR Igus|FR Lower Igus|Belt HTD5")
BY_POSITION = re.compile(r"WCP-2113|Needle Bearing|Belt Idler Pulley|Elevator Hardstop|Belt-in-Tube")


def classify(path: str, name: str, center) -> str | None:
    if "Wrist Assembly" in path:
        # The wrist's own Kraken X44 sits on the carriage at CAD x -0.036.
        if name.startswith("Kraken X44 Brushless Motor") and "Mirrored" not in name and -0.1 < center[0] < 0:
            return "CARRIAGE"
        return "CARRIAGE" if WRIST_ON_CARRIAGE.search(path + "/" + name) else "EE"
    if "Assembly 1 <1>" in path:
        if CARRIAGE.search(name):
            return "CARRIAGE"
        if "Stage 1" in name:
            return "STAGE1"
        if BY_POSITION.search(path + "/" + name):
            x = abs(center[0])
            return "CARRIAGE" if x < 0.03 else "STAGE1" if x < 0.06 else "FIXED"
        return "FIXED"
    return None


def main():
    src, dst = Path(sys.argv[1]).expanduser(), Path(sys.argv[2])
    gltf, binary = read_glb(src)
    nodes, accessors = gltf["nodes"], gltf["accessors"]
    counts: dict[str, int] = {}

    def mesh_center(mi, m):
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for p in gltf["meshes"][mi]["primitives"]:
            a = accessors[p["attributes"]["POSITION"]]
            for corner in [[x, y, z] for x in (a["min"][0], a["max"][0]) for y in (a["min"][1], a["max"][1]) for z in (a["min"][2], a["max"][2])]:
                w = m @ np.array(corner + [1.0])
                lo, hi = np.minimum(lo, w[:3]), np.maximum(hi, w[:3])
        return (lo + hi) / 2

    def walk(i, parent, path):
        n = nodes[i]
        m = parent @ local(n)
        name = n.get("name", "")
        here = f"{path}/{name}"
        if "mesh" in n:
            stage = classify(path, name, mesh_center(n["mesh"], m))
            if stage:
                n["name"] = f"{name} [{stage}]"
                counts[stage] = counts.get(stage, 0) + 1
        for c in n.get("children", []):
            walk(c, m, here)

    for r in gltf["scenes"][gltf.get("scene", 0)]["nodes"]:
        walk(r, np.eye(4), "")
    write_glb(dst, gltf, binary)
    print(f"tagged {counts} -> {dst}")


if __name__ == "__main__":
    main()
