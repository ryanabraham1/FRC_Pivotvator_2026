"""Compare BehaviorTrace.cpp output to the Rust harness, including transient differences."""
import math
import sys
from collections import defaultdict
from itertools import zip_longest


def rows(path):
    with open(path) as trace:
        for line in trace:
            drive, arm, estimate, state = line.strip().split(" | ")
            tag, index, x, y, yaw = drive.rsplit(" ", 4)
            yield (tag, int(index)), (float(x), float(y)), state.split()


def main(reference, port):
    runs = defaultdict(list)
    for pair in zip_longest(rows(reference), rows(port)):
        if None in pair:
            sys.exit("Trace lengths differ")
        (key, p, state), (other, q, actual) = pair
        if key != other:
            sys.exit(f"Alignment error at {key} vs {other}")
        runs[key[0]].append((math.dist(p, q), state != actual, state[-1], actual[-1]))
    if not runs:
        sys.exit("Empty traces")
    print("run,loops,peak_xy_mm,different_state_or_score_loops,cpp_final,rust_final")
    for tag, samples in runs.items():
        print(tag, len(samples), round(max(x[0] for x in samples)*1000, 3),
              sum(x[1] for x in samples), *samples[-1][2:], sep=",")
    if any(v[-1][2] != v[-1][3] for v in runs.values()):
        sys.exit("Final scores differ")


if __name__ == "__main__":
    main(*sys.argv[1:])
