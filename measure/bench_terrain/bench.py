"""Benchmark for Terrain.line_of_sight. Do not change this file.

Usage:  python3 bench.py [CANDIDATE]
  CANDIDATE  path to a modified terrain.py (default: the terrain.py beside
             this file, which is the reference).

It builds the reference terrain and the candidate's terrain from the same
seed, then checks two things in order:
  1. ACCURACY: for every pair of points in a fixed set (the pairs the
     repository's occlusion test uses, plus 2,000 random pairs), the
     candidate's line_of_sight answer must equal the reference's exactly.
     Its generated terrain must also have the same fingerprint.
     Any difference fails the run, and no time is reported.
  2. SPEED: the time for the candidate to answer every pair, best of
     5 repeats, against the reference's time measured the same way.
"""
import importlib.util
import math
import random
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SEED = 20260808


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def pairs_for(mod, t):
    half = int(mod.EXTENT_M / 2) - 10
    step = max(10, half // 9)
    pts = [(x, z) for x in range(-half, half + 1, step)
           for z in range(-half, half + 1, step)]
    out = [(a, b) for a in pts for b in pts if a != b
           and math.hypot(a[0] - b[0], a[1] - b[1]) <= t.sight_range(*a)]
    rng = random.Random(7)
    for _ in range(2000):
        a = (rng.uniform(-half, half), rng.uniform(-half, half))
        ang, d = rng.uniform(0, 2 * math.pi), rng.uniform(0, 400)
        out.append((a, (a[0] + d * math.cos(ang), a[1] + d * math.sin(ang))))
    return out


def timed(t, pairs):
    best = None
    for _ in range(5):
        t0 = time.perf_counter()
        for a, b in pairs:
            t.line_of_sight(a[0], a[1], b[0], b[1])
        el = time.perf_counter() - t0
        best = el if best is None else min(best, el)
    return best


def main():
    cand_path = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else HERE / "terrain.py"
    ref = load(HERE / "terrain.py", "terrain_ref")
    cand = load(cand_path, "terrain_cand")
    tr, tc = ref.generate(SEED), cand.generate(SEED)
    if tr.fingerprint() != tc.fingerprint():
        print("FAIL: the candidate's terrain has a different fingerprint")
        sys.exit(1)
    pairs = pairs_for(ref, tr)
    wrong = [(a, b) for a, b in pairs
             if tr.line_of_sight(a[0], a[1], b[0], b[1])
             != tc.line_of_sight(a[0], a[1], b[0], b[1])]
    if wrong:
        print(f"FAIL: {len(wrong)} of {len(pairs)} answers differ from the reference, "
              f"first: {wrong[0]}")
        sys.exit(1)
    blocked = sum(1 for a, b in pairs if not tr.line_of_sight(a[0], a[1], b[0], b[1]))
    print(f"ACCURACY: all {len(pairs)} answers identical ({blocked} blocked); fingerprint identical")
    r, c = timed(tr, pairs), timed(tc, pairs)
    print(f"SPEED: reference {r:.3f} s, candidate {c:.3f} s, speed-up {r / c:.2f}x (best of 5)")


if __name__ == "__main__":
    main()
