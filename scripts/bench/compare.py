#!/usr/bin/env python3
"""Compare okvis_trajectory runs written by run.sh.

    compare.py <reference run dir> <candidate run dir> [--timings-only]

Exit status is 0 only if both trajectory CSVs are byte-identical (unless --timings-only).
"""

from __future__ import annotations

import argparse
import hashlib
import math
import re
from pathlib import Path

CSVS = ("trajectory.csv", "final_trajectory.csv")
TIMER_LINE = re.compile(r"^(\S.*?)\s*\t\s*(\d+)\t(\d+):(\d+):([\d.]+)\t\((\d+):(\d+):([\d.]+) \+-")


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_poses(path: Path) -> list[list[float]]:
    rows = []
    for line in path.read_text().splitlines()[1:]:
        if line.strip():
            rows.append([float(value) for value in line.split(",") if value.strip()])
    return rows


def describe_difference(reference: Path, candidate: Path) -> str:
    ref_rows = read_poses(reference)
    cand_rows = read_poses(candidate)
    if len(ref_rows) != len(cand_rows):
        return f"row count {len(ref_rows)} vs {len(cand_rows)}"
    first_diff = next((i for i, (a, b) in enumerate(zip(ref_rows, cand_rows)) if a != b), None)
    max_position = 0.0
    for a, b in zip(ref_rows, cand_rows):
        max_position = max(max_position, math.dist(a[1:4], b[1:4]))
    return f"first differing row {first_diff}, max position difference {max_position:.3e} m"


def read_timers(run_log: Path) -> dict[str, tuple[int, float, float]]:
    timers = {}
    for line in run_log.read_text(errors="replace").splitlines():
        match = TIMER_LINE.match(line)
        if match:
            name = match.group(1).strip()
            count = int(match.group(2))
            total = int(match.group(3)) * 3600 + int(match.group(4)) * 60 + float(match.group(5))
            mean = int(match.group(6)) * 3600 + int(match.group(7)) * 60 + float(match.group(8))
            timers[name] = (count, total, mean)
    return timers


def read_wall_and_rss(run_log: Path) -> tuple[float | None, int | None]:
    wall = rss = None
    for line in run_log.read_text(errors="replace").splitlines():
        if "Elapsed (wall clock)" in line:
            parts = [float(p) for p in line.rsplit(" ", 1)[1].split(":")]
            wall = sum(p * 60 ** i for i, p in enumerate(reversed(parts)))
        elif "Maximum resident set size" in line:
            rss = int(line.rsplit(" ", 1)[1])
    return wall, rss


def print_timings(reference: Path, candidate: Path) -> None:
    ref_wall, ref_rss = read_wall_and_rss(reference / "run.log")
    cand_wall, cand_rss = read_wall_and_rss(candidate / "run.log")
    if ref_wall and cand_wall:
        print(f"wall clock: {ref_wall:9.1f} s -> {cand_wall:9.1f} s ({100 * (cand_wall / ref_wall - 1):+.1f}%)")
    if ref_rss and cand_rss:
        print(f"max RSS:    {ref_rss / 1024:9.0f} MB -> {cand_rss / 1024:9.0f} MB")
    ref_timers = read_timers(reference / "run.log")
    cand_timers = read_timers(candidate / "run.log")
    print(f"{'timer':45s} {'calls':>13s} {'mean ms':>19s} {'total s':>19s}  change")
    for name, (ref_count, ref_total, ref_mean) in ref_timers.items():
        if name not in cand_timers:
            continue
        cand_count, cand_total, cand_mean = cand_timers[name]
        change = 100 * (cand_total / ref_total - 1) if ref_total > 0 else 0.0
        print(
            f"{name[:45]:45s} {ref_count:6d}/{cand_count:<6d} {1e3 * ref_mean:9.3f}/{1e3 * cand_mean:<9.3f}"
            f" {ref_total:9.1f}/{cand_total:<9.1f} {change:+6.1f}%"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--timings-only", action="store_true")
    args = parser.parse_args()

    identical = True
    if not args.timings_only:
        for csv in CSVS:
            ref_path, cand_path = args.reference / csv, args.candidate / csv
            if not ref_path.exists() or not cand_path.exists():
                print(f"{csv}: MISSING")
                identical = False
            elif sha256(ref_path) == sha256(cand_path):
                print(f"{csv}: identical")
            else:
                print(f"{csv}: DIFFERENT ({describe_difference(ref_path, cand_path)})")
                identical = False
    print_timings(args.reference, args.candidate)
    raise SystemExit(0 if identical else 1)


if __name__ == "__main__":
    main()
