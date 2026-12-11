#!/usr/bin/env python3
"""Write the first N seconds of a EuRoC mav0 dataset, hard-linking the images."""

from __future__ import annotations

import argparse
import os
import shutil
from pathlib import Path

IMU_MARGIN_NS = 1_000_000_000


def read_rows(csv_path: Path) -> tuple[str, list[str]]:
    lines = csv_path.read_text().splitlines(keepends=True)
    return lines[0], [line for line in lines[1:] if line.strip()]


def link_or_copy(source: Path, destination: Path) -> None:
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="source mav0 directory")
    parser.add_argument("destination", type=Path, help="destination mav0 directory (must not exist)")
    parser.add_argument("seconds", type=float, help="length of the prefix, from the first cam0 frame")
    args = parser.parse_args()

    if args.destination.exists():
        raise SystemExit(f"{args.destination} already exists")

    _, cam0_rows = read_rows(args.source / "cam0" / "data.csv")
    start_ns = int(cam0_rows[0].split(",")[0])
    end_ns = start_ns + int(args.seconds * 1e9)

    last_frame_ns = start_ns
    for sensor in sorted(path.name for path in args.source.iterdir() if path.is_dir()):
        if sensor.startswith("imu"):
            continue
        header, rows = read_rows(args.source / sensor / "data.csv")
        kept = [row for row in rows if int(row.split(",")[0]) <= end_ns]
        (args.destination / sensor / "data").mkdir(parents=True)
        (args.destination / sensor / "data.csv").write_text(header + "".join(kept))
        for row in kept:
            name = row.strip().split(",")[1]
            link_or_copy(args.source / sensor / "data" / name, args.destination / sensor / "data" / name)
        if kept:
            last_frame_ns = max(last_frame_ns, int(kept[-1].split(",")[0]))

    header, rows = read_rows(args.source / "imu0" / "data.csv")
    kept = [row for row in rows if int(row.split(",")[0]) <= last_frame_ns + IMU_MARGIN_NS]
    (args.destination / "imu0").mkdir(parents=True)
    (args.destination / "imu0" / "data.csv").write_text(header + "".join(kept))
    print(f"wrote {args.destination}: frames up to {(last_frame_ns - start_ns) / 1e9:.2f} s, {len(kept)} IMU rows")


if __name__ == "__main__":
    main()
