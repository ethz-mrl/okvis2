#!/usr/bin/env python3
"""Write the first N seconds of a EuRoC mav0 dataset, hard-linking the images.

With --blank-seconds, the first images are replaced by black ones, which makes OKVIS fail to
initialise and reset its estimator (ViGraphEstimator::clear()) for those frames.
"""

from __future__ import annotations

import argparse
import os
import shutil
import struct
import zlib
from pathlib import Path

IMU_MARGIN_NS = 1_000_000_000


def read_rows(csv_path: Path) -> tuple[str, list[str]]:
    lines = csv_path.read_text().splitlines(keepends=True)
    return lines[0], [line for line in lines[1:] if line.strip()]


def black_png_like(png_path: Path) -> bytes:
    """A black PNG with the same size, bit depth and colour type as png_path."""
    data = png_path.read_bytes()
    width, height, bit_depth, colour_type = struct.unpack(">IIBB", data[16:26])
    channels = {0: 1, 2: 3, 4: 2, 6: 4}[colour_type]
    row = b"\x00" + bytes(width * channels * bit_depth // 8)

    def chunk(kind: bytes, payload: bytes) -> bytes:
        return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", zlib.crc32(kind + payload))

    header = struct.pack(">IIBBBBB", width, height, bit_depth, colour_type, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(row * height))
        + chunk(b"IEND", b"")
    )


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
    parser.add_argument(
        "--blank-seconds",
        type=float,
        default=0.0,
        help="replace the images of the first S seconds with black ones (makes initialisation fail)",
    )
    args = parser.parse_args()

    if args.destination.exists():
        raise SystemExit(f"{args.destination} already exists")

    _, cam0_rows = read_rows(args.source / "cam0" / "data.csv")
    start_ns = int(cam0_rows[0].split(",")[0])
    end_ns = start_ns + int(args.seconds * 1e9)
    blank_end_ns = start_ns + int(args.blank_seconds * 1e9)

    last_frame_ns = start_ns
    for sensor in sorted(path.name for path in args.source.iterdir() if path.is_dir()):
        if sensor.startswith("imu"):
            continue
        header, rows = read_rows(args.source / sensor / "data.csv")
        kept = [row for row in rows if int(row.split(",")[0]) <= end_ns]
        (args.destination / sensor / "data").mkdir(parents=True)
        (args.destination / sensor / "data.csv").write_text(header + "".join(kept))
        black = None
        for row in kept:
            timestamp, name = row.strip().split(",")[:2]
            source = args.source / sensor / "data" / name
            destination = args.destination / sensor / "data" / name
            if int(timestamp) < blank_end_ns:
                if black is None:
                    black = black_png_like(source)
                destination.write_bytes(black)
            else:
                link_or_copy(source, destination)
        if kept:
            last_frame_ns = max(last_frame_ns, int(kept[-1].split(",")[0]))

    header, rows = read_rows(args.source / "imu0" / "data.csv")
    kept = [row for row in rows if int(row.split(",")[0]) <= last_frame_ns + IMU_MARGIN_NS]
    (args.destination / "imu0").mkdir(parents=True)
    (args.destination / "imu0" / "data.csv").write_text(header + "".join(kept))
    print(f"wrote {args.destination}: frames up to {(last_frame_ns - start_ns) / 1e9:.2f} s, {len(kept)} IMU rows")


if __name__ == "__main__":
    main()
