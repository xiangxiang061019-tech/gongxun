"""Rasterize the nominal competition field in the ROS map frame."""

import argparse
import json
from pathlib import Path


def rasterize(field: dict) -> bytes:
    size = field["size_mm"]
    step = field["resolution_mm"]
    border = field["border_mm"]
    width = (size + 2 * border) // step
    stations = field["stations"]
    rectangles = [
        *field["no_drive"],
        stations["rough"]["rect"],
        stations["storage"]["rect"],
        stations["qr"]["blocked_rect"],
    ]
    turntable = stations["turntable"]
    turntable_x = turntable["min_center_x_mm"]
    lower_y, upper_y = turntable["center_y_range_mm"]
    radius_squared = (turntable["diameter_mm"] / 2) ** 2
    raster = bytearray(width * width)
    for row in range(width):
        bottom = (width - 1 - row) * step - border
        if not 0 <= bottom < size:
            continue
        top = bottom + step
        dy = max(lower_y - top, bottom - upper_y, 0)
        for col in range(border // step, (size + border) // step):
            left = col * step - border
            right = left + step
            dx = max(turntable_x - right, 0)
            if dx * dx + dy * dy <= radius_squared:
                continue
            if any(
                left < x_max and right > x_min and bottom < y_max and top > y_min
                for x_min, y_min, x_max, y_max in rectangles
            ):
                continue
            raster[row * width + col] = 254
    return f"P5\n{width} {width}\n255\n".encode("ascii") + raster


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent
    geometry = json.loads((directory / "competition_field.json").read_text())
    output = directory / "competition_nominal.pgm"
    raster = rasterize(geometry)
    if args.check:
        return 0 if output.read_bytes() == raster else 1
    output.write_bytes(raster)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
