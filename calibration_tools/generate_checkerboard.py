# Copyright 2026 The RPent Authors.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Generate the GP200-15-12X9 12-by-9-square checkerboard print file."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

SQUARES_X = 12
SQUARES_Y = 9
SQUARE_MM = 15
BORDER_MM = 15
DPI = 600


def generate(output: Path) -> tuple[Path, Path, Path]:
    """Write a 1:1 SVG, print-ready PNG, and machine-readable geometry."""
    width_mm = SQUARES_X * SQUARE_MM + 2 * BORDER_MM
    height_mm = SQUARES_Y * SQUARE_MM + 2 * BORDER_MM
    width_px = round(width_mm * DPI / 25.4)
    height_px = round(height_mm * DPI / 25.4)
    image = np.full((height_px, width_px), 255, dtype=np.uint8)
    square_px = round(SQUARE_MM * DPI / 25.4)
    border_px = round(BORDER_MM * DPI / 25.4)
    for row in range(SQUARES_Y):
        for col in range(SQUARES_X):
            if (row + col) % 2 == 0:
                x1 = border_px + col * square_px
                y1 = border_px + row * square_px
                cv2.rectangle(
                    image,
                    (x1, y1),
                    (x1 + square_px - 1, y1 + square_px - 1),
                    0,
                    thickness=-1,
                )
    output.mkdir(parents=True, exist_ok=True)
    stem = "checkerboard_12x9_15mm"
    png = output / f"{stem}.png"
    svg = output / f"{stem}.svg"
    metadata = output / f"{stem}.json"
    if not cv2.imwrite(str(png), image, [cv2.IMWRITE_PNG_COMPRESSION, 0]):
        raise OSError(f"Cannot write {png}")
    svg.write_text(
        "\n".join(
            [
                '<?xml version="1.0" encoding="UTF-8"?>',
                (
                    f'<svg xmlns="http://www.w3.org/2000/svg" width="{width_mm}mm" '
                    f'height="{height_mm}mm" viewBox="0 0 {width_mm} {height_mm}">'
                ),
                f'<rect width="{width_mm}" height="{height_mm}" fill="white"/>',
                f'<g transform="translate({BORDER_MM} {BORDER_MM})" fill="black">',
                *[
                    f'<rect x="{col * SQUARE_MM}" y="{row * SQUARE_MM}" '
                    f'width="{SQUARE_MM}" height="{SQUARE_MM}"/>'
                    for row in range(SQUARES_Y)
                    for col in range(SQUARES_X)
                    if (row + col) % 2 == 0
                ],
                "</g>",
                "</svg>",
            ]
        ),
        encoding="utf-8",
    )
    metadata.write_text(
        json.dumps(
            {
                "name": "GP200-15-12X9 compatible print target",
                "pattern": "checkerboard",
                "squares": [SQUARES_X, SQUARES_Y],
                "inner_corners": [SQUARES_X - 1, SQUARES_Y - 1],
                "square_mm": SQUARE_MM,
                "outer_border_mm": BORDER_MM,
                "board_mm": [width_mm, height_mm],
                "print": "100% actual size; disable fit-to-page",
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    return svg, png, metadata


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output", type=Path, default=Path(__file__).resolve().parent / "boards"
    )
    for path in generate(parser.parse_args().output):
        print(path)


if __name__ == "__main__":
    main()
