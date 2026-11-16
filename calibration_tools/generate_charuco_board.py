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
"""Generate the A4 ChArUco board used by the wrist hand-eye collector."""

from __future__ import annotations

import argparse
import base64
import json
from pathlib import Path

import cv2

SQUARES_X = 6
SQUARES_Y = 8
SQUARE_MM = 25
MARKER_MM = 18
DICTIONARY = "DICT_4X4_100"
A4_WIDTH_MM = 210
A4_HEIGHT_MM = 297
DPI = 300


def generate(output: Path) -> tuple[Path, Path, Path]:
    """Write a physically sized SVG, 300-DPI PNG, and board metadata JSON."""
    board_width_mm = SQUARES_X * SQUARE_MM
    board_height_mm = SQUARES_Y * SQUARE_MM
    if board_width_mm > A4_WIDTH_MM or board_height_mm > A4_HEIGHT_MM:
        raise ValueError("Board does not fit on A4")
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, DICTIONARY))
    board = cv2.aruco.CharucoBoard(
        (SQUARES_X, SQUARES_Y), SQUARE_MM / 1000, MARKER_MM / 1000, dictionary
    )
    board.setLegacyPattern(False)
    pixels_per_mm = DPI / 25.4
    image = board.generateImage(
        (round(board_width_mm * pixels_per_mm), round(board_height_mm * pixels_per_mm))
    )
    output.mkdir(parents=True, exist_ok=True)
    png_path = output / "charuco_a4_6x8_25mm.png"
    svg_path = output / "charuco_a4_6x8_25mm.svg"
    json_path = output / "charuco_a4_6x8_25mm.json"
    if not cv2.imwrite(str(png_path), image):
        raise OSError(f"Cannot write {png_path}")
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise OSError("Cannot encode ChArUco board")
    x_mm = (A4_WIDTH_MM - board_width_mm) / 2
    y_mm = (A4_HEIGHT_MM - board_height_mm) / 2
    image_b64 = base64.b64encode(encoded.tobytes()).decode("ascii")
    svg_path.write_text(
        "\n".join(
            [
                '<?xml version="1.0" encoding="UTF-8"?>',
                (
                    f'<svg xmlns="http://www.w3.org/2000/svg" width="{A4_WIDTH_MM}mm" '
                    f'height="{A4_HEIGHT_MM}mm" viewBox="0 0 {A4_WIDTH_MM} {A4_HEIGHT_MM}">'
                ),
                '<rect width="210" height="297" fill="white"/>',
                (
                    f'<image x="{x_mm}" y="{y_mm}" width="{board_width_mm}" '
                    f'height="{board_height_mm}" href="data:image/png;base64,{image_b64}"/>'
                ),
                "</svg>",
            ]
        ),
        encoding="utf-8",
    )
    json_path.write_text(
        json.dumps(
            {
                "dictionary": DICTIONARY,
                "squares": [SQUARES_X, SQUARES_Y],
                "square_m": SQUARE_MM / 1000,
                "marker_m": MARKER_MM / 1000,
                "paper": "A4 portrait",
                "board_size_mm": [board_width_mm, board_height_mm],
                "print_instruction": "Print the SVG at actual size / 100%; disable fit-to-page.",
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    return svg_path, png_path, json_path


def main() -> None:
    """Generate the default ChArUco board without opening camera or robot hardware."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output", type=Path, default=Path(__file__).resolve().parent / "boards"
    )
    args = parser.parse_args()
    paths = generate(args.output)
    print("\n".join(map(str, paths)))


if __name__ == "__main__":
    main()
