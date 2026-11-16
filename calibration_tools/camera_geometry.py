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
"""Model-aware calibration projection without altering raw camera metadata."""

from __future__ import annotations

import cv2
import numpy as np
from common import Array, Record, check_camera


class CameraGeometry:
    """Keep PnP coordinates and raw-image reprojection in their correct models."""

    def __init__(self, camera: Record) -> None:
        """Validate intrinsics and load RealSense only for nonzero inverse distortion."""
        check_camera(camera, camera)
        self.K = np.asarray(camera["K"], dtype=float)
        self.dist = np.asarray(camera["distortion"], dtype=float)
        self.height = int(camera["height"])
        self.pixel_transform = camera.get("intrinsics_pixel_transform", "identity")
        if self.pixel_transform not in ("identity", "flip_y"):
            raise ValueError("Unsupported intrinsics pixel transform")
        self.inverse = camera[
            "distortion_model"
        ] == "distortion.inverse_brown_conrady" and bool(np.any(self.dist != 0))
        if self.inverse:
            if self.dist.shape != (5,):
                raise ValueError(
                    "RealSense inverse Brown-Conrady requires five coefficients"
                )
            try:
                import pyrealsense2 as rs
            except ImportError as error:
                raise ValueError(
                    "Inverse Brown-Conrady calibration requires pyrealsense2 "
                    "in the collector's Python environment"
                ) from error
            self.rs = rs
            intrinsics = rs.intrinsics()
            intrinsics.width, intrinsics.height = camera["width"], camera["height"]
            intrinsics.fx, intrinsics.fy = self.K[0, 0], self.K[1, 1]
            intrinsics.ppx, intrinsics.ppy = self.K[0, 2], self.K[1, 2]
            intrinsics.model = rs.distortion.inverse_brown_conrady
            intrinsics.coeffs = self.dist.tolist()
            self.intrinsics = intrinsics
        elif (
            np.any(self.dist != 0)
            and camera["distortion_model"] != "distortion.brown_conrady"
        ):
            raise ValueError(
                f"Unsupported nonzero distortion: {camera['distortion_model']}"
            )
        self.pnp_dist = np.zeros(5) if self.inverse else self.dist

    def _to_intrinsic_pixels(self, points: Array) -> Array:
        """Map displayed image pixels into the factory-intrinsic pixel frame."""
        result = np.asarray(points, dtype=float).copy()
        if self.pixel_transform == "flip_y":
            result[..., 1] = self.height - 1 - result[..., 1]
        return result

    def _from_intrinsic_pixels(self, points: Array) -> Array:
        """Map factory-intrinsic pixels back into the displayed image frame."""
        return self._to_intrinsic_pixels(points)

    def pnp_points(self, points: Array) -> Array:
        """Return PnP pixels expressed in the factory-intrinsic frame."""
        points = self._to_intrinsic_pixels(points)
        if not self.inverse:
            return points
        rays = np.array(
            [
                self.rs.rs2_deproject_pixel_to_point(
                    self.intrinsics, pixel.tolist(), 1.0
                )
                for pixel in np.asarray(points).reshape(-1, 2)
            ],
            dtype=float,
        )
        pixels = rays @ self.K.T
        result = (pixels[:, :2] / pixels[:, 2:]).reshape(-1, 1, 2)
        if not np.isfinite(result).all():
            raise ValueError("RealSense deprojection produced non-finite corners")
        return result

    def project(self, points: Array, rvec: Array, tvec: Array) -> Array:
        """Project board points into the original, distorted camera image."""
        if not self.inverse:
            projected = cv2.projectPoints(points, rvec, tvec, self.K, self.dist)[0]
            return self._from_intrinsic_pixels(projected)
        rotation = cv2.Rodrigues(rvec)[0]
        camera_points = np.asarray(points).reshape(-1, 3) @ rotation.T + tvec.reshape(3)
        if not np.isfinite(camera_points).all() or np.any(camera_points[:, 2] <= 0):
            raise ValueError(
                "Cannot project points behind the camera or non-finite points"
            )
        pixels = np.array(
            [
                self.rs.rs2_project_point_to_pixel(self.intrinsics, point.tolist())
                for point in camera_points
            ],
            dtype=float,
        ).reshape(-1, 1, 2)
        if not np.isfinite(pixels).all():
            raise ValueError("RealSense projection produced non-finite pixels")
        return self._from_intrinsic_pixels(pixels)

    def draw_axes(self, image: Array, rvec: Array, tvec: Array, length: float) -> None:
        """Draw pose axes in the same raw pixel frame as the saved image."""
        if not self.inverse and self.pixel_transform == "identity":
            cv2.drawFrameAxes(image, self.K, self.dist, rvec, tvec, length)
            return
        axes = np.array([[0, 0, 0], [length, 0, 0], [0, length, 0], [0, 0, length]])
        pixels = np.rint(self.project(axes, rvec, tvec).reshape(-1, 2)).astype(int)
        for endpoint, color in zip(pixels[1:], [(0, 0, 255), (0, 255, 0), (255, 0, 0)]):
            cv2.line(image, tuple(pixels[0]), tuple(endpoint), color, 3)
