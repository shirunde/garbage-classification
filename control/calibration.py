"""Pixel-to-table calibration for a fixed-height, planar grasp workspace."""

from __future__ import annotations

import json
import math
from pathlib import Path

from control.poses import GRIPPER_OPEN


class CalibrationError(ValueError):
    """The requested pixel is not covered by a valid workspace calibration."""


class TaughtWorkspace:
    """Interpolate separately taught pickup and approach poses within four triangles."""

    def __init__(self, observation_joints_deg, samples):
        self.observation = self._angles(observation_joints_deg, (180, 180, 180, 180, 270, 180))
        if abs(self.observation[-1] - GRIPPER_OPEN) > 3:
            raise CalibrationError("请记录空夹爪张开时的相机观察位")
        if not isinstance(samples, list) or len(samples) != 5:
            raise CalibrationError("需要按周边顺序记录四个外围点，最后记录一个内部点")
        self.samples = []
        for sample in samples:
            if not isinstance(sample, dict):
                raise CalibrationError("示教点必须包含像素、抓取位和接近位")
            pixel = self._angles(sample.get("pixel"), (639, 479))
            pickup = self._angles(sample.get("pickup_joints_deg"), (180, 180, 180, 180, 270))
            approach = self._angles(sample.get("approach_joints_deg"), (180, 180, 180, 180, 270))
            if pickup == approach:
                raise CalibrationError("每个示教点须分别记录抓取位与接近位")
            self.samples.append((pixel, pickup, approach))
        perimeter = [sample[0] for sample in self.samples[:4]]
        center = self.samples[4][0]
        turns = [self._area(a, b, c) for a, b, c in zip(perimeter, perimeter[1:] + perimeter[:1],
                                                       perimeter[2:] + perimeter[:2])]
        orientation = 1 if turns[0] > 0 else -1
        if any(orientation * turn <= 0 for turn in turns):
            raise CalibrationError("外围示教点须按凸四边形周边顺序填写")
        if any(orientation * self._area(a, b, center) <= 0
               for a, b in zip(perimeter, perimeter[1:] + perimeter[:1])):
            raise CalibrationError("第五个点须严格位于示教区域内部")
        wrist = [pose[4] for _, pickup, approach in self.samples for pose in (pickup, approach)]
        if max(wrist) - min(wrist) > 90:
            raise CalibrationError("示教点混用了不同的腕部朝向，请统一抓取方向")

    @staticmethod
    def _angles(values, limits):
        if not isinstance(values, (list, tuple)) or len(values) != len(limits) or not all(
            type(value) in (int, float) and 0 <= value <= limit for value, limit in zip(values, limits)
        ):
            raise CalibrationError("示教配置存在缺失或越界的像素/关节角")
        return tuple(values)

    @staticmethod
    def _area(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
        if not isinstance(data, dict):
            raise CalibrationError("示教配置须为 JSON 对象")
        return cls(data.get("observation_joints_deg"), data.get("samples"))

    def detection_pixel(self, u, v):
        """Allow one pixel of detection jitter only at a taught corner."""
        try:
            self.poses_at(u, v)
        except CalibrationError:
            matches = [p for p, _, _ in self.samples[:4] if math.hypot(u-p[0], v-p[1]) <= 1]
            if len(matches) == 1:
                return matches[0]
            raise
        return u, v

    def poses_at(self, u, v):
        target = (u, v)
        if not all(math.isfinite(value) for value in target):
            raise CalibrationError("目标像素无效")
        for index in range(4):
            corners = (self.samples[index], self.samples[(index + 1) % 4], self.samples[4])
            a, b, c = (sample[0] for sample in corners)
            total = self._area(a, b, c)
            weights = (self._area(target, b, c) / total, self._area(a, target, c) / total,
                       self._area(a, b, target) / total)
            if min(weights) >= 0:
                poses = []
                for pose_index in (1, 2):
                    columns = zip(*(sample[pose_index] for sample in corners))
                    poses.append(tuple(round(sum(weight * angle for weight, angle in zip(weights, column)), 6)
                                       for column in columns))
                return tuple(poses)
        raise CalibrationError("目标在示教工作区外，本轮停止")


class CalibrationRecord:
    """Four image/table correspondences mapped into arm-base meters.

    Points must be ordered around the workspace in the same direction. Image
    points use the camera frame passed to the detector; base points are XY in
    the arm base frame. `fixed_height_m` is the calibrated grasp height.
    """

    def __init__(
        self,
        image_points=None,
        base_xy_points=None,
        fixed_height_m=None,
    ):
        self.image_points = self._points(image_points, "image_points")
        self.base_xy_points = self._points(base_xy_points, "base_xy_points")
        self.fixed_height = None if fixed_height_m is None else float(fixed_height_m)

    @staticmethod
    def _points(points, name):
        if points is None:
            return None
        parsed = [tuple(map(float, point)) for point in points]
        if len(parsed) != 4 or any(len(point) != 2 for point in parsed):
            raise CalibrationError(f"{name} must contain four (x, y) points")
        if not all(math.isfinite(value) for point in parsed for value in point):
            raise CalibrationError(f"{name} contains a non-finite value")
        return parsed

    @classmethod
    def load(cls, path):
        with Path(path).open("r", encoding="utf-8") as source:
            config = json.load(source)
        return cls(
            image_points=config.get("image_points_px"),
            base_xy_points=config.get("base_xy_points_m"),
            fixed_height_m=config.get("fixed_height_m"),
        )

    def ready(self):
        if (
            self.image_points is None
            or self.base_xy_points is None
            or self.fixed_height is None
            or not math.isfinite(self.fixed_height)
            or self.fixed_height < 0.2
        ):
            return False
        try:
            self._homography()
        except CalibrationError:
            return False
        return True

    def _homography(self):
        import numpy as np

        if (
            self.image_points is None
            or self.base_xy_points is None
            or self.fixed_height is None
            or not math.isfinite(self.fixed_height)
            or self.fixed_height < 0.2
        ):
            raise CalibrationError("Calibration needs four point pairs and a finite grasp height >= 0.2 m")
        rows = []
        values = []
        for (u, v), (x, y) in zip(self.image_points, self.base_xy_points):
            rows.append([u, v, 1, 0, 0, 0, -x * u, -x * v])
            values.append(x)
            rows.append([0, 0, 0, u, v, 1, -y * u, -y * v])
            values.append(y)
        try:
            coefficients = np.linalg.solve(np.asarray(rows, dtype=float), np.asarray(values, dtype=float))
        except np.linalg.LinAlgError as exc:
            raise CalibrationError("Calibration points are degenerate") from exc
        return np.append(coefficients, 1.0).reshape(3, 3)

    def _inside_image_workspace(self, u, v):
        inside = False
        points = self.image_points
        j = len(points) - 1
        for i, (xi, yi) in enumerate(points):
            xj, yj = points[j]
            if (yi > v) != (yj > v):
                crossing_x = (xj - xi) * (v - yi) / (yj - yi) + xi
                if u < crossing_x:
                    inside = not inside
            j = i
        return inside

    def pixel_to_plane(self, u, v):
        import numpy as np

        u, v = float(u), float(v)
        if not math.isfinite(u) or not math.isfinite(v):
            raise CalibrationError("Pixel coordinate is not finite")
        if self.image_points is None or not self._inside_image_workspace(u, v):
            raise CalibrationError("Detection is outside the calibrated workspace")
        homography = self._homography()
        mapped = homography @ np.asarray([u, v, 1.0], dtype=float)
        if abs(mapped[2]) < 1e-9:
            raise CalibrationError("Pixel maps to an invalid plane coordinate")
        x, y = mapped[:2] / mapped[2]
        if not np.isfinite(x) or not np.isfinite(y):
            raise CalibrationError("Pixel maps to a non-finite plane coordinate")
        return float(x), float(y), self.fixed_height
