"""Read-only QST floor-plane estimates. No arm driver or trajectory generation."""

import json
from pathlib import Path

import numpy as np

from control.calibration import CalibrationError


def _edge(strip):
    # Columns cross the black line. Exclude solid objects, gaps and noisy scans.
    dark = strip < 85
    valid = (dark.sum(axis=0) >= 1) & (dark.sum(axis=0) <= 9)
    if valid.mean() < .65:
        raise CalibrationError("黑框被遮挡或画面偏离观察位")
    hits = dark.argmax(axis=0)[valid]
    if np.percentile(hits, 90) - np.percentile(hits, 10) > 14:
        raise CalibrationError("边线不稳定")
    return float(np.median(hits))


class MeasuredMat:
    def __init__(self, path):
        data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
        self.center = np.array(data["cross_xy_mm"], dtype=float)
        self.half = np.array(data["black_frame_mm"], dtype=float) / 2
        self.cube = float(data["cube_mm"])
        self.survey = data["survey"]
        if (data["frame_size_px"] != [640, 480] or self.center.shape != (2,)
                or self.half.shape != (2,) or not np.isfinite(self.center).all()
                or not np.isfinite(self.half).all() or not 0 < self.cube < 2 * min(self.half)):
            raise CalibrationError("分拣垫尺寸或坐标无效")
        # Two rows of the ground plane, from the far edge to the cross.
        points = self.survey["far_left_right_cross_right_left_px"]
        if np.shape(points) != (4, 2) or not np.isfinite(points).all():
            raise CalibrationError("缺少黑框标定参考点")
        rows, values = [], []
        for (u, v), (x, y) in zip(points, [(-1, 1), (1, 1), (1, 0), (-1, 0)]):
            rows.extend(([u, v, 1, 0, 0, 0, -x*u, -x*v],
                         [0, 0, 0, u, v, 1, -y*u, -y*v]))
            values.extend([x, y])
        try:
            self.matrix = np.append(np.linalg.solve(rows, values), 1.).reshape(3, 3)
        except np.linalg.LinAlgError as exc:
            raise CalibrationError("参考点无法确定透视变换") from exc

    def register(self, gray):
        """Estimate small image translations from two top and two right strips."""
        if gray.shape != (480, 640):
            raise CalibrationError("需要机载相机 640×480 原图")
        top = np.array([_edge(gray[25:102, 75:123]), _edge(gray[25:102, 402:475])]) + 25
        dy = top - self.survey["top_left_right_y_px"]
        right = np.array([510 + _edge(gray[165:220, 510:580].T),
                          535 + _edge(gray[325:375, 535:620].T)])
        # Right edge slopes by ~29 px over 157 rows in the reference image.
        dx = right - self.survey["right_upper_lower_x_px"] + dy.mean() * 29 / 157
        if np.ptp(dx) > 5 or np.ptp(dy) > 5 or abs(dx.mean()) > 18 or abs(dy.mean()) > 30:
            raise CalibrationError("黑框与参考图差异过大，请检查观察位和垫子")
        return np.array([dx.mean(), dy.mean()])

    def ground(self, pixel, shift):
        u, v = np.subtract(pixel, shift)
        x, y, z = self.matrix @ [u, v, 1.]
        if not np.isfinite([x, y, z]).all() or abs(z) < 1e-8:
            raise CalibrationError("无效的地面投影")
        return self.center + self.half * np.array([x, y]) / z

    def check_cube(self, xy):
        """Require the whole axis-aligned cube footprint to fit the measured frame."""
        xy = np.asarray(xy, dtype=float)
        if xy.shape != (2,) or not np.isfinite(xy).all():
            raise CalibrationError("方块中心坐标无效")
        if np.any(abs(xy - self.center) > self.half - self.cube / 2):
            raise CalibrationError(f"方块可能越过黑框，中心 ({xy[0]:.2f}, {xy[1]:.2f}) mm")

    def estimate(self, box, shift):
        """Assume an upright cube aligned with the printed square."""
        left, top, right, bottom = box
        if not (0 < left < right < 640 and 0 < top < bottom < 480):
            raise CalibrationError("检测框被截断或坐标无效")
        return self.estimate_contact(((left + right) / 2., bottom), shift)

    def estimate_contact(self, pixel, shift):
        contact = self.ground(pixel, shift)
        xy = contact + [0., self.cube / 2.]
        self.check_cube(xy)
        return {"xy_mm": xy.round(2).tolist(),
                "near_side_extrapolated": bool(contact[1] < self.center[1]),
                "image_shift_px": np.round(shift, 2).tolist()}


def audit_residuals(samples):
    """Leave one point out. Compare J1-J4 only, without commanding a wrist flip."""
    if len(samples) != 5:
        raise CalibrationError("需要五个示教点")
    xy = np.array([s["xy_mm"] for s in samples], dtype=float)
    raw = np.array([s["raw_ik_deg"] for s in samples], dtype=float)
    taught = np.array([s["taught_deg"] for s in samples], dtype=float)
    if (xy.shape != (5, 2) or raw.shape != (5, 5) or taught.shape != (5, 5)
            or not all(np.isfinite(a).all() for a in (xy, raw, taught))):
        raise CalibrationError("示教数据或逆解无效")
    # J1 uses a constant yaw offset. Model the pitch offsets as linear in reach.
    radius = np.linalg.norm(xy, axis=1)
    error = taught[:, :4] - raw[:, :4]
    remaining = []
    for i in range(len(xy)):
        train = np.arange(len(xy)) != i
        dr = radius[train] - radius[train].mean()
        if np.ptp(dr) < 1:
            raise CalibrationError("示教点前后距离不足")
        slopes = dr @ error[train, 1:] / (dr @ dr)
        correction = error[train].mean(axis=0)
        correction[1:] += slopes * (radius[i] - radius[train].mean())
        remaining.append(error[i] - correction)
    residual = np.abs(remaining)
    return {
        "raw_mae_deg_j1_to_j4": np.abs(error).mean(axis=0).round(2).tolist(),
        "leave_one_out_mae_deg_j1_to_j4": residual.mean(axis=0).round(2).tolist(),
        "leave_one_out_max_deg_j1_to_j4": residual.max(axis=0).round(2).tolist(),
        "taught_radius_mm": [round(float(radius.min()), 2), round(float(radius.max()), 2)],
        "taught_wrist_deg": taught[:, 4].tolist(),
        "raw_wrist_deg": raw[:, 4].tolist(),
    }
