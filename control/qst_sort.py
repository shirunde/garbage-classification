"""Plan one QST pick from measured floor coordinates and radial teaching samples."""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import atan2, degrees, hypot
from pathlib import Path
from statistics import median

import numpy as np

from control.calibration import CalibrationError
from control.measured_mat import MeasuredMat, _edge
from control.position_sort import DropRoute, PositionPlan, _lift_target, load_drop_poses, tool_rz


@dataclass(frozen=True)
class QstPlan(PositionPlan):
    center_mm: tuple
    inward_mm: float


class MissingDetection(CalibrationError):
    """No usable cube in this frame. A live camera can supply another frame."""


def _shift(gray, box):
    # Use the uncovered stretches of each border. A corner cube can cover
    # either of the two original registration strips.
    x0, y0, x1, y1 = box
    top, right = [], []
    for x, ref in zip(range(80, 481, 40), (56,55,55,54,54,55,56,57,59,62,65)):
        if y0 < 110 and x0-18 < x < x1+18:
            continue
        try:
            # After a cold start the far border can be as high as row 21.
            # Keep the whole line in view so its leading edge isn't clipped.
            top.append(6 + _edge(gray[6:102, x-12:x+12]) - ref)
        except CalibrationError:
            continue
    for y, ref in zip(range(120, 461, 40), (529,537.5,546,554,561,568,575,581,587)):
        if x1 > 496 and y0-18 < y < y1+18:
            continue
        try:
            right.append(505 + _edge(gray[y-12:y+12, 505:610].T) - ref)
        except CalibrationError:
            continue
    if len(top) < 5 or len(right) < 3 or np.ptp(top) > 7 or np.ptp(right) > 7:
        raise MissingDetection("可见黑框不足或与参考图不匹配")
    dy = median(top)
    dx = median(right) + dy * 29/157
    # Near the upper image limit, confirm the translation independently
    # against the center cross. Never clamp the measured offset.
    if -46 <= dy < -40 and abs(dx) <= 18 and len(top) >= 7 and len(right) >= 5:
        u,v = round(274+dx), round(254+dy)
        cross = gray[v-30:v+30,u-35:u+35] < 85
        rows = np.flatnonzero(cross.mean(axis=1) > .8)
        cols = np.flatnonzero(cross.mean(axis=0) > .8)
        if (1 <= rows.size <= 10 and 1 <= cols.size <= 10
                and abs(np.median(rows)-30) <= 10 and abs(np.median(cols)-35) <= 10
                and cross.mean() < .35):
            return (dx,dy)
    if not -40 <= dy <= 30 or abs(dx) > 18:
        raise MissingDetection(f"观察位或垫子偏移过大，黑框偏移 ({dx:.1f}, {dy:.1f}) px")
    return (dx, dy)


def _face_patch(image, box):
    l,t,r,b = box
    w, h = r-l, b-t
    return image[t+h//6:t+2*h//5, l+w//4:r-w//4].astype(float)


def compensate_mat(image):
    """Use the central white work surface as exposure reference, never the cube."""
    sample = image[100:420:6, 90:480:6]
    level = float(np.median(sample.min(axis=2)))
    gain = min(3.0, 165.0 / max(level, 1.0))
    if gain <= 1.05:
        return image, level, 1.0
    lut = np.minimum(np.rint(np.arange(256) * gain), 255).astype(np.uint8)
    return lut[image], level, round(gain, 3)


def _right_strip(image, box):
    # Historical false positives touch the right edge and exceed cube height.
    # Keep ambiguous or colored regions, even when their model score is low.
    l,t,r,b = box
    if not (515 <= l < r == 640 and 0 <= t < b <= 480 and b-t > 215):
        return False
    strip = image[t:b,l:r].astype(float)
    neutral = (np.ptp(strip, axis=2) < 40) & (strip.min(axis=2) >= 90)
    return neutral.mean() >= .85 and not any(
        mask.mean() > .05 for mask in _color_masks(strip).values())


def _mat_corner_artifact(image, box):
    # The OM can detect the rounded lower right frame as a second cube,
    # even at high confidence. Only discard it on a bright neutral surface.
    l,t,r,b = box
    if not (0 <= l < r <= 640 and 0 <= t < b <= 480
            and r >= 580 and b >= 478 and r-l >= 45 and b-t >= 95):
        return False
    patch = _face_patch(image, box)
    neutral = (np.ptp(patch, axis=2) < 30) & (patch.min(axis=2) >= 85)
    return neutral.mean() >= .90


def _color_masks(patch):
    blue, green, red = patch.transpose(2,0,1)
    return {
        "recyclable": (blue > green+32) & (blue > red+32),
        "kitchen": (green > red+20) & (green > blue+12),
        "hazardous": (red > blue+32) & (red > green+42) & (green < .58*red),
        "other": (green > .61*red) & (red > .85*green) & (blue+40 < np.minimum(green,red)),
    }


def cube_face(image, box):
    """Use only the solid top face of the four course cubes, in BGR order."""
    for category, mask in _color_masks(_face_patch(image, box)).items():
        if mask.mean() >= .8:
            return category
    raise MissingDetection("方块顶面颜色不清晰")


def _solid_span(image, box, dy):
    """Find both visible sides of one solid face independently of YOLO width."""
    l,t,r,b = box
    h = b-t
    width = 118.60 + .06828*(t-dy)
    band = image[t+h//6:t+2*h//5].astype(float)
    matches = []
    for category, mask in _color_masks(band).items():
        dense = mask.mean(axis=0) >= .7
        edges = np.flatnonzero(np.diff(np.r_[False, dense, False]))
        for left, right in edges.reshape(-1,2):
            if (left == 0 or right == image.shape[1] or
                    not .65*width <= right-left <= 1.18*width or
                    min(right,r)-max(left,l) < .75*(right-left)):
                continue
            if mask[:,left:right].mean() >= .8:
                # A loose box can start above the cube. Anchor the height
                # estimate to the first broad row of the same colored face.
                top = image[t:t+h//5,left:right].astype(float)
                rows = np.flatnonzero(_color_masks(top)[category].mean(axis=1) >= .65)
                if rows.size:
                    matches.append((category, int(left), int(right), t+int(rows[0])))
    if len(matches) > 1:
        raise MissingDetection("检测框内有多个纯色顶面")
    return matches[0] if matches else None


def _expected_bottom(top, dy):
    return round(top + 141 + .14*(top-dy))


def contact_row(gray, box, dy):
    """Check for a coherent dark-to-light seam below a truncated YOLO side."""
    l,t,r,b = box
    expected = _expected_bottom(t, dy)
    if expected > 474 or b > expected + 14:
        if abs(b-expected) <= 14:
            return b
        raise MissingDetection("方块底边可能出画")
    strip = gray[expected-18:expected+19, l+(r-l)//4:r-(r-l)//4].astype(float)
    contrast = strip[4:] - strip[:-4]
    rows = np.argmax(contrast,axis=0)
    mid = np.median(rows)
    valid = (np.abs(rows-mid) <= 5) & (contrast.max(axis=0) > 40)
    if valid.mean() < .7:
        if abs(b-expected) <= 14:
            return b
        raise MissingDetection("无法定位方块贴垫侧边")
    return int(expected - 16 + round(float(mid)))


def _edge_contact(box, dy):
    """Recover the bottom midpoint from visible edges at the QST observation pose."""
    l,t,r,b = box
    # Fits to ten full detections of the 30 mm cubes. The top row relative
    # to the survey predicts width and height. Never clamp to a mat boundary.
    row = t - dy if t else (b - dy - 143.84) / 1.11293
    width = 118.60 + .06828 * row
    height = 143.84 + .11293 * row
    if not (-50 <= row <= 375 and r < 640 and
            (abs(r-l-width) <= 12 if l else .34*width <= r <= width) and
            (abs(b-t-height) <= 12 if t and b < 480 else .60*height <= b-t <= height)):
        raise MissingDetection("画面边缘的可见部分不足以定位方块")
    u = (l+r)/2 if l else r-width/2
    return u, b if b < 480 else t+height


class QstPlanner:
    def __init__(self, config):
        config = Path(config)
        self.mat = MeasuredMat(config / "qst-mat.json")
        data = json.loads((config / "qst-reach.json").read_text(encoding="utf-8"))
        self.observation = tuple(data["observation"])
        self.rows = data["profiles"]
        self.zero = data["base_zero_deg"]
        self.wrist = data["wrist_deg"]
        if (self.observation != (90,125,3,3,90,60) or self.wrist != 269
                or not 89 <= self.zero <= 93 or len(self.rows) < 2
                or any(a["mm"] >= b["mm"] for a,b in zip(self.rows, self.rows[1:]))):
            raise CalibrationError("分拣垫配置与观察姿态不匹配")
        self.routes = load_drop_poses(config / "position-drop-qst.json")
        self.routes.update(load_drop_poses(config / "qst-extra-drops.json"))
        for category, base in {"other":131, "kitchen":146, "recyclable":34, "hazardous":48}.items():
            route = self.routes.get(category)
            if not isinstance(route, DropRoute) or any(
                    p[0] != base or p[4] != self.wrist or tool_rz(p)[1] < 10
                    for p in route.waypoints):
                raise CalibrationError(f"投放路线与当前图纸不符 {category}")

    def plan(self, x, y, category, pixel=None):
        if category not in self.routes:
            raise CalibrationError("类别无投放路径")
        self.mat.check_cube((x, y))
        # Keep the detected center for frame validation. At the far edge select
        # a contact inside the cube, never closer than 1/6 side to its edge.
        radius = hypot(x, y)
        lo, hi = self.rows[0]["mm"], self.rows[-1]["mm"]
        inward = max(0., radius-hi)
        if radius < lo or inward > self.mat.cube / 3 or radius == 0:
            raise CalibrationError(f"距轴心 {radius:.2f} mm，姿态表 {lo}～{hi} mm 内无合适抓点")
        r = min(radius, hi)
        contact = (x * (r/radius), y * (r/radius))
        base = round(self.zero - degrees(atan2(x, y)))
        if not 0 <= base <= 180:
            raise CalibrationError(f"底座目标角 {base}° 超出舵机范围")
        for a, b in zip(self.rows, self.rows[1:]):
            if a["mm"] <= r <= b["mm"]:
                break
        else:
            raise CalibrationError("抓点缺少相邻的姿态数据")
        weight = (r-a["mm"])/(b["mm"]-a["mm"])

        def pose(key):
            angles = tuple(round(i+(j-i)*weight) for i,j in zip(a[key], b[key]))
            if len(angles) != 3 or not (4 <= angles[0] <= 75 and
                                       35 <= angles[1] <= 85 and 15 <= angles[2] <= 82):
                raise CalibrationError("关节角超出试验范围")
            return (base, *angles, self.wrist)

        pickup, above = pose("pick"), pose("above")
        pr, pz = tool_rz(pickup)
        ar, az = tool_rz(above)
        if not (10 <= pz <= 32 and 52 <= az <= 105 and az-pz >= 32
                and 22 <= pr-r <= 42 and abs(ar-pr) <= 12):
            raise CalibrationError("姿态高度或前后偏差异常")
        try:
            _lift_target(above, pickup)
        except RuntimeError as exc:
            raise CalibrationError(f"目标 ({x:.1f}, {y:.1f}) mm 无可用回抬姿态") from exc
        # Heights are only forward-model estimates; never pass these to direct XYZ IK.
        xy_m = tuple(v/1000 for v in contact)
        return QstPlan(category, pixel, (*xy_m, pz/1000), (*xy_m, az/1000),
                       pickup, above, (x,y), inward)

    def locate(self, gray, detections, image, *, live=False):
        if gray.shape != (480,640):
            raise CalibrationError("需 640×480 机载画面")
        # OM sometimes labels the strip outside the right border as a second
        # blue block. Its left edge is beyond even the rightmost valid center.
        visible = [d for d in detections if not
                   (d[1] < .7 and d[2][0] >= 550 and d[2][2] == 640)]
        candidates = [d for d in visible if d[1] >= .5]
        if len(candidates) > 1:
            candidates = [d for d in candidates if not _mat_corner_artifact(image, d[2])
                          and not _right_strip(image, d[2])]
        if len(candidates) == 2:
            # At the left crop the detector can split the lid and the side.
            # Require a continuous, single-color lid and the predicted full
            # height. The original upper box must still pass contact_row.
            upper, lower = sorted(candidates, key=lambda d: d[2][1])
            l,t,r,b = upper[2]
            x,y,z,end = lower[2]
            if (l == x == 0 and 60 <= r <= 155 and abs(r-z) <= 5
                    and 0 < t < y <= b-25 and 95 <= b-t <= 150
                    and b < end < 480 and abs(end-_expected_bottom(t,0)) <= 14):
                band = image[t+12:y+15,r//4:3*r//4].astype(float)
                if any(np.all(mask.mean(axis=1) >= .8)
                       for mask in _color_masks(band).values()):
                    candidates = [upper]
        # A weak box still needs independent top-face color confirmation
        # and three stable live localizations. Never choose among weak boxes.
        if len(candidates) == 2:
            # One lid and a short printed side can be reported separately.
            # Use the upper box only if its independent contact seam matches
            # the expected cube height and the lower patch has no solid face.
            upper, lower = sorted(candidates, key=lambda d: d[2][1])
            l,t,r,b = upper[2]
            x,y,z,end = lower[2]
            if (0 < l < r < 640 and 0 <= x < z <= 640 and 0 < t < b < 480
                    and y < end <= 480 and 95 <= b-t <= 140 and 95 <= y-t <= 140
                    and abs(y-b) <= 18 and abs(l-x) <= 15 and abs(r-z) <= 15
                    and 60 <= end-y <= 130 and 95 <= r-l <= 180
                    and upper[0] == lower[0] and upper[1] >= .7):
                patch = _face_patch(image, lower[2])
                if (not any(mask.mean() > .25 for mask in _color_masks(patch).values())
                        and cube_face(image, upper[2]) == upper[0]):
                    dy = _shift(gray, upper[2])[1]
                    seam = contact_row(gray, upper[2], dy)
                    if y+25 <= seam <= end+5 and abs(seam-_expected_bottom(t,dy)) <= 14:
                        candidates = [upper]
        if not candidates and len(visible) == 1 and .25 <= visible[0][1] < .5:
            candidates = visible
        if not candidates:
            raise MissingDetection("未检测到清晰方块")
        if len(candidates) != 1:
            raise MissingDetection(f"检测到 {len(candidates)} 个候选目标，需要一个清晰、独立的方块")
        category, conf, box = candidates[0]
        if not (.25 if live else .7) <= conf <= 1:
            raise CalibrationError(f"方块识别置信度不足 ({conf:.3f})")
        l,t,r,b = box
        clipped = l == 0 or t == 0 or b == 480
        if not (0 <= l < r < 640 and 0 <= t < b <= 480 and
                (45 if clipped else 75) <= r-l <= 190 and 95 <= b-t <= 215):
            raise MissingDetection("检测尺寸与 3 厘米方块不符")
        shift = _shift(gray, box)
        # A cropped top can jitter a few pixels inside the image. Only use
        # the visible bottom as the anchor if the box is also short.
        if 0 < t <= 5 and b < _expected_bottom(t, shift[1]) - 14:
            clipped = True
            # Normalize for the projection only. Keep the actual detector
            # coordinates for the color sample, logging and replay.
            t = 0
        span = None if clipped else _solid_span(image, box, shift[1])
        face = span[0] if span else cube_face(image, box)
        if clipped:
            # Cropping confuses the model label. Use the solid face just
            # like an interior box, after verifying projected cube geometry.
            if self.mat.cube != 30:
                raise CalibrationError("画面边缘的定位仅适用于 3 厘米方块")
            # Left crop: the detector sometimes ends at the colored lid.
            # Use the visible seam on the mat only if supported by contrast,
            # then validate the reconstructed box with the usual edge model.
            if l == 0 and t > 0 and b < 480 and b < _expected_bottom(t, shift[1]) - 14:
                b = contact_row(gray, box, shift[1])
            u, bottom = _edge_contact((l,t,r,b), shift[1])
            result = self.mat.estimate_contact((u,bottom), shift)
        else:
            if not span and conf < .7 and face != category:
                raise MissingDetection("低置信度目标与方块颜色不一致")
            if span:
                _, l, r, face_top = span
                if b > _expected_bottom(t, shift[1]) + 14:
                    t = face_top
            bottom = contact_row(gray, (l,t,r,b), shift[1])
            result = self.mat.estimate((l,t,r,bottom), shift)
        return dict(result, category=face, model_category=category, contact_row=bottom,
                    edge_estimate=clipped, confidence=float(conf), box_px=box,
                    face_span_px=[l,r] if span else None)

    def consensus(self, frames):
        if len(frames) < 3 or len({f["category"] for f in frames}) != 1:
            raise MissingDetection("三帧识别类别不一致")
        # Edge boxes already passed the projected size check. Require a
        # stable face color and position across all three frames either way.
        if any(not f.get("edge_estimate") and not f.get("face_span_px") and f.get("confidence", 1) < .7
               and f.get("model_category") != f["category"]
               for f in frames):
            raise MissingDetection("低置信度目标与方块颜色不一致")
        xy = np.array([f["xy_mm"] for f in frames])
        if not np.isfinite(xy).all() or np.ptp(xy,axis=0).max() > 3:
            raise MissingDetection("目标移动或定位不稳定")
        for f in frames:
            self.plan(*f["xy_mm"], f["category"])
        l,t,r,b = np.median([f["box_px"] for f in frames],axis=0)
        x,y = np.median(xy,axis=0)
        u = np.median([np.mean(f.get("face_span_px") or f["box_px"][::2]) for f in frames])
        return self.plan(float(x), float(y), frames[0]["category"], (u,(t+b)/2))
