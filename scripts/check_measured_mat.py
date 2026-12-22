"""Estimate block positions on the measured QST mat. No servo commands."""

import argparse
import json
import sys
from math import hypot
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from control.calibration import CalibrationError, TaughtWorkspace
from control.kinematics import RosKinematicsClient
from control.measured_mat import MeasuredMat, audit_residuals
from vision.detector import AscendDetector


def inspect_image(mat, detector, image, solver=None):
    import cv2

    if image is None or image.shape != (480, 640, 3):
        raise CalibrationError("需要机载相机的 640×480 彩色原图")
    shift = mat.register(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
    matches = [item for item in detector.detect_boxes(image) if item[1] >= .7]
    if len(matches) != 1:
        raise CalibrationError("画面须包含一个置信度达到 0.7 的方块")
    category, confidence, box = matches[0]
    result = mat.estimate(box, shift)
    result.update(category=category, confidence=float(confidence), box_px=box)
    if solver:
        joints = solver.solve_tabletop(*(v / 1000 for v in result["xy_mm"]))
        result["raw_ik_deg"] = [round(j, 2) for j in joints]
    return result


def compare_sample(result, sample):
    (u, v), pickup, _ = sample
    l, t, r, b = result["box_px"]
    if hypot((l+r)/2-u, (t+b)/2-v) > 5:
        raise CalibrationError("照片检测结果与对应示教点不匹配")
    result["taught_deg"] = pickup
    if "raw_ik_deg" in result:
        result["ik_minus_taught_deg"] = [
            round(a-b, 2) for a, b in zip(result["raw_ik_deg"], pickup)
        ]


def main():
    import cv2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mat", type=Path, default=ROOT / "config/qst-mat.json")
    parser.add_argument("--model", type=Path)
    parser.add_argument("--ros", action="store_true", help="仅查询桌面逆解")
    parser.add_argument("--output", type=Path)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", type=Path)
    source.add_argument("--camera", type=int)
    source.add_argument("--replay", type=Path, help="五点标定照片所在目录")
    parser.add_argument("--taught-calibration", type=Path)
    args = parser.parse_args()
    if bool(args.replay) != bool(args.taught_calibration):
        parser.error("--replay 和 --taught-calibration 须一起使用")
    mat = MeasuredMat(args.mat)
    solver = RosKinematicsClient() if args.ros else None
    detector = AscendDetector(model_path=args.model, camera_index=args.camera,
                              class_agnostic_nms=True)
    results = []
    try:
        if args.replay:
            workspace = TaughtWorkspace.load(args.taught_calibration)
            names = ["far-left", "far-right", "near-right", "near-left", "center"]
            for name, sample in zip(names, workspace.samples):
                suffix = "-current" if name == "center" else ""
                path = args.replay / f"{name}-observation{suffix}.jpg"
                result = inspect_image(mat, detector, cv2.imread(str(path)), solver)
                compare_sample(result, sample)
                results.append(dict(image=path.name, **result))
        else:
            if args.image:
                image = cv2.imread(str(args.image))
            else:
                camera = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
                try:
                    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    for _ in range(6):
                        ok, image = camera.read()
                        if not ok:
                            raise RuntimeError("相机读取失败")
                finally:
                    camera.release()
            results.append(inspect_image(mat, detector, image, solver))
    finally:
        detector.close()
    data = {"preview_only": True, "estimates": results}
    if args.replay and solver:
        data["audit"] = audit_residuals(results)
    report = json.dumps(data, indent=2)
    print(report)
    if args.output:
        args.output.write_text(report + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
