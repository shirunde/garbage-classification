"""Preview or run one planar pick using a measured workspace calibration."""

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from control import poses
from control.calibration import CalibrationRecord
from control.fixed_sort import select_target
from control.kinematics import RosKinematicsClient
from control.position_sort import check_calibration, execute_position, load_drop_poses, plan_position


def detect_category(detector, frame, category):
    return next((item for item in detector.detect_all(frame) if item.cls == category), None)


def read_target(camera_index, model, location_check, transform=None, image=None, category=None):
    import cv2
    from vision.detector import AscendDetector
    from vision.live_camera import camera_source_if_running

    read_frame = None if image else camera_source_if_running(cv2, camera_index)
    camera = None
    detector = None
    try:
        if image:
            frame = cv2.imread(str(image))
            if frame is None or frame.shape[:2] != (480, 640):
                raise ValueError("预检照片必须是 640×480")
            read_frame = lambda: frame.copy()
        elif read_frame is None:
            camera = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
            if not camera.isOpened():
                raise RuntimeError("无法打开相机")
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

            def read_frame():
                ok, frame = camera.read()
                if not ok or frame is None or frame.shape[:2] != (480, 640):
                    raise RuntimeError("相机未返回标定使用的 640×480 画面")
                return frame

        if not image:
            for _ in range(5):
                read_frame()
        frame_source = (lambda: transform(read_frame())) if transform else read_frame
        detector = AscendDetector(model_path=model, frame_source=frame_source)
        selected = detector
        if category is not None:
            selected = SimpleNamespace(detect=lambda: detect_category(detector, frame_source(), category))
        if image:
            target = selected.detect()
            if target is None or target.conf < .7:
                raise ValueError("预检照片没有达到识别置信度的目标")
            location_check(target)
            return target
        return select_target(selected, location_check=location_check)[0]
    finally:
        try:
            if detector is not None:
                detector.close()
        finally:
            if camera is not None:
                camera.release()


def preview_course_map(corners, camera_index, model, image, category=None):
    import cv2
    import numpy as np

    from control.fixed_sort import TargetRejected

    source = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    if not np.isfinite(source).all() or not cv2.isContourConvex(source) or abs(cv2.contourArea(source)) < 10000:
        raise ValueError("请按左上、右上、右下、左下填写有效的黑框四角")
    dest = np.float32([(0, 0), (640, 0), (640, 480), (0, 480)])
    matrix = cv2.getPerspectiveTransform(source, dest)

    def transform(frame):
        return cv2.warpPerspective(frame, matrix, (640, 480))

    def check_location(target):
        if not (24 <= target.u <= 616 and 24 <= target.v <= 456):
            raise TargetRejected("目标靠近课例估算的工作区边界")

    target = read_target(camera_index, model, check_location, transform, image, category)
    x = (target.u - 320) / 4000
    y = 0.19 + (480 - target.v) / 3750
    joints = RosKinematicsClient().solve_tabletop(x, y)
    print(json.dumps({"mode": "course_tabletop_preview", "category": target.cls,
                      "corrected_pixel": [target.u, target.v], "course_xy_m": [x, y],
                      "ik_joints_deg": joints}, ensure_ascii=False, indent=2))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mapping = parser.add_mutually_exclusive_group(required=True)
    mapping.add_argument("--calibration", type=Path)
    mapping.add_argument("--course-corners", type=float, nargs=8, metavar="PX",
                         help="课例桌面逆解预检，填左上、右上、右下、左下四对像素")
    parser.add_argument("--clearance-m", type=float)
    parser.add_argument("--pixel", type=float, nargs=2, metavar=("U", "V"),
                        help="手动输入原图像素，仅计算，不下发动作")
    parser.add_argument("--map-only", action="store_true",
                        help="配合 --pixel 在本机换算基座坐标，无需主板或 ROS")
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--model")
    parser.add_argument("--target-category", choices=tuple(poses.BIN_POSES),
                        help="单类调试时仅从指定类别的检测结果选目标")
    parser.add_argument("--image", type=Path, help="课例桌面预检使用的已拍照片")
    parser.add_argument("--drop-poses", type=Path, help="当前图纸的类别到投放关节角 JSON")
    motion = parser.add_mutually_exclusive_group()
    motion.add_argument("--approach-only", action="store_true", help="空夹爪移到目标上方再返回")
    motion.add_argument("--execute", action="store_true", help="执行一次抓取和投放")
    args = parser.parse_args(argv)
    if args.execute and args.drop_poses is None:
        parser.error("--execute 需要 --drop-poses 提供当前图纸的投放位")
    if args.drop_poses is not None and not args.execute:
        parser.error("--drop-poses 需要配合 --execute")
    if args.course_corners:
        if args.execute or args.approach_only or args.map_only or args.pixel or args.clearance_m is not None:
            parser.error("--course-corners 仅用于课例坐标与桌面逆解预检")
        try:
            preview_course_map(args.course_corners, args.camera, args.model, args.image, args.target_category)
        except Exception as exc:
            print(f"桌面逆解预检已停止：{exc}", file=sys.stderr)
            return 2
        return 0
    if args.image:
        parser.error("--image 需要配合 --course-corners")
    if args.pixel and (args.approach_only or args.execute):
        parser.error("--pixel 仅用于坐标核对")
    if args.pixel and args.target_category:
        parser.error("--target-category 需要相机或照片输入")
    if args.map_only and not args.pixel:
        parser.error("--map-only 需要 --pixel U V")
    if not args.map_only and args.clearance_m is None:
        parser.error("计算逆解或执行时需要 --clearance-m")
    try:
        drop_poses = load_drop_poses(args.drop_poses) if args.execute else {}
        calibration = CalibrationRecord.load(args.calibration)
        if args.map_only:
            check_calibration(calibration)
            x, y, z = calibration.pixel_to_plane(*args.pixel)
            print(json.dumps({"x_m": x, "y_m": y, "z_m": z}))
            return 0
        check_calibration(calibration, args.clearance_m)
        solver = RosKinematicsClient()
        if args.pixel:
            u, v = args.pixel
            category = None
        else:
            print("请从标定时的观察姿态采集画面。", flush=True)
            target = read_target(args.camera, args.model,
                                 lambda item: calibration.pixel_to_plane(item.u, item.v),
                                 category=args.target_category)
            u, v, category = target.u, target.v, target.cls
        if args.execute and category not in drop_poses:
            raise ValueError(f"当前图纸尚无 {category} 的示教投放位")
        plan = plan_position(calibration, solver, u, v, args.clearance_m, category)
        print(json.dumps(asdict(plan), ensure_ascii=False, indent=2), flush=True)
        if args.execute or args.approach_only:
            from control.arm import BoardArm

            inspect = None
            if args.approach_only:
                inspect = lambda: input("已到目标上方，核对夹爪位置后按 Enter 返回：")
            execute_position(BoardArm(), plan, inspect_approach=inspect,
                             drop_pose=drop_poses.get(category))
            print("动作序列完成，请现场核对对点或投放结果。")
    except KeyboardInterrupt:
        print("已中止。", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"本轮已停止：{exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
