"""Preview or run one pick in a calibrated camera workspace."""

import argparse
import json
import sys
from dataclasses import asdict
from math import hypot
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from control import poses
from control.calibration import CalibrationError, CalibrationRecord, TaughtWorkspace
from control.fixed_sort import TargetRejected, select_target
from control.kinematics import RosKinematicsClient
from control.position_sort import (
    DropRoute, check_calibration, execute_position, load_drop_poses, plan_position, plan_taught_position,
)


def detect_category(detector, frame, category):
    return next((item for item in detector.detect_all(frame) if item.cls == category), None)


def detect_single_in_workspace(detector, frame, location_check, category):
    candidates = []
    for item in detector.detect_all(frame):
        if item.conf < .7:
            continue
        try:
            location_check(item)
        except CalibrationError:
            continue
        candidates.append(item)
    if len(candidates) > 1:
        raise TargetRejected("工作区内检测到多个候选方块，请保留一个目标")
    target = next(iter(candidates), None)
    return target if target and (category is None or target.cls == category) else None


def read_target(camera_index, model, location_check, transform=None, image=None, category=None,
                single_in_workspace=False):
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
            if single_in_workspace:
                camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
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
        detector = AscendDetector(model_path=model, frame_source=frame_source,
                                  class_agnostic_nms=single_in_workspace)
        selected = detector
        if single_in_workspace:
            selected = SimpleNamespace(detect=lambda: detect_single_in_workspace(
                detector, frame_source(), location_check, category))
        elif category is not None:
            selected = SimpleNamespace(detect=lambda: detect_category(detector, frame_source(), category))
        if image:
            target = selected.detect()
            if target is None or target.conf < .7:
                raise ValueError("预检照片没有达到识别置信度的目标")
            location_check(target)
            return target
        target, observations = select_target(selected, location_check=location_check)
        if single_in_workspace and any(
            frame and frame["conf"] >= .7 and hypot(frame["u"] - target.u, frame["v"] - target.v) > 12
            for frame in observations
        ):
            raise TargetRejected("目标多帧位置波动过大，本轮停止", observations)
        return target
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
    argv = sys.argv[1:] if argv is None else argv
    parser = argparse.ArgumentParser(description=__doc__)
    mapping = parser.add_mutually_exclusive_group()
    mapping.add_argument("--calibration", type=Path)
    mapping.add_argument("--taught-calibration", type=Path, help="用实测示教点规划，本模式无需 ROS 逆解")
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
    parser.add_argument("--image", type=Path, help="预检使用的 640×480 已拍照片，仍需推理环境")
    parser.add_argument("--drop-poses", type=Path, help="当前图纸的投放点或分段路径 JSON")
    motion = parser.add_mutually_exclusive_group()
    motion.add_argument("--approach-only", action="store_true", help="空夹爪移到目标上方再返回")
    motion.add_argument("--pick-only", action="store_true", help="抓取并抬起后停住，保持夹紧")
    motion.add_argument("--execute", action="store_true", help="执行一次抓取和投放")
    parser.add_argument("--read-pose", action="store_true", help="只读取六个舵机角度，单独使用")
    args = parser.parse_args(argv)
    if argv == ["--read-pose"]:
        from control.arm import BoardArm

        try:
            print(json.dumps({"joints_deg": BoardArm().read_joints()}))
            return 0
        except Exception as exc:
            print(f"读取姿态失败：{exc}", file=sys.stderr)
            return 2
    if args.read_pose or not (args.calibration or args.taught_calibration or args.course_corners):
        parser.error("请指定标定方式，或单独使用 --read-pose")
    moving = args.execute or args.approach_only or args.pick_only
    if args.pick_only and not args.taught_calibration:
        parser.error("--pick-only 需要 --taught-calibration")
    if args.execute and args.taught_calibration and args.target_category:
        parser.error("按类别自动投放时不能使用 --target-category")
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
    if args.image and (moving or args.pixel or not args.taught_calibration):
        parser.error("--image 仅用于照片预检，不能同时指定像素或执行动作")
    if args.pixel and moving:
        parser.error("--pixel 仅用于坐标核对")
    if args.pixel and args.target_category:
        parser.error("--target-category 需要相机或照片输入")
    if args.map_only and not args.pixel:
        parser.error("--map-only 需要 --pixel U V")
    if args.taught_calibration and (args.clearance_m is not None or args.map_only):
        parser.error("示教配置包含两组关节角，像素预检只需 --pixel")
    if not args.taught_calibration and not args.map_only and args.clearance_m is None:
        parser.error("计算逆解或执行时需要 --clearance-m")
    try:
        drop_poses = load_drop_poses(args.drop_poses) if args.execute else {}
        if not args.taught_calibration and any(isinstance(route, DropRoute) for route in drop_poses.values()):
            raise ValueError("分段投放需要 --taught-calibration")
        workspace = TaughtWorkspace.load(args.taught_calibration) if args.taught_calibration else None
        calibration = None if workspace else CalibrationRecord.load(args.calibration)
        if args.map_only:
            check_calibration(calibration)
            x, y, z = calibration.pixel_to_plane(*args.pixel)
            print(json.dumps({"x_m": x, "y_m": y, "z_m": z}))
            return 0
        arm = None
        if workspace and moving:
            from control.arm import BoardArm

            arm = BoardArm()
            arm.require_pose(workspace.observation, tolerance=1)
        if calibration:
            check_calibration(calibration, args.clearance_m)
            solver = RosKinematicsClient()
        locate = workspace.detection_pixel if workspace else calibration.pixel_to_plane
        if args.pixel:
            u, v = args.pixel
            category = None
        else:
            print("请从标定时的观察姿态采集画面。", flush=True)
            target = read_target(args.camera, args.model, lambda item: locate(item.u, item.v),
                                 image=args.image, category=args.target_category,
                                 single_in_workspace=workspace is not None)
            u, v, category = target.u, target.v, target.cls
            if workspace:
                point = workspace.detection_pixel(u, v)
                if point != (u, v):
                    print(f"角点检测偏差不超过 1 像素，使用示教点 {(u, v)} -> {point}", flush=True)
                    u, v = point
        if args.execute and category not in drop_poses:
            raise ValueError(f"当前图纸尚无 {category} 的示教投放位")
        if workspace:
            plan = plan_taught_position(workspace, u, v, category)
        else:
            plan = plan_position(calibration, solver, u, v, args.clearance_m, category)
        print(json.dumps(asdict(plan), ensure_ascii=False, indent=2), flush=True)
        if moving:
            from control.arm import BoardArm

            inspect = None
            if args.approach_only:
                inspect = lambda: input("已到目标上方，核对夹爪位置后按 Enter 返回：")
            execute_position(arm if arm is not None else BoardArm(), plan, inspect_approach=inspect,
                             drop_pose=drop_poses.get(category), pick_only=args.pick_only,
                             observation=workspace.observation if workspace else None,
                             report_stage=(lambda stage: print(stage, flush=True)) if workspace else None)
            if args.pick_only:
                print("夹取和抬起命令已完成。夹爪保持闭合，实际夹持待核验。")
            else:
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
