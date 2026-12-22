"""One QST pick and placement, or preview live frames, files or nine test locations."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import re
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from control.qst_sort import MissingDetection, QstPlanner, compensate_mat
from control.position_sort import _execute_measured, execute_position, return_open_from_transfer
from vision.detector import AscendDetector
from vision.live_camera import camera_source_if_running


def grid(planner):
    cx, cy = planner.mat.center
    dx, dy = planner.mat.half - planner.mat.cube / 2
    return [planner.plan(float(x), float(y), "recyclable")
            for y in (cy+dy, cy, cy-dy) for x in (cx-dx, cx, cx+dx)]


def locate_live(planner, samples, record):
    """Try consecutive triples. Keep only the accepted window for lift replay."""
    window = record["frames"] = []
    raw = record["detections"] = []
    reason = "未检测到清晰方块"
    for gray, boxes, image in samples:
        raw.append(boxes)
        try:
            frame = planner.locate(gray, boxes, image, live=True)
        except MissingDetection as exc:
            window.clear()
            reason = str(exc)
            continue
        window.append(frame)
        del window[:-3]
        if len(window) < 3:
            reason = "连续定位不足三帧"
            continue
        try:
            return planner.consensus(window)
        except MissingDetection as exc:
            reason = str(exc)
    raise MissingDetection(f"连续采集 {len(raw)} 帧后仍无法确认方块，{reason}")


def acquire(planner, args, record):
    import cv2
    model = args.model
    if not model:
        rel = Path("models/blocks4_v3/blocks4_yolov8n.om")
        model = next((p/rel for p in (ROOT, ROOT.parent) if (p/rel).is_file()), ROOT/rel)
    detector = AscendDetector(model_path=model, class_agnostic_nms=True)
    camera = None
    try:
        if args.image:
            image = cv2.imread(str(args.image))
            if image is None:
                raise ValueError("无法读取照片")
            def read():
                return image
        else:
            read = camera_source_if_running(cv2, args.camera)
            if read is None:
                camera = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
                camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

                def read():
                    ok, frame = camera.read()
                    if not ok:
                        raise RuntimeError("机载相机读取失败")
                    return frame
                for _ in range(9):
                    read()
        def samples():
            for _ in range(1 if args.image else 12):
                frame = read()
                if frame is None or frame.shape != (480, 640, 3):
                    raise ValueError("需要标定观察位的 640×480 原图")
                frame, level, gain = compensate_mat(frame)
                record.setdefault("exposure", []).append({"mat_level": level, "gain": gain})
                yield cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), detector.detect_boxes(frame), frame

        if not args.image:
            return locate_live(planner, samples(), record)
        gray, boxes, frame = next(samples())
        record["detections"] = [boxes]
        f = planner.locate(gray, boxes, frame)
        record["frames"] = [f]
        l,t,r,b = f["box_px"]
        return planner.plan(*f["xy_mm"], f["category"], ((l+r)/2, (t+b)/2))
    finally:
        if camera is not None:
            camera.release()
        detector.close()


def _refused_start(record):
    """Recognize only a sort/home that refused the pose before any motion."""
    stages = record.get("stages", [])
    if (not (record.get("execute") or record.get("home")) or record.get("completed")
            or "plan" in record or "resumed_from" in record or len(stages) != 2
            or stages[0] != "检查观察位和空爪"):
        return None
    match = re.fullmatch(r"本轮停止：仅允许从已知张爪过渡位回位，实际 (\(\d+(?:, \d+){5}\))，保持停止",
                         stages[1])
    return match[1] if match else None


def latest_lift_record(directory, *, empty=False):
    # A no-motion retry must not hide the held cube. Never search past an
    # actual movement, another resume, a completed run or an unknown failure.
    refused = set()
    paths = sorted(directory.glob("qst-*.json"), key=lambda p: (p.stat().st_mtime_ns, p.name),
                   reverse=True)
    for path in paths:
        record = json.loads(path.read_text(encoding="utf-8"))
        pose = _refused_start(record)
        if pose:
            refused.add(pose)
            continue
        if refused:
            stages = record.get("stages", [])
            pose = next(iter(refused))
            expected = f"停止回抬：{pose}" if empty else f"实际 {pose}，停止搬运"
            if len(refused) != 1 or not stages or expected not in stages[-1]:
                raise ValueError("重试时的姿态与上次抬升中断记录不一致，保持停止")
        return path
    raise ValueError("没有可继续的分拣记录")


def missed_pick(planner, path):
    record = json.loads(path.read_text(encoding="utf-8"))
    stages = record.get("stages", [])
    if (not record.get("execute") or record.get("completed") or len(stages) < 2
            or stages[-2] != "抓取位已到达"):
        raise ValueError("最近一轮没有在低位空夹后停止")
    match = re.fullmatch(r"本轮停止：夹爪未闭合或接近空夹，停止回抬：(\(\d+(?:, \d+){5}\))", stages[-1])
    if not match:
        raise ValueError("最近一轮没有空夹记录")
    pose = tuple(map(int, match[1][1:-1].split(", ")))
    plan = planner.consensus(record["frames"])
    if pose[5] not in (133,134) or tuple(record["plan"]["pickup_joints_deg"]) != plan.pickup_joints_deg:
        raise ValueError("空夹读数或原抓取姿态不符")
    return plan, pose


def interrupted_lift(planner, path):
    """Only resume a stopped lift, never an earlier run or a partly executed transfer."""
    previous = json.loads(path.read_text(encoding="utf-8"))
    stages = previous["stages"]
    if (not previous.get("execute") or previous.get("completed") or len(stages) < 2
            or not stages[-1].startswith(("本轮停止：抬升后关节偏离目标", "本轮停止：抬升不足"))):
        raise ValueError("最近一次没有可继续的抬升记录")
    match = re.fullmatch(r"夹紧后六轴回读 \(([0-9, ]+)\)，回抬目标 .*", stages[-2])
    if not match:
        raise ValueError("缺少夹紧后的六轴记录")
    before = tuple(int(n) for n in match[1].split(","))
    plan = planner.consensus(previous["frames"])
    if (len(before) != 6 or any(abs(a-b) > 3 for a,b in zip(before, plan.pickup_joints_deg))
            or previous["plan"]["category"] != plan.category
            or tuple(previous["release"]) != planner.routes[plan.category].waypoints[-1]):
        raise ValueError("夹持记录或投放配置不匹配")
    return plan, before


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--grid", action="store_true", help="离线检查九个点，不连接机械臂")
    group.add_argument("--image", type=Path, help="历史图片仅预检")
    group.add_argument("--execute", action="store_true", help="从观察位或已知空爪过渡位开始，实时识别并分拣一次")
    group.add_argument("--resume", action="store_true", help="仅从最近一次抬升中断处继续搬运，需确认原方块仍夹稳且已离地")
    group.add_argument("--home", action="store_true", help="清空活动范围后，仅从已知空爪过渡位回观察位")
    group.add_argument("--empty", action="store_true", help="仅在现场确认低位空夹且活动范围清空后回观察位")
    group.add_argument("--status", action="store_true", help="仅读取六轴角度，不移动机械臂")
    parser.add_argument("--model", type=Path)
    parser.add_argument("--camera", type=int, default=0)
    args = parser.parse_args(argv)
    planner = QstPlanner(ROOT / "config")
    if args.grid:
        for plan in grid(planner):
            print("center mm", plan.center_mm, "inward mm", round(plan.inward_mm, 2),
                  "pick", plan.pickup_joints_deg, "above", plan.approach_joints_deg)
        return 0
    start = time.monotonic()
    record = {"execute": args.execute, "home": args.home, "stages": [], "elapsed_s": [], "completed": False}
    path = ROOT / "records" / f"qst-{time.time_ns()}.json"

    def stage(message):
        print(message, flush=True)
        record["stages"].append(message)
        record["elapsed_s"].append(round(time.monotonic() - start, 2))
        if args.execute or args.home or record.get("resumed_from") or record.get("empty_from"):
            path.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")

    try:
        if args.empty:
            from control.arm import BoardArm
            previous = latest_lift_record(path.parent, empty=True)
            plan, pose = missed_pick(planner, previous)
            arm = BoardArm(fast_feedback=True)
            def recovery_stage(message):
                record["empty_from"] = previous.name
                stage(message)
            _execute_measured(arm, plan, planner.observation, planner.routes[plan.category],
                              None, False, recovery_stage, empty_from=pose)
            record["completed"] = True
            stage("空夹回位完成，未投放")
            return 0
        if args.resume:
            from control.arm import BoardArm
            previous = latest_lift_record(path.parent)
            plan, before = interrupted_lift(planner, previous)
            route = planner.routes[plan.category]
            record.update(resumed_from=previous.name, plan=asdict(plan), release=route.waypoints[-1])
            arm = BoardArm(fast_feedback=True)
            _execute_measured(arm, plan, planner.observation, route, None, False, stage,
                              resume_hold=before)
            record["completed"] = True
            stage("已松爪并回观察位，落点待核验")
            return 0
        if args.status:
            from control.arm import BoardArm
            actual = BoardArm().read_joints(qst_start=True)
            print("六轴回读", actual, "观察位", planner.observation)
            if min(actual[2:4]) < 0:
                print("3、4 号中负角度为零点附近的原始反馈换算值，仅用于检查开机姿态")
            return 0
        if args.execute or args.home:
            from control.arm import BoardArm
            path.parent.mkdir(exist_ok=True)
            arm = BoardArm(fast_feedback=args.execute)
            stage("检查观察位和空爪")
            return_open_from_transfer(arm, planner.observation, stage)
            if args.home:
                record["completed"] = True
                stage("已在观察位，未启动分拣")
                return 0
        plan = acquire(planner, args, record)
        record["plan"] = asdict(plan)
        route = planner.routes[plan.category]
        record["release"] = route.waypoints[-1]
        if not args.execute:
            print(json.dumps(record, ensure_ascii=False), flush=True)
        else:
            print(f"采集 {len(record['detections'])} 帧，目标 {plan.category}，"
                  f"中心 ({plan.center_mm[0]:.1f}, {plan.center_mm[1]:.1f}) mm", flush=True)
        if args.execute:
            if plan.inward_mm:
                stage(f"远端抓点向底座偏移 {plan.inward_mm:.1f} mm")
            stage("三帧定位通过，开始一次分拣")
            execute_position(arm, plan, observation=planner.observation, drop_pose=route,
                             report_stage=stage, measured=True)
            record["completed"] = True
            stage("已松爪并回观察位，落点待核验")
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        stage(f"本轮停止：{exc or '中断'}")
        if args.execute and "接近空夹，停止回抬" in str(exc) and str(exc).endswith((", 133)", ", 134)")):
            print("确认没夹到、活动范围清空后，可运行 ~/qst empty 抬起并回观察位")
        if _refused_start(record):
            try:
                interrupted_lift(planner, latest_lift_record(path.parent))
            except (ValueError, OSError, KeyError, TypeError, RuntimeError):
                pass
            else:
                print("上轮在抬升后中断。仅在原方块仍夹稳离地、目标格和活动范围清空时运行 ~/qst resume")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
