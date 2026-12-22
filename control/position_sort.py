"""Plan and execute one pick in a calibrated camera workspace."""

from __future__ import annotations

from dataclasses import dataclass
import json
from math import ceil, cos, isfinite, radians, sin
import time

from control import poses


@dataclass(frozen=True)
class PositionPlan:
    category: str | None
    pixel: tuple
    pickup_m: tuple | None
    approach_m: tuple | None
    pickup_joints_deg: tuple
    approach_joints_deg: tuple


@dataclass(frozen=True)
class DropRoute:
    waypoints: tuple


def tool_rz(joints):
    """Approximate radius and height in mm from the board URDF and 120 mm tool."""
    a, b, c = joints[1:4]
    t, u, v = map(radians, (a, a+b-90, a+b+c-180))
    return (82.85*(cos(t)+cos(u)) + 193.85*cos(v) - 2.15*sin(v),
            107.5 + 82.85*(sin(t)+sin(u)) + 193.85*sin(v) + 2.15*cos(v))


def check_calibration(calibration, clearance_m=None):
    if not calibration.ready():
        raise ValueError("需要四对有效标定点和受当前 IK 支持的实测抓取高度")
    for points in (calibration.image_points, calibration.base_xy_points):
        turns = []
        for i in range(4):
            a, b, c = (points[(i + offset) % 4] for offset in range(3))
            turns.append((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]))
        if not (all(turn > 0 for turn in turns) or all(turn < 0 for turn in turns)):
            raise ValueError("标定点须按凸四边形周边顺序排列")
    if clearance_m is not None and (not isfinite(clearance_m) or clearance_m <= 0):
        raise ValueError("接近位必须高于抓取位，请填写实测的高度差")


def _joint_pose(solver, point):
    joints = tuple(solver.solve(*point))
    limits = (180, 180, 180, 180, 270)
    if len(joints) != len(limits) or not all(
        isfinite(angle) and 0 <= angle <= limit for angle, limit in zip(joints, limits)
    ):
        raise ValueError("逆运动学返回无效关节角")
    return joints


def plan_position(calibration, solver, u, v, clearance_m, category=None):
    check_calibration(calibration, clearance_m)
    if category is not None and category not in poses.BIN_POSES:
        raise ValueError("类别没有对应的投放位")
    pickup = calibration.pixel_to_plane(u, v)
    x, y, z = pickup
    approach = (x, y, z + clearance_m)
    if not isfinite(approach[2]):
        raise ValueError("接近位高度无效")
    return PositionPlan(category, (u, v), pickup, approach,
                        _joint_pose(solver, pickup), _joint_pose(solver, approach))


def plan_taught_position(workspace, u, v, category=None):
    pickup, approach = workspace.poses_at(u, v)
    return PositionPlan(category, (u, v), None, None, pickup, approach)


def load_drop_poses(path):
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or not data:
        raise ValueError("投放配置须包含至少一个现场示教的类别")
    limits = (180, 180, 180, 180, 270)
    def valid_pose(joints):
        return isinstance(joints, list) and len(joints) == len(limits) and all(
            type(angle) in (int, float) and 0 <= angle <= limit
            for angle, limit in zip(joints, limits)
        )

    for category, joints in data.items():
        if category not in poses.BIN_POSES:
            raise ValueError(f"未知投放类别：{category}")
        if isinstance(joints, dict) and set(joints) == {"waypoints"}:
            route = joints["waypoints"]
            if (not isinstance(route, list) or len(route) < 2
                    or not all(valid_pose(pose) for pose in route)
                    or any((pose[0], pose[4]) != (route[0][0], route[0][4]) for pose in route)):
                raise ValueError(f"投放路径 {category} 需要至少两个有效姿态，底座和旋腕角保持一致")
            data[category] = DropRoute(tuple(tuple(pose) for pose in route))
        elif not valid_pose(joints):
            raise ValueError(f"投放位 {category} 需要五个有效关节角")
    return data


def _lift_target(above, before):
    """One lift from the measured grasp. Never pitch down against a lagging shoulder."""
    base, shoulder, elbow, pitch, wrist = map(round, before[:5])
    radius, height = tool_rz(before)
    # Stay within the calibrated approach angles and the 12 mm radial allowance.
    # Reserve a block height of planned clearance before checking actual lift.
    for j2 in range(min(shoulder + 10, round(above[1])), shoulder + 3, -1):
        for j3 in range(min(elbow + 3, round(above[2])), elbow - 1, -1):
            target = (base, j2, j3, pitch, wrist)
            r, z = tool_rz(target)
            if abs(r - radius) <= 12 and z - height >= 30:
                return target
    raise RuntimeError("无法在抓取半径附近规划抬升，停止搬运")


def _check_lift(before, target, current):
    rise = tool_rz(current)[1] - tool_rz(before)[1]
    if abs(current[5] - before[5]) > 3 or not 124 <= current[5] <= 131:
        raise RuntimeError(f"夹持不稳 {before[5]}° → {current[5]}°，停止搬运")
    if current[1] - before[1] < 3 or rise < 22:
        raise RuntimeError(f"抬升不足，肩轴 {before[1]}° → {current[1]}°，目标 {target[1]}°，"
                           f"估算抬升 {rise:.1f} mm，停止搬运")
    # An under-traveling shoulder can still lift the block clear. Use the
    # measured pose for the next fold, not the nominal shoulder position.
    if current[1] > target[1] + 3 or any(abs(current[i]-target[i]) > 3 for i in (0,2,3,4)):
        raise RuntimeError(f"抬升后关节偏离目标 {target}，实际 {current}，停止搬运")
    return rise


def _drop_path(waypoints):
    """Skip only intermediate points within 1 degree and 3 mm of a straight segment."""
    result = [waypoints[0]]
    start = 0
    for end in range(2, len(waypoints)):
        a, b = waypoints[start], waypoints[end]
        direction = tuple(y-x for x,y in zip(a,b))
        length_sq = sum(d*d for d in direction)
        last = 0
        for point in waypoints[start + 1:end]:
            along = sum((v-x)*d for v,x,d in zip(point,a,direction))
            t = along / length_sq if length_sq else 0
            line = tuple(x + t*(y-x) for x,y in zip(a,b))
            if (not last < t < 1 or any(abs(x-y) > 1 for x,y in zip(line,point))
                    or any(abs(x-y) > 3 for x,y in zip(tool_rz(line),tool_rz(point)))):
                start = end - 1
                result.append(waypoints[start])
                break
            last = t
    return (*result, waypoints[-1])


def _can_fold(current, high):
    return tool_rz((high[0], current[1], *high[2:]))[1] >= 55


def _shoulder_bridge(current, high):
    """Keep clearance if J2 stalls while J3/J4 fold on a long reach."""
    if _can_fold(current, high):
        return None
    # At J2=48 (45 with tracking error) even a complete fold stays above 55 mm.
    # Fold only as much as the current lift allows before confirming J2 motion.
    for step in range(9, -1, -1):
        elbow, pitch = (round(a + (b-a)*step/10) for a,b in zip(current[2:4], high[2:4]))
        if tool_rz((current[0], current[1], elbow, pitch))[1] >= 50:
            return (current[0], 48, elbow, pitch, current[4])
    return (current[0], 48, *current[2:5])


def _camera_path(observation):
    bridge = tuple(round((actual + top) / 2) for actual, top in zip(observation, poses.TOP))
    wrist = [round(bridge[-1] + (poses.TOP[-1] - bridge[-1]) * step / 4)
             for step in range(5)]
    return bridge, wrist


def _return_from_top(arm, observation, move):
    bridge, wrist = _camera_path(observation)
    for angle in reversed(wrist[:-1]):
        arm._move_camera_joint(5, angle)
    move(bridge)
    # Split the final wrist turn, which can be lost in a six-axis write.
    move((*observation[:4], bridge[-1]))
    if bridge[-1] != observation[4]:
        for step in range(1, 5):
            angle = round(bridge[-1] + (observation[4] - bridge[-1]) * step / 4)
            arm._move_camera_joint(5, angle)
    arm.require_pose(observation, tolerance=1)


def _turn_open_wrist(arm, start_angle, angle, body, tolerance=3, *, speed=45):
    # A six-axis write sometimes loses the camera turn. Use J5 directly.
    duration = max(600, ceil(1000 * abs(start_angle - angle) / speed))
    arm._servo_write(5, angle, duration, retries=1)
    time.sleep(duration / 1000 + .2)
    current = arm.require_pose((*body[:4], angle, poses.GRIPPER_OPEN), tolerance=tolerance)
    if abs(current[4] - angle) > 2:
        raise RuntimeError(f"旋腕未到位，目标 {angle}°，实际 {current[4]}°")
    return current


def _qst_folded_start(joints):
    base, shoulder, elbow, pitch, wrist, grip = joints
    return (86 <= base <= 94 and 145 <= shoulder <= 152
            and -2.5 <= elbow <= 4 and -2.5 <= pitch <= 4
            and abs(wrist - 90) <= 2 and abs(grip - poses.GRIPPER_OPEN) <= 2)


def return_open_from_transfer(arm, observation, report=None):
    """Return only from a known open QST transfer or folded startup pose."""
    actual = arm.read_joints(qst_start=True)
    if len(actual) != 6:
        raise RuntimeError("回位需要六轴读数")
    if all(abs(a-b) <= 1 for a,b in zip(actual, observation)):
        return
    if _qst_folded_start(actual) and tuple(observation) == (90,125,3,3,90,60):
        check = arm.read_joints(qst_start=True)
        if not _qst_folded_start(check) or any(abs(a-b) > 1 for a,b in zip(check, actual)):
            raise RuntimeError(f"开机折叠姿态不稳定，保持停止 {actual} → {check}")
        if report:
            report(f"开机张爪折叠姿态 {check}，同步回观察位")
        arm._move_synced(observation[:5], observation[5], 2200)
        # Strict SDK feedback is mandatory after leaving the zero stop.
        arm.require_pose(observation, tolerance=1)
        return
    base, shoulder, elbow, pitch, wrist, grip = actual
    if not (88 <= base <= 92 and 68 <= shoulder <= 82 and
            48 <= elbow <= 52 and 48 <= pitch <= 52 and
            268 <= wrist <= 270 and abs(grip - poses.GRIPPER_OPEN) <= 2):
        raise RuntimeError(f"仅允许从已知张爪过渡位回位，实际 {actual}，保持停止")
    arm.require_pose(actual, tolerance=1)
    if report:
        report(f"从张爪过渡位 {actual} 收臂回观察位")

    def move(joints):
        arm._move_synced(tuple(joints), poses.GRIPPER_OPEN, 1800)
        arm.require_pose((*joints, poses.GRIPPER_OPEN))

    bridge, _ = _camera_path(observation)
    body = actual
    if shoulder < poses.TOP[1] - 3:
        # Fold in before rotating the camera. Keep the first step short
        # enough to verify shoulder motion before lowering the wrist further.
        body = tuple(round((a+b)/2) for a,b in zip(actual[:4], bridge))
        move((*body, wrist))
    _turn_open_wrist(arm, wrist, bridge[4], body)
    move(bridge)
    move((*observation[:4], bridge[4]))
    _turn_open_wrist(arm, bridge[4], observation[4], observation, tolerance=1)


def _execute_measured(arm, plan, observation, route, inspect, pick_only, report, *,
                      resume_hold=None, empty_from=None):
    """QST only. The board interpolates each segment in a single timed write."""
    above, pickup = plan.approach_joints_deg, plan.pickup_joints_deg
    drop = _drop_path(route.waypoints)
    bridge, _ = _camera_path(observation)
    top = (*poses.TOP[:4], above[4])
    source_high = (above[0], *top[1:])
    bin_high = (drop[0][0], *top[1:])
    current = None
    holding = None

    # Speeds are degrees/second of the joint with the longest travel.
    # Keep the loaded lift, low approach and final set-down independently paced.
    wrist_speed = 85

    def move(joints, speed=55, *, clearance=None):
        nonlocal current
        goal = tuple(round(x) for x in joints)
        delta = max(abs(a-b) for a,b in zip(current[:4], goal[:4]))
        duration = max(350, ceil(1000 * delta / speed),
                       ceil(1000 * abs(current[4] - goal[4]) / wrist_speed))
        grip = poses.GRIPPER_OPEN if holding is None else poses.GRIPPER_CLOSE
        arm._move_synced(goal, grip, duration, settle_s=.10)
        expected = grip if holding is None else holding
        current = arm.require_pose((*goal, expected), shoulder_clearance=clearance)
        if holding is not None and not 124 <= current[5] <= 131:
            raise RuntimeError(f"搬运时夹持角度异常 {current[5]}°，停止搬运")

    def pick():
        nonlocal current
        _lift_target(above, pickup)
        current = arm.require_pose(observation, tolerance=1)
        # Do not spin the base at pickup height. Keep the camera cable turn at TOP.
        move(bridge)
        move((*top[:4], bridge[4]))
        current = _turn_open_wrist(arm, current[4], top[4], top, speed=wrist_speed)
        if source_high != top:
            move(source_high)
        move(above, 42)
        report("接近位已到达")
        if inspect is not None:
            inspect()
            move(source_high)
            return None
        move(pickup, 16)
        _lift_target(above, current)  # Reject an infeasible lift while still open.
        report("抓取位已到达")
        arm._servo_write(6, poses.GRIPPER_CLOSE, 950, retries=1)
        time.sleep(1.15)
        return arm.read_taught_hold(pickup)

    if empty_from is not None:
        # Explicitly confirmed empty grasp. Lift clear without turning the
        # base or spreading the fingers next to the missed cube.
        current = arm.require_pose(empty_from, tolerance=1)
        if (resume_hold is not None or not 133 <= current[5] <= poses.GRIPPER_CLOSE
                or any(abs(a-b) > 3 for a,b in zip(current,pickup))):
            raise RuntimeError(f"与空夹时姿态不符，保持停止 {current}")
        shoulder = min(current[1] + 9, above[1])
        raised = (current[0], shoulder, *current[2:])
        z0 = tool_rz(current)[1]
        if shoulder <= current[1] or tool_rz(raised)[1] < max(55, z0+30):
            raise RuntimeError("空爪抬肩余量不足，保持停止")
        report(f"核对空夹姿态 {current}，先原地抬肩")
        arm._servo_write(2, shoulder, 1200, retries=1)
        time.sleep(1.45)
        current = arm.require_pose(raised)
        if not 133 <= current[5] <= poses.GRIPPER_CLOSE or tool_rz(current)[1] < max(50, z0+25):
            raise RuntimeError(f"空夹回抬未确认，保持停止 {current}")
        arm._clamp(False)
        current = arm.require_pose((*current[:5], poses.GRIPPER_OPEN))
        report("空爪已抬起并张开，收臂回观察位")
        before = None
    else:
        before = pick() if resume_hold is None else resume_hold
    if before is not None:
        holding = before[5]
        if not 124 <= holding <= 131:
            raise RuntimeError(f"夹持角度异常 {holding}°，停止回抬")
        target = _lift_target(above, before)
        if resume_hold is None:
            report(f"夹紧后六轴回读 {before}，回抬目标 {target}")
            arm._move_synced(target, poses.GRIPPER_CLOSE, 1200, settle_s=.25)
        else:
            report("核对上次抬升后的夹持状态")
        # A second sample catches a shoulder sagging after the command finishes.
        first_sample = time.monotonic()
        for sample in range(2):
            if sample:
                # Preserve the sag detection window even with faster feedback.
                time.sleep(max(0, first_sample + .5 - time.monotonic()))
            current = arm.read_joints()
            rise = _check_lift(before, target, current)
        report(f"回抬通过，估算抬升 {rise:.1f} mm，回读 {current}")
        if pick_only:
            return
    if before is not None or empty_from is not None:
        shoulder_bridge = _shoulder_bridge(current, source_high)
        if shoulder_bridge is not None:
            move(shoulder_bridge, 26, clearance=lambda q: _can_fold(q, source_high))
        def above_bins(q):
            return tool_rz(q)[1] >= 190
        move(source_high, 26, clearance=above_bins)
    if before is not None:
        move(bin_high, 38, clearance=above_bins)
        report("已到投放区上方")
        for waypoint in drop[:-1]:
            move(waypoint, 28)
        # Slow down on shoulder-only descents and check height before release.
        move(drop[-1], 12 if drop[-2][2:] == drop[-1][2:] else 16)
        release_z = tool_rz(current)[1]
        low_bin = {"kitchen": "绿格", "other": "灰格", "hazardous": "红格"}.get(plan.category)
        if low_bin and not 10 <= release_z <= 23:
            raise RuntimeError(f"{low_bin}下放高度异常，估算 {release_z:.1f} mm，保持夹持 {current}")
        report(f"低位已到达，估算高度 {release_z:.1f} mm，松爪前六轴回读 {current}")
        arm._clamp(False)
        holding = None
        current = arm.require_pose((*drop[-1], poses.GRIPPER_OPEN))
        report("低位已松爪")
        for waypoint in reversed(drop[:-1]):
            move(waypoint, 32)
            # Retrace the low section until the open fingers clear the block.
            # At the current four bins the direct retreat from here only rises.
            if tool_rz(current)[1] >= 70:
                break
        move(bin_high)
    move(top)
    current = _turn_open_wrist(arm, current[4], bridge[4], top, speed=wrist_speed)
    # At fixed wrist angle the bridge is the rounded midpoint of this
    # return segment. Interpolate through it without stopping halfway.
    move((*observation[:4], bridge[4]))
    _turn_open_wrist(arm, current[4], observation[4], observation, tolerance=1, speed=wrist_speed)
    report("已回到标定观察位")


def execute_position(arm, plan, inspect_approach=None, *, drop_pose=None, pick_only=False,
                     observation=None, report_stage=None, measured=False):
    if inspect_approach is None and drop_pose is None and not pick_only:
        raise ValueError("执行分拣需要当前图纸的投放位")
    if isinstance(drop_pose, DropRoute) and observation is None:
        raise ValueError("分段投放需要示教标定")
    if measured and (observation is None or not isinstance(drop_pose, DropRoute)):
        raise ValueError("实测垫模式需要观察位与分段投放路线")
    if measured:
        return _execute_measured(arm, plan, observation, drop_pose, inspect_approach,
                                 pick_only, report_stage or (lambda message: None))

    gripper = poses.GRIPPER_OPEN
    holding_angle = None
    above = plan.approach_joints_deg

    def move(joints):
        if observation is None:
            arm._move(joints, 1800)
        else:
            commanded = tuple(round(angle) for angle in joints)
            arm._move_synced(commanded, gripper, 1800)
            arm.require_pose(commanded)

    def carry(joints):
        commanded = tuple(round(angle) for angle in joints)
        arm._move_synced(commanded, poses.GRIPPER_CLOSE, 2000)
        arm.require_pose((*commanded, holding_angle))

    def travel_over(joints):
        move((joints[0], *poses.TOP[1:4], joints[4]))

    def blend(start, end, fraction):
        return tuple(a + fraction * (b - a) for a, b in zip(start, end))

    if observation is not None:
        arm.require_pose(observation, tolerance=1)
        arm._clamp(False)
        arm.require_pose((*observation[:5], poses.GRIPPER_OPEN))
        # Split the half-turn of the wrist while leaving the camera pose.
        bridge, wrist_stages = _camera_path(observation)
        move(bridge)
        move((*poses.TOP[:4], bridge[-1]))
        for angle in wrist_stages[1:]:
            arm._move_camera_joint(5, angle)
        arm.require_pose(poses.TOP)
    else:
        move(poses.TOP)
    if observation is not None:
        travel_over(plan.approach_joints_deg)
        travel = (plan.approach_joints_deg[0], *poses.TOP[1:4], plan.approach_joints_deg[4])
        move(blend(travel, plan.approach_joints_deg, 1 / 3))
        move(blend(travel, plan.approach_joints_deg, 2 / 3))
    move(plan.approach_joints_deg)
    if report_stage:
        report_stage("接近位已到达")
    if inspect_approach:
        inspect_approach()
    else:
        if observation is None:
            arm._clamp(False)
        else:
            descent_midpoint = blend(plan.approach_joints_deg, plan.pickup_joints_deg, .5)
            move(descent_midpoint)
        move(plan.pickup_joints_deg)
        if report_stage:
            report_stage("抓取位已到达")
        arm._clamp(True)
        gripper = poses.GRIPPER_CLOSE
        if report_stage:
            report_stage("已发出夹紧指令，开始回抬")
        if observation is not None:
            before = arm.read_taught_hold(plan.pickup_joints_deg)
            if report_stage:
                report_stage(f"夹紧后六轴回读 {before}")
            for waypoint, final in ((descent_midpoint, False), (above, True)):
                target = tuple(round(angle) for angle in waypoint)
                arm._move_synced(target, gripper, 1800)
                arm.check_taught_lift(target, before, final=final, report=report_stage)
        else:
            move(plan.approach_joints_deg)
        if report_stage:
            report_stage("回抬位已到达")
        if pick_only:
            return
        if isinstance(drop_pose, DropRoute):
            holding_angle = before[5]
            waypoints = drop_pose.waypoints
            source_high = (round(plan.approach_joints_deg[0]), *poses.TOP[1:4], waypoints[0][4])
            bin_high = (waypoints[0][0], *source_high[1:])
            for fraction in (1 / 3, 2 / 3, 1):
                carry(blend(above, source_high, fraction))
            for fraction in (.5, 1):
                carry(blend(source_high, bin_high, fraction))
            for waypoint in waypoints:
                carry(waypoint)
            if report_stage:
                report_stage(f"低位已到达，松爪前六轴回读 {arm.read_joints()}")
            arm._clamp(False)
            gripper = poses.GRIPPER_OPEN
            arm.require_pose((*waypoints[-1], gripper))
            if report_stage:
                report_stage("低位已松爪")
            for waypoint in reversed(waypoints[:-1]):
                move(waypoint)
            move(bin_high)
        elif observation is None:
            move(poses.TOP)
            move(drop_pose)
            arm._clamp(False)
            gripper = poses.GRIPPER_OPEN
            arm._move_up()
        else:
            travel_over(plan.approach_joints_deg)
            travel_over(drop_pose)
            move(drop_pose)
            arm._clamp(False)
            gripper = poses.GRIPPER_OPEN
            arm.require_pose((*drop_pose, poses.GRIPPER_OPEN))
            travel_over(drop_pose)
    if observation is not None and inspect_approach is not None:
        travel_over(plan.approach_joints_deg)
    move(poses.TOP)
    if observation is not None:
        _return_from_top(arm, observation, move)
        if report_stage:
            report_stage("已回到标定观察位")
    else:
        move(poses.MOULD)
