"""机械臂接口。

本机用 MockArm；开发板用 BoardArm（依赖板上的 Arm_Lib，封装课例 test8 的写法）。
"""

from __future__ import annotations

import math
import time
from contextlib import redirect_stdout
from io import StringIO

from control import poses as default_poses


class CommError(Exception):
    """臂侧通信异常。出现后停止下发新的运动。"""


class MockArm:
    def __init__(self, grasp_results=None, link_down_after=None):
        self.grasp_results = list(grasp_results or [])
        self.link_down_after = link_down_after
        self.attempts = 0
        self.safe_moves = 0
        self.waves = 0

    def grasp(self, detect):
        self.attempts += 1
        if self.link_down_after is not None and self.attempts > self.link_down_after:
            raise CommError("臂侧通信异常")
        if not self.grasp_results:
            return True
        return self.grasp_results.pop(0)

    def go_safe(self):
        self.safe_moves += 1

    def wave(self):
        self.waves += 1


def _load_arm_device():
    try:
        from Arm_Lib import Arm_Device
    except ImportError as exc:
        raise ImportError(
            "未找到 Arm_Lib。BoardArm 只能在开发板上使用；本机请用 MockArm。"
        ) from exc
    device = Arm_Device()
    time.sleep(0.1)
    return device


class BoardArm:
    """教育舵机臂。动作序列对齐课例：张开→过渡→抓取点→夹紧→过渡→投放→松开→抬起。

    With a workspace calibration and IK client, the detected pixel is converted
    to a fixed-height base-frame target before any servo command is sent. Without
    calibration, only the taught image-center pickup is permitted.
    """

    def __init__(self, device=None, pose_set=None, calibration=None, ik_solver=None,
                 after_lift=None, *, fast_feedback=False):
        self.arm = device if device is not None else _load_arm_device()
        self.poses = pose_set or default_poses
        self.calibration = calibration
        self.ik_solver = ik_solver
        self.after_lift = after_lift
        self._read_interval = .025 if fast_feedback else .08
        self.attempts = 0

    def grasp(self, detect):
        self.attempts += 1
        cls = getattr(detect, "cls", None)
        bin_pose = self.poses.BIN_POSES.get(cls)
        if bin_pose is None:
            return False
        try:
            pick_pose = self._resolve_pick_pose(detect)
            self._clamp(False)
            self._move(self.poses.MOULD, 1000)
            self._move(self.poses.TOP, 1000)
            self._move(pick_pose, 1000)
            self._clamp(True)
            self._move(self.poses.TOP, 1000)
            if self.after_lift is not None:
                self.after_lift(detect)
            self._move(bin_pose, 1000)
            self._clamp(False)
            self._move_up()
            self._move(self.poses.MOULD, 1100)
            return True
        except CommError:
            raise
        except Exception as exc:
            raise CommError(f"抓取过程异常: {exc}") from exc

    def _resolve_pick_pose(self, detect):
        if self.calibration is None and self.ik_solver is None:
            u = float(getattr(detect, "u", 320.0))
            v = float(getattr(detect, "v", 240.0))
            if abs(u - 320.0) > 1.0 or abs(v - 240.0) > 1.0:
                raise CommError(
                    "检测目标偏离中心，但工作区尚未标定；拒绝使用固定抓取位"
                )
            return self.poses.PICK
        if self.calibration is None or self.ik_solver is None:
            raise CommError("动态抓取必须同时提供工作区标定和 IK 求解器")
        x_m, y_m, z_m = self.calibration.pixel_to_plane(detect.u, detect.v)
        return self.ik_solver.solve(x_m, y_m, z_m)

    def go_safe(self):
        try:
            self._clamp(False)
            self._move_up()
            self._move(self.poses.MOULD, 1100)
        except Exception as exc:
            raise CommError(f"回安全位失败: {exc}") from exc

    def move_bin_camera(self, view):
        """Reach a taught observation view through the center, with the gripper open."""
        center = tuple(self.poses.MOULD[:2])
        supported = {center, *self.poses.BIN_CAMERA_VIEWS.values()}
        if view not in supported:
            raise CommError(f"投放相机观察姿态未示教: {view}")
        expected = [*self.poses.MOULD[2:], self.poses.GRIPPER_OPEN]
        actual = [self.arm.Arm_serial_servo_read(joint) for joint in range(3, 7)]
        if any(value is None or abs(value - goal) > 3 for value, goal in zip(actual, expected)):
            raise CommError(f"机械臂未到张爪观察姿态: {actual}")
        actual = [self.arm.Arm_serial_servo_read(joint) for joint in (1, 2)]
        start = next((known for known in supported if all(
            value is not None and abs(value - goal) <= 3 for value, goal in zip(actual, known)
        )), None)
        if start is None:
            raise CommError(f"底座和肩关节未在已示教的相机观察姿态: {actual}")
        if start == view:
            return
        if start[0] != center[0]:
            self._move_camera_joint(1, center[0])
        if start[1] != view[1]:
            if abs(start[1] - view[1]) > 10:
                self._move_camera_joint(2, (start[1] + view[1]) // 2)
            self._move_camera_joint(2, view[1])
        if view[0] != center[0]:
            self._move_camera_joint(1, view[0])

    def _move_camera_joint(self, joint, angle):
        time.sleep(.25)
        self._servo_write(joint, angle, 1200)
        time.sleep(1.6)
        for _ in range(4):
            position = self.arm.Arm_serial_servo_read(joint)
            if position is not None and abs(position - angle) <= 2:
                time.sleep(.25)
                return
            time.sleep(.3)
        raise CommError(f"相机观察姿态未到位，舵机 {joint} 目标 {angle}°，回读 {position}")

    def at_camera_observation(self):
        expected = [*self.poses.MOULD, self.poses.GRIPPER_OPEN]
        for _ in range(3):
            actual = [self.arm.Arm_serial_servo_read(joint) for joint in range(1, 7)]
            if all(value is not None and abs(value - goal) <= 3 for value, goal in zip(actual, expected)):
                return True
            time.sleep(.25)
        return False

    def _folded_zero_angle(self, joint):
        """Inspect the readback register filtered by Arm_Lib on this QST board."""
        # Arm_Lib requests position at 0x30 + id, then reads a byte-swapped
        # word. J3/J4 are reversed. Only the narrow interval just beyond
        # zero can explain a filtered None (int conversion first exceeds 180).
        try:
            time.sleep(.08)
            reg = 0x30 + joint
            self.arm.bus.write_byte_data(self.arm.addr, reg, 0)
            time.sleep(.003)
            word = self.arm.bus.read_word_data(self.arm.addr, reg)
        except (AttributeError, OSError) as exc:
            raise CommError(f"{joint} 号舵机原始回读失败") from exc
        if type(word) is not int or not 0 <= word <= 65535:
            raise CommError(f"{joint} 号舵机没有有效反馈")
        raw = (word >> 8) | ((word & 255) << 8)
        if not 3113 <= raw <= 3130:
            raise CommError(f"{joint} 号舵机原始值 {raw} 不符合折叠零点，停止")
        return round((3100 - raw) * 180 / 2200, 2)

    def read_joints(self, count=6, *, qst_start=False):
        # Back-to-back board reads intermittently lose joint 3 on this arm.
        readings = []
        limits = (180, 180, 180, 180, 270, 180)
        for joint in range(1, count + 1):
            time.sleep(self._read_interval)
            angle = self.arm.Arm_serial_servo_read(joint)
            if angle is None and self._read_interval < .08:
                # A transient missed reply gets one retry at the original pace.
                time.sleep(.08)
                angle = self.arm.Arm_serial_servo_read(joint)
            if qst_start and joint in (3, 4) and angle is None:
                angle = self._folded_zero_angle(joint)
            elif type(angle) not in (int, float) or not 0 <= angle <= limits[joint-1]:
                raise CommError(f"无法读取有效的舵机角度，{joint} 号反馈 {angle}")
            readings.append(angle)
        return tuple(readings)

    def require_pose(self, expected, tolerance=3, *, shoulder_clearance=None):
        actual = None
        for _ in range(3):
            try:
                actual = self.read_joints(len(expected))
            except CommError:
                time.sleep(.25)
                continue
            # Only high, loaded transfer segments permit shoulder undershoot.
            # All other axes, grip feedback and shoulder overshoot stay bounded.
            if shoulder_clearance is not None:
                shoulder_ok = actual[1] <= expected[1] + tolerance and shoulder_clearance(actual)
            else:
                shoulder_ok = True
            if shoulder_ok and all(abs(angle - goal) <= tolerance
                                   for i, (angle, goal) in enumerate(zip(actual, expected))
                                   if i != 1 or shoulder_clearance is None):
                return actual
            time.sleep(.25)
        raise CommError(f"关节未到位，目标 {tuple(expected)}，实际 {actual}")

    def read_taught_hold(self, pickup):
        """Validate the pickup pose and distinguish obvious open/empty states."""
        actual = self.read_joints()
        if any(abs(a - round(b)) > 3 for a, b in zip(actual, pickup)):
            raise CommError(f"夹紧后抓取姿态偏移，停止回抬：{actual}")
        if not self.poses.GRIPPER_OPEN + 3 < actual[5] < self.poses.GRIPPER_CLOSE - 2:
            raise CommError(f"夹爪未闭合或接近空夹，停止回抬：{actual}")
        return actual

    def check_taught_lift(self, expected, before, *, final=False, report=None):
        """Only correct a small isolated shoulder lag, never raise the target."""
        actual = self.read_joints()
        if report:
            report(f"回抬目标 {expected}，六轴回读 {actual}")
        lag = expected[1] - actual[1]
        others_ok = all(abs(actual[i] - expected[i]) <= 3 for i in (0, 2, 3, 4))
        if abs(actual[5] - before[5]) > 3:
            raise CommError("回抬中夹爪角度变化过大，停止搬运")
        if (3 < lag <= 5 and others_ok and actual[1] >= before[1]
                and expected[1] > before[1]):
            if report:
                report("仅肩关节小幅滞后，单独重发一次原目标")
            self._servo_write(2, expected[1], 1200, retries=1)
            time.sleep(1.6)
        self.require_pose((*expected, before[5]))
        if final:
            end = self.read_joints()
            if report:
                report(f"回抬结束六轴回读 {end}")
            if end[1] - before[1] < 3 or any(
                abs(a - b) > 3 for a, b in zip(end, (*expected, before[5]))
            ):
                raise CommError("未确认有效回抬，停止搬运")

    def wave(self):
        """分拣成功后的短互动：底座左右摆一下再回中。"""
        try:
            mould = list(self.poses.MOULD)
            left = list(mould)
            right = list(mould)
            left[0] = max(20, mould[0] - 25)
            right[0] = min(160, mould[0] + 25)
            self._move(left, 600)
            self._move(right, 600)
            self._move(mould, 600)
        except Exception as exc:
            raise CommError(f"挥手动作失败: {exc}") from exc

    def _clamp(self, enable):
        angle = self.poses.GRIPPER_CLOSE if enable else self.poses.GRIPPER_OPEN
        self._servo_write(6, angle, 400)
        time.sleep(0.6)

    def _move(self, joints, s_time=500):
        joints = list(joints)
        limits = (180.0, 180.0, 180.0, 180.0, 270.0)
        if len(joints) != len(limits) or not all(
            math.isfinite(float(angle)) and 0.0 <= float(angle) <= limit
            for angle, limit in zip(joints, limits)
        ):
            raise CommError(f"拒绝下发越界关节姿态: {joints}")
        for index, angle in enumerate(joints, start=1):
            use_time = s_time
            if index == 5:
                use_time = int(s_time * 1.2)
                time.sleep(0.01)
            self._servo_write(index, int(angle), use_time)
            time.sleep(0.05)
        time.sleep(s_time / 1000 + 0.15)

    def _move_up(self):
        self._servo_write(2, 90, 1500)
        time.sleep(0.05)
        self._servo_write(3, 90, 1500)
        time.sleep(0.05)
        self._servo_write(4, 90, 1500)
        time.sleep(0.05)

    def _move_synced(self, joints, gripper, move_ms, *, settle_s=.5):
        limits = (180, 180, 180, 180, 270, 180)
        angles = (*joints, gripper)
        if len(angles) != len(limits) or not all(0 <= value <= limit for value, limit in zip(angles, limits)):
            raise CommError(f"拒绝下发越界关节姿态: {angles}")
        output = StringIO()
        with redirect_stdout(output):
            result = self.arm.Arm_serial_servo_write6_array([round(angle) for angle in angles], move_ms)
        if result is False or "error" in output.getvalue().lower():
            raise CommError(f"舵机同步写入失败: {output.getvalue().strip()}")
        time.sleep(move_ms / 1000 + settle_s)

    def _servo_write(self, servo_id, angle, use_time, retries=3):
        last = None
        for _ in range(retries):
            output = StringIO()
            try:
                # The coursework Arm_Lib swallows SMBus exceptions and prints an
                # error while returning None. Capture that message so a failed
                # I2C write is never reported as a successful servo command.
                with redirect_stdout(output):
                    result = self.arm.Arm_serial_servo_write(servo_id, angle, use_time)
                message = output.getvalue().strip()
                if "i2c error" in message.lower():
                    raise CommError(
                        f"机械臂 I2C 写入失败 id={servo_id} angle={angle}: {message}"
                    )
            except CommError:
                raise
            except Exception as exc:
                last = exc
                time.sleep(0.05)
                continue
            if result == 0 or result is None or result:
                return True
            time.sleep(0.05)
        raise CommError(f"舵机写入失败 id={servo_id} angle={angle} last={last}")
