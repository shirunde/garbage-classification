import json
from pathlib import Path
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

from control import poses
from control.arm import CommError
from control.calibration import CalibrationError, CalibrationRecord, TaughtWorkspace
from control.position_sort import DropRoute, execute_position, load_drop_poses, plan_position, plan_taught_position
from scripts import run_position_sort
from vision.detector import _decode


class PositionSortTests(unittest.TestCase):
    def setUp(self):
        self.calibration = CalibrationRecord(
            [(100, 100), (500, 100), (500, 400), (100, 400)],
            [(-.1, .2), (.1, .2), (.1, .35), (-.1, .35)], .22,
        )
        self.solver = Mock()
        self.solver.solve.return_value = [90, 70, 40, 35, 250]

    def test_converts_off_center_pixel_and_checks_both_heights(self):
        plan = plan_position(self.calibration, self.solver, 400, 250, .04, "other")
        for actual, expected in zip(plan.pickup_m, (.05, .275, .22)):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(plan.approach_m[2], .26)
        self.assertEqual(self.solver.solve.call_count, 2)

    def test_outside_workspace_never_calls_ik(self):
        with self.assertRaises(CalibrationError):
            plan_position(self.calibration, self.solver, 600, 250, .04)
        self.solver.solve.assert_not_called()

    def test_bad_approach_solution_rejects_whole_plan(self):
        self.solver.solve.side_effect = [[90, 70, 40, 35, 250], [90, 70, 40, 35, 280]]
        with self.assertRaisesRegex(ValueError, "无效关节角"):
            plan_position(self.calibration, self.solver, 400, 250, .04)

    def test_approach_check_never_descends_or_closes_claw(self):
        self.solver.solve.side_effect = [[90, 70, 40, 35, 250], [90, 80, 40, 35, 250]]
        plan = plan_position(self.calibration, self.solver, 400, 250, .04, "other")
        arm = Mock()
        inspect = Mock()
        execute_position(arm, plan, inspect_approach=inspect)
        inspect.assert_called_once()
        arm._clamp.assert_not_called()
        moved = [call.args[0] for call in arm._move.call_args_list]
        self.assertIn(plan.approach_joints_deg, moved)
        self.assertNotIn(plan.pickup_joints_deg, moved)

    def test_pixel_preview_never_opens_camera_or_arm(self):
        with patch.object(run_position_sort.CalibrationRecord, "load", return_value=self.calibration), \
             patch.object(run_position_sort, "RosKinematicsClient", return_value=self.solver), \
             patch.object(run_position_sort, "read_target") as camera, \
             patch("control.arm.BoardArm") as arm, patch("builtins.print"):
            self.assertEqual(run_position_sort.main([
                "--calibration", "measured.json", "--clearance-m", ".04", "--pixel", "400", "250",
            ]), 0)
            camera.assert_not_called()
            arm.assert_not_called()

    def test_map_only_never_initializes_ik_camera_or_arm(self):
        with patch.object(run_position_sort.CalibrationRecord, "load", return_value=self.calibration), \
             patch.object(run_position_sort, "RosKinematicsClient") as solver, \
             patch.object(run_position_sort, "read_target") as camera, \
             patch("control.arm.BoardArm") as arm, patch("builtins.print") as output:
            self.assertEqual(run_position_sort.main([
                "--calibration", "measured.json", "--map-only", "--pixel", "400", "250",
            ]), 0)
            result = json.loads(output.call_args.args[0])
            self.assertAlmostEqual(result["x_m"], .05)
            self.assertAlmostEqual(result["y_m"], .275)
            self.assertEqual(result["z_m"], .22)
            solver.assert_not_called()
            camera.assert_not_called()
            arm.assert_not_called()

    def test_full_cycle_lifts_from_pickup_before_using_class_bin(self):
        self.solver.solve.side_effect = [[90, 70, 40, 35, 250], [90, 80, 40, 35, 250]]
        plan = plan_position(self.calibration, self.solver, 400, 250, .04, "other")
        arm = Mock()
        gray_drop_pose = [120, 55, 48, 35, 270]
        execute_position(arm, plan, drop_pose=gray_drop_pose)
        moved = [call.args[0] for call in arm._move.call_args_list]
        self.assertEqual(moved, [
            poses.TOP, plan.approach_joints_deg, plan.pickup_joints_deg,
            plan.approach_joints_deg, poses.TOP, gray_drop_pose,
            poses.TOP, poses.MOULD,
        ])

    def test_communication_error_aborts_remaining_motion(self):
        plan = plan_position(self.calibration, self.solver, 400, 250, .04, "other")
        arm = Mock()
        arm._move.side_effect = [None, CommError("I2C failed")]
        with self.assertRaises(CommError):
            execute_position(arm, plan, drop_pose=poses.BIN_POSES["other"])
        self.assertEqual(arm._move.call_count, 2)
        arm._clamp.assert_not_called()

    def test_execute_without_current_map_drop_pose_refuses_all_motion(self):
        plan = plan_position(self.calibration, self.solver, 400, 250, .04, "other")
        arm = Mock()
        with self.assertRaisesRegex(ValueError, "当前图纸"):
            execute_position(arm, plan)
        self.assertEqual(arm.mock_calls, [])

    def test_selected_category_can_follow_a_higher_confidence_false_positive(self):
        false_positive = SimpleNamespace(cls="recyclable", conf=.93)
        expected = SimpleNamespace(cls="hazardous", conf=.91)
        detector = Mock()
        detector.detect_all.return_value = [false_positive, expected]
        frame = object()
        self.assertIs(run_position_sort.detect_category(detector, frame, "hazardous"), expected)
        self.assertIsNone(run_position_sort.detect_category(detector, frame, "kitchen"))
        detector.detect.assert_not_called()

    def test_missing_category_never_initializes_arm_or_falls_back_to_old_map(self):
        with patch.object(run_position_sort, "load_drop_poses", return_value={"hazardous": [90] * 5}), \
             patch.object(run_position_sort.CalibrationRecord, "load", return_value=self.calibration), \
             patch.object(run_position_sort, "RosKinematicsClient", return_value=self.solver), \
             patch.object(run_position_sort, "read_target", return_value=SimpleNamespace(u=400, v=250, cls="other")), \
             patch("control.arm.BoardArm") as arm, patch("builtins.print") as output:
            self.assertEqual(run_position_sort.main([
                "--calibration", "measured.json", "--clearance-m", ".04",
                "--execute", "--drop-poses", "new-map.json",
            ]), 2)
            self.assertIn("当前图纸尚无 other", output.call_args.args[0])
            self.solver.solve.assert_not_called()
            arm.assert_not_called()

class TaughtWorkspaceTests(unittest.TestCase):
    def setUp(self):
        self.observation = (90, 124, 1, 2, 90, 59)
        self.samples = [
            {"pixel": pixel, "pickup_joints_deg": [base, 50, 35, 40, 270],
             "approach_joints_deg": [base, 70, 35, 40, 270]}
            for pixel, base in [((100, 100), 70), ((500, 100), 110), ((500, 400), 110),
                                ((100, 400), 70), ((300, 250), 90)]
        ]

    def workspace(self):
        return TaughtWorkspace(self.observation, self.samples)

    def test_blue_release_only_after_low_waypoint_and_retracts_along_route(self):
        path = Path(__file__).resolve().parents[1] / "config" / "position-drop-qst.json"
        route = load_drop_poses(path)["recyclable"]
        self.assertIsInstance(route, DropRoute)
        self.assertEqual(route.waypoints[-1], (34, 68, 18, 35, 269))
        plan = plan_taught_position(self.workspace(), 400, 175, "recyclable")
        arm = Mock()
        arm.read_taught_hold.return_value = (*plan.pickup_joints_deg, 129)
        execute_position(arm, plan, observation=self.observation, drop_pose=route)
        low_joints = (*route.waypoints[-1], 129)
        low_check = arm.mock_calls.index(call.require_pose(low_joints))
        self.assertEqual(arm.mock_calls[low_check + 1], call._clamp(False))
        moved_open = [args[0] for args, _ in arm._move_synced.call_args_list if args[1] == poses.GRIPPER_OPEN]
        self.assertIn(route.waypoints[-2], moved_open)
        self.assertEqual(moved_open[-1], (*self.observation[:4], 180))
        self.assertEqual(arm._move_camera_joint.call_args_list[-4:], [
            call(5, 158), call(5, 135), call(5, 112), call(5, 90),
        ])
        self.assertEqual(arm.require_pose.call_args, call(self.observation, tolerance=1))

        arm.reset_mock()
        def require_pose(joints, tolerance=3):
            if joints == low_joints:
                raise CommError("low pose missed")
        arm.require_pose.side_effect = require_pose
        with self.assertRaises(CommError):
            execute_position(arm, plan, observation=self.observation, drop_pose=route)
        self.assertEqual(arm._clamp.call_args_list, [call(False), call(True)])

    def test_interpolates_both_poses_and_rejects_extrapolation(self):
        workspace = self.workspace()
        plan = plan_taught_position(workspace, 400, 175)
        self.assertEqual(plan.pickup_joints_deg, (100, 50, 35, 40, 270))
        self.assertEqual(plan.approach_joints_deg, (100, 70, 35, 40, 270))
        self.assertEqual(workspace.poses_at(300, 250)[0], tuple(self.samples[-1]["pickup_joints_deg"]))
        self.assertEqual(workspace.poses_at(500, 100)[0], tuple(self.samples[1]["pickup_joints_deg"]))
        with self.assertRaises(CalibrationError):
            workspace.poses_at(501, 250)

    def test_corner_jitter_never_extrapolates(self):
        w = self.workspace()
        self.assertEqual(w.detection_pixel(99, 100), (100, 100))
        self.assertEqual(w.detection_pixel(500.5, 400.5), (500, 400))
        self.assertEqual(w.detection_pixel(100.5, 100.5), (100.5, 100.5))
        for outside in [(98.9, 100), (99, 99), (99.5, 250), (float("nan"), 100)]:
            with self.assertRaises(CalibrationError):
                w.detection_pixel(*outside)
        with self.assertRaises(CalibrationError):
            w.poses_at(99, 100)

    def test_rejects_swapped_points_and_wrist_flip(self):
        self.samples[1], self.samples[2] = self.samples[2], self.samples[1]
        with self.assertRaisesRegex(CalibrationError, "凸四边形"):
            self.workspace()
        self.samples[1], self.samples[2] = self.samples[2], self.samples[1]
        self.samples[0]["pickup_joints_deg"][4] = 90
        with self.assertRaisesRegex(CalibrationError, "腕部朝向"):
            self.workspace()

    def test_single_target_ignores_prints_outside_workspace(self):
        workspace = self.workspace()
        detector = Mock()
        outside = SimpleNamespace(u=550, v=250, cls="hazardous", conf=.99)
        inside = SimpleNamespace(u=400, v=175, cls="other", conf=.9)
        detector.detect_all.return_value = [outside, inside]
        locate = lambda target: workspace.poses_at(target.u, target.v)
        self.assertIs(run_position_sort.detect_single_in_workspace(detector, None, locate, None), inside)
        detector.detect_all.return_value.append(SimpleNamespace(u=300, v=200, cls="kitchen", conf=.9))
        with self.assertRaisesRegex(ValueError, "多个候选"):
            run_position_sort.detect_single_in_workspace(detector, None, locate, None)

    def test_overlapping_classes_are_suppressed_together_in_taught_mode(self):
        import numpy as np

        prediction = np.array([
            [259, 291, 50, 50, .1, .1, .92, .1],
            [259, 292, 50, 50, .74, .1, .1, .1],
            [400, 240, 50, 50, .1, .9, .1, .1],
        ]).T
        cv2 = Mock()
        cv2.dnn.NMSBoxes.return_value = [0, 2]
        targets = _decode(prediction, 1, (0, 0), (480, 640), cv2, .25, .5, class_agnostic=True)
        self.assertEqual([target[0] for target in targets], ["hazardous", "kitchen"])
        self.assertEqual(len(cv2.dnn.NMSBoxes.call_args.args[0]), 3)
        self.assertEqual(cv2.dnn.NMSBoxes.call_count, 1)

    def test_offline_pixel_preview_does_not_use_camera_ros_or_arm(self):
        with patch.object(run_position_sort.TaughtWorkspace, "load", return_value=self.workspace()), \
             patch.object(run_position_sort, "RosKinematicsClient") as solver, \
             patch.object(run_position_sort, "read_target") as camera, \
             patch("control.arm.BoardArm") as arm, patch("builtins.print") as output:
            result = run_position_sort.main(["--taught-calibration", "taught.json", "--pixel", "400", "175"])
            self.assertEqual(result, 0)
            self.assertEqual(json.loads(output.call_args.args[0])["pickup_joints_deg"], [100, 50, 35, 40, 270])
            solver.assert_not_called()
            camera.assert_not_called()
            arm.assert_not_called()

    def test_pick_only_holds_after_checked_lift(self):
        plan = plan_taught_position(self.workspace(), 400, 175, "recyclable")
        arm = Mock()
        with patch.object(run_position_sort.TaughtWorkspace, "load", return_value=self.workspace()), \
             patch.object(run_position_sort, "read_target", return_value=SimpleNamespace(
                 u=400, v=175, cls="recyclable")), patch("control.arm.BoardArm", return_value=arm), \
             patch("builtins.print"):
            self.assertEqual(run_position_sort.main(["--taught-calibration", "taught.json", "--pick-only"]), 0)
        self.assertEqual(arm._clamp.call_args_list, [call(False), call(True)])
        self.assertEqual(arm.require_pose.call_args_list[0], call(self.observation, tolerance=1))
        midpoint = tuple((a + b) / 2 for a, b in zip(plan.pickup_joints_deg, plan.approach_joints_deg))
        self.assertEqual(arm._move_synced.call_args_list[-3:], [
            call(plan.pickup_joints_deg, poses.GRIPPER_OPEN, 1800),
            call(midpoint, poses.GRIPPER_CLOSE, 1800),
            call(plan.approach_joints_deg, poses.GRIPPER_CLOSE, 1800),
        ])
        self.assertEqual(arm.check_taught_lift.call_count, 2)
        self.assertEqual(arm.check_taught_lift.call_args.args[0], plan.approach_joints_deg)
        self.assertTrue(arm.check_taught_lift.call_args.kwargs["final"])

    def test_hold_rejects_open_empty_or_shifted_grasp(self):
        from control.arm import BoardArm
        arm = BoardArm(device=Mock())
        pickup = (95, 27, 54, 62, 269)
        for bad in [(*pickup, 60), (*pickup, 133), (95, 20, 54, 62, 269, 128)]:
            arm.read_joints = Mock(return_value=bad)
            with self.assertRaises(CommError):
                arm.read_taught_hold(pickup)
        arm.read_joints = Mock(return_value=(*pickup, 128))
        self.assertEqual(arm.read_taught_hold(pickup)[5], 128)

    def test_lift_failure_never_rotates_or_releases(self):
        plan = plan_taught_position(self.workspace(), 400, 175)
        arm = Mock()
        arm.check_taught_lift.side_effect = CommError("stalled")
        with self.assertRaises(CommError):
            execute_position(arm, plan, observation=self.observation, drop_pose=poses.TOP)
        self.assertEqual(arm._clamp.call_args_list, [call(False), call(True)])
        self.assertEqual(arm._move_synced.call_args.args[0][0], plan.pickup_joints_deg[0])

    @patch("control.arm.time.sleep")
    def test_only_small_isolated_shoulder_lag_can_retry(self, sleep):
        from control.arm import BoardArm
        before = (94, 27, 54, 62, 269, 128)
        target = (95, 34, 57, 56, 269)
        arm = BoardArm(device=Mock())
        arm._servo_write = Mock()
        arm.read_joints = Mock(side_effect=[(94, 30, 56, 55, 269, 128),
                                            (*target, 128), (*target, 128)])
        arm.check_taught_lift(target, before, final=True)
        arm._servo_write.assert_called_once_with(2, 34, 1200, retries=1)
        for bad in [(94, 27, 56, 55, 269, 128), (94, 30, 50, 55, 269, 128),
                    (94, 30, 56, 55, 269, 134), (94, 30, 56, 55, 269, 128)]:
            arm._servo_write.reset_mock()
            arm.read_joints = Mock(return_value=bad)
            with self.assertRaises(CommError):
                arm.check_taught_lift(target, before, final=True)
            self.assertEqual(arm._servo_write.call_count, int(bad == (94, 30, 56, 55, 269, 128)))

    def test_does_not_descend_if_approach_readback_fails(self):
        plan = plan_taught_position(self.workspace(), 400, 175)
        arm = Mock()

        def require_pose(joints, tolerance=3):
            if joints == plan.approach_joints_deg:
                raise CommError("approach not reached")

        arm.require_pose.side_effect = require_pose
        with self.assertRaises(CommError):
            execute_position(arm, plan, pick_only=True, observation=self.observation)
        self.assertEqual(arm._clamp.call_args_list, [call(False)])
        self.assertNotIn(call(plan.pickup_joints_deg, poses.GRIPPER_OPEN, 1800), arm._move_synced.call_args_list)
