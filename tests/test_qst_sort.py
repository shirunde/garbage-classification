from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np

from control.calibration import CalibrationError
from control.arm import BoardArm, CommError
from control.position_sort import (_check_lift, _drop_path, _lift_target, _shoulder_bridge, execute_position,
                                   return_open_from_transfer)
from control.qst_sort import QstPlanner, compensate_mat, contact_row, cube_face, tool_rz
from scripts.run_qst_sort import grid, locate_live, main


class SimulatedDevice:
    """Follow timed servo commands, with optional feedback faults during lift."""
    def __init__(self, observation, lift_samples=()):
        self.state = list(observation)
        self.writes = []
        self.lift_samples = iter(lift_samples)
        self.lifting = False

    def Arm_serial_servo_write6_array(self, angles, duration):
        self.writes.append((0, tuple(angles), duration))
        self.state = list(angles)
        self.lifting = angles[5] == 134
        if self.lifting:
            self.state[5] = 128

    def Arm_serial_servo_write(self, joint, angle, duration):
        self.writes.append((joint, angle, duration))
        self.state[joint-1] = 128 if joint == 6 and angle == 134 else angle

    def Arm_serial_servo_read(self, joint):
        if self.lifting and joint == 1:
            self.state = list(next(self.lift_samples, self.state))
        return self.state[joint-1]


class QstTests(unittest.TestCase):
    def setUp(self):
        self.p = QstPlanner(Path(__file__).resolve().parents[1] / "config")

    def test_grid_and_continuous_radius(self):
        points = grid(self.p)
        self.assertEqual(len(points), 9)
        self.assertGreater(points[0].pickup_joints_deg[0], points[2].pickup_joints_deg[0])
        for plan in points + [self.p.plan(0, r/10, "other") for r in range(1950,3251)]:
            self.assertGreater(tool_rz(plan.approach_joints_deg)[1] -
                               tool_rz(plan.pickup_joints_deg)[1], 30)
            self.assertEqual(plan.pickup_joints_deg[-1], 269)
        self.assertEqual(self.p.plan(2,225,"recyclable").pickup_joints_deg, (91,46,44,37,269))

    def test_preserve_physical_limits(self):
        for x,y in [(0,194.99), (50,325.01), (-65.01,250), (float('nan'),225)]:
            with self.assertRaises(CalibrationError):
                self.p.plan(x,y,"recyclable")
        with patch("scripts.run_qst_sort.acquire") as acquire, patch("builtins.print"):
            self.assertEqual(main(["--grid"]),0)
            acquire.assert_not_called()

    def test_cube_footprint_and_radial_reach_are_independent(self):
        for sign in (-1,1):
            for x,y in [(59.9,290.1), (60,250), (65,304), (65,202), (65,305), (0,195)]:
                frame = dict(category="kitchen", xy_mm=[sign*x,y], box_px=[405,40,535,200])
                plan = self.p.consensus([frame]*3)
                self.assertAlmostEqual(plan.pickup_m[0]*1000, sign*x)
                self.assertAlmostEqual(plan.pickup_m[1]*1000, y)
            with self.assertRaisesRegex(CalibrationError, "黑框"):
                self.p.plan(sign*65.01,250,"other")
        for point in grid(self.p):
            x,y = point.center_mm
            px,py = (v*1000 for v in point.pickup_m[:2])
            self.assertAlmostEqual(np.hypot(px-x,py-y),point.inward_mm)
            self.assertLessEqual(point.inward_mm,10)
            self.assertAlmostEqual(px*y,py*x)
            self.assertEqual(point.inward_mm > 0, y == 325)
        self.assertAlmostEqual(self.p.plan(65,325,"other").inward_mm,9.44,delta=.01)

    def test_projected_edge_contact_requires_consistent_cube(self):
        gray = np.zeros((480,640),np.uint8)
        image = np.full((480,640,3),[130,33,0],np.uint8)
        def locate(box):
            return self.p.locate(gray,[("recyclable",.91,box)],image)
        with patch("control.qst_sort._shift",return_value=(0,0)):
            for box in [(210,0,328,130),(195,333,336,480),(0,332,73,480)]:
                frame = locate(box)
                self.assertTrue(frame["edge_estimate"])
                self.p.consensus([frame]*3)
            for box in [(200,0,285,130),(0,340,46,480),(195,365,336,480)]:
                with self.assertRaises(CalibrationError):
                    locate(box)

    @patch("control.qst_sort._shift", return_value=(-.62, -25))
    def test_yellow_top_clipped_at_far_left_uses_visible_bottom(self, shift):
        # Two failed sorts followed by a weak detection from the same scene.
        boxes = [(27,0,148,121), (26,1,148,121), (23,0,149,120)]
        image = np.full((480,640,3), 205, np.uint8)
        image[:48,35:135] = [0,165,230]
        image[48:119,35:135] = 110
        gray = image[:,:,1]
        samples = [(gray, [("hazardous",score,box)], image)
                   for score, box in zip((.859,.854,.576), boxes)]
        record = {}
        plan = locate_live(self.p, samples, record)
        self.assertEqual(plan.category, "other")
        self.assertEqual(self.p.routes[plan.category].waypoints[-1][0], 131)
        # Median bottom midpoint (87,121) in the registered camera frame.
        np.testing.assert_allclose(plan.center_mm, (-58.19,314.38), atol=.01)
        self.assertEqual([f["contact_row"] for f in record["frames"]], [121,121,120])
        self.assertEqual([f["box_px"] for f in record["frames"]], boxes)
        self.assertEqual(self.p.consensus(record["frames"]), plan)
        for box in [(26,1,111,121), (26,24,148,121)]:
            with self.assertRaises(CalibrationError):
                self.p.locate(gray, [("hazardous",.85,box)], image, live=True)
        image[:48] = 205
        with self.assertRaisesRegex(CalibrationError, "颜色不清晰"):
            self.p.locate(*samples[0], live=True)

    @patch("control.qst_sort._shift", return_value=(3.49,-19))
    def test_stable_face_despite_jumping_detector_left_edge(self, shift):
        boxes = [(27,50,192,212),(54,52,192,212),(11,47,192,212)]
        gray = np.full((480,640),200,np.uint8)
        image = np.repeat(gray[:,:,None],3,axis=2)
        for color,category in [([0,165,230],"other"),([150,30,10],"recyclable"),
                               ([20,130,20],"kitchen"),([10,20,190],"hazardous")]:
            image[58:136,77:182] = color
            samples = [(gray,[("hazardous",s,b)],image)
                       for b,s in zip(boxes,(.83,.48,.82))]
            blank = np.full_like(image,205)
            record = {}
            plan = locate_live(self.p,[(gray,samples[0][1],blank),*samples],record)
            self.assertEqual(plan.category,category)
            self.assertEqual(plan.pixel[0],129.5)
            self.assertEqual(len(record["detections"]),4)
            self.assertEqual([f["box_px"] for f in record["frames"]],boxes)
            self.assertTrue(all(f["face_span_px"] == [77,182] for f in record["frames"]))
            self.assertEqual(plan,self.p.consensus(record["frames"]))

    @patch("control.qst_sort._shift", return_value=(-.49,-27))
    def test_left_crop_recovers_visible_seam_or_retries(self, shift):
        # qst-1797528200049515523: third box stopped at the yellow lid.
        image = np.full((480,640,3), 210, np.uint8)
        image[262:376,:102] = [0,165,230]
        gray = np.full((480,640), 210, np.uint8)
        gray[376:438,:102] = 90
        boxes = [(0,261,118,437),(0,262,117,440),(0,260,117,382)]
        samples = [(gray,[("other",.91,b)],image) for b in boxes]
        record = {}
        plan = locate_live(self.p,samples,record)
        self.assertEqual(plan.category,"other")
        self.assertEqual(record["frames"][-1]["box_px"],boxes[-1])
        self.assertAlmostEqual(record["frames"][-1]["contact_row"],438,delta=2)
        np.testing.assert_allclose(plan.center_mm,[-53.7,209.6],atol=.5)
        gray[:] = 210
        good = samples[0]
        bad = samples[-1]
        record = {}
        locate_live(self.p,[*samples,good,good,good],record)
        self.assertEqual(len(record["detections"]),6)
        self.assertEqual([f["box_px"] for f in record["frames"]],[boxes[0]]*3)
        with self.assertRaisesRegex(CalibrationError,"12 帧"):
            locate_live(self.p,[bad]*12,{})

    def test_red_split_side_and_cross_checked_shift(self):
        gray = np.full((480,640),190,np.uint8)
        for x,y in zip(range(80,481,40),(56,55,55,54,54,55,56,57,59,62,65)):
            gray[y-43:y-40,x-12:x+12] = 10
        for y,x in zip(range(120,461,40),(529,538,546,554,561,568,575,581,587)):
            gray[y-12:y+12,x+17:x+20] = 10
        gray[250:425,6:156] = 80
        image = np.repeat(gray[:,:,None],3,axis=2)
        image[250:355,6:156] = [12,20,155]
        boxes = [("hazardous",.911,(6,250,156,368)),("hazardous",.898,(1,362,160,479))]
        with self.assertRaisesRegex(CalibrationError,"偏移过大"):
            self.p.locate(gray,boxes,image,live=True)
        gray[203:208,230:340] = 10
        gray[150:260,282:287] = 10
        frame = self.p.locate(gray,boxes,image,live=True)
        self.assertAlmostEqual(frame["contact_row"],425,delta=3)
        self.assertEqual(frame["image_shift_px"][1],-43)
        image[360:475,:160] = [14,22,162]
        with self.assertRaisesRegex(CalibrationError,"2 个候选"):
            self.p.locate(gray,boxes,image,live=True)
        # A transient ambiguity must clear before three fresh localizations.
        good = (gray,[("hazardous",.93,(9,250,164,425))],image)
        record = {}
        plan = locate_live(self.p,[good,(gray,boxes,image),good,good,good],record)
        self.assertEqual(plan.category,"hazardous")
        self.assertEqual(len(record["detections"]),5)

    def test_corner_boxes_with_partially_covered_frame(self):
        # Synthetic survey lines and projected boxes 0.5 mm inside each corner.
        for box, xy in [((0,338,64,480), (-64.5,195.5)), ((13,0,131,122), (-64.5,324.5)),
                        ((476,355,618,480), (64.5,195.5)), ((422,0,540,133), (64.5,324.5))]:
            gray = np.full((480,640), 210, np.uint8)
            for x, y in zip(range(80,481,40), (56,55,55,54,54,55,56,57,59,62,65)):
                gray[y:y+3,x-12:x+12] = 0
            for y, x in zip(range(120,461,40), (529,538,546,554,561,568,575,581,587)):
                gray[y-12:y+12,x:x+3] = 0
            l,t,r,b = box
            gray[t:b,l:r] = 35
            image = np.repeat(gray[:,:,None], 3, axis=2)
            image[t:b,l:r] = [130,33,0]
            frame = self.p.locate(gray, [("recyclable",.92,box)], image)
            point = self.p.consensus([frame]*3)
            np.testing.assert_allclose(point.center_mm, xy, atol=.3)

    def test_reach_tracks_configuration_and_checks_lift(self):
        self.p.mat.cube = 40
        with self.assertRaisesRegex(CalibrationError, "黑框"):
            self.p.plan(61,260,"other")
        self.p.rows = [row for row in self.p.rows if 225 <= row["mm"] <= 295]
        with self.assertRaisesRegex(CalibrationError, "225～295"):
            self.p.plan(0,310,"other")
        with patch("control.qst_sort._lift_target", side_effect=RuntimeError):
            with self.assertRaisesRegex(CalibrationError,"回抬"):
                self.p.plan(0,260,"other")

    def test_dim_mat_recovers_color_without_brightening_normal_frames(self):
        box = (107,225,241,404)
        for color, label in [([140,33,12],"recyclable"),([34,119,18],"kitchen"),
                             ([20,25,170],"hazardous"),([15,150,180],"other")]:
            image = np.full((480,640,3),200,np.uint8)
            image[225:404,107:241] = color
            self.assertIs(compensate_mat(image)[0],image)
            fixed,level,gain = compensate_mat(image//4)
            self.assertEqual((level,gain),(50,3))
            self.assertEqual(cube_face(fixed,box),label)
        noise = np.random.default_rng(3).integers(0,12,image.shape,dtype=np.uint8)
        with self.assertRaises(CalibrationError):
            cube_face(compensate_mat(noise)[0],box)

    @patch("control.qst_sort._shift",return_value=(0,0))
    def test_right_edge_oversize_neutral_distractor(self, shift):
        gray = np.full((480,640),185,np.uint8)
        image = np.repeat(gray[:,:,None],3,axis=2)
        image[225:404,107:241] = [160,42,14]
        boxes = [("recyclable",.946,(107,225,241,404)),("recyclable",.603,(527,0,640,297))]
        frame = self.p.locate(gray,boxes,image,live=True)
        self.assertEqual(frame["category"],"recyclable")
        image[40:140,535:630] = [135,32,12]
        with self.assertRaisesRegex(CalibrationError,"2 个候选"):
            self.p.locate(gray,boxes,image,live=True)

    def test_green_cube_and_false_red_corner_after_cold_start(self):
        gray = np.full((480,640), 195, np.uint8)
        for x, y in zip(range(80,481,40), (22,21,21,22,22,24,26,27,29,32,34)):
            gray[y:y+3,x-12:x+12] = 0
        for y,x in zip(range(120,461,40), (545,553,561,569,575,582,589,594,600)):
            gray[y-12:y+12,x:x+3] = 0
        gray[230:405,410:524] = 60
        image = np.repeat(gray[:,:,None], 3, axis=2)
        image[230:336,420:540] = [34,70,20]
        extra = ("hazardous",.88,(495,344,603,479))
        frames = []
        for b in (393,388,382):
            green = ("kitchen",.78,(408,230,551,b))
            frames.append(self.p.locate(gray,[extra,green],image))
        plan = self.p.consensus(frames)
        self.assertEqual(plan.category, "kitchen")
        np.testing.assert_allclose(plan.center_mm, (49.6,221), atol=1)
        # A genuinely colored second face, even in this corner, blocks sorting.
        image[355:408,520:580] = [30,36,175]
        with self.assertRaisesRegex(CalibrationError,"2 个候选"):
            self.p.locate(gray,[extra,green],image)
        with self.assertRaises(CalibrationError):
            self.p.locate(np.roll(gray,-13,axis=0),[green],image)

    def test_color_and_truncated_model_box(self):
        box = (17,260,165,375)
        for bgr,cls in [([130,33,0],"recyclable"),([40,122,31],"kitchen"),
                        ([30,36,175],"hazardous"),([20,184,224],"other")]:
            image = np.full((480,640,3),bgr,np.uint8)
            self.assertEqual(cube_face(image,box),cls)
        gray = np.zeros((480,640),np.uint8)
        with self.assertRaises(CalibrationError):
            contact_row(gray,box,-8)
        gray[435:] = 150
        self.assertAlmostEqual(contact_row(gray,box,-8),435,delta=2)

    def test_reject_motion_or_label_change(self):
        f = dict(category="other",xy_mm=[0,250],box_px=[200,130,320,278])
        for changed in (dict(category="kitchen"),dict(xy_mm=[4,250])):
            with self.assertRaises(CalibrationError):
                self.p.consensus([f,f,dict(f,**changed)])

    @patch("control.qst_sort._shift",return_value=(6,-23))
    def test_live_green_scored_0497_can_support_a_stable_pick(self, shift):
        gray = np.full((480,640), 200, np.uint8)
        image = np.full((480,640,3), [34,70,20], np.uint8)
        def samples(scores):
            for score in scores:
                box = (410,27,538,175 if score > .7 else 174)
                yield gray, [("kitchen",score,box)] if score else [], image

        for scores, used in [([.805,.497,.93,.91],3), ([.545,.326,.304,.372,.928,.937,.742],3),
                             ([.497]*12,3), ([.93,.497,.497],3),
                             ([.93,.91,0,.91,.91,.92],6)]:
            record = {}
            plan = locate_live(self.p,samples(scores),record)
            self.assertEqual(plan.category,"kitchen")
            self.assertEqual(len(record["detections"]),used)
            self.assertEqual(len(record["frames"]),3)
            self.assertEqual(plan,self.p.consensus(record["frames"]))
        for scores in [[.497,0,.497]*4, [0]*12]:
            with self.assertRaisesRegex(CalibrationError,"仍无法确认"):
                locate_live(self.p,samples(scores),{})
        with self.assertRaisesRegex(CalibrationError,"置信度不足"):
            self.p.locate(*next(samples([.497])))
        bad = (gray,[("hazardous",.497,(410,27,538,174))],image)
        with self.assertRaises(CalibrationError):
            locate_live(self.p,[*samples([.94]),bad,*samples([.95])],{})
        with self.assertRaisesRegex(CalibrationError,"2 个候选"):
            locate_live(self.p,[(gray,[("kitchen",.9,(410,27,538,174)),
                                        ("other",.8,(150,150,280,310))],image)],{})

    @patch("control.qst_sort._shift",return_value=(0,-24))
    def test_split_left_lid_needs_continuous_color_and_seam(self,shift):
        gray = np.full((480,640),180,np.uint8)
        gray[260:437,:117] = 75
        image = np.repeat(gray[:,:,None],3,axis=2)
        image[260:380,:117] = [0,122,181]
        boxes = [("other",.95,(0,260,117,380)),("other",.74,(0,345,117,437))]
        self.assertEqual(self.p.locate(gray,boxes,image,live=True)["category"],"other")
        image[330:342,:117] = 180
        with self.assertRaisesRegex(CalibrationError,"2 个候选"):
            self.p.locate(gray,boxes,image,live=True)

    def test_live_transient_color_still_requires_three_matching_frames(self):
        frames = [dict(category=c,xy_mm=(0,260),box_px=(240,120,375,280))
                  for c in ["other","kitchen","other","other","other"]]
        with patch.object(self.p,"locate",side_effect=frames):
            record = {}
            plan = locate_live(self.p,[(None,[],None)]*5,record)
            self.assertEqual(plan.category,"other")
            self.assertEqual(record["frames"],frames[-3:])
            self.assertEqual(len(record["detections"]),5)

    def test_replay_green_corner_without_two_high_scores(self):
        # qst-1797525156285429593: the last three measured centers and boxes.
        frames = [
            dict(category="kitchen",model_category="kitchen",confidence=score,
                 xy_mm=xy,box_px=box)
            for score,xy,box in [
                (.46875,[58.02,297.82],[410,28,538,175]),
                (.59375,[58.14,296.29],[410,26,540,175]),
                (.53369140625,[57.87,297.82],[409,28,538,174])]]
        plan = self.p.consensus(frames)
        self.assertEqual(plan.center_mm,(58.02,297.82))
        self.assertEqual(plan.category,"kitchen")
        for change in [dict(model_category="other"), dict(xy_mm=[58,291]),
                       dict(xy_mm=[66,297]),dict(category="recyclable")]:
            with self.assertRaises(CalibrationError):
                self.p.consensus([*frames[:2],dict(frames[2],**change)])

    @patch("time.sleep")
    def test_routes_only_release_after_hold_and_lift(self, sleep):
        for cls, route in self.p.routes.items():
            for point in grid(self.p):
                plan = self.p.plan(*point.center_mm, cls)
                sleep.reset_mock()
                device = SimulatedDevice(self.p.observation)
                execute_position(BoardArm(device=device, fast_feedback=True), plan, observation=self.p.observation,
                                 measured=True, drop_pose=route)
                self.assertEqual(tuple(device.state), self.p.observation)
                held = [q[:5] for j,q,_ in device.writes if j == 0 and q[5] == 134]
                self.assertEqual(held[0], _lift_target(plan.approach_joints_deg, plan.pickup_joints_deg))
                self.assertEqual(held[-1], route.waypoints[-1])
                self.assertEqual([q for j,q,_ in device.writes if j == 6], [134,60])
                self.assertEqual([q for j,q,_ in device.writes if j == 5], [269,180,90])
                for a,b in zip(held,held[1:]):
                    if a[0] != b[0]:
                        self.assertEqual(a[1:4],(80,50,50))
                        self.assertEqual(b[1:4],(80,50,50))
                self.assertLessEqual(len(device.writes), 20)
                self.assertLess(sum(args[0] for args,_ in sleep.call_args_list), 26)
                # The return crosses the midpoint without a separate stop.
                self.assertEqual([j for j,_,_ in device.writes[-3:]], [5,0,5])
                self.assertEqual(device.writes[-2][1], (*self.p.observation[:4],180,60))
                self.assertIn((6,134,950), device.writes)
                self.assertIn((0,(*held[0],134),1200), device.writes)

    def test_near_bins_extend_twenty_mm_at_low_release(self):
        old = {"recyclable": (34,76,11,31,269), "kitchen": (146,80,16,22,269)}
        for category, previous in old.items():
            path = _drop_path(self.p.routes[category].waypoints)
            release = path[-1]
            r0,z0 = tool_rz(previous)
            r1,z1 = tool_rz(release)
            self.assertEqual((release[0],release[4]),(previous[0],previous[4]))
            self.assertAlmostEqual(r1-r0,20,delta=1)
            if category == "kitchen":
                previous_r,previous_z = tool_rz((146,68,23,28,269))
                self.assertAlmostEqual(r1,previous_r,delta=.1)
                self.assertAlmostEqual(previous_z-z1,4.34,delta=.1)
                self.assertEqual(sum(release[1:4]), 68+23+28)
                blue = self.p.routes["recyclable"].waypoints[-1]
                self.assertEqual(blue,(34,68,18,35,269))
                self.assertAlmostEqual(z1,tool_rz(blue)[1],delta=1)
            else:
                self.assertAlmostEqual(z1,z0,delta=1)
            # Keep the first open-gripper retreat on the shoulder alone.
            self.assertEqual(path[-2][2:],release[2:])
            self.assertGreater(tool_rz(path[-2])[1], z1+35)
            self.assertEqual(len(path),2)
            for start,end in zip([(release[0],80,50,50,269), *path[:-1]], path):
                last_z = tool_rz(start)[1]
                for i in range(1,21):
                    pose = tuple(a+(b-a)*i/20 for a,b in zip(start,end))
                    z = tool_rz(pose)[1]
                    self.assertLess(z,last_z)
                    self.assertGreaterEqual(z,10)
                    last_z = z

    @patch("time.sleep")
    def test_red_low_release_preserves_radius(self, sleep):
        route = self.p.routes["hazardous"]
        above, release = _drop_path(route.waypoints)
        r0,z0 = tool_rz((48,53,44,34,269))
        r,z = tool_rz(release)
        self.assertEqual(release[0],48)
        self.assertAlmostEqual(r,r0,delta=.2)
        self.assertAlmostEqual(z0-z,25.9,delta=.1)
        self.assertEqual(above[2:],release[2:])
        self.assertGreater(tool_rz(above)[1],70)
        for start,end in [((48,80,50,50,269),above),(above,release)]:
            heights = [tool_rz(j)[1] for j in np.linspace(start,end,31)]
            self.assertTrue(np.all(np.diff(heights)<0))
            self.assertGreaterEqual(min(heights),10)
        plan = self.p.plan(0,260,"hazardous")
        # Replay the measured +1 degree wrist pitch error and shoulder faults.
        for shoulder in (44,47,42):
            device = SimulatedDevice(self.p.observation)
            original = device.Arm_serial_servo_write6_array
            def write(angles, ms):
                original(angles, ms)
                if tuple(angles[:5]) == release and angles[5] == 134:
                    self.assertGreaterEqual(ms,1000)
                    device.state = [48,shoulder,47,37,268,128]
            device.Arm_serial_servo_write6_array = write
            def run():
                execute_position(BoardArm(device=device, fast_feedback=True), plan,
                                 observation=self.p.observation, measured=True, drop_pose=route)
            if shoulder == 44:
                run()
                self.assertIn((6,60,400),device.writes)
                self.assertEqual(tuple(device.state),self.p.observation)
            else:
                with self.assertRaisesRegex(RuntimeError,"红格下放高度异常"):
                    run()
                self.assertNotIn((6,60,400),device.writes)

    @patch("time.sleep")
    def test_yellow_low_release_in_gray_bin(self, sleep):
        route = self.p.routes["other"]
        above, release = _drop_path(route.waypoints)
        old_r, old_z = tool_rz((131,48,40,40,269))
        r, z = tool_rz(release)
        self.assertEqual(release[0], 131)
        self.assertAlmostEqual(r, old_r, delta=.5)
        self.assertAlmostEqual(old_z-z, 4.33, delta=.1)
        self.assertEqual(sum(release[1:4]), 128)
        self.assertEqual(above[2:], release[2:])
        self.assertGreater(tool_rz(above)[1], 70)
        for start, end in [((131,80,50,50,269), above), (above, release)]:
            heights = [tool_rz(j)[1] for j in np.linspace(start, end, 31)]
            self.assertTrue(np.all(np.diff(heights) < 0))
            self.assertGreaterEqual(min(heights), 10)

        plan = self.p.plan(0,260,"other")
        # Replay the two yellow drops with +1 wrist and optional +1 elbow error.
        for shoulder,elbow,wrist,ok in [(48,37,43,True), (48,37,44,True),
                                        (48,38,44,True), (47,38,44,True),
                                        (50,38,44,False), (47,37,44,False)]:
            device = SimulatedDevice(self.p.observation)
            original = device.Arm_serial_servo_write6_array
            def write(angles, ms):
                original(angles, ms)
                if tuple(angles[:5]) == release and angles[5] == 134:
                    self.assertGreaterEqual(ms, 1000)
                    device.state = [130,shoulder,elbow,wrist,268,128]
            device.Arm_serial_servo_write6_array = write
            def run():
                execute_position(BoardArm(device=device, fast_feedback=True), plan,
                                 observation=self.p.observation, measured=True, drop_pose=route)
            if ok:
                run()
                self.assertIn((6,60,400), device.writes)
                self.assertEqual(tuple(device.state), self.p.observation)
            else:
                with self.assertRaisesRegex(RuntimeError, "灰格下放高度异常"):
                    run()
                self.assertNotIn((6,60,400), device.writes)

    @patch("time.sleep")
    def test_green_release_at_measured_low_point_only(self, sleep):
        route = self.p.routes["kitchen"]
        plan = self.p.plan(49.14,219.69,"kitchen")
        for reading in [(145,68,20,31,268,127), (145,68,19,32,268,128),
                        (146,71,20,31,269,128), (146,67,20,31,269,128)]:
            device = SimulatedDevice(self.p.observation)
            original = device.Arm_serial_servo_write6_array
            def write(angles, ms):
                original(angles, ms)
                if tuple(angles[:5]) == route.waypoints[-1] and angles[-1] == 134:
                    self.assertGreaterEqual(ms, 800)
                    device.state = list(reading)
            device.Arm_serial_servo_write6_array = write
            def run():
                execute_position(BoardArm(device=device, fast_feedback=True), plan,
                                 observation=self.p.observation, measured=True, drop_pose=route)
            if reading[1] == 68:
                run()
                self.assertEqual(tuple(device.state), self.p.observation)
                self.assertIn((6,60,400),device.writes)
            else:
                with self.assertRaisesRegex(RuntimeError, "绿格下放高度异常"):
                    run()
                self.assertEqual(tuple(device.state),reading)
                self.assertNotIn((6,60,400),device.writes)

    @patch("time.sleep")
    def test_quick_feedback_retries_a_missed_read_once(self, sleep):
        device = SimulatedDevice(self.p.observation)
        arm = BoardArm(device=device, fast_feedback=True)
        device.Arm_serial_servo_read = Mock(side_effect=[90,125,None,3,3,90,60])
        self.assertEqual(arm.read_joints(), self.p.observation)
        self.assertEqual([args[0] for args,_ in sleep.call_args_list].count(.08),1)
        device.Arm_serial_servo_read = Mock(side_effect=[90,125,None,None])
        with self.assertRaises(CommError):
            arm.read_joints()
        self.assertFalse(device.writes)

    def test_lift_with_loaded_shoulder(self):
        for i in range(1950, 3251):
            plan = self.p.plan(0, i/10, "kitchen")
            pick, above = plan.pickup_joints_deg, plan.approach_joints_deg
            target = _lift_target(above, pick)
            self.assertLessEqual(abs(tool_rz(target)[0]-tool_rz(pick)[0]),12)
            self.assertEqual(target[3:],pick[3:])
            self.assertLessEqual(target[1],above[1])
            lag = (target[0],target[1]-3,pick[2],*target[3:],128)
            self.assertGreaterEqual(_check_lift((*pick,128),target,lag),22)
            high = (target[0],80,50,50,269)
            bridge = _shoulder_bridge(lag,high)
            if bridge:
                stalled = (lag[0], lag[1], *bridge[2:])
                self.assertGreaterEqual(tool_rz(stalled)[1],min(50,tool_rz(lag)[1]))
                self.assertGreaterEqual(tool_rz((lag[0],bridge[1]-3,*high[2:]))[1],55)
            else:
                self.assertGreaterEqual(tool_rz((lag[0],lag[1],*high[2:]))[1],55)

    @patch("time.sleep")
    def test_far_green_carries_when_shoulder_lags_but_clears_mat(self, sleep):
        before = (99,6,73,76,268,127)
        raised = (98,12,73,76,268,127)
        target = (99,16,75,76,268)
        self.assertAlmostEqual(_check_lift(before,target,raised),36.05,places=2)
        for fault in [(98,21,73,76,268,127),(92,12,73,76,268,127),(98,12,73,76,240,127)]:
            with self.assertRaises(RuntimeError):
                _check_lift(before,target,fault)
        plan = self.p.plan(-39.32,310.48,"kitchen")
        for shoulder, high, succeeds in [(44,76,True),(40,76,False),(44,65,False)]:
            samples = [raised,raised,(98,shoulder,73,76,268,127),(99,high,50,50,269,127)]
            device = SimulatedDevice(self.p.observation,samples)
            def run():
                execute_position(BoardArm(device=device),plan,observation=self.p.observation,
                                 drop_pose=self.p.routes["kitchen"],measured=True)
            if succeeds:
                run()
                self.assertEqual(tuple(device.state),self.p.observation)
                self.assertIn((6,60,400),device.writes)
            else:
                with self.assertRaises(CommError):
                    run()
                self.assertFalse(any(j == 0 and q[0] == 146 for j,q,_ in device.writes))
                self.assertNotIn((6,60,400),device.writes)

    @patch("time.sleep")
    @patch("builtins.print")
    def test_confirmed_empty_returns_without_sorting(self, output, sleep):
        import json
        from tempfile import TemporaryDirectory
        pose = (101,4,75,79,268,133)
        frame = dict(category="other",xy_mm=[-58.14,313.96],box_px=[26,0,148,121])
        old = dict(execute=True,completed=False,frames=[frame]*3,
                   plan=dict(pickup_joints_deg=[102,4,74,79,269]),
                   stages=["抓取位已到达",f"本轮停止：夹爪未闭合或接近空夹，停止回抬：{pose}"])
        for start,stall in [(pose,False),(pose,True),((*pose[:5],128),False),
                            ((101,10,*pose[2:]),False)]:
            device = SimulatedDevice(start)
            if stall:
                device.Arm_serial_servo_write = Mock()
            with TemporaryDirectory() as root, patch("scripts.run_qst_sort.ROOT",Path(root)), \
                    patch("scripts.run_qst_sort.QstPlanner",return_value=self.p), \
                    patch("control.arm.BoardArm",return_value=BoardArm(device=device)), \
                    patch("scripts.run_qst_sort.acquire") as acquire:
                records = Path(root)/"records"
                records.mkdir()
                (records/"qst-1.json").write_text(json.dumps(old),encoding="utf-8")
                if start != pose or stall:
                    self.assertEqual(main(["--empty"]),2)
                    self.assertFalse(device.writes)
                    if stall:
                        device.Arm_serial_servo_write.assert_called_once_with(2,13,1200)
                else:
                    self.assertEqual(main(["--execute"]),2)
                    self.assertFalse(device.writes)
                    self.assertEqual(main(["--empty"]),0)
                    self.assertEqual(device.writes[:2],[(2,13,1200),(6,60,400)])
                    self.assertEqual(tuple(device.state),self.p.observation)
                    self.assertFalse(any(j==0 and q[0]==131 for j,q,_ in device.writes))
                    device.writes.clear()
                    self.assertEqual(main(["--empty"]),2)
                    self.assertFalse(device.writes)
                acquire.assert_not_called()

    @patch("time.sleep")
    @patch("builtins.print")
    def test_resume_checks_real_lift_before_any_motion(self, output, sleep):
        import json
        from tempfile import TemporaryDirectory
        frame = dict(category="kitchen",xy_mm=[-39.32,310.48],box_px=[90,0,209,150])
        old = dict(execute=True,completed=False,frames=[frame]*3,plan=dict(category="kitchen"),
                   release=self.p.routes["kitchen"].waypoints[-1],
                   stages=["夹紧后六轴回读 (99, 6, 73, 76, 268, 127)，回抬目标 (99, 16, 75, 76, 268)",
                           "本轮停止：抬升后关节偏离目标 (99, 16, 75, 76, 268)，实际 (98, 12, 73, 76, 268, 127)，停止搬运"])
        for state in [(98,12,73,76,268,127),(98,12,73,76,268,60),(99,6,73,76,268,127)]:
            device = SimulatedDevice(state)
            with TemporaryDirectory() as root, patch("scripts.run_qst_sort.ROOT",Path(root)), \
                    patch("scripts.run_qst_sort.QstPlanner",return_value=self.p), \
                    patch("control.arm.BoardArm",return_value=BoardArm(device=device)), \
                    patch("scripts.run_qst_sort.acquire") as acquire:
                records = Path(root)/"records"
                records.mkdir()
                (records/"qst-1.json").write_text(json.dumps(old),encoding="utf-8")
                if state[1] == 12 and state[-1] == 127:
                    # Reproduce the two commands in the terminal. The mistaken
                    # sort must not move the arm or supersede the held pickup.
                    for _ in range(2):
                        self.assertEqual(main(["--execute"]),2)
                        self.assertFalse(device.writes)
                        self.assertIn("~/qst resume",output.call_args[0][0])
                    self.assertEqual(main(["--resume"]),0)
                    self.assertEqual(device.writes[0][1], (98,48,73,76,268,134))
                    self.assertEqual(tuple(device.state),self.p.observation)
                    self.assertEqual([q for j,q,_ in device.writes if j == 6],[60])
                    device.writes.clear()
                    self.assertEqual(main(["--resume"]),2)
                    self.assertFalse(device.writes)
                else:
                    self.assertEqual(main(["--resume"]),2)
                    self.assertFalse(device.writes)
                acquire.assert_not_called()

    def test_refused_retry_cannot_skip_other_motion_or_changed_pose(self):
        import json
        from tempfile import TemporaryDirectory
        from scripts.run_qst_sort import latest_lift_record
        pose = "(98, 12, 73, 76, 268, 127)"
        refused = dict(execute=True,completed=False,stages=["检查观察位和空爪",
            f"本轮停止：仅允许从已知张爪过渡位回位，实际 {pose}，保持停止"])
        with TemporaryDirectory() as root:
            directory = Path(root)
            for earlier in [
                dict(completed=True,stages=["已回到标定观察位"]),
                dict(stages=["本轮停止：抬升后关节偏离目标，实际 (98, 12, 73, 76, 268, 60)，停止搬运"]),
                dict(stages=["检查观察位和空爪", "开始回位", refused["stages"][-1]]),
            ]:
                (directory/"qst-1.json").write_text(json.dumps(earlier),encoding="utf-8")
                (directory/"qst-2.json").write_text(json.dumps(refused),encoding="utf-8")
                with self.assertRaises(ValueError):
                    latest_lift_record(directory)

    def test_green_corner_lift_replay(self):
        for above, before, stalled in [
            ((81,23,71,60,269), (81,14,66,71,269,127), (81,15,67,67,269,127)),
            ((83,23,70,60,269), (83,14,65,72,269,127), (83,16,66,67,269,128)),
            ((81,27,66,59,269), (81,18,59,71,269,128), (81,18,60,71,269,128)),
        ]:
            target = _lift_target(above,before)
            self.assertEqual(target[1],above[1])
            self.assertEqual(target[3],before[3])
            with self.assertRaisesRegex(RuntimeError,"抬升不足"):
                _check_lift(before,target,stalled)
            self.assertGreaterEqual(_check_lift(before,target,(*target,128)),30)

    @patch("time.sleep")
    def test_stall_slip_or_sag_never_rotates_or_releases(self, sleep):
        plan = self.p.plan(55.65,291.84,"kitchen")
        before = (*plan.pickup_joints_deg,128)
        raised = (*_lift_target(plan.approach_joints_deg,before),128)
        for samples, error in [
            ([before],"抬升不足"),
            ([raised, (81,11,67,70,269,128)],"抬升不足"),
            ([(*raised[:5],134)],"夹持不稳"),
        ]:
            device = SimulatedDevice(self.p.observation,samples)
            with self.assertRaisesRegex(RuntimeError,error):
                execute_position(BoardArm(device=device),plan,observation=self.p.observation,
                                 measured=True,drop_pose=self.p.routes["kitchen"])
            held = [q for j,q,_ in device.writes if j == 0 and q[5] == 134]
            self.assertEqual(held,[(*raised[:5],134)])
            self.assertEqual([q for j,q,_ in device.writes if j == 6],[134])

    @patch("builtins.print")
    @patch("scripts.run_qst_sort.acquire")
    @patch("control.arm.BoardArm")
    def test_status_only_reads_joints(self, board, acquire, output):
        board.return_value.read_joints.return_value = (93,150,-1.72,-2.21,89,59)
        self.assertEqual(main(["--status"]), 0)
        board.return_value.read_joints.assert_called_once_with(qst_start=True)
        acquire.assert_not_called()
        self.assertEqual([c[0] for c in board.return_value.method_calls],["read_joints"])

    def folded_device(self, samples):
        device = SimulatedDevice((93,150,None,None,89,59))
        device.addr = 0x15
        device.bus = Mock()
        device.bus.read_word_data.side_effect = [
            (v >> 8) | ((v & 255) << 8) for v in samples]
        return device

    @patch("time.sleep")
    def test_folded_start_uses_two_raw_reads_then_strict_observation(self, sleep):
        device = self.folded_device([3121,3127,3121,3126])
        arm = BoardArm(device=device)
        with self.assertRaises(CommError):
            arm.read_joints()
        device.bus.read_word_data.assert_not_called()
        return_open_from_transfer(arm, self.p.observation)
        self.assertEqual([args[1] for args,_ in device.bus.read_word_data.call_args_list],
                         [0x33,0x34,0x33,0x34])
        self.assertEqual(device.writes, [(0,self.p.observation,2200)])
        self.assertEqual(arm.read_joints(), self.p.observation)

    @patch("time.sleep")
    def test_folded_start_rejects_missing_unstable_or_unexpected_feedback(self, sleep):
        for samples in ([0], [65535], [3131], [3100], [3121,3127,3121,0],
                        [3113,3126,3130,3127]):
            device = self.folded_device(samples)
            with self.assertRaises((CommError, RuntimeError)):
                return_open_from_transfer(BoardArm(device=device), self.p.observation)
            self.assertFalse(device.writes)
        for index, value in [(0,102),(1,125),(2,10),(4,269),(5,128),(1,None)]:
            device = self.folded_device([3121,3127])
            device.state[index] = value
            with self.assertRaises((CommError, RuntimeError)):
                return_open_from_transfer(BoardArm(device=device), self.p.observation)
            self.assertFalse(device.writes)

    @patch("time.sleep")
    def test_stuck_zero_after_home_stops_sort_before_camera(self, sleep):
        device = self.folded_device([3121,3127,3121,3127])
        device.Arm_serial_servo_write6_array = Mock()
        with patch("control.arm.BoardArm",return_value=BoardArm(device=device)), \
                patch("scripts.run_qst_sort.acquire") as acquire, \
                patch.object(Path, "write_text"), patch.object(Path, "mkdir"), patch("builtins.print"):
            self.assertEqual(main(["--execute"]), 2)
        device.Arm_serial_servo_write6_array.assert_called_once()
        acquire.assert_not_called()

    @patch("time.sleep")
    def test_recovery_wrist_fault_stops_before_folding(self, sleep):
        device = SimulatedDevice((89,72,50,51,269,59))
        device.Arm_serial_servo_write = Mock(return_value=None)
        from control.arm import CommError
        with self.assertRaises(CommError):
            return_open_from_transfer(BoardArm(device=device),self.p.observation)
        self.assertEqual(len(device.writes),1)
        self.assertEqual(device.Arm_serial_servo_write.call_count,1)

    @patch("time.sleep")
    def test_home_is_limited_to_known_open_poses(self, sleep):
        arm = Mock()
        arm.require_pose.side_effect = lambda pose, tolerance=3: pose
        obs = self.p.observation
        for pose in [(89,68,50,51,269,128), (83,14,65,72,269,60)]:
            arm.read_joints.return_value = pose
            with self.assertRaises(RuntimeError):
                return_open_from_transfer(arm, obs)
        arm.read_joints.return_value = obs
        return_open_from_transfer(arm, obs)
        arm._move_synced.assert_not_called()
        arm._move_camera_joint.assert_not_called()
        arm._servo_write.assert_not_called()
        arm.read_joints.return_value = (89,68,50,51,269,59)
        return_open_from_transfer(arm, obs)
        arm.require_pose.assert_called_with(obs,tolerance=1)
        self.assertEqual(arm._move_synced.call_count,3)
        self.assertEqual([args[1] for args,_ in arm._servo_write.call_args_list],[180,90])
        arm._clamp.assert_not_called()
        arm.reset_mock()
        arm.read_joints.return_value = (89,76,50,51,269,59)
        return_open_from_transfer(arm, obs)
        self.assertEqual(arm._move_synced.call_args_list[0][0][0],(90,89,38,38,269))
        arm.require_pose.assert_called_with(obs,tolerance=1)
