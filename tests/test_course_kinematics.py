import subprocess
import unittest
from unittest.mock import patch

from control.kinematics import RosKinematicsClient


class CourseKinematicsTest(unittest.TestCase):
    def test_reads_response_joints_and_ignores_request_defaults(self):
        output = (
            "requester: making request: Kinemarics_Request("
            "cur_joint1=0.0, cur_joint2=0.0, cur_joint3=0.0, cur_joint4=0.0, cur_joint5=0.0)\n"
            "response:\nKinemarics_Response(joint1=90.12, joint2=50.61, "
            "joint3=32.2, joint4=40.33, joint5=90.1)"
        )
        with patch("control.kinematics.shutil.which", return_value="ros2"), patch(
            "control.kinematics.subprocess.run", return_value=subprocess.CompletedProcess([], 0, stdout=output),
        ):
            self.assertEqual(RosKinematicsClient().solve_tabletop(-.0005, .2425),
                             [90.12, 50.61, 32.2, 40.33, 90.1])
