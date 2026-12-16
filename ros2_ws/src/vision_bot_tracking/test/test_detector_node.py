"""drone_detector as a ROS node: sky frame + camera_info + TF in, map-frame bearing out.

Three instances: robot1 with a static map -> camera transform, robot2 with
no transform at all (must publish nothing and stay up), and one without its
required `robot` parameter (must exit with status 1).
"""

import math
import time
import unittest

import cv2
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import numpy as np
import pytest
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from launch.events.process import ProcessStarted
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage
from vision_bot_interfaces.msg import BearingMeasurement

FX = 160.0 / math.tan(1.0)  # 320 px wide, 2.0 rad field of view
CAMERA_FRAME = "sky_camera_optical_frame"
ORIGIN = (1.0, 2.0, 0.2)
TF_REMAP = [("/tf", "tf"), ("/tf_static", "tf_static")]


def detector(namespace, params):
    return launch_ros.actions.Node(
        package="vision_bot_tracking", executable="drone_detector", name="drone_detector",
        namespace=namespace, parameters=[params], remappings=TF_REMAP, output="screen")


robot1 = detector("robot1", {"robot": "robot1"})
robot2_no_tf = detector("robot2", {"robot": "robot2"})
no_robot_param = detector("robot3", {})


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        robot1, robot2_no_tf, no_robot_param, launch_testing.actions.ReadyToTest()])


def sky_frame(with_drone):
    frame = np.zeros((240, 320, 3), np.uint8)
    frame[:] = (200, 170, 140)
    if with_drone:
        cv2.circle(frame, (100, 60), 4, (30, 30, 30), cv2.FILLED)
    return frame


class TestDetectorNode(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("detector_tester")
        cls.bridge = CvBridge()
        cls.bearings = []
        cls.node.create_subscription(BearingMeasurement, "/drone/bearings",
                                     cls.bearings.append, 10)
        static = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        tf_pub = cls.node.create_publisher(TFMessage, "/robot1/tf_static", static)
        t = TransformStamped()
        t.header.frame_id = "map"
        t.child_frame_id = CAMERA_FRAME
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = ORIGIN
        t.transform.rotation.w = 1.0  # optical z (the camera's view axis) = map up
        tf_pub.publish(TFMessage(transforms=[t]))
        cls.tf_pub = tf_pub
        cls.pubs = {}
        for robot in ("robot1", "robot2"):
            cls.pubs[robot] = (
                cls.node.create_publisher(Image, f"/{robot}/sky_camera/image_raw", 10),
                cls.node.create_publisher(CameraInfo, f"/{robot}/sky_camera/camera_info", 10))

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def camera_info(self):
        info = CameraInfo(width=320, height=240)
        info.header.frame_id = CAMERA_FRAME
        info.k = [FX, 0.0, 160.0, 0.0, FX, 120.0, 0.0, 0.0, 1.0]
        return info

    def send(self, robot, with_drone, seconds):
        """Publish camera_info and frames at 10 Hz for `seconds`."""
        image_pub, info_pub = self.pubs[robot]
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = self.bridge.cv2_to_imgmsg(sky_frame(with_drone), encoding="bgr8")
            msg.header.frame_id = CAMERA_FRAME
            msg.header.stamp = self.node.get_clock().now().to_msg()
            info_pub.publish(self.camera_info())
            image_pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def test_publishes_bearing(self):
        self.bearings.clear()
        self.send("robot1", True, 6.0)
        mine = [b for b in self.bearings if b.robot == "robot1"]
        self.assertTrue(mine, "no bearing from robot1")
        b = mine[-1]
        self.assertEqual(b.header.frame_id, "map")
        self.assertAlmostEqual(b.origin.x, ORIGIN[0], places=6)
        self.assertAlmostEqual(b.origin.y, ORIGIN[1], places=6)
        self.assertAlmostEqual(b.origin.z, ORIGIN[2], places=6)
        want = np.array([(100 - 160) / FX, (60 - 120) / FX, 1.0])
        want /= np.linalg.norm(want)
        got = np.array([b.direction.x, b.direction.y, b.direction.z])
        self.assertLess(math.acos(min(1.0, float(got @ want))), 0.01)
        self.assertGreater(b.sigma_rad, 0.0)
        self.assertGreater(b.blob_area_px, 0.0)

    def test_no_bearing_for_empty_sky(self):
        self.send("robot1", False, 1.0)  # let any queued frames drain
        self.bearings.clear()
        self.send("robot1", False, 3.0)
        self.assertEqual([b for b in self.bearings if b.robot == "robot1"], [])

    def test_no_bearing_without_tf(self, proc_info):
        self.bearings.clear()
        self.send("robot2", True, 3.0)
        self.assertEqual([b for b in self.bearings if b.robot == "robot2"], [])
        self.assertIsInstance(proc_info[robot2_no_tf], ProcessStarted)  # still running

    def test_missing_robot_param_exits_1(self, proc_info, proc_output):
        proc_info.assertWaitForShutdown(process=no_robot_param, timeout=10)
        self.assertEqual(proc_info[no_robot_param].returncode, 1)
        proc_output.assertWaitFor("robot", process=no_robot_param, timeout=5)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_running_detectors_exit_cleanly(self, proc_info):
        for process in (robot1, robot2_no_tf):
            launch_testing.asserts.assertExitCodes(
                proc_info, process=process,
                allowable_exit_codes=[0, -2, -15, launch_testing.asserts.EXIT_OK])
