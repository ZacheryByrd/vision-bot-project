"""drone_tracker as a ROS node, on simulation time.

The test publishes /clock and bearings from two virtual robots watching a
point that moves at 1 m/s, then stops the bearings and checks the track's
status sequence. A second instance with accel_sigma:=-1 must exit with 1.
"""

import math
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from vision_bot_interfaces.msg import BearingMeasurement, DroneTrack

ROBOTS = {"robot1": (0.0, 0.0, 0.2), "robot2": (-2.5, 0.0, 0.2)}

tracker = launch_ros.actions.Node(
    package="vision_bot_tracking", executable="drone_tracker", name="drone_tracker",
    parameters=[{"use_sim_time": True}], output="screen")
bad_tracker = launch_ros.actions.Node(
    package="vision_bot_tracking", executable="drone_tracker", name="bad_tracker",
    parameters=[{"use_sim_time": True, "accel_sigma": -1.0}],
    remappings=[("/drone/track", "/bad/track"), ("/drone/bearings", "/bad/bearings")],
    output="screen")


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([tracker, bad_tracker, launch_testing.actions.ReadyToTest()])


T0 = 100.0  # simulation time the test starts at


def target(t):
    """The watched point: from (1, 4, 4) at T0, moving +x at 1 m/s."""
    return (1.0 + 1.0 * (t - T0), 4.0, 4.0)


def stamp(t):
    sec = int(t)
    return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)))


class TestTrackerNode(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("tracker_tester")
        cls.tracks = []
        cls.node.create_subscription(DroneTrack, "/drone/track", cls.tracks.append, 50)
        cls.clock_pub = cls.node.create_publisher(Clock, "/clock", 10)
        cls.bearing_pub = cls.node.create_publisher(BearingMeasurement, "/drone/bearings", 50)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def bearing(self, t, robot):
        o = ROBOTS[robot]
        p = target(t)
        d = [p[i] - o[i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in d))
        msg = BearingMeasurement(robot=robot, sigma_rad=0.01, blob_area_px=50.0)
        msg.header.stamp = stamp(t)
        msg.header.frame_id = "map"
        msg.origin.x, msg.origin.y, msg.origin.z = o
        msg.direction.x, msg.direction.y, msg.direction.z = (c / n for c in d)
        return msg

    def run_sim(self, t0, seconds, with_bearings):
        """Advance sim time by 1/30 s per step at about real time."""
        t = t0
        for k in range(int(seconds * 30)):
            t = t0 + k / 30.0
            self.clock_pub.publish(Clock(clock=stamp(t)))
            if with_bearings:
                self.bearing_pub.publish(self.bearing(t, "robot1" if k % 2 == 0 else "robot2"))
            end = time.monotonic() + 1.0 / 30.0
            while time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.005)
        return t

    def test_status_sequence_and_accuracy(self):
        # Let discovery settle with the clock running, then fly for 4 s.
        t = self.run_sim(T0, 2.0, with_bearings=False)
        self.tracks.clear()
        t = self.run_sim(t, 4.0, with_bearings=True)
        flying = list(self.tracks)
        statuses = [m.status for m in flying]
        self.assertIn(DroneTrack.TENTATIVE, statuses)
        self.assertIn(DroneTrack.CONFIRMED, statuses)
        self.assertLess(statuses.index(DroneTrack.TENTATIVE), statuses.index(DroneTrack.CONFIRMED))

        confirmed = [m for m in flying if m.status == DroneTrack.CONFIRMED]
        for m in confirmed[len(confirmed) // 2:]:  # once settled
            ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p = target(ts)
            err = math.dist((m.position.x, m.position.y, m.position.z), p)
            self.assertLess(err, 0.5, f"track {err:.2f} m from the target at t={ts:.2f}")
            self.assertEqual(sorted(m.robots), ["robot1", "robot2"])
            self.assertEqual(len(m.covariance), 36)

        # Bearings stop: coasting after 0.5 s, LOST once after 3 s, then silence.
        self.tracks.clear()
        self.run_sim(t, 5.0, with_bearings=False)
        statuses = [m.status for m in self.tracks]
        self.assertIn(DroneTrack.COASTING, statuses)
        self.assertEqual(statuses.count(DroneTrack.LOST), 1)
        self.assertEqual(statuses[-1], DroneTrack.LOST)

    def test_bad_param_exits_1(self, proc_info, proc_output):
        proc_info.assertWaitForShutdown(process=bad_tracker, timeout=10)
        self.assertEqual(proc_info[bad_tracker].returncode, 1)
        proc_output.assertWaitFor("accel_sigma", process=bad_tracker, timeout=5)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_tracker_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, process=tracker,
            allowable_exit_codes=[0, -2, -15, launch_testing.asserts.EXIT_OK])
