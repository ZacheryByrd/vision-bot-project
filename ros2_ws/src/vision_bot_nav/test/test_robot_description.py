"""The robot description's optional sky camera (drone tracking, spec section 4.2).

Runs xacro on urdf/vision_bot_nav.urdf.xacro; needs ROS sourced (xacro).
Run: python3 -m pytest ros2_ws/src/vision_bot_nav/test
"""

import math
from pathlib import Path

import numpy as np
import pytest

xacro = pytest.importorskip("xacro")

XACRO = Path(__file__).resolve().parents[1] / "urdf" / "vision_bot_nav.urdf.xacro"
# The links with every optional sensor off, as before the sky camera existed.
BASE_LINKS = ["base_link", "caster_wheel", "imu_link", "left_wheel", "lidar_link", "right_wheel"]


def description(**args):
    return xacro.process_file(str(XACRO), mappings={k: str(v).lower() for k, v in args.items()})


def links(doc):
    return sorted(link.getAttribute("name") for link in doc.getElementsByTagName("link"))


def joint(doc, name):
    return next(j for j in doc.getElementsByTagName("joint") if j.getAttribute("name") == name)


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def joint_rotation(doc, name):
    rpy = [float(v) for v in joint(doc, name).getElementsByTagName("origin")[0]
           .getAttribute("rpy").split()]
    return rpy_matrix(*rpy)


def test_no_sky_camera_by_default():
    assert "sky_camera_link" not in links(description(with_camera=False))


def test_existing_links_unchanged():
    assert links(description(with_camera=False)) == BASE_LINKS


def test_sky_camera_points_up():
    doc = description(with_camera=False, with_sky_camera=True)
    assert {"sky_camera_link", "sky_camera_optical_frame"} <= set(links(doc))
    # Gazebo cameras look along their link's +x; the joint must turn it to +z (up).
    up = joint_rotation(doc, "sky_camera_joint") @ np.array([1.0, 0.0, 0.0])
    assert np.allclose(up, [0.0, 0.0, 1.0], atol=1e-9)
    # The optical frame (z forward, x right, y down) also looks up.
    optical = (joint_rotation(doc, "sky_camera_joint")
               @ joint_rotation(doc, "sky_camera_optical_joint"))
    assert np.allclose(optical @ np.array([0.0, 0.0, 1.0]), [0.0, 0.0, 1.0], atol=1e-9)

    sensor = next(s for s in doc.getElementsByTagName("sensor")
                  if s.getAttribute("name") == "sky_camera")

    def text(tag):
        return sensor.getElementsByTagName(tag)[0].firstChild.data.strip()
    assert float(text("horizontal_fov")) == 2.0
    assert (int(text("width")), int(text("height"))) == (320, 240)
    assert float(text("update_rate")) == 15.0
    assert text("frame_name") == "sky_camera_optical_frame"
    assert text("camera_name") == "sky_camera"
