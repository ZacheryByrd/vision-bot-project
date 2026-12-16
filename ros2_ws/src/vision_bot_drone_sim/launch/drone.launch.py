"""Drone tracking nodes for a running two-robot simulation.

Included by multi_robot.launch.py when drone:=true (which also turns on the
robots' sky cameras and raises Gazebo's clock to 30 Hz). Starts drone_flight,
which spawns and flies the drone.

    seed  (default -1)  -1 draws a fresh seed (logged); a fixed seed replays a flight
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    seed = ParameterValue(LaunchConfiguration("seed"), value_type=int)
    return LaunchDescription([
        DeclareLaunchArgument(
            "seed", default_value="-1",
            description="Flight seed; -1 draws a fresh one, logged as drone_flight seed=<n>."),
        Node(package="vision_bot_drone_sim", executable="drone_flight", name="drone_flight",
             output="screen", parameters=[{"seed": seed, "use_sim_time": True}]),
    ])
