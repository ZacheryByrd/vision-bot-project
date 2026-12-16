"""drone:=true wiring in multi_robot.launch.py, nav2.launch.py and nav_sim.launch.py.

drone defaults to false and then nothing changes; drone:=true turns on the
sky cameras, raises Gazebo's clock to 30 Hz and includes drone.launch.py.
Needs the built workspace sourced (the launch files look up package shares).
Run: python3 -m pytest ros2_ws/src/vision_bot_nav/test
"""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.utilities import perform_substitutions

LAUNCH = Path(__file__).resolve().parents[1] / "launch"


def entities(name):
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), LAUNCH / name)
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
        return module.generate_launch_description().entities
    except Exception as err:  # the package lookups need the sourced workspace
        pytest.skip(f"cannot load {name} (workspace not sourced?): {err}")


def walk(items):
    for item in items:
        yield item
        actions = getattr(item, "_GroupAction__actions", None)
        if isinstance(actions, list):
            yield from walk(actions)


def resolve(context, value):
    if isinstance(value, str):
        return value
    if hasattr(value, "perform"):
        return value.perform(context)
    return perform_substitutions(context, value)


def default(items, name):
    arg = next(a for a in items if isinstance(a, DeclareLaunchArgument) and a.name == name)
    return resolve(LaunchContext(), arg.default_value)


def context_with(**configs):
    context = LaunchContext()
    context.launch_configurations.update(configs)
    return context


def includes(items):
    return [i for i in items if isinstance(i, IncludeLaunchDescription)]


def include_args(include, context):
    return {resolve(context, k): resolve(context, v) for k, v in include.launch_arguments}


def source_path(include, context):
    # .location is only a display string until the include runs; the raw
    # substitutions live in the source's private __location.
    source = include.launch_description_source
    return resolve(context, source._LaunchDescriptionSource__location)


def multi_robot(drone):
    items = list(walk(entities("multi_robot.launch.py")))
    return items, context_with(drone=drone, seed="-1", world="w", gui="false", rviz="false")


def test_drone_and_seed_defaults():
    items = list(walk(entities("multi_robot.launch.py")))
    assert default(items, "drone") == "false"
    assert default(items, "seed") == "-1"


@pytest.mark.parametrize("drone", ["false", "true"])
def test_drone_include_only_when_drone_true(drone):
    items, context = multi_robot(drone)
    drone_includes = [i for i in includes(items) if i.condition is not None]
    assert len(drone_includes) == 1
    assert drone_includes[0].condition.evaluate(context) == (drone == "true")


@pytest.mark.parametrize("drone, clock", [("false", ""), ("true", "gazebo_clock.yaml")])
def test_gazebo_clock_only_when_drone_true(drone, clock):
    items, context = multi_robot(drone)
    gazebo = next(i for i in includes(items)
                  if source_path(i, context).endswith("gazebo.launch.py"))
    params = include_args(gazebo, context).get("params_file", "")
    assert params.endswith(clock) if clock else params == ""


@pytest.mark.parametrize("drone", ["false", "true"])
def test_sky_cameras_follow_drone(drone):
    items, context = multi_robot(drone)
    robots = [i for i in includes(items) if source_path(i, context).endswith("nav2.launch.py")]
    assert len(robots) == 2
    assert all(include_args(r, context)["with_sky_camera"] == drone for r in robots)


def test_nav2_and_nav_sim_forward_with_sky_camera():
    nav2 = list(walk(entities("nav2.launch.py")))
    assert default(nav2, "with_sky_camera") == "false"
    sim = next(i for i in includes(nav2)
               if source_path(i, context_with()).endswith("nav_sim.launch.py"))
    forwarded = {resolve(context_with(), name) for name, _ in sim.launch_arguments}
    assert "with_sky_camera" in forwarded
    nav_sim = list(walk(entities("nav_sim.launch.py")))
    assert default(nav_sim, "with_sky_camera") == "false"


def test_group_actions_are_walked():
    # Guards the helper: the robots sit inside GroupActions.
    items = entities("multi_robot.launch.py")
    assert any(isinstance(i, GroupAction) for i in items)
