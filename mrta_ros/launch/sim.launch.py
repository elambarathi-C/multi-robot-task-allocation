"""Launch Gazebo Classic with the warehouse world plus the allocator node.

    ros2 launch mrta_ros sim.launch.py seed:=10 policy:=utility gui:=true
"""
import os
import tempfile

from ament_index_python.packages import (PackageNotFoundError, get_package_prefix,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mrta_ros._args import parse_run_args
from mrta_ros._path import ensure_mrta_importable
from mrta_ros.world_gen import generate_world_sdf


def _setup(context):
    ensure_mrta_importable()
    from mrta.config import SimConfig
    from mrta.grid import generate_tasks, shared_warehouse

    seed, policy, tick_sec, gui = parse_run_args(
        LaunchConfiguration("seed").perform(context),
        LaunchConfiguration("policy").perform(context),
        LaunchConfiguration("tick_sec").perform(context),
        LaunchConfiguration("gui").perform(context))
    exit_when_done = LaunchConfiguration("exit_when_done").perform(context).lower() == "true"

    cfg = SimConfig()
    grid = shared_warehouse(cfg.grid)
    tasks = generate_tasks(grid, seed, cfg.tasks, cfg.deadlines)
    world = os.path.join(tempfile.gettempdir(), f"mrta_warehouse_seed{seed}.world")
    with open(world, "w") as f:
        f.write(generate_world_sdf(grid, tasks, cfg.robots.n_robots))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")),
        launch_arguments={"world": world, "gui": gui, "verbose": "false"}.items())
    node = Node(package="mrta_ros", executable="allocator_node", output="screen",
                parameters=[{"seed": seed, "policy": policy, "tick_sec": tick_sec,
                             "exit_when_done": exit_when_done, "use_sim_time": True}])
    actions = [gazebo, node]
    # gzclient finds the text-label plugin (libmrta_text_label.so) through GAZEBO_PLUGIN_PATH
    try:
        plugin_dir = os.path.join(get_package_prefix("mrta_gazebo_text"), "lib")
    except PackageNotFoundError:
        # Labels are cosmetic: keep the simulation working and say how to get them.
        actions.insert(0, LogInfo(msg="WARNING: package mrta_gazebo_text is not built/sourced, so "
                                      "Gazebo will show no text labels. Build it with: colcon build "
                                      "--base-paths mrta_ros mrta_gazebo_text ..."))
    else:
        old = os.environ.get("GAZEBO_PLUGIN_PATH", "")
        actions.insert(0, SetEnvironmentVariable(
            "GAZEBO_PLUGIN_PATH", plugin_dir + (os.pathsep + old if old else "")))
    if exit_when_done:   # stop Gazebo too once the replay has finished
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=[EmitEvent(event=Shutdown())])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("seed", default_value="10"),
        DeclareLaunchArgument("policy", default_value="utility",
                              description="nearest | priority | utility"),
        DeclareLaunchArgument("gui", default_value="true", description="open gzclient"),
        DeclareLaunchArgument("tick_sec", default_value="1.0",
                              description="sim seconds per simulator tick (1 cell); larger = slower"),
        DeclareLaunchArgument("exit_when_done", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
