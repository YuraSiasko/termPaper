"""Повний політ: симуляція, SLAM і вузли проєкту. Завершується після посадки."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = {
    "scenario": ("base", "Сценарій із config/scenarios"),
    "safety_margin": ("0.5", "Безпечний відступ, м"),
    "max_speed": ("0.5", "Гранична швидкість, м/с"),
    "algorithm": ("C", "Код алгоритму: A, B, C або D"),
    "seed": ("0", "Зерно випадкової перешкоди; 0 - нове щоразу"),
    "output_dir": ("results/run", "Каталог журналу польоту"),
    "frames_dir": ("", "Каталог кадрів камери"),
}


def start(context):
    value = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    here = Path(get_package_share_directory("uav_maze"))
    config = str(here / "config" / "mission.yaml")
    scenario = str(here / "config" / "scenarios" / f"{value['scenario']}.yaml")
    margin = {"safety_margin": float(value["safety_margin"])}
    algorithm = {"algorithm": value["algorithm"]}
    info = json.dumps({**margin, **algorithm, "scenario": value["scenario"],
                       "max_speed": float(value["max_speed"])})

    def node(executable, name, **parameters):
        return Node(package="uav_maze", executable=executable, name=name, output="screen",
                    parameters=[config, {"use_sim_time": True, **parameters}])

    logger = node("logger", "mission_logger", output_dir=value["output_dir"], run_info=info)
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(here / "launch" / "simulation.launch.py")),
            launch_arguments={"frames_dir": value["frames_dir"]}.items()),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
             output="screen",
             parameters=[str(here / "config" / "slam.yaml"), {"use_sim_time": True}]),
        node("planner", "planner", **margin, **algorithm),
        node("follower", "follower", max_speed=float(value["max_speed"])),
        node("safety", "safety_monitor"),
        node("obstacle", "obstacle_spawner", scenario_file=scenario, seed=int(value["seed"]),
             **margin, **algorithm),
        node("mission", "mission_manager", route_file=str(here / "config" / "routes.yaml")),
        logger,
        RegisterEventHandler(OnProcessExit(
            target_action=logger,
            on_exit=[EmitEvent(event=Shutdown(reason="mission finished"))])),
    ]


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=text)
          for name, (default, text) in ARGUMENTS.items()),
        OpaqueFunction(function=start),
    ])
