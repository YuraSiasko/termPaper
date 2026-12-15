"""Gazebo з лабіринтом, модель Iris із 2D LiDAR, ArduPilot SITL і міст ROS 2."""
import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Камера над лабіринтом для відеозапису; кадри зберігає сам Gazebo, але лише
# тоді, коли на тему камери хтось підписаний.
CAMERA = """
    <model name="overview_camera"><static>true</static><pose>0 0 46 0 1.5708 1.5708</pose>
      <link name="link"><sensor name="camera" type="camera"><update_rate>5</update_rate>
        <topic>overview</topic>
        <camera><horizontal_fov>0.5</horizontal_fov>
          <image><width>1440</width><height>1440</height></image>
          <clip><near>1</near><far>100</far></clip>
          <save enabled="true"><path>{path}</path></save>
        </camera><always_on>1</always_on></sensor></link></model>
  </world>"""


def share(package):
    return Path(get_package_share_directory(package))


def temporary(text, suffix):
    with tempfile.NamedTemporaryFile("w", delete=False, suffix=suffix) as stream:
        stream.write(text)
    return stream.name


def include(path, **arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=arguments.items())


def start(context):
    frames = LaunchConfiguration("frames_dir").perform(context)
    world = (share("ardupilot_gz_gazebo") / "worlds" / "maze.sdf").read_text()
    if frames:
        world = world.replace("</world>", CAMERA.format(path=frames))
    world_file = temporary(world, ".sdf")

    model = (share("ardupilot_gz_description") / "models" / "iris_with_lidar"
             / "model.sdf").read_text().replace("model://lidar_3d", "model://lidar_2d")
    os.environ["SDF_PATH"] = ":".join(filter(None, (
        os.environ.get("SDF_PATH"), os.environ.get("GZ_SIM_RESOURCE_PATH"))))

    sitl = share("ardupilot_sitl") / "config" / "default_params"
    defaults = ",".join(str(sitl / name) for name in (
        "copter.parm", "gazebo-iris.parm", "dds_udp.parm", "dds_use_ns.parm"))
    recorder = [Node(package="ros_gz_bridge", executable="parameter_bridge", name="overview_bridge",
                     arguments=["/overview@sensor_msgs/msg/Image[gz.msgs.Image"])] if frames else []
    return recorder + [
        include(share("ros_gz_sim") / "launch" / "gz_sim.launch.py",
                gz_args=f"-v2 -s -r {world_file}"),
        include(share("ardupilot_gz_bringup") / "launch" / "robots" / "robot.launch.py",
                namespace="", use_gz_tf="true", sdf_file=temporary(model, ".sdf"),
                bridge_config_file=str(share("uav_maze") / "config" / "bridge.yaml"),
                command="arducopter", robot_name="iris", world_name="maze", model="json",
                defaults=defaults, synthetic_clock="True", sim_address="127.0.0.1",
                x=LaunchConfiguration("x"), y=LaunchConfiguration("y"), z="0.2",
                R="0", P="0", Y="0", instance="0", sysid="", use_instance_dir="False",
                use_dds_agent="True"),
        # Gazebo видає /clock із частотою 1 кГц; вузлам достатньо 100 Гц.
        Node(package="topic_tools", executable="drop",
             arguments=["clock_raw", "9", "10", "clock"]),
        # LiDAR закріплено шарніром без руху, тому його трансформація статична.
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--z", "0.075", "--frame-id", "base_link",
                        "--child-frame-id", "base_scan"]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("x", default_value="0.0", description="Старт дрона, м"),
        DeclareLaunchArgument("y", default_value="0.0", description="Старт дрона, м"),
        DeclareLaunchArgument("frames_dir", default_value="",
                              description="Каталог кадрів камери; порожньо - без запису"),
        OpaqueFunction(function=start),
    ])
