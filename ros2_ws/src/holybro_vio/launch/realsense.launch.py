"""The D435i for OpenVINS on the drone: realsense2_camera_node with the camera section of the YAML (both infrared
cameras, fixed exposure, projector off, IMU united at ~200 Hz; no colour, no depth). On the companion:

  ros2 launch holybro_vio realsense.launch.py                       # config/holybro_vio.yaml
  ros2 launch holybro_vio realsense.launch.py config:=other.yaml    # a file in config/, or a path

Separate from openvins.launch.py, so OpenVINS can be restarted (it re-initialises) while the camera keeps running;
holybro_vio.launch.py starts both. Topics: <namespace>/<name>/infra1/image_rect_raw, infra2/..., camera_info, imu, and
the camera's frames on /tf_static.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import holybro_vio_common as common  # noqa: E402 (this folder's)


def setup(context):
    path, cfg = common.load(context)
    cam = cfg["camera"]
    return common.dds(cfg, "realsense") + [Node(
        package="realsense2_camera", executable="realsense2_camera_node", namespace=cam["namespace"],
        name=cam["name"], parameters=[cam["parameters"]], output="screen", emulate_tty=True)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="holybro_vio.yaml",
                              description="the settings: a file name in holybro_vio's config folder, or a path"),
        OpaqueFunction(function=setup),
    ])
