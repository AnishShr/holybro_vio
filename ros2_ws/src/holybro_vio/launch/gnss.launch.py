"""The UM982 RTK GNSS receiver (dual antenna) on the companion's USB: scripts/gnss_fix.py publishes its position (RTK
when it gets corrections) and the heading from its two antennas as gps_msgs/GPSFix on gnss.topic (/gps/fix), with the
gnss section of the YAML. On the companion:

  ros2 launch holybro_vio gnss.launch.py                       # config/holybro_vio.yaml
  ros2 launch holybro_vio gnss.launch.py config:=other.yaml    # a file in config/, or a path

Records nothing itself: openvins.launch.py gnss:=true puts gnss.topic in the run's bag, and holybro_vio.launch.py
gnss:=true starts this launch with the camera and OpenVINS. Separate from openvins.launch.py, as the camera is, so
OpenVINS can be restarted while the receiver keeps its fix. RTCM corrections: gnss.rtcm_udp_port (QGC forwards its
NTRIP stream there). Refuses to start while gnss.port doesn't exist.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import holybro_vio_common as common  # noqa: E402 (this folder's)


def setup(context):
    path, cfg = common.load(context)
    common.installed("gnss_fix.py")
    return common.dds(cfg, "gnss") + [common.gnss_fix(cfg)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="holybro_vio.yaml",
                              description="the settings: a file name in holybro_vio's config folder, or a path"),
        OpaqueFunction(function=setup),
    ])
