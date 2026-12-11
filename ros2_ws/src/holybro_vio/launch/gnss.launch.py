"""The GNSS on gnss.topic (/holybro_vio/gnss_fix, gps_msgs/GPSFix), the one GNSS topic the run's bag records (not a GT:
live runs take PX4's local position), from gnss.source in the YAML:
  um982     scripts/gnss_fix.py reads the UM982 RTK receiver (dual antenna) on the Jetson's USB and publishes its
            position (RTK when it gets corrections) and the heading from its two antennas (the um982 section)
  a topic   scripts/gnss_relay.py republishes it: gps_msgs/GPSFix, sensor_msgs/NavSatFix or px4_msgs/SensorGps (PX4's
            GPS, /fmu/out/vehicle_gps_position, with the uXRCE-DDS agent running)
On the Jetson:

  ros2 launch holybro_vio gnss.launch.py                       # config/holybro_vio.yaml
  ros2 launch holybro_vio gnss.launch.py config:=other.yaml    # a file in config/, or a path

Records nothing itself: openvins.launch.py gnss:=true puts gnss.topic in the run's bag, and holybro_vio.launch.py
gnss:=true starts this launch with the camera and OpenVINS. Separate from openvins.launch.py, as the camera is, so
OpenVINS can be restarted while the receiver keeps its fix. UM982: RTCM corrections on um982.rtcm_udp_port (QGC
forwards its NTRIP stream there); refuses to start while um982.port doesn't exist.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import holybro_vio_common as common  # noqa: E402 (this folder's)


def setup(context):
    path, cfg = common.load(context)
    g = cfg["gnss"]
    um982 = g["source"] == "um982"
    common.installed("gnss_fix.py" if um982 else "gnss_relay.py")
    return common.dds(cfg, "gnss") + [
        LogInfo(msg="[gnss] %s -> %s" % ("the UM982 on " + cfg["um982"]["port"] if um982 else g["source"], g["topic"])),
        common.gnss_fix(cfg) if um982 else common.gnss_relay(cfg)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="holybro_vio.yaml",
                              description="the settings: a file name in holybro_vio's config folder, or a path"),
        OpaqueFunction(function=setup),
    ])
