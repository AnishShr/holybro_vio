"""The live pose window on the LAPTOP for a run on the Jetson (Jazzy; nothing to build: it runs the repository's
scripts/pose_view.py with the laptop's python3; apt ros-jazzy-gps-msgs for a GNSS GT):
  ros2 launch ~/holybro_vio/tools/view_laptop.launch.py [vio:=openvins|letvins] [gt_topic:=<topic>|none] [run:=<name>]
    [config:=<yaml>]
The run itself is started on the Jetson (over ssh, so no screen there); this draws its VIO camera path seen from
above, as the Jetson publishes it (vio_pose.py's pose.topic), with a GT: gt_topic:=, by default view_laptop.yaml's
gt_topic, the Jetson's RTK GNSS /gps/fix (gps_msgs/GPSFix, the run started with gnss:=true), or
/holybro_vio/gt_camera_pose (the mocap's, ground_truth:=mocap), or none. Both start at zero position and heading and
move on their own from there (pose_view.py: the GNSS from its first fix with a heading). vio:= and run:= only name
the line and the window: say what the Jetson runs.
Settings: tools/view_laptop.yaml (config:=, every key required), and from the Jetson's holybro_vio.yaml (the
repository's copy) its domain, pose.topic and view (redraw period, the GNSS fixes used).
- The window's process gets the drone's domain and the laptop's Fast DDS profile (dds_profile, with the Jetson's
  address in place of its SET-ME: refused until then); ROS_STATIC_PEERS, ROS_LOCALHOST_ONLY and
  ROS_AUTOMATIC_DISCOVERY_RANGE are unset for it, whatever the shell has (README "DDS").
- It subscribes best effort: what crosses the network is the poses (15 Hz) and the GT (the GNSS's fixes, up to 20 Hz,
  or the mocap's GT at <= 60 Hz), and the Jetson never resends one for it.
- Start it for each run: a new run on the Jetson would continue the old line. Closing the window or Ctrl-C ends it;
  the run on the Jetson goes on.
"""
import os
import re

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, SetEnvironmentVariable,
                            UnsetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
SCRIPT = os.path.join(REPO, "ros2_ws", "src", "holybro_vio", "scripts", "pose_view.py")
KEYS = {"vio_config": str, "dds_profile": str, "gt_topic": str}
LABEL = {"openvins": "OpenVINS", "letvins": "LET-VINS"}


def settings(config):
    """(settings, profile path, the Jetson's holybro_vio.yaml): config checked"""
    with open(config) as f:
        cfg = yaml.safe_load(f)
    missing, unknown = [k for k in KEYS if k not in cfg], [k for k in cfg if k not in KEYS]
    if missing or unknown:
        raise RuntimeError("%s: missing %s, unknown %s" % (config, missing, unknown))
    for k, t in KEYS.items():
        if not isinstance(cfg[k], t):
            raise RuntimeError("%s: %s is %r, not %s" % (config, k, cfg[k], t.__name__))
    profile = os.path.join(REPO, cfg["dds_profile"])
    if not os.path.isfile(profile):
        raise RuntimeError("%s: dds_profile %s not found" % (config, profile))
    with open(profile) as f:
        if re.search(r"<address>\s*SET-ME\s*</address>", f.read()):  # the element: its comment says SET-ME too
            raise RuntimeError("%s: put the Jetson's address in place of SET-ME in its initialPeersList" % profile)
    with open(os.path.join(REPO, cfg["vio_config"])) as f:
        vio = yaml.safe_load(f)
    return cfg, profile, vio


def setup(context):
    config = os.path.expanduser(LaunchConfiguration("config").perform(context))
    cfg, profile, vio_cfg = settings(config)
    vio = LaunchConfiguration("vio").perform(context)
    if vio not in LABEL:
        raise RuntimeError("vio:=%s: one of %s" % (vio, ", ".join(LABEL)))
    gt_topic = LaunchConfiguration("gt_topic").perform(context) or cfg["gt_topic"]
    if gt_topic != "none" and not gt_topic.startswith("/"):
        raise RuntimeError("gt_topic:=%s: an absolute topic name, or none" % gt_topic)
    run = LaunchConfiguration("run").perform(context) or "live"
    domain, topic, view = vio_cfg["dds"]["domain_id"], vio_cfg["pose"]["topic"], vio_cfg["view"]
    return [
        SetEnvironmentVariable("ROS_DOMAIN_ID", str(domain)),
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", profile),
        UnsetEnvironmentVariable("ROS_STATIC_PEERS"),
        UnsetEnvironmentVariable("ROS_LOCALHOST_ONLY"),
        UnsetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE"),
        LogInfo(msg="[view_laptop] the Jetson's %s (%s), GT %s, domain %s. From another terminal: unset "
                    "ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE; export ROS_DOMAIN_ID=%s "
                    "FASTRTPS_DEFAULT_PROFILES_FILE=%s; ros2 daemon stop"
                    % (topic, LABEL[vio], gt_topic, domain, domain, profile)),
        ExecuteProcess(cmd=["python3", SCRIPT, "--topic", topic, "--gt-topic", gt_topic, "--label", LABEL[vio],
                            "--title", run, "--period", str(view["period"]),
                            "--gnss-status"] + [str(s) for s in view["gnss_status"]],
                       name="pose_view", output="screen", emulate_tty=True),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=os.path.join(HERE, "view_laptop.yaml"),
                              description="the laptop window's settings (tools/view_laptop.yaml)"),
        DeclareLaunchArgument("vio", default_value="openvins",
                              description="openvins | letvins: what the Jetson runs (names the line only)"),
        DeclareLaunchArgument("gt_topic", default_value="",
                              description="the GT: a gps_msgs/GPSFix or nav_msgs/Odometry topic, or none; empty: "
                                          "view_laptop.yaml's gt_topic (/gps/fix, the Jetson's RTK GNSS)"),
        DeclareLaunchArgument("run", default_value="",
                              description="the window's title (the run's name); empty: live"),
        OpaqueFunction(function=setup),
    ])
