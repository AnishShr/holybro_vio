"""The mocap client on the LAPTOP for holybro_vio's runs in the lab (Jazzy; apt ros-jazzy-vrpn-mocap and
ros-jazzy-topic-tools): the Jetson's bag records the mocap's pose, which a replay takes as its GT
(replay.launch.py ground_truth:=mocap).
  ros2 launch ~/holybro_vio/tools/mocap_laptop.launch.py [config:=<yaml>]
Settings: tools/mocap_laptop.yaml (config:=, every key required), and from the Jetson's holybro_vio.yaml (the
repository's copy) its domain and the mocap topic its bag records (ground_truth.mocap_topic).
- vrpn_mocap's client reads the mocap PC (VRPN) and publishes every rigid body at the mocap's rate (~240 Hz) under
  raw_namespace: on the laptop only, nothing on the drone subscribes to them.
- topic_tools throttle forwards rigid_body's pose at most `rate` times a second to ground_truth.mocap_topic: the one
  mocap topic that crosses the Wi-Fi. The client itself only publishes on the laptop, so a congested Wi-Fi can't hold
  it up and delay its stamps.
- Both get the drone's domain and the laptop's Fast DDS profile (dds_profile, with the Jetson's address in place of
  its SET-ME: refused until then); ROS_STATIC_PEERS, ROS_LOCALHOST_ONLY and ROS_AUTOMATIC_DISCOVERY_RANGE are unset for
  them, whatever the shell has (for them only, not the terminal). To look at the topics from another terminal: the
  same unset + export there (the launch prints it; README "DDS").
"""
import os
import re

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable,
                            UnsetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
KEYS = {"vio_config": str, "dds_profile": str, "server": str, "port": int, "update_freq": float,
        "use_vrpn_timestamps": bool, "raw_namespace": str, "rigid_body": str, "rate": float}


def settings(config):
    """(settings, domain, mocap topic, raw topic, profile path): config checked, the Jetson's two values read"""
    with open(config) as f:
        cfg = yaml.safe_load(f)
    missing, unknown = [k for k in KEYS if k not in cfg], [k for k in cfg if k not in KEYS]
    if missing or unknown:
        raise RuntimeError("%s: missing %s, unknown %s" % (config, missing, unknown))
    for k, t in KEYS.items():
        if isinstance(cfg[k], bool) != (t is bool) or not isinstance(cfg[k], (int, float) if t is float else t):
            raise RuntimeError("%s: %s is %r, not %s" % (config, k, cfg[k], t.__name__))
    if cfg["rate"] <= 0 or cfg["update_freq"] <= 0 or not 0 < cfg["port"] < 65536:
        raise RuntimeError("%s: rate and update_freq must be > 0, port 1-65535" % config)
    if not cfg["raw_namespace"].startswith("/"):
        raise RuntimeError("%s: raw_namespace %s: an absolute name" % (config, cfg["raw_namespace"]))
    profile = os.path.join(REPO, cfg["dds_profile"])
    if not os.path.isfile(profile):
        raise RuntimeError("%s: dds_profile %s not found" % (config, profile))
    with open(profile) as f:
        if re.search(r"<address>\s*SET-ME\s*</address>", f.read()):  # the element: its comment says SET-ME too
            raise RuntimeError("%s: put the Jetson's address in place of SET-ME in its initialPeersList" % profile)
    with open(os.path.join(REPO, cfg["vio_config"])) as f:
        vio = yaml.safe_load(f)
    domain, mocap_topic = vio["dds"]["domain_id"], vio["ground_truth"]["mocap_topic"]
    raw_topic = "%s/%s/pose" % (cfg["raw_namespace"].rstrip("/"), cfg["rigid_body"])
    if mocap_topic == raw_topic:
        raise RuntimeError("%s: the raw topic %s is the drone's mocap topic: choose another raw_namespace"
                           % (config, raw_topic))
    return cfg, domain, mocap_topic, raw_topic, profile


def setup(context):
    config = os.path.expanduser(LaunchConfiguration("config").perform(context))
    cfg, domain, mocap_topic, raw_topic, profile = settings(config)
    return [
        SetEnvironmentVariable("ROS_DOMAIN_ID", str(domain)),
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", profile),
        UnsetEnvironmentVariable("ROS_STATIC_PEERS"),
        UnsetEnvironmentVariable("ROS_LOCALHOST_ONLY"),
        UnsetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE"),
        LogInfo(msg="[mocap_laptop] %s (the mocap's rate, laptop only) -> %s at most %s Hz, domain %s. From another "
                    "terminal: unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE; "
                    "export ROS_DOMAIN_ID=%s FASTRTPS_DEFAULT_PROFILES_FILE=%s; ros2 daemon stop"
                    % (raw_topic, mocap_topic, cfg["rate"], domain, domain, profile)),
        Node(package="vrpn_mocap", executable="client_node", namespace=cfg["raw_namespace"],
             name="vrpn_mocap_client_node", output="screen", emulate_tty=True,
             parameters=[{"server": cfg["server"], "port": cfg["port"], "update_freq": float(cfg["update_freq"]),
                          "use_vrpn_timestamps": cfg["use_vrpn_timestamps"],
                          "sensor_data_qos": True}]),  # best effort: a late pose is no use, never resend it
        Node(package="topic_tools", executable="throttle", name="mocap_throttle", output="screen", emulate_tty=True,
             arguments=["messages", raw_topic, str(float(cfg["rate"])), mocap_topic]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=os.path.join(HERE, "mocap_laptop.yaml"),
                              description="the laptop mocap client's settings (tools/mocap_laptop.yaml)"),
        OpaqueFunction(function=setup),
    ])
