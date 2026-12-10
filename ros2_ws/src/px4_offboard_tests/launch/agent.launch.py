"""
Runs PX4's uXRCE-DDS agent (MicroXRCEAgent) on the X650's Jetson, as config/agent.yaml says: the bridge that gives
ROS 2 PX4's /fmu/out/... topics and takes /fmu/in/... (every node of this package needs it). Built by
setup_workspace.py's agent step (outside the colcon workspace, with its own Fast-DDS).

    ros2 launch px4_offboard_tests agent.launch.py                  # leave it running
    ros2 launch px4_offboard_tests agent.launch.py dry_run:=true    # checks, prints the command, starts nothing
    ros2 launch px4_offboard_tests agent.launch.py config:=other.yaml

PX4 connects by itself once the agent runs (and reconnects after a reboot of either): with verbosity 4 the agent logs
"session established" and the topics it creates. Then, in another terminal:
    ros2 topic list | grep fmu
    ros2 topic echo --once /fmu/out/vehicle_status_v1
The ROS 2 domain is PX4's UXRCE_DDS_DOM_ID (10); the terminal needs ROS_DOMAIN_ID=10 to see the topics.

config: a file name is looked up in this package's config folder; a path is used as given.
"""
import os
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

KEYS = ("executable", "library_path", "transport", "udp_port", "jetson_address", "serial_device", "baudrate",
        "verbosity")


def load(context):
    name = LaunchConfiguration("config").perform(context)
    path = name if os.sep in name else os.path.join(get_package_share_directory("px4_offboard_tests"), "config", name)
    with open(os.path.expanduser(path)) as f:
        cfg = (yaml.safe_load(f) or {}).get("agent")
    missing = [k for k in KEYS if not isinstance(cfg, dict) or k not in cfg]
    if missing:
        raise RuntimeError("%s: agent.%s missing" % (path, ", agent.".join(missing)))
    if cfg["transport"] not in ("udp4", "serial"):
        raise RuntimeError("%s: agent.transport %s: udp4 or serial" % (path, cfg["transport"]))
    return path, cfg


def local_addresses():
    """The IPv4 addresses of this computer's interfaces (ip -o -4 addr), empty if ip isn't there"""
    try:
        out = subprocess.run(["ip", "-o", "-4", "addr", "show"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                             universal_newlines=True).stdout
    except OSError:
        return []
    return [f[f.index("inet") + 1].split("/")[0] for f in (line.split() for line in out.splitlines()) if "inet" in f]


def setup(context):
    path, cfg = load(context)
    dry = LaunchConfiguration("dry_run").perform(context).lower() in ("true", "1", "yes")
    exe, lib = os.path.expanduser(cfg["executable"]), os.path.expanduser(cfg["library_path"])
    if not os.access(exe, os.X_OK):
        raise RuntimeError("%s: agent.executable %s isn't there: build it on the Jetson with "
                           "./setup_workspace.py --config setup.yaml agent" % (path, exe))
    actions = []
    if cfg["transport"] == "udp4":
        cmd = [exe, "udp4", "-p", str(cfg["udp_port"]), "-v", str(cfg["verbosity"])]
        addresses = local_addresses()
        if cfg["jetson_address"] not in addresses:
            actions.append(LogInfo(msg="[agent] WARNING: no interface has %s (this computer: %s): PX4 sends to "
                                       "UXRCE_DDS_AG_IP, so it won't reach this agent. Give the baseboard's Ethernet "
                                       "interface that address (JETSON_X650.md \"2. PX4\")"
                                       % (cfg["jetson_address"], ", ".join(addresses) or "none found")))
    else:
        if not os.path.exists(cfg["serial_device"]):
            raise RuntimeError("%s: agent.serial_device %s doesn't exist" % (path, cfg["serial_device"]))
        cmd = [exe, "serial", "--dev", cfg["serial_device"], "-b", str(cfg["baudrate"]), "-v", str(cfg["verbosity"])]
    env_lib = os.environ.get("LD_LIBRARY_PATH", "")
    actions.append(LogInfo(msg="[agent] %s: %s (LD_LIBRARY_PATH %s first)%s"
                               % (path, " ".join(cmd), lib, "; dry run: not started" if dry else "")))
    if not dry:
        actions.append(ExecuteProcess(cmd=cmd, name="microxrce_agent", output="screen", emulate_tty=True,
                                      additional_env={"LD_LIBRARY_PATH": lib + (":" + env_lib if env_lib else "")}))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="agent.yaml",
                              description="settings: a file name in this package's config folder, or a path"),
        DeclareLaunchArgument("dry_run", default_value="false",
                              description="true: check and print the command, start nothing"),
        OpaqueFunction(function=setup),
    ])
