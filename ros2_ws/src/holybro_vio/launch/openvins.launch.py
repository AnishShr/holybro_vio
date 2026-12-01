"""OpenVINS v2.7 (MSCKF, CPU only) live on the drone's D435i, with the camera already running (realsense.launch.py;
holybro_vio.launch.py starts both). On the companion:

  ros2 launch holybro_vio openvins.launch.py                    # nothing written but OpenVINS's config (in /tmp)
  ros2 launch holybro_vio openvins.launch.py save:=true         # keep the run in <data_dir>/<run>
  ros2 launch holybro_vio openvins.launch.py record:=true       # + a bag of the input and the estimate (saves too)
  ros2 launch holybro_vio openvins.launch.py run:=hover_1 config:=other.yaml

Start it with the drone still on the ground and the motors off: OpenVINS initialises once the IMU has been still for
~2 s (ZUPT, static initialisation). Then take off.

What runs:
  ov_msckf/run_subscribe_msckf  scripts/openvins_start.py waits for the camera (camera_info, images, IMU, /tf_static),
                                writes the config folder <run_dir>/openvins/ from config/openvins/ (openvins.template)
                                and the camera's factory calibration, then becomes OpenVINS's node. Its end ends the
                                launch.
  vio_status                    one line per second: rate, delay behind the camera, position, uncertainty
  bag_record                    record:=true only: ros2 bag of the images, camera_info, IMU, /tf_static, the estimate
Topics (OpenVINS): /ov_msckf/poseimu (PoseWithCovarianceStamped, the IMU's pose in OpenVINS's world frame "global",
one per image), /ov_msckf/odomimu (Odometry at the IMU rate, computed only while someone subscribes), pathimu, ...
Files: run_dir = <data_dir>/<run> with save or record (the YAML used, openvins/, openvins_timing.txt,
trajectory.txt (TUM, poseimu), bag/), else <tmp_dir>/<run> with only openvins/.
"""
import os
import shutil
import sys
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import holybro_vio_common as common  # noqa: E402 (this folder's)

ARGS = [
    ("config", "holybro_vio.yaml", "the settings: a file name in holybro_vio's config folder, or a path"),
    ("run", "", "the run's name (its folder); empty: the start time, e.g. 2026-12-01_14-05-09"),
    ("save", "false", "true: keep the run in <files.data_dir>/<run> (config, OpenVINS's timing, trajectory.txt)"),
    ("record", "false", "true: also a ros2 bag of the input and the estimate in <run_dir>/bag (implies save)"),
]


def setup(context):
    path, cfg = common.load(context)
    save, record = common.flag(context, "save"), common.flag(context, "record")
    keep = save or record
    run = LaunchConfiguration("run").perform(context) or time.strftime("%Y-%m-%d_%H-%M-%S")
    if "/" in run or run in (".", ".."):
        raise RuntimeError("run:=%s: a folder name, not a path" % run)
    run_dir = os.path.join(os.path.expanduser(cfg["files"]["data_dir" if keep else "tmp_dir"]), run)
    bag_dir = os.path.join(run_dir, "bag")
    if record and os.path.exists(bag_dir):
        raise RuntimeError("%s exists already: give another run:=" % bag_dir)
    os.makedirs(run_dir, exist_ok=True)
    if keep:
        shutil.copyfile(path, os.path.join(run_dir, os.path.basename(path)))  # the settings this run used

    ov = cfg["openvins"]
    prefix = common.camera_prefix(cfg)
    template = common.resolve(ov["template"])
    actions = common.dds(cfg, "openvins") + [LogInfo(msg="[openvins] run %s, %s, camera %s (%s)" % (
        run_dir, "saved" if keep else "not saved", prefix, ov["camera"]))]

    actions.append(Node(
        package="holybro_vio", executable="openvins_start.py", namespace="ov_msckf", name="run_subscribe_msckf",
        arguments=["--template", template, "--run-dir", run_dir, "--camera", ov["camera"], "--camera-prefix", prefix,
                   "--save", "true" if keep else "false"],
        parameters=[{"publish_global_to_imu_tf": ov["publish_tf"], "publish_calibration_tf": ov["publish_tf"],
                     "max_camera_queue": ov["max_camera_queue"]}],
        output="screen", emulate_tty=True, on_exit=Shutdown(reason="OpenVINS has ended")))

    actions.append(Node(
        package="holybro_vio", executable="vio_status.py", name="vio_status",
        arguments=["--pose-topic", "/ov_msckf/poseimu", "--period", str(cfg["status"]["period"]),
                   "--trajectory", os.path.join(run_dir, "trajectory.txt") if keep else "none"],
        output="screen", emulate_tty=True))

    if record:
        streams = ["infra1", "infra2"] if ov["camera"] == "stereo" else ["infra1"]
        topics = [prefix + "/%s/%s" % (s, kind) for s in streams for kind in ("image_rect_raw", "camera_info")]
        topics += [prefix + "/imu", "/tf_static", "/ov_msckf/poseimu"]
        actions.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-s", cfg["record"]["storage"], "-o", bag_dir] + topics,
            name="bag_record", output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
                             + [OpaqueFunction(function=setup)])
