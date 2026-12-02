"""OpenVINS v2.7 (MSCKF, CPU only) live on the drone's D435i, with the camera already running (realsense.launch.py;
holybro_vio.launch.py starts both). On the companion:

  ros2 launch holybro_vio openvins.launch.py                    # + a bag of the VIO poses in <data_dir>/<run>/bag
  ros2 launch holybro_vio openvins.launch.py record:=all        # the bag also holds the input: images, IMU, ...
  ros2 launch holybro_vio openvins.launch.py record:=none       # no bag, nothing kept
  ros2 launch holybro_vio openvins.launch.py run:=hover_1 config:=other.yaml

Start it with the drone still on the ground and the motors off: OpenVINS initialises once the IMU has been still for
~2 s (ZUPT, static initialisation). Then take off.

What runs:
  ov_msckf/run_subscribe_msckf  scripts/openvins_start.py waits for the camera (camera_info, images, IMU, /tf_static),
                                writes the config folder <run_dir>/openvins/ from config/openvins/ (openvins.template)
                                and the camera's factory calibration, then becomes OpenVINS's node. Its end ends the
                                launch.
  vio_pose                      the camera's pose from OpenVINS's IMU pose (pose.topic, Odometry), /tf global ->
                                camera_link (the driver's static tree hangs under global: one tree), and one status
                                line per second: rate, delay behind the camera, position, uncertainty
  bag_record                    unless record:=none: ros2 bag of the poses (+ the input with record:=all)
Topics: pose.topic (default /holybro_vio/camera_pose: the left infrared camera's pose in OpenVINS's world frame
"global"), /tf (global -> camera_link), /ov_msckf/poseimu (OpenVINS's IMU pose, one per image), ...
Files: run_dir = <data_dir>/<run> unless record:=none: the YAML used, openvins/ (OpenVINS's config), bag/. With
record:=none, <tmp_dir>/<run> with only openvins/. No text outputs: everything the run produces is in the bag.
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
    ("record", "poses", "poses: a bag of the VIO poses in <files.data_dir>/<run>/bag | all: also the input (images, "
                        "camera_info, IMU) | none: no bag, nothing kept"),
]
RECORD = ("poses", "all", "none")


def setup(context):
    path, cfg = common.load(context)
    record = LaunchConfiguration("record").perform(context).lower()
    if record not in RECORD:
        raise RuntimeError("record:=%s: one of %s" % (record, ", ".join(RECORD)))
    keep = record != "none"
    run = LaunchConfiguration("run").perform(context) or time.strftime("%Y-%m-%d_%H-%M-%S")
    if "/" in run or run in (".", ".."):
        raise RuntimeError("run:=%s: a folder name, not a path" % run)
    run_dir = os.path.join(os.path.expanduser(cfg["files"]["data_dir" if keep else "tmp_dir"]), run)
    bag_dir = os.path.join(run_dir, "bag")
    if keep and os.path.exists(bag_dir):
        raise RuntimeError("%s exists already: give another run:=" % bag_dir)
    os.makedirs(run_dir, exist_ok=True)
    if keep:
        shutil.copyfile(path, os.path.join(run_dir, os.path.basename(path)))  # the settings this run used

    ov, pose = cfg["openvins"], cfg["pose"]
    prefix = common.camera_prefix(cfg)
    template = common.resolve(ov["template"])
    actions = common.dds(cfg, "openvins") + [LogInfo(msg="[openvins] run %s, record %s, camera %s (%s)" % (
        run_dir, record, prefix, ov["camera"]))]

    actions.append(Node(
        package="holybro_vio", executable="openvins_start.py", namespace="ov_msckf", name="run_subscribe_msckf",
        arguments=["--template", template, "--run-dir", run_dir, "--camera", ov["camera"], "--camera-prefix", prefix],
        parameters=[{"publish_global_to_imu_tf": ov["publish_tf"], "publish_calibration_tf": ov["publish_tf"],
                     "max_camera_queue": ov["max_camera_queue"]}],
        output="screen", emulate_tty=True, on_exit=Shutdown(reason="OpenVINS has ended")))

    actions.append(Node(
        package="holybro_vio", executable="vio_pose.py", name="vio_pose",
        arguments=["--imu-pose-topic", "/ov_msckf/poseimu",
                   "--imucam", os.path.join(run_dir, "openvins", "kalibr_imucam_chain.yaml"),
                   "--camera-info-topic", prefix + "/infra1/camera_info",  # cam0 is infra1, stereo or not
                   "--topic", pose["topic"], "--period", str(pose["period"])],
        output="screen", emulate_tty=True))

    if keep:
        topics = [pose["topic"], "/tf", "/tf_static", "/ov_msckf/poseimu"]
        if record == "all":
            streams = ["infra1", "infra2"] if ov["camera"] == "stereo" else ["infra1"]
            topics += [prefix + "/%s/%s" % (s, kind) for s in streams for kind in ("image_rect_raw", "camera_info")]
            topics.append(prefix + "/imu")
        actions.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-s", cfg["record"]["storage"], "--max-cache-size",
                 str(cfg["record"]["max_cache_size"]), "-o", bag_dir] + topics,
            name="bag_record", output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
                             + [OpaqueFunction(function=setup)])
