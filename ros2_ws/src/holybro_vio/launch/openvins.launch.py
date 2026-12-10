"""OpenVINS v2.7 (MSCKF, CPU only) live on the drone's D435i, with the camera already running (realsense.launch.py;
holybro_vio.launch.py starts both). On the companion:

  ros2 launch holybro_vio openvins.launch.py                    # + a bag of the VIO poses in <data_dir>/<run>/bag
  ros2 launch holybro_vio openvins.launch.py record:=all        # the bag also holds the input: images, IMU, ...
  ros2 launch holybro_vio openvins.launch.py record:=none       # no bag, nothing kept
  ros2 launch holybro_vio openvins.launch.py run:=hover_1 config:=other.yaml
  ros2 launch holybro_vio openvins.launch.py ground_truth:=mocap  # + the mocap's camera pose, also in the bag
  ros2 launch holybro_vio openvins.launch.py gnss:=true         # the bag also records the UM982's /gps/fix (the
                                                                # receiver: gnss.launch.py)

To run OpenVINS again on a recorded run (record:=all) instead of the camera: replay.launch.py.

Start it with the drone still on the ground and the motors off: OpenVINS initialises once the IMU has been still for
~2 s (ZUPT, static initialisation). Then take off.

What runs:
  ov_msckf/run_subscribe_msckf  scripts/openvins_start.py waits for the camera (camera_info, images, IMU, /tf_static),
                                writes the config folder <run_dir>/openvins/ from config/openvins/ (openvins.template)
                                and the camera's factory calibration, then becomes OpenVINS's node. Its end ends the
                                launch.
  vio_pose                      the camera's pose from OpenVINS's IMU pose (pose.topic, Odometry), /tf global ->
                                camera_link (the driver's static tree hangs under global: one tree), and one status
                                line per second: rate, delay behind the camera, position, uncertainty. With
                                ground_truth:=mocap only while the mocap is there: no GT, no camera pose (OpenVINS
                                runs anyway)
  gt_pose                       with ground_truth:=mocap: scripts/gt_pose.py, the mocap's pose of the drone
                                (ground_truth.mocap_topic) as the camera's pose in global, placed on the VIO's first
                                camera pose (ground_truth.topic), and one status line per second
  bag_record                    unless record:=none: ros2 bag of the poses (+ the input with record:=all; + the GT
                                with ground_truth:=mocap, and with record:=all the mocap's own pose too, for replays;
                                + gnss.topic with gnss:=true, which gnss.launch.py publishes: started separately, or
                                by holybro_vio.launch.py gnss:=true)
Topics: pose.topic (default /holybro_vio/camera_pose: the left infrared camera's pose in OpenVINS's world frame
"global"), /tf (global -> camera_link), /ov_msckf/poseimu (OpenVINS's IMU pose, one per image), ...
Files: run_dir = <data_dir>/<run> unless record:=none: the YAML used, openvins/ (OpenVINS's config), bag/. With
record:=none, <tmp_dir>/<run> with only openvins/. No text outputs: everything the run produces is in the bag.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import holybro_vio_common as common  # noqa: E402 (this folder's)

ARGS = [
    ("config", "holybro_vio.yaml", "the settings: a file name in holybro_vio's config folder, or a path"),
    ("run", "", "the run's name (its folder); empty: the start time, e.g. 2026-12-01_14-05-09"),
    ("record", "poses", "poses: a bag of the VIO poses in <files.data_dir>/<run>/bag | all: also the input (images, "
                        "camera_info, IMU) | none: no bag, nothing kept"),
    ("ground_truth", "none", "none | mocap: the mocap's camera pose (ground_truth in the YAML), started at the VIO's "
                             "first pose, on ground_truth.topic and in the bag"),
    ("gnss", "false", "true: the bag also records gnss.topic, the UM982's GPSFix (gnss.launch.py runs the receiver; "
                      "holybro_vio.launch.py gnss:=true starts it)"),
]
RECORD = ("poses", "all", "none")


def setup(context):
    path, cfg = common.load(context)
    record = common.choice(context, "record", RECORD)
    ground_truth = common.choice(context, "ground_truth", common.GROUND_TRUTH)
    gnss = common.flag(context, "gnss")
    if ground_truth == "mocap":
        common.installed("gt_pose.py")  # before the run's folder is made
    keep = record != "none"
    run_dir, bag_dir = common.run_folder(context, cfg, path, keep, common.start_time())
    actions = common.dds(cfg, "openvins") + [LogInfo(msg="[openvins] run %s, record %s, camera %s (%s), ground truth "
                                                         "%s, gnss %s" % (run_dir, record, common.camera_prefix(cfg),
                                                                          cfg["openvins"]["camera"], ground_truth,
                                                                          "recorded (%s)" % cfg["gnss"]["topic"]
                                                                          if gnss and keep else "not recorded"))]
    actions.append(common.openvins(cfg, run_dir, "live"))
    actions.append(common.vio_pose(cfg, run_dir, False, ground_truth))
    if ground_truth == "mocap":
        actions.append(common.gt_pose(cfg, sim_time=False))
        if cfg["dds"]["localhost_only"]:
            actions.append(LogInfo(msg="[openvins] dds.localhost_only is true: %s must be published on this computer; "
                                       "from a mocap client on another computer it needs localhost_only false"
                                       % cfg["ground_truth"]["mocap_topic"]))
    if keep:
        topics = [cfg["pose"]["topic"]] + common.POSE_TOPICS + common.gt_topics(cfg, ground_truth, record == "all")
        if record == "all":
            topics += common.input_topics(cfg)
        if gnss:
            topics.append(cfg["gnss"]["topic"])
        actions.append(common.bag_record(cfg, bag_dir, topics))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
                             + [OpaqueFunction(function=setup)])
