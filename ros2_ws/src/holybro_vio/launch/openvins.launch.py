"""OpenVINS v2.7 (MSCKF, CPU only) live on the drone's D435i, with the camera already running (realsense.launch.py;
holybro_vio.launch.py starts both). letvins.launch.py is the same with LET-VINS. On the Jetson:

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
from launch.actions import DeclareLaunchArgument, OpaqueFunction

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import holybro_vio_common as common  # noqa: E402 (this folder's)


def setup(context):
    return common.live_run(context, "openvins")


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in common.LIVE_ARGS]
                             + [OpaqueFunction(function=setup)])
