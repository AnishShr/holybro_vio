"""LET-VINS (LET-NET2 + VINS-Fusion, the ROS 2 port let_vins; LET-NET2 on the Jetson's GPU through ONNX Runtime) live on
the drone's D435i, with the camera already running (realsense.launch.py; holybro_vio.launch.py vio:=letvins starts
both). The same arguments, outputs and bag as openvins.launch.py, with LET-VINS instead of OpenVINS. On the Jetson:

  ros2 launch holybro_vio letvins.launch.py                    # + a bag of the VIO poses in <data_dir>/<run>/bag
  ros2 launch holybro_vio letvins.launch.py record:=all        # the bag also holds the input: images, IMU, ...
  ros2 launch holybro_vio letvins.launch.py record:=none       # no bag, nothing kept
  ros2 launch holybro_vio letvins.launch.py run:=hover_lv_1 config:=other.yaml
  ros2 launch holybro_vio letvins.launch.py ground_truth:=mocap  # + the mocap's camera pose, also in the bag
  ros2 launch holybro_vio letvins.launch.py gnss:=true         # the bag also records the UM982's /gps/fix

To run LET-VINS again on a recorded run (record:=all) instead of the camera: replay.launch.py vio:=letvins.

Start it with the drone still on the ground and the motors off: in stereo, VINS-Fusion takes gravity from the
accelerometer at its first frames. Then take off.

What runs:
  let_vins_estimator  scripts/letvins_start.py waits for the camera (camera_info, images, IMU, /tf_static), writes the
                      config folder <run_dir>/letvins/ (vins.yaml, cam0.yaml, cam1.yaml) from config/letvins/
                      (letvins.template), the YAML's letvins section and the camera's factory calibration, then becomes
                      let_vins_node: LET-NET2 is loaded and run once (on letvins.let_device) before it subscribes. Its
                      end ends the launch. With multiple_thread 1 (the template) the back end solves every second
                      frame: ~7.5 poses per second from the 15 Hz camera
  vio_pose            the camera's pose from LET-VINS's IMU pose (/let_vins_estimator/odometry, frame "world") on
                      pose.topic in "global", /tf global -> camera_link, and the status line, as with OpenVINS (no
                      covariance: std "-"). With ground_truth:=mocap only while the mocap is there
  gt_pose             with ground_truth:=mocap, as with OpenVINS
  bag_record          unless record:=none: pose.topic, /tf, /tf_static, /let_vins_estimator/odometry (+ the input with
                      record:=all, the GT, gnss.topic), as with OpenVINS
Topics: pose.topic (the left infrared camera's pose in "global"), /tf (global -> camera_link),
/let_vins_estimator/odometry (VINS-Fusion's IMU pose and velocity), /let_vins_estimator/imu_propagate (at the IMU's
rate), point clouds and markers. LET-VINS's own /tf (world -> body -> camera) is off (letvins.publish_tf): one tree.
Files: run_dir = <data_dir>/<run> unless record:=none: the YAML used, letvins/ (the config), bag/.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import holybro_vio_common as common  # noqa: E402 (this folder's)


def setup(context):
    return common.live_run(context, "letvins")


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in common.LIVE_ARGS]
                             + [OpaqueFunction(function=setup)])
