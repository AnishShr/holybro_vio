#!/usr/bin/env python3
"""The VIO camera pose for the bag and rviz, and one status line per period, from the estimator's IMU pose.

The estimator publishes the IMU's pose: OpenVINS on /ov_msckf/poseimu (PoseWithCovarianceStamped, frame "global"),
LET-VINS on /let_vins_estimator/odometry (Odometry, frame "world", no covariance). This node turns each one into the
pose of the left infrared camera's optical frame (the estimator's cam0: z forward, x right, y down), with the
extrinsics the estimator itself was given (--extrinsics: OpenVINS's T_imu_cam of cam0 in
<run>/openvins/kalibr_imucam_chain.yaml, written by openvins_start.py; LET-VINS's body_T_cam0 in
<run>/letvins/vins.yaml, written by letvins_start.py), and publishes:

  --topic   nav_msgs/Odometry: header = the IMU pose's stamp (the image's capture time) in frame "global" (the
            estimator's world, z up, origin where it initialised; LET-VINS's "world" is published as global too, so
            rviz, gt_pose and the bag are the same for both), child_frame_id = the camera's frame (its camera_info's,
            e.g. camera_infra1_optical_frame), the camera's pose and its 6x6 covariance (position in global,
            orientation in the camera's frame; zeros from LET-VINS, which gives none); twist not filled (zeros)
  /tf       global -> the root of the camera's /tf_static tree (camera_link), placed so that the camera's frame in
            the tree is exactly the pose above. The driver's static tree (cameras, IMU) then hangs under global: one
            tree, no frames of its own. Nothing is published on /tf until /tf_static links the camera's frame to a
            parent (the driver publishes it at start, long before the estimator's first pose)

and one line per period on the launch's screen, readable over ssh without rviz:

  [vio_pose] 15.0 Hz, delay 48 ms (max 71), camera at (0.12, -0.03, 0.85) m, std 0.02 m, 3.2 m travelled

  Hz        poses per second (OpenVINS: one per image it processed, the camera's rate if it keeps up;
            LET-VINS: one per back-end solve, the camera's rate with multiple_thread 0, half of it with 1)
  delay     now minus the newest pose's stamp (the image's capture time on this computer's clock), and the largest
            in the period. If it climbs, the estimator is slower than the camera: see the README (Load). "Now" is the
            node's clock: in a replay (use_sim_time, replay.launch.py) the bag's /clock, so the delay is in the
            bag's time (real delay x the playback rate). The status period runs on the same clock, so Hz stays
            poses per second of camera time at any playback rate
  camera at the camera's position in global [m]
  std       the position's standard deviation from the filter's covariance [m] (OpenVINS; "-" for LET-VINS)
  travelled path length since initialisation [m]

Before the first pose it says what the estimator waits for.

No GT, no camera pose (--mocap-topic: replay.launch.py ground_truth:=mocap): the topic and /tf are published only
while the mocap is there, i.e. its newest pose came at most --mocap-max-age s ago (on the node's clock). The
estimator runs regardless, and the status line goes on; it says when poses are held and how many:

  [vio_pose] 15.0 Hz, ..., 3.2 m travelled; NOT PUBLISHED: 15 (no mocap on /vrpn_mocap/holybro_x650/pose for 2.4 s)

The mocap is subscribed raw (not deserialised): only its arrival counts (<= 60 per second from the laptop's launch).
Writes no files. Started by launch/openvins.launch.py, letvins.launch.py and replay.launch.py.

  vio_pose.py --estimator openvins|letvins --imu-pose-topic /ov_msckf/poseimu --extrinsics PATH
              --camera-info-topic /camera/infra1/camera_info --topic /holybro_vio/camera_pose --period 1.0
              --mocap-topic none|TOPIC --mocap-max-age 0.5 [--ros-args ...]
"""
import argparse
import math
import os
import re
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage

NAME = "vio_pose"
WORLD = "global"  # the frame of the published pose and /tf (OpenVINS's own name for its world)
LABEL = {"openvins": "OpenVINS", "letvins": "LET-VINS"}


def say(msg, *args):
    sys.stdout.write("[%s] %s\n" % (NAME, msg % args if args else msg))
    sys.stdout.flush()


def quat_to_rot(x, y, z, w):
    """Rotation matrix of a Hamilton quaternion (ROS's)"""
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R):
    """Hamilton quaternion (x, y, z, w) of a rotation matrix, w >= 0"""
    t = np.trace(R)
    if t > 0:
        s = 2 * math.sqrt(t + 1)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * math.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
        q = [0.0] * 4
        q[i], q[j], q[k], q[3] = s / 4, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s, (R[k, j] - R[j, k]) / s
    q = np.array(q) / np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def quat_mul(a, b):
    """Hamilton product a * b, (x, y, z, w)"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def load_T_imu_cam0(path, estimator):
    """cam0's T_imu_cam (p_imu = T_imu_cam * p_cam): OpenVINS's kalibr_imucam_chain.yaml (cam0 T_imu_cam) or LET-VINS's
    vins.yaml (body_T_cam0, an OpenCV matrix)"""
    if estimator == "openvins":
        with open(path) as f:
            chain = yaml.safe_load(re.sub(r"\A%YAML:1.0[^\n]*\n", "", f.read())) or {}
        T, what = np.array(chain.get("cam0", {}).get("T_imu_cam", []), dtype=float), "cam0 T_imu_cam"
    else:
        import cv2
        fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
        node = fs.getNode("body_T_cam0")
        T, what = (np.zeros(0) if node.empty() else np.array(node.mat(), dtype=float)), "body_T_cam0"
        fs.release()
    if T.shape != (4, 4) or not np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-6):
        raise ValueError("%s: %s is not a 4x4 rigid transform" % (path, what))
    return T


def transform_matrix(tf):
    """4x4 matrix of a geometry_msgs/Transform"""
    T = np.eye(4)
    r, t = tf.rotation, tf.translation
    T[:3, :3] = quat_to_rot(r.x, r.y, r.z, r.w)
    T[:3, 3] = [t.x, t.y, t.z]
    return T


class Pose:
    def __init__(self, node, a):
        self.node, self.a = node, a
        self.T_imu_cam = None  # read at the first pose: <vio>_start.py writes the file before the estimator starts
        self.cam_frame = None  # the camera's frame, from its camera_info
        self.static = {}  # /tf_static: {child: (parent, T_parent_child)}
        self.root = None  # (root frame, T_cam_root) up /tf_static from the camera's frame; None: to look up again
        self.count, self.max_delay, self.last, self.last_pos = 0, 0.0, None, None
        self.travelled, self.t_start, self.t_last_msg = 0.0, time.monotonic(), None
        self.warned_no_frame = self.warned_no_tf = False
        self.t_mocap, self.held, self.holding = None, 0, False  # the newest mocap's arrival; poses held this period
        self.pub = node.create_publisher(Odometry, a.topic, QoSProfile(depth=10))
        self.pub_tf = node.create_publisher(TFMessage, "/tf", QoSProfile(depth=100))
        # best effort hears reliable publishers too; one message is all this needs
        self.info_sub = node.create_subscription(CameraInfo, a.camera_info_topic, self.on_info,
                                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(TFMessage, "/tf_static", self.on_tf_static, QoSProfile(
            depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # both carry pose.pose and pose.covariance
        msg_type = PoseWithCovarianceStamped if a.estimator == "openvins" else Odometry
        node.create_subscription(msg_type, a.imu_pose_topic, self.on_pose, QoSProfile(depth=50))
        if a.mocap_topic != "none":  # raw: only the arrival counts, no deserialising at the mocap's rate
            node.create_subscription(PoseStamped, a.mocap_topic, self.on_mocap,
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
            say("the camera pose is published only while the mocap is there (%s, newest at most %g s old)",
                a.mocap_topic, a.mocap_max_age)
        node.create_timer(a.period, self.report)
        say("%s (%s) -> %s and /tf (global -> the root of the camera's static tree), cam0's extrinsics from %s",
            a.imu_pose_topic, LABEL[a.estimator], a.topic, a.extrinsics)

    def now(self):
        """The node's clock [s]: this computer's, or /clock with use_sim_time (a replay: the bag's time)"""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def on_mocap(self, _raw):
        self.t_mocap = self.now()

    def mocap_missing(self):
        """None if the mocap is there (or not asked for), else why not"""
        if self.a.mocap_topic == "none":
            return None
        if self.t_mocap is None:
            return "no mocap on %s yet" % self.a.mocap_topic
        age = self.now() - self.t_mocap
        return None if age <= self.a.mocap_max_age else "no mocap on %s for %.1f s" % (self.a.mocap_topic, age)

    def on_info(self, msg):
        if self.cam_frame is None:
            self.cam_frame = msg.header.frame_id
            self.node.destroy_subscription(self.info_sub)

    def on_tf_static(self, msg):
        for t in msg.transforms:
            self.static[t.child_frame_id] = (t.header.frame_id, transform_matrix(t.transform))
        self.root = None

    def static_root(self):
        """(root, T_cam_root): up /tf_static from the camera's frame to the top of its tree"""
        frame, T_root_cam, seen = self.cam_frame, np.eye(4), set()
        while frame in self.static and frame not in seen:
            seen.add(frame)
            frame, T_parent = self.static[frame]
            T_root_cam = T_parent @ T_root_cam
        return frame, np.linalg.inv(T_root_cam)

    def on_pose(self, msg):
        if self.T_imu_cam is None:
            self.T_imu_cam = load_T_imu_cam0(self.a.extrinsics, self.a.estimator)
            self.R_ic, self.p_ic = self.T_imu_cam[:3, :3], self.T_imu_cam[:3, 3]
            self.q_ic = rot_to_quat(self.R_ic)
            say("cam0 at (%.4f, %.4f, %.4f) m in the IMU frame", *self.p_ic)
        if self.cam_frame is None:
            if not self.warned_no_frame:
                say("WARNING: no %s yet (the camera's frame): no camera pose until it comes", self.a.camera_info_topic)
                self.warned_no_frame = True
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        q_gi = np.array([q.x, q.y, q.z, q.w])
        R_gi = quat_to_rot(*q_gi)
        p_gc = np.array([p.x, p.y, p.z]) + R_gi @ self.p_ic
        q_gc = quat_mul(q_gi, self.q_ic)
        q_gc /= np.linalg.norm(q_gc)

        # OpenVINS's covariance: [position in global, orientation error in the IMU's frame] (JPL, local). The camera's:
        # dp_c = dp_i - R_gi [p_ic]x dtheta_i, dtheta_c = R_ci dtheta_i. LET-VINS's: zeros, which stay zeros
        J = np.zeros((6, 6))
        J[:3, :3] = np.eye(3)
        J[:3, 3:] = -R_gi @ skew(self.p_ic)
        J[3:, 3:] = self.R_ic.T
        P = J @ np.array(msg.pose.covariance).reshape(6, 6) @ J.T

        odom = Odometry()
        odom.header = msg.header
        odom.header.frame_id = WORLD  # LET-VINS's "world"
        odom.child_frame_id = self.cam_frame
        o = odom.pose.pose
        o.position.x, o.position.y, o.position.z = (float(v) for v in p_gc)
        o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w = (float(v) for v in q_gc)
        odom.pose.covariance = [float(v) for v in P.flatten()]
        missing = self.mocap_missing()
        if missing is None:
            self.pub.publish(odom)
            self.publish_tf(odom.header, R_gi @ self.R_ic, p_gc)
        else:
            self.held += 1
        if (missing is not None) != self.holding:
            self.holding = missing is not None
            say("camera pose held: %s" % missing if self.holding else "the mocap is there: camera pose published")

        if self.last_pos is not None:
            self.travelled += float(np.linalg.norm(p_gc - self.last_pos))
        self.last_pos = p_gc
        self.count += 1
        self.max_delay = max(self.max_delay, self.now() - stamp)
        self.last, self.last_cov, self.t_last_msg = odom, P, time.monotonic()

    def publish_tf(self, header, R_gc, p_gc):
        """global -> the root of the camera's static tree, T_g_root = T_g_cam * T_cam_root"""
        if self.root is None:
            if self.cam_frame not in self.static:
                if not self.warned_no_tf:
                    say("WARNING: /tf_static has no parent for %s yet: nothing on /tf until it has", self.cam_frame)
                    self.warned_no_tf = True
                return
            self.root = self.static_root()
            say("/tf: global -> %s, the root of the camera's static tree (%s is (%.4f, %.4f, %.4f) m from it): one "
                "tree", self.root[0], self.cam_frame, *np.linalg.inv(self.root[1])[:3, 3])
        T_gc = np.eye(4)
        T_gc[:3, :3], T_gc[:3, 3] = R_gc, p_gc
        T = T_gc @ self.root[1]
        q = rot_to_quat(T[:3, :3])
        tf = TransformStamped()
        tf.header, tf.child_frame_id = header, self.root[0]
        tr = tf.transform
        tr.translation.x, tr.translation.y, tr.translation.z = (float(v) for v in T[:3, 3])
        tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w = (float(v) for v in q)
        self.pub_tf.publish(TFMessage(transforms=[tf]))

    def report(self):
        now = time.monotonic()
        if self.last is None:
            waited = now - self.t_start
            if int(waited) % 5 == 0 or waited < self.a.period * 1.5:
                if self.a.estimator == "openvins":
                    say("no pose yet (%.0f s): OpenVINS initialises once the drone has stood still for ~2 s "
                        "(on the ground, motors off), then publishes while it stands; it first waits for the camera. "
                        "None after that: README step 2", waited)
                else:
                    say("no pose yet (%.0f s): LET-VINS loads LET-NET2 and waits for the camera, then initialises from "
                        "its first frames (stereo: with the drone still; mono needs motion). README step 2", waited)
            return
        if self.count == 0:
            say("no pose for %.1f s: %s stopped, or the camera did", now - self.t_last_msg, LABEL[self.a.estimator])
            return
        m = self.last
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose.position
        var = float(np.trace(self.last_cov[:3, :3]))
        std = "%.2f m" % math.sqrt(var) if var > 0 else "-"  # LET-VINS: no covariance
        held = "; NOT PUBLISHED: %d (%s)" % (self.held, self.mocap_missing() or "the mocap is back") if self.held \
            else ""
        say("%.1f Hz, delay %.0f ms (max %.0f), camera at (%.2f, %.2f, %.2f) m, std %s, %.1f m travelled%s",
            self.count / self.a.period, 1000 * (self.now() - stamp), 1000 * self.max_delay, p.x, p.y, p.z, std,
            self.travelled, held)
        self.count, self.max_delay, self.held = 0, 0.0, 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--estimator", required=True, choices=sorted(LABEL))
    ap.add_argument("--imu-pose-topic", required=True, help="the estimator's IMU pose: OpenVINS's "
                    "PoseWithCovarianceStamped, LET-VINS's Odometry")
    ap.add_argument("--extrinsics", required=True, help="the run's openvins/kalibr_imucam_chain.yaml (OpenVINS) or "
                    "letvins/vins.yaml (LET-VINS)")
    ap.add_argument("--camera-info-topic", required=True, help="cam0's camera_info (its frame)")
    ap.add_argument("--topic", required=True, help="the camera's pose (Odometry) to publish")
    ap.add_argument("--period", required=True, type=float, help="status line period [s]")
    ap.add_argument("--mocap-topic", required=True, help="none, or the mocap's pose: publish only while it comes")
    ap.add_argument("--mocap-max-age", required=True, type=float, help="the mocap is there while its newest pose is "
                    "at most this old [s]")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if a.period <= 0 or a.mocap_max_age <= 0:
        sys.exit("%s: --period and --mocap-max-age must be > 0" % NAME)
    a.extrinsics = os.path.abspath(os.path.expanduser(a.extrinsics))
    rclpy.init(args=sys.argv)
    node = rclpy.create_node(NAME)
    Pose(node, a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
