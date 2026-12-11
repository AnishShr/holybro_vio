#!/usr/bin/env python3
"""Ground truth from motion capture, in the VIO's frame: the mocap's pose of the drone's rigid body, turned into the
camera's pose and placed on the VIO's first camera pose, so the two start at the same pose and each moves from there.

The mocap gives T_w_b, the rigid body's pose in the mocap's world (--mocap-topic, geometry_msgs/PoseStamped, e.g.
vrpn_mocap's /vrpn_mocap/<body>/pose). The camera's pose in that world is T_w_c = T_w_b * T_b_link * T_link_c:
  T_b_link  the camera frame --frame (camera_link) in the rigid body's frame: --xyz [m], --rpy [deg] (static, from
            the YAML; R = Rz(yaw) Ry(pitch) Rx(roll))
  T_link_c  from --frame down to the VIO's camera frame (camera_infra1_optical_frame), on the driver's /tf_static
At the VIO's first camera pose T_g_c0 (--vio-topic, vio_pose.py's Odometry in "global"), with the newest mocap pose
received then (at most --max-age s old: the drone stands still while OpenVINS initialises), the anchor is
  T_g_w = T_g_c0 * T_w_c0^-1,
and the mocap poses after that are published as the camera's pose in global, T_g_c = T_g_w * T_w_c, at most
--max-rate per second (the first in each 1/max-rate s of the mocap's stamps; the mocap runs at ~240 Hz, the laptop
sends <= 60):

  --topic   nav_msgs/Odometry, as the VIO's: frame "global" (the VIO message's), child_frame_id the VIO's camera
            frame, stamp = the mocap message's (the clock of the computer running the mocap client), covariance and
            twist zeros

Nothing on /tf (the GT is not part of the tree). The mocap's world needs no particular orientation for this; if it is
z up, the tilt check at the anchor (the angle between the mocap's z and OpenVINS's gravity, seen from the camera)
tests --rpy's roll and pitch: a few degrees at most. Yaw and --xyz it can't test.

One line per period on the launch's screen:

  [gt_pose] mocap 60 Hz, GT 55 Hz, GT camera at (0.10, -0.02, 0.84) m, VIO - GT 0.04 m (largest 0.07)

  VIO - GT  the newest VIO pose minus the newest GT pose when the VIO pose arrives (rough: the VIO's delay, ~50 ms,
            times the speed comes in)

Writes no files. Started by launch/replay.launch.py with ground_truth:=mocap (on the recorded mocap pose, played
under replay.gt_play_topic); live runs take PX4's GT instead (px4_gt.py).

  gt_pose.py --mocap-topic T --vio-topic /holybro_vio/camera_pose --topic /holybro_vio/gt_camera_pose
             --max-rate 60 --frame camera_link --xyz X Y Z --rpy R P Y --max-age 0.5 --period 1.0 [--ros-args ...]
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vio_pose import quat_to_rot, rot_to_quat, transform_matrix  # noqa: E402 (this folder's)

NAME = "gt_pose"


def say(msg, *args):
    sys.stdout.write("[%s] %s\n" % (NAME, msg % args if args else msg))
    sys.stdout.flush()


def rpy_matrix(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll), angles in radians (ROS's fixed-axis roll, pitch, yaw)"""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), \
        math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def pose_matrix(pose):
    """4x4 matrix of a geometry_msgs/Pose, or None if its quaternion isn't one"""
    q, p = pose.orientation, pose.position
    n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not 0.9 < n < 1.1:
        return None
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(q.x / n, q.y / n, q.z / n, q.w / n)
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class GroundTruth:
    def __init__(self, node, a):
        self.node, self.a = node, a
        self.T_b_link = np.eye(4)
        self.T_b_link[:3, :3] = rpy_matrix(*(math.radians(v) for v in a.rpy))
        self.T_b_link[:3, 3] = a.xyz
        self.static = {}  # /tf_static: {child: (parent, T_parent_child)}
        self.cam_frame = None  # the VIO camera pose's child frame
        self.T_b_c = None  # rigid body -> the VIO's camera frame, once /tf_static links it to --frame
        self.T_g_w = None  # the anchor
        self.world = None  # the VIO's world frame (global)
        self.latest = None  # (T_w_b, when it was received on the node's clock)
        self.first_vio = None  # the first VIO pose's stamp
        self.gt_pos = None  # the newest GT camera position
        self.count, self.diff, self.max_diff, self.t_start = 0, None, 0.0, time.monotonic()
        self.published, self.last_slot = 0, None  # GT poses this period; the 1/max_rate slot of the last one
        self.warned = set()
        self.pub = node.create_publisher(Odometry, a.topic, QoSProfile(depth=50))
        # best effort hears reliable publishers too (vrpn_mocap publishes best effort by default)
        node.create_subscription(PoseStamped, a.mocap_topic, self.on_mocap,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(Odometry, a.vio_topic, self.on_vio, QoSProfile(depth=10))
        node.create_subscription(TFMessage, "/tf_static", self.on_tf_static, QoSProfile(
            depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_timer(a.period, self.report)
        say("%s -> %s: the mocap's camera pose, placed on the VIO's first camera pose (%s); %s at (%.3f, %.3f, "
            "%.3f) m, rpy (%.1f, %.1f, %.1f) deg in the rigid body", a.mocap_topic, a.topic, a.vio_topic, a.frame,
            *a.xyz, *a.rpy)

    def now(self):
        """The node's clock [s]: this computer's, or /clock with use_sim_time (a replay: the bag's time)"""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def warn_once(self, key, msg, *args):
        if key not in self.warned:
            self.warned.add(key)
            say("WARNING: " + msg, *args)

    def on_tf_static(self, msg):
        for t in msg.transforms:
            self.static[t.child_frame_id] = (t.header.frame_id, transform_matrix(t.transform))
        self.link_camera()

    def link_camera(self):
        """T_b_c, once the camera's frame is known and /tf_static leads from it up to --frame"""
        if self.T_b_c is not None or self.cam_frame is None:
            return
        frame, T_link_c, seen = self.cam_frame, np.eye(4), set()
        while frame != self.a.frame:
            if frame not in self.static or frame in seen:
                return
            seen.add(frame)
            frame, T_parent = self.static[frame]
            T_link_c = T_parent @ T_link_c
        self.T_b_c = self.T_b_link @ T_link_c
        say("%s is (%.4f, %.4f, %.4f) m from %s (/tf_static)", self.cam_frame, *T_link_c[:3, 3], self.a.frame)

    def on_mocap(self, msg):
        T_w_b = pose_matrix(msg.pose)
        if T_w_b is None:
            self.warn_once("quat", "%s has a pose without a unit quaternion (body not tracked?): skipped",
                           self.a.mocap_topic)
            return
        self.latest = (T_w_b, self.now())
        self.count += 1
        if self.T_g_w is None:
            return
        slot = int(math.floor(stamp_s(msg.header.stamp) * self.a.max_rate))
        if slot == self.last_slot:
            return
        self.last_slot = slot
        T = self.T_g_w @ T_w_b @ self.T_b_c
        q = rot_to_quat(T[:3, :3])
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = msg.header.stamp, self.world, self.cam_frame
        o = odom.pose.pose
        o.position.x, o.position.y, o.position.z = (float(v) for v in T[:3, 3])
        o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w = (float(v) for v in q)
        self.pub.publish(odom)
        self.gt_pos = T[:3, 3]
        self.published += 1

    def on_vio(self, msg):
        T_g_c = pose_matrix(msg.pose.pose)
        if T_g_c is None:
            return
        stamp = stamp_s(msg.header.stamp)
        if self.first_vio is None:
            self.first_vio = stamp
        if self.T_g_w is not None:
            if self.gt_pos is not None:
                self.diff = float(np.linalg.norm(T_g_c[:3, 3] - self.gt_pos))
                self.max_diff = max(self.max_diff, self.diff)
            return
        if self.cam_frame is None:
            self.cam_frame = msg.child_frame_id
            self.link_camera()
        if self.T_b_c is None:
            self.warn_once("tf", "/tf_static doesn't lead from %s up to %s yet: no GT until it does", self.cam_frame,
                           self.a.frame)
            return
        if self.latest is None:
            self.warn_once("nomocap", "the VIO's first pose has come, but no mocap on %s yet: the GT is anchored at "
                           "the first VIO pose after the mocap comes", self.a.mocap_topic)
            return
        age = self.now() - self.latest[1]
        if age > self.a.max_age:
            self.warn_once("old", "the newest mocap pose is %.2f s old (max_age %.2f): waiting for a newer one to "
                           "anchor the GT", age, self.a.max_age)
            return
        T_w_c = self.latest[0] @ self.T_b_c
        self.T_g_w = T_g_c @ np.linalg.inv(T_w_c)
        self.world = msg.header.frame_id
        # the mocap world's z and OpenVINS's gravity (global's z), both seen from the camera
        tilt = math.degrees(math.acos(float(np.clip(T_w_c[2, :3] @ T_g_c[2, :3], -1.0, 1.0))))
        say("GT anchored on the VIO pose at %.3f s (%.1f s after its first): the mocap's camera was at (%.2f, %.2f, "
            "%.2f) m in its world. Tilt check %.1f deg (the mocap's z vs OpenVINS's gravity: a few deg at most if the "
            "mocap's world is z up and rpy is right)", stamp, stamp - self.first_vio, *T_w_c[:3, 3], tilt)
        if stamp - self.first_vio > 1.0:
            say("WARNING: anchored %.1f s after the VIO's first pose: right only if the drone stood still then",
                stamp - self.first_vio)

    def report(self):
        rate, gt_rate = self.count / self.a.period, self.published / self.a.period
        self.count = self.published = 0
        if self.latest is None:
            say("no mocap on %s yet (%.0f s): is the mocap client running, on this ROS_DOMAIN_ID? From another "
                "computer it needs dds.localhost_only false", self.a.mocap_topic, time.monotonic() - self.t_start)
            return
        if self.T_g_w is None:
            say("mocap %.0f Hz, waiting for the VIO's first pose to anchor the GT", rate)
            return
        if self.gt_pos is None:
            say("mocap %.0f Hz, no GT pose yet", rate)
            return
        diff = "no VIO pose since the anchor" if self.diff is None else \
            "VIO - GT %.2f m (largest %.2f)" % (self.diff, self.max_diff)
        say("mocap %.0f Hz, GT %.0f Hz, GT camera at (%.2f, %.2f, %.2f) m, %s", rate, gt_rate, *self.gt_pos, diff)
        self.max_diff = 0.0 if self.diff is None else self.diff


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--mocap-topic", required=True, help="the rigid body's pose (geometry_msgs/PoseStamped)")
    ap.add_argument("--vio-topic", required=True, help="the VIO camera pose (Odometry, vio_pose.py's)")
    ap.add_argument("--topic", required=True, help="the GT camera pose (Odometry) to publish")
    ap.add_argument("--max-rate", required=True, type=float, help="GT poses per second at most [Hz]")
    ap.add_argument("--frame", required=True, help="the camera frame --xyz/--rpy place in the rigid body")
    ap.add_argument("--xyz", required=True, type=float, nargs=3, help="that frame's origin in the rigid body [m]")
    ap.add_argument("--rpy", required=True, type=float, nargs=3, help="its roll, pitch, yaw in the rigid body [deg]")
    ap.add_argument("--max-age", required=True, type=float, help="oldest mocap pose to anchor with [s]")
    ap.add_argument("--period", required=True, type=float, help="status line period [s]")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if a.period <= 0 or a.max_age <= 0 or a.max_rate <= 0:
        sys.exit("%s: --period, --max-age and --max-rate must be > 0" % NAME)
    rclpy.init(args=sys.argv)
    node = rclpy.create_node(NAME)
    GroundTruth(node, a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
