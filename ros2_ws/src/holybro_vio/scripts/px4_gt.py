#!/usr/bin/env python3
"""PX4's local position as the GT: px4_msgs/VehicleLocalPosition republished as nav_msgs/Odometry on holybro_vio's
topic for it (px4_gt.topic in holybro_vio.yaml), which the pose window draws (live on the laptop:
tools/view_laptop.launch.py, without px4_msgs there). A live run's bag records the source as received; a replay runs
this node again on it (replay.launch.py ground_truth:=px4, the source played under replay.gt_play_topic).

PX4 v1.17 sends it through the uXRCE-DDS agent on /fmu/out/vehicle_local_position_v1, up to 50 Hz: EKF2's estimate,
from the IMU and what EKF2 fuses (with v1.17's defaults, EKF2_GPS_CTRL 7: the GNSS position and velocity, RTK when
PX4's GPS has it, the GNSS height, and the magnetometer's heading; a dual-antenna GNSS heading only with
EKF2_GPS_CTRL bit 3 set). The VIO isn't fed to PX4, so the two are independent.

Each message with xy_valid and a finite x, y and heading becomes one Odometry:
  header.stamp     timestamp_sample (the IMU sample EKF2's output is for). PX4's DDS client turns it into the agent's
                   clock, this computer's, with UXRCE_DDS_SYNCT 1 (PX4's default). When it is more than MAX_SKEW s
                   off the node's clock (UXRCE_DDS_SYNCT 0: PX4's boot clock), the time it arrived here, and the
                   status line says so. In a replay the node's clock is the bag's (use_sim_time), so recorded stamps
                   pass the same test
  header.frame_id  --frame-id: ENU from EKF2's origin (x east = PX4's y, y north = PX4's x, z up = -PX4's z)
  child_frame_id   --child-frame-id: the drone's body, x forward, y left, z up
  pose             that position (z NaN while z_valid is false); orientation the heading alone, a yaw about z from
                   east, counterclockwise (90 deg - PX4's heading): this message has no roll or pitch
  pose.covariance  x, y: eph^2; z: epv^2; yaw: heading_var; roll, pitch: 0 (not given)
  twist            zeros
Not on /tf (not part of the drone's tree).

One line per --period on the launch's screen:
  [px4_gt] /fmu/out/vehicle_local_position_v1 -> /holybro_vio/px4_pose: 50.0 Hz, (E, N) (1.23, -4.56) m, heading
  157.3 deg, eph 0.02 m, epv 0.05 m
and, when they happen, messages not valid (no position yet, e.g. before the GNSS fix), dead reckoning, position resets
(the GT jumps with EKF2's estimate) and stamps from the arrival time.

Writes no files. Started by openvins.launch.py / letvins.launch.py (holybro_vio.launch.py) in every live run, and by
replay.launch.py with ground_truth:=px4.

  px4_gt.py --source /fmu/out/vehicle_local_position_v1 --topic /holybro_vio/px4_pose --frame-id px4_local_enu
            --child-frame-id px4_body --period 1.0
"""
import argparse
import math
import signal
import sys
import threading

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args

NAME = "px4_gt"
MAX_SKEW = 1.0  # [s] PX4's stamps further than this from this computer's clock aren't on it: stamped on arrival
NAN = float("nan")


def say(msg, *args):
    sys.stdout.write("[%s] %s\n" % (NAME, msg % args if args else msg))
    sys.stdout.flush()


class Gt:
    def __init__(self, node, cls, a):
        self.node, self.a = node, a
        self.pub = node.create_publisher(Odometry, a.topic, QoSProfile(depth=10))
        self.lock = threading.Lock()
        self.n = self.n_invalid = self.n_arrival = self.n_dead = 0  # in the current period
        self.newest = None       # the newest published Odometry and its VehicleLocalPosition
        self.resets = 0          # EKF2's position resets since the first valid message
        self.reset_counter = None
        self.ever = False        # anything received yet
        node.create_subscription(cls, a.source, self.on_position,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_timer(a.period, self.status)
        say("waiting for %s (PX4 on, the uXRCE-DDS agent running), to republish on %s (nav_msgs/Odometry)",
            a.source, a.topic)

    def on_position(self, m):
        if not (m.xy_valid and math.isfinite(m.x) and math.isfinite(m.y) and math.isfinite(m.heading)):
            with self.lock:
                self.ever = True
                self.n_invalid += 1
            return
        msg = Odometry()
        now = self.node.get_clock().now()
        if abs(m.timestamp_sample * 1e-6 - now.nanoseconds * 1e-9) <= MAX_SKEW:
            msg.header.stamp.sec, us = divmod(m.timestamp_sample, 1000000)
            msg.header.stamp.nanosec = us * 1000
            arrival = False
        else:
            msg.header.stamp = now.to_msg()
            arrival = True
        msg.header.frame_id = self.a.frame_id
        msg.child_frame_id = self.a.child_frame_id
        p = msg.pose.pose
        p.position.x, p.position.y = float(m.y), float(m.x)
        p.position.z = -float(m.z) if m.z_valid else NAN
        yaw = math.pi / 2.0 - m.heading
        p.orientation.z, p.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = float(m.eph) ** 2
        cov[14] = float(m.epv) ** 2
        cov[35] = float(m.heading_var)
        msg.pose.covariance = cov
        self.pub.publish(msg)
        with self.lock:
            self.ever = True
            self.n += 1
            self.n_arrival += arrival
            self.n_dead += bool(m.dead_reckoning)
            if self.reset_counter is not None and m.xy_reset_counter != self.reset_counter:
                self.resets += 1
            self.reset_counter = m.xy_reset_counter
            self.newest = (msg, m)

    def status(self):
        a = self.a
        with self.lock:
            n, n_invalid, n_arrival, n_dead = self.n, self.n_invalid, self.n_arrival, self.n_dead
            self.n = self.n_invalid = self.n_arrival = self.n_dead = 0
            newest, resets, ever = self.newest, self.resets, self.ever
        if not ever:
            say("waiting for %s (PX4 on, the uXRCE-DDS agent running: README \"PX4\")", a.source)
            return
        head = "%s -> %s: " % (a.source, a.topic)
        if n == 0:
            say(head + ("%d not valid in the last %g s (EKF2 has no position yet: no GNSS fix?)" % (n_invalid, a.period)
                        if n_invalid else "nothing in the last %g s" % a.period))
            return
        msg, m = newest
        p = msg.pose.pose.position
        line = "%.1f Hz, (E, N) (%.2f, %.2f) m, heading %.1f deg, eph %.2f m, epv %.2f m" % (
            n / a.period, p.x, p.y, math.degrees(m.heading) % 360.0, m.eph, m.epv)
        if n_invalid:
            line += "; %d not valid" % n_invalid
        if n_dead:
            line += "; dead reckoning (%d/%d)" % (n_dead, n)
        if resets:
            line += "; %d position resets since the first (the GT jumps with them)" % resets
        if n_arrival:
            line += "; stamped on arrival (%d/%d): PX4's stamps aren't on this clock (UXRCE_DDS_SYNCT 0?)" % (
                n_arrival, n)
        say(head + line)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--source", required=True, help="PX4's VehicleLocalPosition topic")
    ap.add_argument("--topic", required=True, help="the Odometry topic it is republished on (px4_gt.topic)")
    ap.add_argument("--frame-id", required=True, help="header.frame_id: ENU from EKF2's origin")
    ap.add_argument("--child-frame-id", required=True, help="child_frame_id: the drone's body (x forward, z up)")
    ap.add_argument("--period", required=True, type=float, help="status line period [s]")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if a.period <= 0:
        sys.exit("%s: --period must be > 0" % NAME)
    if a.source == a.topic:
        sys.exit("%s: --source and --topic are both %s" % (NAME, a.topic))
    try:
        from px4_msgs.msg import VehicleLocalPosition
    except ImportError:
        sys.exit("%s: px4_msgs isn't built in this workspace (README \"The Jetson\")" % NAME)
    rclpy.init(args=sys.argv)
    node = rclpy.create_node(NAME)
    Gt(node, VehicleLocalPosition, a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl-C in the launch's terminal comes twice (from the terminal, then passed on by the launch): the second
        # would interrupt the clean-up (a KeyboardInterrupt in destroy_node)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
