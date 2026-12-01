#!/usr/bin/env python3
"""One status line per period for OpenVINS running live on the drone, readable over ssh without rviz:

  [vio_status] 15.0 Hz, delay 48 ms (max 71), at (0.12, -0.03, 0.85) m, std 0.02 m, 3.2 m travelled

  Hz        OpenVINS's poses per second (one per processed image: the camera's rate if it keeps up)
  delay     now minus the newest pose's stamp (the image's capture time on this computer's clock), and the largest
            in the period. If it climbs, OpenVINS is slower than the camera: see the README (CPU)
  at        the IMU's position in OpenVINS's world frame (z up, origin where it initialised) [m]
  std       the position's standard deviation from the filter's covariance [m]
  travelled path length since initialisation [m]

Before the first pose it says what OpenVINS waits for. Optionally writes every pose as TUM
(stamp x y z qx qy qz qw) to --trajectory. Started by launch/openvins.launch.py.

  vio_status.py --pose-topic /ov_msckf/poseimu --period 1.0 --trajectory PATH|none [--ros-args ...]
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile
from rclpy.utilities import remove_ros_args

NAME = "vio_status"


def say(msg, *args):
    sys.stdout.write("[%s] %s\n" % (NAME, msg % args if args else msg))
    sys.stdout.flush()


class Status:
    def __init__(self, node, a):
        self.node, self.period = node, a.period
        self.out = open(a.trajectory, "w") if a.trajectory != "none" else None
        self.count, self.max_delay, self.last, self.last_pos = 0, 0.0, None, None
        self.travelled, self.t_start, self.t_last_msg = 0.0, time.monotonic(), None
        node.create_subscription(PoseWithCovarianceStamped, a.pose_topic, self.on_pose, QoSProfile(depth=50))
        node.create_timer(a.period, self.report)
        say("watching %s%s", a.pose_topic, ", poses to " + a.trajectory if self.out else "")

    def on_pose(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        delay = time.time() - stamp
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if self.last_pos is not None:
            self.travelled += math.dist(self.last_pos, (p.x, p.y, p.z))
        self.last_pos = (p.x, p.y, p.z)
        self.count += 1
        self.max_delay = max(self.max_delay, delay)
        self.last, self.t_last_msg = msg, time.monotonic()
        if self.out:
            self.out.write("%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n" % (stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def report(self):
        now = time.monotonic()
        if self.out:
            self.out.flush()
        if self.last is None:
            waited = now - self.t_start
            if int(waited) % 5 == 0 or waited < self.period * 1.5:
                say("no pose yet (%.0f s): OpenVINS initialises once the drone has stood still for ~2 s "
                    "(on the ground, motors off); it first waits for the camera", waited)
            return
        if self.count == 0:
            say("no pose for %.1f s: OpenVINS stopped, or the camera did", now - self.t_last_msg)
            return
        m = self.last
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p, c = m.pose.pose.position, m.pose.covariance
        std = math.sqrt(max(0.0, c[0] + c[7] + c[14]))
        say("%.1f Hz, delay %.0f ms (max %.0f), at (%.2f, %.2f, %.2f) m, std %.2f m, %.1f m travelled",
            self.count / self.period, 1000 * (time.time() - stamp), 1000 * self.max_delay, p.x, p.y, p.z, std,
            self.travelled)
        self.count, self.max_delay = 0, 0.0

    def close(self):
        if self.out:
            self.out.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--pose-topic", required=True)
    ap.add_argument("--period", required=True, type=float)
    ap.add_argument("--trajectory", required=True, help="TUM file to write, or none")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if a.period <= 0:
        sys.exit("%s: --period must be > 0" % NAME)
    rclpy.init(args=sys.argv)
    node = rclpy.create_node(NAME)
    status = Status(node, a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        status.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
