#!/usr/bin/env python3
"""A window with the VIO's camera path as it is estimated, seen from above, and a ground truth's: both start at zero
position and zero heading, and each moves from there on its own (nothing is fitted to the other).

  --topic     the VIO camera pose (nav_msgs/Odometry, vio_pose.py's, in "global", z up). Its start: its first pose
              this window receives. The plot's x is the camera's forward direction then (its optical z, flattened),
              y its left; the origin where it was
  --gt        the GT drawn with it: px4, mocap or none, on --gt-topic (holybro_vio's own topic for it, which the
              launch files take from holybro_vio.yaml). Both are nav_msgs/Odometry, started the same way as the VIO:
              from their first pose at or after the VIO's start, with their own heading there
    px4    PX4's local position (px4_gt.topic, px4_gt.py's: ENU, the drone's heading as the yaw of its x axis). Not
           taken into account: the lever arm from the flight controller to the camera; the drone's forward axis is
           taken as the camera's (the D435i looks forward)
    mocap  a camera pose in "global" (ground_truth.topic, gt_pose.py's: replays)

Planar throughout (no height). Above the plot: the VIO's pose rate, time, position, distance from its start, path
length; the GT's distance from its start (PX4's: its rate and eph too), and VIO - GT: now and as the RMS over all of
the GT's samples, each paired with the VIO's position at its stamp (both on the Jetson's clock: PX4's GT is stamped
with EKF2's sample time, which PX4 puts on the Jetson's clock; the mocap's with the laptop's, chrony-synced).

The time is the VIO messages' stamps from its start (in a replay the bag's time, whatever the rate; live the Jetson's
clock), and the rate is poses per second of that time. Colours as tools/plot_vio_gt.py: the GT thick black, the VIO
thin yellow. It subscribes best effort: a message lost on the way is only a gap, and the Jetson never resends one.

Needs a display: without one (no $DISPLAY, e.g. over ssh) it says so and ends, and the launch goes on. Closing the
window ends it too. Writes no files. Started by launch/replay.launch.py (view:=true) and, for a live run on the
Jetson, on the laptop by tools/view_laptop.launch.py (Jazzy, the drone's DDS settings). Alone:

  pose_view.py --topic /holybro_vio/camera_pose --gt px4 --gt-topic /holybro_vio/px4_pose --label OpenVINS
               --title flight_1 --period 0.2
"""
import argparse
import math
import os
import signal
import sys
import threading

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args

NAME = "pose_view"
GT_STYLE = {"color": "#000000", "lw": 2.2, "zorder": 1}
VIO_STYLE = {"color": "#E6B800", "lw": 0.9, "zorder": 2}
RATE_WINDOW = 2.0  # [s] of the stamps: a rate is counted over the newest messages in it
GT = ("px4", "mocap", "none")  # --gt
GT_NAME = {"px4": "PX4", "mocap": "mocap"}  # in the legend and the line
PAIR_GAP = 0.2     # [s] a GT sample is paired with the VIO only if a VIO pose is this close to its stamp; the GT's
                   # start may be this much before the VIO's


def say(msg, *args):
    sys.stdout.write("[%s] %s\n" % (NAME, msg % args if args else msg))
    sys.stdout.flush()


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def rate(t):
    """Messages per second over the newest RATE_WINDOW s of the stamps t"""
    recent = [s for s in t[-int(RATE_WINDOW * 100):] if s > t[-1] - RATE_WINDOW] if len(t) else []
    return (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 and recent[-1] > recent[0] else 0.0


class Poses:
    """An Odometry topic: stamps [s], x, y and the heading of the forward axis in the x-y plane [rad], filled by the
    ROS thread, copied by the window's. forward: "z" for camera poses (the optical z axis), "x" for a body (PX4's).
    Also the newest horizontal standard deviation [m] from the covariance (PX4's eph)"""

    def __init__(self, forward):
        self.lock = threading.Lock()
        self.forward = forward
        self.t, self.x, self.y, self.yaw = [], [], [], []
        self.std = math.nan

    def add(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if self.forward == "z":  # the rotation's third column in the parent frame, x and y
            fx, fy = 2.0 * (q.x * q.z + q.w * q.y), 2.0 * (q.y * q.z - q.w * q.x)
        else:  # its first column
            fx, fy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z), 2.0 * (q.x * q.y + q.w * q.z)
        with self.lock:
            self.t.append(stamp(msg))
            self.x.append(p.x)
            self.y.append(p.y)
            self.yaw.append(math.atan2(fy, fx) if fx or fy else math.nan)
            self.std = math.sqrt(msg.pose.covariance[0]) if msg.pose.covariance[0] >= 0 else math.nan

    def copy(self):
        with self.lock:
            return list(self.t), list(self.x), list(self.y), list(self.yaw)


def from_start(track, i):
    """Sample i on of (t, x, y, yaw) as positions from sample i, turned by its heading (x forward, y left)"""
    t, x, y, yaw = track
    c, s = math.cos(yaw[i]), math.sin(yaw[i])
    dx, dy = np.array(x[i:]) - x[i], np.array(y[i:]) - y[i]
    return np.array(t[i:]), c * dx + s * dy, -s * dx + c * dy


def gt_start(gt, t0):
    """Index of the GT's start: its first sample at or after the VIO's start t0 (PAIR_GAP before allowed) that has a
    heading; None before one comes"""
    t, _, _, yaw = gt
    return next((i for i in range(len(t)) if t[i] >= t0 - PAIR_GAP and math.isfinite(yaw[i])), None)


def errors(gt, vio):
    """VIO - GT [m] at each GT sample with a VIO pose within PAIR_GAP of its stamp"""
    gt_t, gx, gy = gt
    vt, vx, vy = vio
    if len(gt_t) == 0 or len(vt) < 2:
        return np.array([])
    i = np.clip(np.searchsorted(vt, gt_t), 1, len(vt) - 1)
    ok = (gt_t >= vt[0]) & (gt_t <= vt[-1]) & (np.minimum(np.abs(vt[i] - gt_t), np.abs(vt[i - 1] - gt_t)) <= PAIR_GAP)
    return np.hypot(np.interp(gt_t[ok], vt, vx) - gx[ok], np.interp(gt_t[ok], vt, vy) - gy[ok])


def vio_line(label, v, path):
    t, x, y = v
    if len(t) == 0:
        return "%s: waiting for its first pose" % label
    return "%s %.1f Hz   t %.1f s   camera (%.2f, %.2f) m   from start %.2f m   path %.1f m" % (
        label, rate(t), t[-1] - t[0], x[-1], y[-1], math.hypot(x[-1], y[-1]), path)


def gt_line(name, short, g, err):
    """name: the GT's head of the line; short: its name in VIO - <short>"""
    line = "%s   from start %.2f m" % (name, math.hypot(g[1][-1], g[2][-1]))
    if len(err):
        line += "   VIO - %s %.2f m, RMS %.2f m" % (short, err[-1], math.sqrt(float((err ** 2).mean())))
    return line


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--topic", required=True, help="the VIO camera pose (Odometry, vio_pose.py's)")
    ap.add_argument("--gt", required=True, choices=GT,
                    help="the GT: px4 (Odometry, px4_gt.py's), mocap (Odometry in global, gt_pose.py's) or none")
    ap.add_argument("--gt-topic", help="its topic (holybro_vio.yaml's px4_gt.topic or ground_truth.topic); not "
                    "with --gt none")
    ap.add_argument("--label", required=True, help="the estimator's name, in the legend and the line")
    ap.add_argument("--title", required=True, help="the window's title (the run's name)")
    ap.add_argument("--period", required=True, type=float, help="redraw period [s]")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if a.period <= 0:
        sys.exit("%s: --period must be > 0" % NAME)
    if (a.gt == "none") != (a.gt_topic is None):
        sys.exit("%s: --gt-topic goes with --gt px4 or mocap, and only with them" % NAME)
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        say("no display ($DISPLAY is empty, e.g. over ssh): no window. The rest runs on; view:=false leaves me out")
        return
    import matplotlib
    try:
        matplotlib.use("TkAgg")  # Tk reports a display it can't open as an error, Qt aborts the process
    except ImportError:
        pass
    import matplotlib.pyplot as plt

    rclpy.init(args=sys.argv)
    node = rclpy.create_node(NAME)
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    vio = Poses("z")
    node.create_subscription(Odometry, a.topic, vio.add, qos)
    gt = None  # the GT's Poses
    if a.gt != "none":
        gt = Poses("x" if a.gt == "px4" else "z")
        node.create_subscription(Odometry, a.gt_topic, gt.add, qos)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:  # Ctrl-C / the launch's end: the window's loop ends on rclpy.ok()
            pass

    spinner = threading.Thread(target=spin)
    spinner.start()

    def stop():
        """The ROS thread ends before its executor, the node and the process do (else C++ aborts: terminate called
        without an active exception). Shutting the context down (if Ctrl-C hasn't) wakes it and ends its spin.
        Ctrl-C in the launch's terminal comes twice (from the terminal, then passed on by the launch): from here on
        it is ignored, or the second would interrupt the clean-up (a KeyboardInterrupt in destroy_node)"""
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            rclpy.try_shutdown()
        except Exception:  # RCLError: Ctrl-C's handler shut it down in the same moment
            pass
        spinner.join()
        executor.shutdown()
        node.destroy_node()

    try:
        fig, ax = plt.subplots(figsize=(8.5, 7.5))
    except Exception as e:  # e.g. Tk's TclError: the display is there but refuses this user
        say("can't open a window on %s: %s", os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"), e)
        stop()
        return
    fig.canvas.manager.set_window_title("%s: %s" % (a.title, a.label))
    gt_path, = ax.plot([], [], label=GT_NAME.get(a.gt, "_nolegend_"), **GT_STYLE)
    vio_path, = ax.plot([], [], label=a.label, **VIO_STYLE)
    ax.plot([0.0], [0.0], "o", color="#666666", ms=5, zorder=3, label="start")
    now, = ax.plot([], [], "o", color=VIO_STYLE["color"], mec="#000000", ms=8, zorder=4)
    ax.set_xlabel("x [m]: forward at the start")
    ax.set_ylabel("y [m]: left at the start")
    ax.grid(color="#e6e6e6", lw=0.6)
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=3, frameon=False)
    text = fig.text(0.01, 0.985, "", ha="left", va="top", fontsize=9, color="#333333", linespacing=1.5)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    plt.show(block=False)  # once: plt.pause would raise the window at every redraw
    say("window open: %s%s (close it to end me)", a.topic, "" if gt is None else ", %s %s" % (a.gt, a.gt_topic))

    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            raw = vio.copy()
            first = next((i for i, yaw in enumerate(raw[3]) if math.isfinite(yaw)), None)
            v = from_start(raw, first) if first is not None else (np.array([]),) * 3
            path = float(np.hypot(np.diff(v[1]), np.diff(v[2])).sum()) if len(v[0]) > 1 else 0.0
            vio_path.set_data(v[1], v[2])
            if len(v[0]):
                now.set_data([v[1][-1]], [v[2][-1]])
            lines = [vio_line(a.label, v, path)]
            g = None
            if gt is not None:
                poses = gt.copy()
                short = GT_NAME[a.gt]
                i = gt_start(poses, v[0][0]) if len(v[0]) else None
                if not poses[0]:
                    lines.append("%s %s: nothing yet%s" % (short, a.gt_topic, " (PX4 on, the uXRCE-DDS agent running, "
                                                           "a GNSS fix?)" if a.gt == "px4" else ""))
                elif i is None:
                    lines.append("%s %s: waiting for its first pose at or after the VIO's start" % (short, a.gt_topic))
                else:
                    g = from_start(poses, i)
                    name = short + (" %.1f Hz   eph %.2f m" % (rate(poses[0]), gt.std) if a.gt == "px4" else "")
                    lines.append(gt_line(name, short, g, errors(g, v)))
            gt_path.set_data(*((g[1], g[2]) if g is not None else ([], [])))
            text.set_text("\n".join(lines))
            ax.relim()
            ax.autoscale_view()
            fig.canvas.draw_idle()
            fig.canvas.start_event_loop(a.period)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop()
        plt.close("all")


if __name__ == "__main__":
    main()
