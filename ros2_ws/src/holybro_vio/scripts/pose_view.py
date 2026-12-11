#!/usr/bin/env python3
"""A window with the VIO's camera path as it is estimated, seen from above, and a ground truth's: both start at zero
position and zero heading, and each moves from there on its own (nothing is fitted to the other).

  --topic     the VIO camera pose (nav_msgs/Odometry, vio_pose.py's, in "global", z up). Its start: its first pose
              this window receives. The plot's x is the camera's forward direction then (its optical z, flattened),
              y its left; the origin where it was
  --gt-topic  the GT, or none. Its type is read from the topic once it appears:
    nav_msgs/Odometry  a camera pose in "global" (gt_pose.py's mocap GT): started the same way, from its first pose at
                       or after the VIO's start, with its own heading there
    gps_msgs/GPSFix    the Jetson's GNSS (gnss_fix.py's /gps/fix: ANT1 in WGS84, `track` the drone's heading from the
                       two antennas, NaN when not fixed). Only fixes whose status.status is in --gnss-status. Its
                       start: the first of them at or after the VIO's start that has a heading; east/north metres
                       from there, turned by that heading (forward = x). Before such a fix comes it isn't drawn.
                       Not taken into account: ANT1 isn't at the camera (the lever arm, a few dm, turns with the
                       drone's yaw), and both headings are taken as the same direction (the front camera looks along
                       the drone's forward axis, which heading_offset makes the GNSS heading)

Planar throughout (no height). Above the plot: the VIO's pose rate, time, position, distance from its start, path
length; the GT's distance from its start, and VIO - GT: now and as the RMS over all of the GT's samples, each paired
with the VIO's position at its stamp (both on the Jetson's clock; GNSS fixes are stamped on arrival, tens of ms after
their epoch).

The time is the VIO messages' stamps from its start (in a replay the bag's time, whatever the rate; live the Jetson's
clock), and the rate is poses per second of that time. Colours as tools/plot_vio_gt.py: the GT thick black, the VIO
thin yellow. It subscribes best effort: a message lost on the way is only a gap, and the Jetson never resends one.

Needs a display: without one (no $DISPLAY, e.g. over ssh) it says so and ends, and the launch goes on. Closing the
window ends it too. Writes no files. Started by launch/replay.launch.py (view:=true) and, for a live run on the
Jetson, on the laptop by tools/view_laptop.launch.py (Jazzy, the drone's DDS settings). Alone:

  pose_view.py --topic /holybro_vio/camera_pose --gt-topic /gps/fix --label OpenVINS --title flight_1 --period 0.2
               --gnss-status 19
"""
import argparse
import math
import os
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
ODOMETRY, GPSFIX = "nav_msgs/msg/Odometry", "gps_msgs/msg/GPSFix"
FIX_NAMES = {19: "RTK fixed", 20: "RTK float", 18: "DGNSS", 2: "GBAS", 1: "SBAS", 0: "single", -1: "no fix"}
PAIR_GAP = 0.2     # [s] a GT sample is paired with the VIO only if a VIO pose is this close to its stamp; the GT's
                   # start may be this much before the VIO's
WGS84_A, WGS84_F = 6378137.0, 1.0 / 298.257223563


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
    """An Odometry topic of camera poses: stamps [s], x, y and the heading of the camera's forward axis (optical z)
    in the x-y plane [rad], filled by the ROS thread, copied by the window's"""

    def __init__(self):
        self.lock = threading.Lock()
        self.t, self.x, self.y, self.yaw = [], [], [], []

    def add(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        # the rotation's third column (the optical z axis) in the parent frame, x and y
        fx, fy = 2.0 * (q.x * q.z + q.w * q.y), 2.0 * (q.y * q.z - q.w * q.x)
        with self.lock:
            self.t.append(stamp(msg))
            self.x.append(p.x)
            self.y.append(p.y)
            self.yaw.append(math.atan2(fy, fx) if fx or fy else math.nan)

    def copy(self):
        with self.lock:
            return list(self.t), list(self.x), list(self.y), list(self.yaw)


class Fixes:
    """A GPSFix topic: every fix's stamp and status; those with a status in `use` as east/north [m] around the first of
    them, with the drone's heading as an ENU yaw [rad] (NaN without one)"""

    def __init__(self, use):
        self.lock = threading.Lock()
        self.use = set(use)
        self.t_all, self.status = [], []
        self.t, self.x, self.y, self.yaw = [], [], [], []
        self.origin = None

    def add(self, msg):
        with self.lock:
            self.t_all.append(stamp(msg))
            self.status.append(msg.status.status)
            if msg.status.status not in self.use or not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
                return
            lat, lon = math.radians(msg.latitude), math.radians(msg.longitude)
            if self.origin is None:  # the local tangent plane's radii there (WGS84)
                e2 = WGS84_F * (2.0 - WGS84_F)
                w = 1.0 - e2 * math.sin(lat) ** 2
                self.origin = (lat, lon, WGS84_A * (1.0 - e2) / w ** 1.5, WGS84_A / math.sqrt(w) * math.cos(lat))
            lat0, lon0, north_m, east_m = self.origin
            self.t.append(stamp(msg))
            self.x.append((lon - lon0) * east_m)
            self.y.append((lat - lat0) * north_m)
            self.yaw.append(math.radians(90.0 - msg.track) if math.isfinite(msg.track) else math.nan)

    def copy(self):
        with self.lock:
            return list(self.t_all), list(self.status), (list(self.t), list(self.x), list(self.y), list(self.yaw))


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
    ap.add_argument("--gt-topic", required=True,
                    help="the GT: Odometry in global (gt_pose.py's) or GPSFix (gnss_fix.py's), or none")
    ap.add_argument("--label", required=True, help="the estimator's name, in the legend and the line")
    ap.add_argument("--title", required=True, help="the window's title (the run's name)")
    ap.add_argument("--period", required=True, type=float, help="redraw period [s]")
    ap.add_argument("--gnss-status", required=True, type=int, nargs="+",
                    help="a GPSFix GT: the status.status values used (19 RTK fixed, 20 RTK float, 18 DGNSS, 0 single)")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if a.period <= 0:
        sys.exit("%s: --period must be > 0" % NAME)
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
    vio = Poses()
    node.create_subscription(Odometry, a.topic, vio.add, qos)
    gt = {"kind": None, "data": None}  # kind: ODOMETRY or GPSFIX once the topic's type is known

    def find_gt():
        """Subscribe to the GT once its topic appears, by its type"""
        types = dict(node.get_topic_names_and_types()).get(a.gt_topic, [])
        if not types:
            return
        finder.cancel()
        kind = next((k for k in (ODOMETRY, GPSFIX) if k in types), None)
        if kind is None:
            say("%s is %s: not Odometry or GPSFix, no GT drawn", a.gt_topic, ", ".join(types))
            return
        if kind == GPSFIX:
            try:
                from gps_msgs.msg import GPSFix
            except ImportError:
                say("%s is GPSFix, but gps_msgs isn't installed here: apt install ros-%s-gps-msgs", a.gt_topic,
                    os.environ.get("ROS_DISTRO", "<distro>"))
                return
            data = Fixes(a.gnss_status)
            node.create_subscription(GPSFix, a.gt_topic, data.add, qos)
        else:
            data = Poses()
            node.create_subscription(Odometry, a.gt_topic, data.add, qos)
        gt["data"], gt["kind"] = data, kind
        say("GT %s: %s", a.gt_topic, kind)

    finder = node.create_timer(0.5, find_gt) if a.gt_topic != "none" else None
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
        without an active exception). Shutting the context down (if Ctrl-C hasn't) wakes it and ends its spin"""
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
    gt_path, = ax.plot([], [], label="GT" if a.gt_topic != "none" else "_nolegend_", **GT_STYLE)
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
    say("window open: %s%s (close it to end me)", a.topic,
        "" if a.gt_topic == "none" else ", GT " + a.gt_topic + " once it appears")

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
            if a.gt_topic != "none" and gt["kind"] is None:
                lines.append("GT %s: waiting for the topic (live: the Jetson's run with gnss:=true for /gps/fix)"
                             % a.gt_topic)
            elif gt["kind"] == GPSFIX:
                t_all, status, fixes = gt["data"].copy()
                if gt_path.get_label() != "GNSS":
                    gt_path.set_label("GNSS")
                    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=3, frameon=False)
                if not t_all:
                    lines.append("GNSS %s: no fix yet" % a.gt_topic)
                else:
                    name = "GNSS %s %.1f Hz   fixes used %d/%d (status %s)" % (
                        FIX_NAMES.get(status[-1], "status %d" % status[-1]), rate(t_all), len(fixes[0]), len(t_all),
                        " ".join(str(s) for s in sorted(a.gnss_status)))
                    i = gt_start(fixes, v[0][0]) if len(v[0]) else None
                    if i is None:
                        lines.append(name + "   waiting for a used fix with a heading (track) %s" % (
                            "at or after the VIO's start" if len(v[0]) else "and for the VIO's start"))
                    else:
                        g = from_start(fixes, i)
                        lines.append(gt_line(name, "GNSS", g, errors(g, v)))
            elif gt["kind"] == ODOMETRY:
                poses = gt["data"].copy()
                i = gt_start(poses, v[0][0]) if len(v[0]) else None
                if i is None:
                    lines.append("GT %s: waiting for its first pose at or after the VIO's start" % a.gt_topic)
                else:
                    g = from_start(poses, i)
                    lines.append(gt_line("GT", "GT", g, errors(g, v)))
            gt_path.set_data(*((g[1], g[2]) if g is not None else ([], [])))
            text.set_text("\n".join(lines))
            ax.relim()
            ax.autoscale_view()
            fig.canvas.draw_idle()
            fig.canvas.start_event_loop(a.period)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        plt.close("all")
        stop()


if __name__ == "__main__":
    main()
