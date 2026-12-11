#!/usr/bin/env python3
"""A window with the VIO's camera path as it is estimated: the top view (x, y) and the height (z) over time, of
--topic (nav_msgs/Odometry, vio_pose.py's, in "global"), and of the GT's (--gt-topic, gt_pose.py's) when given.
Above them one line: the pose rate, the time, the camera's position, its distance from the first pose, the path
length, and with a GT the distance VIO - GT (the newest of each: rough while moving).

Times are the messages' stamps from the VIO's first pose (in a replay: the bag's time, whatever the rate), and the
rate is VIO poses per second of that time. Colours as tools/plot_vio_gt.py: GT thick black, the VIO thin yellow.

Needs a display: without one (no $DISPLAY, e.g. over ssh) it says so and ends, and the launch goes on. Closing the
window ends it too. Writes no files. Started by launch/replay.launch.py (view:=true); also runs alone, e.g. on the
laptop (Jazzy) for a live run, in a shell with the drone's DDS settings (README "DDS"):

  pose_view.py --topic /holybro_vio/camera_pose --gt-topic none --label OpenVINS --title hover_1 --period 0.2
"""
import argparse
import math
import os
import sys
import threading

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import QoSProfile
from rclpy.utilities import remove_ros_args

NAME = "pose_view"
GT_STYLE = {"color": "#000000", "lw": 2.2, "zorder": 1}
VIO_STYLE = {"color": "#E6B800", "lw": 0.9, "zorder": 2}
RATE_WINDOW = 2.0  # [s] of the stamps: the pose rate is counted over the newest poses in it


def say(msg, *args):
    sys.stdout.write("[%s] %s\n" % (NAME, msg % args if args else msg))
    sys.stdout.flush()


class Track:
    """Stamps [s] and positions of one Odometry topic, filled by the ROS thread, copied by the window's"""

    def __init__(self):
        self.lock = threading.Lock()
        self.t, self.x, self.y, self.z = [], [], [], []

    def add(self, msg):
        p = msg.pose.pose.position
        with self.lock:
            self.t.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            self.x.append(p.x)
            self.y.append(p.y)
            self.z.append(p.z)

    def copy(self):
        with self.lock:
            return list(self.t), list(self.x), list(self.y), list(self.z)


def status(label, vio, gt):
    """The line above the plots"""
    t, x, y, z = vio
    if not t:
        return "%s: waiting for its first pose" % label
    n = len(t)
    recent = sum(1 for s in t if s > t[-1] - RATE_WINDOW)
    rate = (recent - 1) / (t[-1] - t[n - recent]) if recent > 1 and t[-1] > t[n - recent] else 0.0
    path = sum(math.dist((x[i], y[i], z[i]), (x[i - 1], y[i - 1], z[i - 1])) for i in range(1, n))
    line = "%s %.1f Hz   t %.1f s   camera (%.2f, %.2f, %.2f) m   from start %.2f m   path %.1f m" % (
        label, rate, t[-1] - t[0], x[-1], y[-1], z[-1], math.dist((x[-1], y[-1], z[-1]), (x[0], y[0], z[0])), path)
    if gt is not None and gt[0]:
        line += "   VIO - GT %.2f m" % math.dist((x[-1], y[-1], z[-1]), (gt[1][-1], gt[2][-1], gt[3][-1]))
    return line


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--topic", required=True, help="the VIO camera pose (Odometry, vio_pose.py's)")
    ap.add_argument("--gt-topic", required=True, help="the GT camera pose (Odometry, gt_pose.py's), or none")
    ap.add_argument("--label", required=True, help="the estimator's name, in the legend and the line")
    ap.add_argument("--title", required=True, help="the window's title (the run's name)")
    ap.add_argument("--period", required=True, type=float, help="redraw period [s]")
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
    vio, gt = Track(), (Track() if a.gt_topic != "none" else None)
    node.create_subscription(Odometry, a.topic, vio.add, QoSProfile(depth=100))
    if gt is not None:
        node.create_subscription(Odometry, a.gt_topic, gt.add, QoSProfile(depth=100))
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
        rclpy.try_shutdown()
        spinner.join()
        executor.shutdown()
        node.destroy_node()

    try:
        fig, (top, side) = plt.subplots(1, 2, figsize=(12, 5.5), gridspec_kw={"width_ratios": [3, 2]})
    except Exception as e:  # e.g. Tk's TclError: the display is there but refuses this user
        say("can't open a window on %s: %s", os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"), e)
        stop()
        return
    fig.canvas.manager.set_window_title("%s: %s" % (a.title, a.label))
    lines = {}
    for name, style, track in (("GT", GT_STYLE, gt), (a.label, VIO_STYLE, vio)):
        if track is None:
            continue
        lines[name] = (top.plot([], [], label=name, **style)[0], side.plot([], [], label=name, **style)[0], track)
    start, = top.plot([], [], "o", color="#666666", ms=5, zorder=3, label="start")
    now, = top.plot([], [], "o", color=VIO_STYLE["color"], mec="#000000", ms=8, zorder=4)
    for ax, xl, yl in ((top, "x [m]", "y [m]"), (side, "t [s]", "z [m]")):
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.grid(color="#e6e6e6", lw=0.6)
    top.set_aspect("equal", adjustable="datalim")
    top.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3, frameon=False)
    text = fig.text(0.01, 0.97, "", ha="left", va="top", fontsize=10, color="#333333")
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    plt.show(block=False)  # once: plt.pause would raise the window at every redraw
    say("window open: %s%s (close it to end me)", a.topic, "" if gt is None else " and " + a.gt_topic)

    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            v = vio.copy()
            g = gt.copy() if gt is not None else None
            t0 = v[0][0] if v[0] else (g[0][0] if g and g[0] else 0.0)
            for top_line, side_line, track in lines.values():
                t, x, y, z = v if track is vio else g
                top_line.set_data(x, y)
                side_line.set_data([s - t0 for s in t], z)
            if v[0]:
                start.set_data([v[1][0]], [v[2][0]])
                now.set_data([v[1][-1]], [v[2][-1]])
            text.set_text(status(a.label, v, g))
            for ax in (top, side):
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
