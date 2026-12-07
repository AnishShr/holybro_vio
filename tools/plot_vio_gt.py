#!/usr/bin/env python3
"""Top view of a run's VIO camera path against its mocap GT camera path (runs with ground_truth:=mocap). Laptop side,
after copying the run back:
  source /opt/ros/jazzy/setup.bash
  ~/holybro_vio/tools/plot_vio_gt.py ~/holybro_vio/data/<run> ~/holybro_vio/data/<run>/vio_vs_gt.png
Reads <run>/bag; the topics are the run's own settings (<run>/holybro_vio.yaml: pose.topic, ground_truth.topic).
Both paths are in OpenVINS's world frame `global` and start at the same pose (gt_pose.py anchors the GT on the VIO's
first pose), so they are plotted as recorded, without any alignment. Saves the figure, then shows it."""
import argparse
import os

import matplotlib.pyplot as plt
import rosbag2_py
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

GT_STYLE = {"color": "#000000", "lw": 2.2, "label": "GT", "zorder": 1}
VIO_STYLE = {"color": "#E6B800", "lw": 0.9, "label": "OpenVINS", "zorder": 2}


def read_xy(bag, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    xy = {t: ([], []) for t in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        p = deserialize_message(data, Odometry).pose.pose.position
        xy[topic][0].append(p.x)
        xy[topic][1].append(p.y)
    return xy


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="the run's folder, e.g. ~/holybro_vio/data/teleop_with_mocap_gt")
    ap.add_argument("out", help="the figure to write, e.g. <run>/vio_vs_gt.png")
    a = ap.parse_args()
    run = os.path.abspath(os.path.expanduser(a.run))
    with open(os.path.join(run, "holybro_vio.yaml")) as f:
        cfg = yaml.safe_load(f)
    if "ground_truth" not in cfg:
        raise SystemExit(f"{run} is from before ground_truth:=mocap existed: no GT to plot")
    vio_topic, gt_topic = cfg["pose"]["topic"], cfg["ground_truth"]["topic"]
    xy = read_xy(os.path.join(run, "bag"), [vio_topic, gt_topic])
    for topic in (vio_topic, gt_topic):
        if not xy[topic][0]:
            raise SystemExit(f"no {topic} in {run}/bag" + (" (was it run with ground_truth:=mocap?)"
                                                             if topic == gt_topic else ""))

    fig, ax = plt.subplots(figsize=(7.5, 7))
    ax.plot(*xy[gt_topic], **GT_STYLE)
    ax.plot(*xy[vio_topic], **VIO_STYLE)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(os.path.basename(run), loc="left")
    ax.grid(color="#e6e6e6", lw=0.6)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=2, frameon=False)
    out = os.path.expanduser(a.out)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    print("saved", out)
    plt.show()


if __name__ == "__main__":
    main()
