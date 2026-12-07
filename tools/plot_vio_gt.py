#!/usr/bin/env python3
"""Top view of a run's VIO camera path against its mocap GT camera path (runs with ground_truth:=mocap), with the
position error, the time offset between the two and OpenVINS's rate above it. Laptop side, after copying the run back:
  source /opt/ros/jazzy/setup.bash
  ~/holybro_vio/tools/plot_vio_gt.py ~/holybro_vio/data/<run> ~/holybro_vio/data/<run>/vio_vs_gt.png
Reads <run>/bag; the topics are the run's own settings (<run>/holybro_vio.yaml: pose.topic, ground_truth.topic).
Both paths are in OpenVINS's world frame `global` and start at the same pose (gt_pose.py anchors the GT on the VIO's
first pose), so they are plotted as recorded, without any alignment.
- Time offset (GT stamp - VIO stamp for the same instant): the shift that best lines up the two paths' speeds (which
  don't depend on how the paths are turned). The VIO is stamped with the camera's capture time on the companion's
  clock, the GT with the time the laptop's mocap client received each pose on the laptop's clock: the offset is the
  clocks' difference plus the mocap's own delay.
- RMSE and max: |VIO - GT position| at each VIO camera pose, the GT interpolated at the VIO stamp + the offset; no
  spatial alignment (both start at the same pose).
- OpenVINS's rate: its poses per second on /ov_msckf/poseimu (all of them, also the camera poses held for missing
  mocap), from its first to its last.
Saves the figure, then shows it."""
import argparse
import os

import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

OPENVINS_POSE_TOPIC = "/ov_msckf/poseimu"  # OpenVINS's own output (its fixed name; the launches use it the same way)
OFFSETS = np.arange(-1.5, 1.5, 0.002)      # [s] time offsets tried
SPEED_GRID = 0.02                          # [s] the speeds are compared on this grid
GT_STYLE = {"color": "#000000", "lw": 2.2, "label": "GT", "zorder": 1}
VIO_STYLE = {"color": "#E6B800", "lw": 0.9, "label": "OpenVINS", "zorder": 2}


def read(bag, types):
    """{topic: array of rows [stamp, x, y, z]}"""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    rows = {t: [] for t in types}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        m = deserialize_message(data, types[topic])
        p = m.pose.pose.position
        rows[topic].append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z])
    return {t: np.array(r).reshape(-1, 4) for t, r in rows.items()}


def at(t_query, rows):
    """positions of rows [stamp, x, y, z] at t_query, linearly interpolated"""
    return np.stack([np.interp(t_query, rows[:, 0], rows[:, i]) for i in (1, 2, 3)], 1)


def speed(rows, grid):
    p = at(grid, rows)
    p = np.stack([np.convolve(p[:, i], np.ones(5) / 5, "same") for i in range(3)], 1)  # 0.1 s moving average
    return np.linalg.norm(np.gradient(p, grid, axis=0), axis=1)


def time_offset(vio, gt):
    """GT stamp - VIO stamp for the same instant [s]: the best correlation of the two speeds"""
    best = (-np.inf, None)
    for off in OFFSETS:
        lo, hi = max(vio[0, 0], gt[0, 0] - off) + 1.0, min(vio[-1, 0], gt[-1, 0] - off) - 1.0
        if hi - lo < 5.0:
            continue
        grid = np.arange(lo, hi, SPEED_GRID)
        shifted = gt.copy()
        shifted[:, 0] -= off
        r = np.corrcoef(speed(vio, grid), speed(shifted, grid))[0, 1]
        if r > best[0]:
            best = (r, off)
    if best[1] is None:
        raise SystemExit("VIO and GT overlap for less than 7 s: no time offset")
    return best[1]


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
    d = read(os.path.join(run, "bag"),
             {vio_topic: Odometry, gt_topic: Odometry, OPENVINS_POSE_TOPIC: PoseWithCovarianceStamped})
    for topic in d:
        if len(d[topic]) < 2:
            raise SystemExit(f"no {topic} in {run}/bag" + (" (was it run with ground_truth:=mocap?)"
                                                             if topic == gt_topic else ""))
    vio, gt, ov = d[vio_topic], d[gt_topic], d[OPENVINS_POSE_TOPIC]

    off = time_offset(vio, gt)
    t = vio[:, 0] + off
    inside = (t >= gt[0, 0]) & (t <= gt[-1, 0])
    err = np.linalg.norm(vio[inside, 1:] - at(t[inside], gt), axis=1)
    rmse, emax = np.sqrt(np.mean(err ** 2)), err.max()
    rate = (len(ov) - 1) / (ov[-1, 0] - ov[0, 0])
    stats = (f"RMSE {rmse:.3f} m   max error {emax:.3f} m   GT - VIO time offset {off * 1e3:+.0f} ms   "
             f"OpenVINS {rate:.1f} Hz")
    print(stats)

    fig, ax = plt.subplots(figsize=(7.5, 7))
    ax.plot(gt[:, 1], gt[:, 2], **GT_STYLE)
    ax.plot(vio[:, 1], vio[:, 2], **VIO_STYLE)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(os.path.basename(run), loc="left", pad=22)
    ax.text(0, 1.015, stats, transform=ax.transAxes, ha="left", va="bottom", fontsize=9, color="#333333")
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
