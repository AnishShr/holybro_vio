#!/usr/bin/env python3
"""Play a recorded run's camera topics for a replay, once the VIO listens: waits until each --wait-for topic has a
subscriber (the estimator's IMU and image subscriptions), then becomes `ros2 bag play` (os.execv), so the bag plays from
its first message and the launch sees the player's end. Stops instead if something else already publishes the topics
it will publish (the camera driver: a replay must run without it). Started by launch/replay.launch.py.

  replay_play.py --bag DIR --topics T [T ...] --wait-for T [T ...] [--remap OLD:=NEW ...] --rate R --clock HZ
                 --delay S [--dry-run] [--ros-args ...]

--bag       the recorded run's bag folder (record:=all)
--topics    what to play: the camera topics OpenVINS uses, /tf_static and the GT's source topic (not the run's own
            outputs: the replay makes new ones)
--wait-for  topics that must have a subscriber before the bag plays
--remap     OLD:=NEW: the bag's OLD is published as NEW (the GT's source as replay.gt_play_topic, so it doesn't mix
            with a live one: PX4's agent, a mocap client)
--rate      playback rate (0.5: half speed, OpenVINS gets twice the time per image)
--clock     /clock rate [Hz]: the bag's time, for vio_pose's delay
--delay     [s] after the subscribers are there, before the first message (discovery of the player's publishers)
--dry-run   print the play command, don't play
"""
import argparse
import os
import shutil
import sys
import time

NAME = "replay_play"


def log(msg, *args):
    sys.stderr.write(NAME + ": " + (msg % args if args else msg) + "\n")
    sys.stderr.flush()


def fail(msg, *args):
    log(msg, *args)
    sys.exit(1)


def wait_for_subscribers(topics, wait_for):
    """Returns once every wait_for topic has a subscriber; stops if one of topics (as published: remapped) already
    has a publisher"""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=sys.argv)  # the launch's --ros-args (node name); the rest is ignored
    node = rclpy.create_node(NAME)
    t0 = t_log = time.monotonic()
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            busy = [t for t in topics if t != "/tf_static" and node.count_publishers(t) > 0]
            if busy:
                fail("%s already published by something else (the camera driver?): stop it, a replay plays these "
                     "topics from the bag", ", ".join(busy))
            left = [t for t in wait_for if node.count_subscribers(t) == 0]
            if not left and time.monotonic() - t0 > 1.0:  # 1 s: time to discover a driver that is running
                break
            if time.monotonic() - t_log >= 5.0:
                t_log = time.monotonic()
                log("%.0f s, waiting for the VIO to subscribe to %s", t_log - t0, ", ".join(left) or "...")
    except (KeyboardInterrupt, ExternalShutdownException):
        fail("stopped before the bag played")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    log("the VIO listens after %.1f s", time.monotonic() - t0)


def main():
    argv = sys.argv[1:]
    cut = argv.index("--ros-args") if "--ros-args" in argv else len(argv)
    own = argv[:cut]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--bag", required=True)
    ap.add_argument("--topics", required=True, nargs="+")
    ap.add_argument("--wait-for", required=True, nargs="+")
    ap.add_argument("--remap", nargs="+", default=[], help="OLD:=NEW (none: nothing renamed)")
    ap.add_argument("--rate", required=True, type=float)
    ap.add_argument("--clock", required=True, type=float)
    ap.add_argument("--delay", required=True, type=float)
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(own)
    a.bag = os.path.abspath(os.path.expanduser(a.bag))
    if not os.path.isfile(os.path.join(a.bag, "metadata.yaml")):
        fail("--bag %s: no metadata.yaml (a bag that wasn't closed: ros2 bag reindex first)", a.bag)
    if a.rate <= 0 or a.clock <= 0 or a.delay <= 0:
        fail("--rate, --clock and --delay must be > 0")
    remap = dict(r.split(":=", 1) for r in a.remap if ":=" in r)
    if len(remap) != len(a.remap) or not set(remap) <= set(a.topics):
        fail("--remap %s: OLD:=NEW, each OLD one of --topics", " ".join(a.remap))
    ros2 = shutil.which("ros2")
    if ros2 is None:
        fail("ros2 not found: source the workspace")
    cmd = [ros2, "bag", "play", a.bag, "--rate", repr(a.rate), "--clock", repr(a.clock), "--delay", repr(a.delay),
           "--topics"] + a.topics + (["--remap"] + a.remap if a.remap else [])
    if a.dry_run:
        log("dry run, not playing: %s", " ".join(cmd))
        return
    wait_for_subscribers([remap.get(t, t) for t in a.topics], a.wait_for)
    log("playing at %gx: %s", a.rate, " ".join(cmd))
    sys.stdout.flush()
    os.execv(ros2, cmd)


if __name__ == "__main__":
    main()
