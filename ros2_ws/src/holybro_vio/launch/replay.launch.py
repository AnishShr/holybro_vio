"""OpenVINS (or LET-VINS, vio:=letvins) again on a recorded run (recorded with record:=all, by either estimator), with
today's settings, instead of the camera. On the Jetson, with the camera driver NOT running:

  ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1             # as fast as it was recorded
  ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 rate:=0.5   # half speed: twice the CPU time
  ros2 launch holybro_vio replay.launch.py bag:=... run:=hover_1_noise10 record:=none
  ros2 launch holybro_vio replay.launch.py bag:=... ground_truth:=mocap  # a run recorded with ground_truth:=mocap
  ros2 launch holybro_vio replay.launch.py bag:=... vio:=letvins          # LET-VINS on it (letvins/ in the run folder)
  ros2 launch holybro_vio replay.launch.py bag:=... view:=false           # no window (on the Jetson: its CPU time)

bag:= is the recorded run's folder or its bag/ folder. The replay is a run of its own: <data_dir>/<run> (default
<recorded run>_replay_<start time>) holds the YAML used, openvins/ (written from config/openvins/ now, so edits there
take effect; letvins/ from config/letvins/ with vio:=letvins) and bag/ (the replay's poses, as a live run's, plus the
estimator's feature clouds: OpenVINS's points_msckf and points_slam, LET-VINS's point_cloud).

What runs:
  ov_msckf/run_subscribe_msckf  scripts/openvins_start.py reads the camera's calibration (camera_info, /tf_static)
                                from the bag itself, writes <run_dir>/openvins/ and becomes OpenVINS's node, as live
  replay_play                   scripts/replay_play.py waits until OpenVINS subscribes to the IMU and the images, then
                                becomes `ros2 bag play` of the camera topics OpenVINS uses and /tf_static (rate:=,
                                /clock at replay.clock). When the bag has played, the launch ends replay.end_wait s
                                later (OpenVINS finishes the images it holds)
  vio_pose                      as live; its clock is /clock (the bag's time): its delay is in the bag's time
                                (real delay x rate), its Hz per second of the bag's time (15 if OpenVINS keeps up)
  pose_view                     view:=true (the default): scripts/pose_view.py, a window with the camera path as it is
                                estimated, seen from above (the GT's too with ground_truth:=mocap; both from zero
                                position and heading), redrawn every view.period s. Without a display it says so and
                                ends; closing it ends only it
  gt_pose                       with ground_truth:=mocap: as live, from the recorded run's mocap topic (played with
                                the camera's), placed on the replay's first VIO pose. The run must have been
                                recorded with ground_truth:=mocap and record:=all (only that keeps the mocap's pose)
  bag_record                    unless record:=none: the poses as a live run's bag (pose.topic, /tf, /tf_static,
                                /ov_msckf/poseimu; + the GT with ground_truth:=mocap), and
                                /ov_msckf/points_msckf and points_slam: the features of each update (OpenVINS
                                publishes them only when something subscribes)
OpenVINS uses the images' and IMU's own stamps, so the estimate doesn't depend on the rate; only how much CPU time it
gets per image does (images dropped with max_camera_queue, the IMU queue).
With vio:=letvins: let_vins_estimator (scripts/letvins_start.py, the same way from the bag, then let_vins_node) instead
of run_subscribe_msckf; the player waits until it subscribes (after LET-NET2's warm-up); the same holds for its stamps,
with letvins.max_image_queue.
"""
import os
import sys

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import holybro_vio_common as common  # noqa: E402 (this folder's)

ARGS = [
    ("config", "holybro_vio.yaml", "the settings: a file name in holybro_vio's config folder, or a path"),
    ("bag", None, "the recorded run (record:=all): its folder, e.g. ~/holybro_vio/data/hover_1, or its bag/ folder"),
    ("vio", "openvins", "openvins: OpenVINS | letvins: LET-VINS (the YAML's section of the same name)"),
    ("run", "", "the replay's name (its folder); empty: <recorded run>_replay_<start time>"),
    ("record", "poses", "poses: a bag of the replay's poses and feature clouds in <files.data_dir>/<run>/bag | none: "
                        "no bag, nothing kept"),
    ("rate", "1.0", "playback rate: 1.0 as recorded, 0.5 half speed"),
    ("ground_truth", "none", "none | mocap: the recorded mocap pose as the GT camera pose, started at the replay's "
                             "first VIO pose (the run must have it: recorded with ground_truth:=mocap record:=all)"),
    ("view", "true", "true: a window with the camera path as it is estimated (scripts/pose_view.py; needs a display) "
                     "| false: none"),
]
RECORD = ("poses", "none")
# The estimator's features of each update (OpenVINS publishes them only when something subscribes)
FEATURE_TOPICS = {"openvins": ["/ov_msckf/points_msckf", "/ov_msckf/points_slam"],
                  "letvins": ["/let_vins_estimator/point_cloud"]}


def source_bag(context):
    """(the bag folder, the recorded run's name) from bag:="""
    path = os.path.abspath(os.path.expanduser(LaunchConfiguration("bag").perform(context)))
    for bag in (path, os.path.join(path, "bag")):
        if os.path.isfile(os.path.join(bag, "metadata.yaml")):
            break
    else:
        raise RuntimeError("bag:=%s: neither it nor its bag/ has a metadata.yaml (a bag that wasn't closed: "
                           "ros2 bag reindex first)" % path)
    name = os.path.basename(os.path.dirname(bag) if os.path.basename(bag) == "bag" else bag)
    return bag, name


def bag_topics(bag):
    """The topics a bag holds, from its metadata.yaml"""
    with open(os.path.join(bag, "metadata.yaml")) as f:
        info = yaml.safe_load(f)["rosbag2_bagfile_information"]
    return {t["topic_metadata"]["name"] for t in info["topics_with_message_count"] if t["message_count"] > 0}


def setup(context):
    path, cfg = common.load(context)
    vio = common.choice(context, "vio", common.VIO)
    bag, recorded = source_bag(context)
    record = common.choice(context, "record", RECORD)
    ground_truth = common.choice(context, "ground_truth", common.GROUND_TRUTH)
    mocap_topic = cfg["ground_truth"]["mocap_topic"]
    if ground_truth == "mocap" and mocap_topic not in bag_topics(bag):
        raise RuntimeError("ground_truth:=mocap: the bag %s has no %s (ground_truth.mocap_topic): was the run "
                           "recorded with ground_truth:=mocap record:=all?" % (bag, mocap_topic))
    try:
        rate = float(LaunchConfiguration("rate").perform(context))
    except ValueError:
        rate = 0.0
    if rate <= 0:
        raise RuntimeError("rate:=%s: a number > 0" % LaunchConfiguration("rate").perform(context))
    keep = record != "none"
    view = common.flag(context, "view")
    common.installed("replay_play.py")  # before anything starts
    if view:
        common.installed("pose_view.py")
    common.installed("%s_start.py" % vio)
    if ground_truth == "mocap":
        common.installed("gt_pose.py")
    # run_folder refuses a kept run whose bag exists, so the recorded run itself can't be the replay's
    run_dir, bag_dir = common.run_folder(context, cfg, path, keep, "%s_replay_%s" % (recorded, common.start_time()))

    replay = cfg["replay"]
    camera_topics = common.input_topics(cfg, vio)
    images_imu = [t for t in camera_topics if not t.endswith("camera_info")]
    played = camera_topics + ["/tf_static"] + ([mocap_topic] if ground_truth == "mocap" else [])
    player = Node(
        package="holybro_vio", executable="replay_play.py", name="replay_play",
        arguments=["--bag", bag, "--topics"] + played + ["--wait-for"] + images_imu
        + ["--rate", repr(rate), "--clock", str(replay["clock"]), "--delay", str(replay["start_delay"])],
        output="screen", emulate_tty=True)

    actions = common.dds(cfg, "replay") + [LogInfo(msg="[replay] %s at %gx through %s -> run %s, record %s, camera %s "
                                                       "(%s), ground truth %s, view %s"
                                                       % (bag, rate, common.LABEL[vio], run_dir, record,
                                                          common.camera_prefix(cfg), cfg[vio]["camera"],
                                                          ground_truth, view))]
    actions.append(common.estimator(cfg, vio, run_dir, bag))
    actions.append(common.vio_pose(cfg, run_dir, True, ground_truth, vio))
    if view:  # before the player, so the window has the path from its first pose
        actions.append(Node(
            package="holybro_vio", executable="pose_view.py", name="pose_view",
            arguments=["--topic", cfg["pose"]["topic"],
                       "--gt-topic", cfg["ground_truth"]["topic"] if ground_truth == "mocap" else "none",
                       "--label", common.LABEL[vio], "--title", os.path.basename(run_dir),
                       "--period", str(cfg["view"]["period"]),
                       "--gnss-status"] + [str(s) for s in cfg["view"]["gnss_status"]],
            output="screen", emulate_tty=True))
    if ground_truth == "mocap":
        actions.append(common.gt_pose(cfg, sim_time=True))
    actions.append(player)
    actions.append(RegisterEventHandler(OnProcessExit(target_action=player, on_exit=[
        LogInfo(msg="[replay] the player has ended; the launch ends in %g s" % replay["end_wait"]),
        TimerAction(period=float(replay["end_wait"]), actions=[Shutdown(reason="the replay has ended")])])))
    if keep:
        actions.append(common.bag_record(cfg, bag_dir, [cfg["pose"]["topic"]] + common.pose_topics(vio)
                                         + FEATURE_TOPICS[vio] + common.gt_topics(cfg, ground_truth, raw=False)))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, description=t) if d is None else
                              DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
                             + [OpaqueFunction(function=setup)])
