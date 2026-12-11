"""OpenVINS (or LET-VINS, vio:=letvins) again on a recorded run (recorded with record:=all, by either estimator), with
today's settings, instead of the camera, with a GT from the same bag. On the Jetson, with the camera driver NOT
running:

  ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/flight_1            # GT: PX4's, as recorded live
  ros2 launch holybro_vio replay.launch.py bag:=... rate:=0.5          # half speed: twice the CPU time
  ros2 launch holybro_vio replay.launch.py bag:=... run:=flight_1_noise10 record:=none
  ros2 launch holybro_vio replay.launch.py bag:=... ground_truth:=mocap                # the mocap's pose in the bag
  ros2 launch holybro_vio replay.launch.py bag:=... ground_truth:=mocap gt_topic:=/vrpn_mocap/other/pose
  ros2 launch holybro_vio replay.launch.py bag:=... gt_topic:=/fmu/out/vehicle_local_position   # another PX4 topic
  ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 ground_truth:=none  # a bag without a GT
  ros2 launch holybro_vio replay.launch.py bag:=... vio:=letvins       # LET-VINS on it (letvins/ in the run folder)
  ros2 launch holybro_vio replay.launch.py bag:=... view:=false        # no window (on the Jetson: its CPU time)

bag:= is the recorded run's folder or its bag/ folder. The replay is a run of its own: <data_dir>/<run> (default
<recorded run>_replay_<start time>) holds the YAML used, openvins/ (written from config/openvins/ now, so edits there
take effect; letvins/ from config/letvins/ with vio:=letvins) and bag/ (the replay's poses, as a live run's, the GT,
plus the estimator's feature clouds: OpenVINS's points_msckf and points_slam, LET-VINS's point_cloud).

The GT (ground_truth:=, gt_topic:=): a topic of the bag, played with the camera's.
  px4    (the default) px4_msgs/VehicleLocalPosition, PX4's local position: gt_topic default px4_gt.source, which
         every live run records
  mocap  geometry_msgs/PoseStamped, the mocap's pose of the drone: gt_topic default ground_truth.mocap_topic, which a
         live run records while the laptop's mocap client publishes it (the lab)
  none   no GT
gt_topic:= takes another topic of the bag instead; the launch refuses one that isn't in the bag or isn't of that
type (and lists the bag's topics that are). The player publishes it as replay.gt_play_topic, so the replay's GT never
mixes with a live one (PX4's agent, a mocap client running while the Jetson replays).

What runs:
  ov_msckf/run_subscribe_msckf  scripts/openvins_start.py reads the camera's calibration (camera_info, /tf_static)
                                from the bag itself, writes <run_dir>/openvins/ and becomes OpenVINS's node, as live
  replay_play                   scripts/replay_play.py waits until OpenVINS subscribes to the IMU and the images, then
                                becomes `ros2 bag play` of the camera topics OpenVINS uses, /tf_static and the GT's
                                topic (rate:=, /clock at replay.clock). When the bag has played, the launch ends
                                replay.end_wait s later (OpenVINS finishes the images it holds)
  vio_pose                      as live; its clock is /clock (the bag's time): its delay is in the bag's time
                                (real delay x rate), its Hz per second of the bag's time (15 if OpenVINS keeps up).
                                With ground_truth:=mocap it publishes the camera pose only while the mocap is there
  px4_gt                        ground_truth:=px4: scripts/px4_gt.py on the played topic, as live (px4_gt.topic)
  gt_pose                       ground_truth:=mocap: scripts/gt_pose.py, the mocap's pose as the camera's pose in
                                global, placed on the replay's first VIO pose (ground_truth.topic)
  pose_view                     view:=true (the default): scripts/pose_view.py, a window with the camera path as it is
                                estimated, seen from above, and the GT's, both from zero position and heading, redrawn
                                every view.period s. Without a display it says so and ends; closing it ends only it
  bag_record                    unless record:=none: the poses as a live run's bag (pose.topic, /tf, /tf_static,
                                /ov_msckf/poseimu), the GT (px4_gt.topic or ground_truth.topic), and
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
    ("ground_truth", "px4", "the GT, from a topic of the bag: px4 (px4_msgs/VehicleLocalPosition, PX4's local "
                            "position, which live runs record) | mocap (geometry_msgs/PoseStamped, the mocap's pose, "
                            "as the camera's pose placed on the replay's first VIO pose) | none"),
    ("gt_topic", "", "the bag's topic the GT comes from, of ground_truth's type; empty: px4_gt.source (px4) or "
                     "ground_truth.mocap_topic (mocap)"),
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
    """{topic: type} of the topics a bag holds messages of, from its metadata.yaml"""
    with open(os.path.join(bag, "metadata.yaml")) as f:
        info = yaml.safe_load(f)["rosbag2_bagfile_information"]
    return {t["topic_metadata"]["name"]: t["topic_metadata"]["type"] for t in info["topics_with_message_count"]
            if t["message_count"] > 0}


def gt_source(context, cfg, bag, ground_truth):
    """The bag's topic the GT comes from (None with ground_truth:=none): gt_topic:=, or the YAML's for the kind.
    Raises unless the bag holds it with the kind's type"""
    if ground_truth == "none":
        if LaunchConfiguration("gt_topic").perform(context):
            raise RuntimeError("gt_topic:= goes with ground_truth:=px4 or mocap")
        return None
    topic = LaunchConfiguration("gt_topic").perform(context) or \
        {"px4": cfg["px4_gt"]["source"], "mocap": cfg["ground_truth"]["mocap_topic"]}[ground_truth]
    want, topics = common.GT_TYPE[ground_truth], bag_topics(bag)
    if topics.get(topic) != want:
        same = sorted(t for t, kind in topics.items() if kind == want)
        raise RuntimeError("ground_truth:=%s: the bag %s %s; its %s topics: %s. Give one with gt_topic:=, another "
                           "ground_truth:=, or ground_truth:=none"
                           % (ground_truth, bag, "has no %s" % topic if topic not in topics
                              else "has %s as %s, not %s" % (topic, topics[topic], want),
                              want, ", ".join(same) or "none"))
    return topic


def setup(context):
    path, cfg = common.load(context)
    vio = common.choice(context, "vio", common.VIO)
    bag, recorded = source_bag(context)
    record = common.choice(context, "record", RECORD)
    ground_truth = common.choice(context, "ground_truth", common.GROUND_TRUTH)
    gt_topic = gt_source(context, cfg, bag, ground_truth)
    gt_play = cfg["replay"]["gt_play_topic"]  # the name the player gives it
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
    if ground_truth != "none":
        common.installed({"px4": "px4_gt.py", "mocap": "gt_pose.py"}[ground_truth])
    gt_node = {"px4": lambda: common.px4_gt(cfg, gt_play, sim_time=True),  # px4_gt refuses without px4_msgs
               "mocap": lambda: common.gt_pose(cfg, True, gt_play)}.get(ground_truth, lambda: None)()
    # run_folder refuses a kept run whose bag exists, so the recorded run itself can't be the replay's
    run_dir, bag_dir = common.run_folder(context, cfg, path, keep, "%s_replay_%s" % (recorded, common.start_time()))

    replay = cfg["replay"]
    camera_topics = common.input_topics(cfg, vio)
    images_imu = [t for t in camera_topics if not t.endswith("camera_info")]
    played = camera_topics + ["/tf_static"] + ([gt_topic] if gt_topic else [])
    player = Node(
        package="holybro_vio", executable="replay_play.py", name="replay_play",
        arguments=["--bag", bag, "--topics"] + played + ["--wait-for"] + images_imu
        + (["--remap", "%s:=%s" % (gt_topic, gt_play)] if gt_topic else [])
        + ["--rate", repr(rate), "--clock", str(replay["clock"]), "--delay", str(replay["start_delay"])],
        output="screen", emulate_tty=True)

    actions = common.dds(cfg, "replay") + [LogInfo(msg="[replay] %s at %gx through %s -> run %s, record %s, camera %s "
                                                       "(%s), GT %s, view %s"
                                                       % (bag, rate, common.LABEL[vio], run_dir, record,
                                                          common.camera_prefix(cfg), cfg[vio]["camera"],
                                                          "none" if gt_topic is None else "%s from the bag's %s "
                                                          "(played as %s)" % (ground_truth, gt_topic, gt_play),
                                                          view))]
    actions.append(common.estimator(cfg, vio, run_dir, bag))
    actions.append(common.vio_pose(cfg, run_dir, True, vio, gt_play if ground_truth == "mocap" else None))
    if view:  # before the player, so the window has the path from its first pose
        actions.append(Node(
            package="holybro_vio", executable="pose_view.py", name="pose_view",
            arguments=["--topic", cfg["pose"]["topic"]] + common.gt_view(cfg, ground_truth)
            + ["--label", common.LABEL[vio], "--title", os.path.basename(run_dir),
               "--period", str(cfg["view"]["period"])],
            output="screen", emulate_tty=True))
    if gt_node is not None:
        actions.append(gt_node)
    actions.append(player)
    actions.append(RegisterEventHandler(OnProcessExit(target_action=player, on_exit=[
        LogInfo(msg="[replay] the player has ended; the launch ends in %g s" % replay["end_wait"]),
        TimerAction(period=float(replay["end_wait"]), actions=[Shutdown(reason="the replay has ended")])])))
    if keep:
        gt_out = common.gt_output(cfg, ground_truth)
        actions.append(common.bag_record(cfg, bag_dir, [cfg["pose"]["topic"]] + common.pose_topics(vio)
                                         + FEATURE_TOPICS[vio] + ([gt_out] if gt_out else [])))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, description=t) if d is None else
                              DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in ARGS]
                             + [OpaqueFunction(function=setup)])
