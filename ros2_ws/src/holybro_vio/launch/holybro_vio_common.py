"""What holybro_vio's launch files share: the YAML (config:=, every key required), the DDS settings for every process
they start, the run folder, and the estimator (OpenVINS or LET-VINS), vio_pose, px4_gt (the GT: live always, replays
with ground_truth:=px4), gt_pose (replays with ground_truth:=mocap), gnss_fix or gnss_relay (gnss.launch.py) and bag
record actions (openvins.launch.py / letvins.launch.py live through live_run, replay.launch.py from a bag). Not a
launch file."""
import os
import shutil
import time

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import ExecuteProcess, LogInfo, SetEnvironmentVariable, Shutdown, UnsetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NUMBER = (int, float)
SCHEMA = {
    "dds": {"domain_id": int, "localhost_only": bool},
    "camera": {"namespace": str, "name": str, "parameters": dict},
    "openvins": {"camera": str, "template": str, "max_camera_queue": int, "publish_tf": bool},
    "letvins": {"camera": str, "template": str, "front_end": str, "let_device": str, "let_threads": int,
                "let_trt_fp16": bool, "let_trt_cache": str, "max_image_queue": int, "publish_tf": bool},
    "pose": {"topic": str, "period": NUMBER},
    "files": {"data_dir": str, "tmp_dir": str},
    "record": {"storage": str, "max_cache_size": int},
    "replay": {"start_delay": NUMBER, "end_wait": NUMBER, "clock": NUMBER, "gt_play_topic": str},
    "view": {"period": NUMBER},
    "ground_truth": {"topic": str, "mocap_topic": str, "max_rate": NUMBER, "frame": str, "xyz": list, "rpy": list,
                     "max_age": NUMBER},
    "px4_gt": {"source": str, "topic": str, "frame_id": str, "child_frame_id": str, "period": NUMBER},
    "gnss": {"topic": str, "source": str, "frame_id": str, "period": NUMBER},
    "um982": {"port": str, "baud": int, "reconnect": NUMBER, "send_on_start": list, "heading_offset": NUMBER,
              "heading_types": list, "max_age": NUMBER, "rtcm_udp_port": int},
}
GROUND_TRUTH = ("px4", "mocap", "none")  # replay.launch.py's ground_truth:= (live runs: always PX4's)
# The type of the recorded topic each ground_truth:= takes as its source (replay.launch.py gt_topic:=)
GT_TYPE = {"px4": "px4_msgs/msg/VehicleLocalPosition", "mocap": "geometry_msgs/msg/PoseStamped"}
VIO = ("openvins", "letvins")  # the vio:= launch arg (holybro_vio.launch.py, replay.launch.py): the YAML section too
LABEL = {"openvins": "OpenVINS", "letvins": "LET-VINS"}
STREAMS = {"stereo": ["infra1", "infra2"], "infra1": ["infra1"]}  # <vio>.camera -> the infrared streams it uses
# The estimator's IMU pose (vio_pose's input): OpenVINS's PoseWithCovarianceStamped, LET-VINS's Odometry (node
# let_vins_estimator, the name let_vins_node gives itself)
IMU_POSE = {"openvins": "/ov_msckf/poseimu", "letvins": "/let_vins_estimator/odometry"}
# The estimator's config folder in the run (<run_dir>/<vio>/) and the file in it that holds cam0's extrinsics
EXTRINSICS = {"openvins": "kalibr_imucam_chain.yaml", "letvins": "vins.yaml"}


def pose_topics(vio):
    """Recorded with pose.topic (record:=poses): /tf, /tf_static and the estimator's IMU pose"""
    return ["/tf", "/tf_static", IMU_POSE[vio]]


def installed(script):
    """Raises unless the package's script is installed: a new script is installed only by a build"""
    exe = os.path.join(get_package_prefix("holybro_vio"), "lib", "holybro_vio", script)
    if not os.access(exe, os.X_OK):
        raise RuntimeError("%s isn't installed or isn't executable: build on the Jetson again (README: The Jetson); "
                           "if it is there, chmod +x the script in scripts/" % exe)


def config_dir():
    return os.path.join(get_package_share_directory("holybro_vio"), "config")


def resolve(path):
    """A path from the YAML or a launch arg: a bare name is in this package's config folder"""
    path = os.path.expanduser(path)
    return path if os.sep in path else os.path.join(config_dir(), path)


def check(where, d, keys):
    if not isinstance(d, dict):
        raise RuntimeError("%s: expected a mapping" % where)
    missing, unknown = [k for k in keys if k not in d], [k for k in d if k not in keys]
    if missing or unknown:
        raise RuntimeError("%s: missing %s, unknown %s" % (where, missing, unknown))
    for k, t in keys.items():
        bad_bool = isinstance(d[k], bool) and t is not bool  # bool is an int in Python
        if bad_bool or not isinstance(d[k], t):
            raise RuntimeError("%s: %s is %r, not %s" % (where, k, d[k], getattr(t, "__name__", "a number")))


def load(context):
    """(path, settings) of config:=, checked against SCHEMA"""
    path = resolve(LaunchConfiguration("config").perform(context))
    if not os.path.isfile(path):
        raise RuntimeError("config %s not found" % path)
    with open(path) as f:
        cfg = yaml.safe_load(f)
    check(path, cfg, {k: dict for k in SCHEMA})
    for section, keys in SCHEMA.items():
        check("%s: %s" % (path, section), cfg[section], keys)
    for vio in VIO:
        if cfg[vio]["camera"] not in STREAMS:
            raise RuntimeError("%s: %s camera %s: stereo or infra1" % (path, vio, cfg[vio]["camera"]))
    lv = cfg["letvins"]
    if lv["front_end"] not in ("let", "klt") or lv["let_device"] not in ("cuda", "tensorrt", "cpu"):
        raise RuntimeError("%s: letvins front_end %s, let_device %s: front_end let or klt, let_device cuda, tensorrt "
                           "or cpu" % (path, lv["front_end"], lv["let_device"]))
    if not lv["let_trt_cache"]:
        raise RuntimeError("%s: letvins let_trt_cache: a folder (TensorRT's engine cache)" % path)
    if lv["let_threads"] < 0 or lv["max_image_queue"] < 0 or cfg["openvins"]["max_camera_queue"] < 0:
        raise RuntimeError("%s: letvins let_threads, max_image_queue and openvins max_camera_queue: 0 or more" % path)
    if cfg["pose"]["period"] <= 0:
        raise RuntimeError("%s: pose period must be > 0" % path)
    if not cfg["pose"]["topic"].startswith("/"):
        raise RuntimeError("%s: pose topic %s: an absolute topic name" % (path, cfg["pose"]["topic"]))
    replay = cfg["replay"]
    if replay["start_delay"] <= 0 or replay["end_wait"] < 0 or replay["clock"] <= 0:
        raise RuntimeError("%s: replay start_delay and clock must be > 0, end_wait >= 0" % path)
    if not replay["gt_play_topic"].startswith("/"):
        raise RuntimeError("%s: replay gt_play_topic %s: an absolute topic name" % (path, replay["gt_play_topic"]))
    if replay["gt_play_topic"] in (cfg["px4_gt"]["source"], cfg["ground_truth"]["mocap_topic"]):
        raise RuntimeError("%s: replay gt_play_topic %s: not a live GT topic (the replay's GT must not mix with a "
                           "live one)" % (path, replay["gt_play_topic"]))
    if cfg["view"]["period"] <= 0:
        raise RuntimeError("%s: view period must be > 0" % path)
    gt = cfg["ground_truth"]
    for k in ("xyz", "rpy"):
        if len(gt[k]) != 3 or not all(isinstance(v, NUMBER) and not isinstance(v, bool) for v in gt[k]):
            raise RuntimeError("%s: ground_truth %s is %r, not three numbers" % (path, k, gt[k]))
    for k in ("topic", "mocap_topic"):
        if not gt[k].startswith("/"):
            raise RuntimeError("%s: ground_truth %s %s: an absolute topic name" % (path, k, gt[k]))
    if gt["max_age"] <= 0 or gt["max_rate"] <= 0:
        raise RuntimeError("%s: ground_truth max_age and max_rate must be > 0" % path)
    px4 = cfg["px4_gt"]
    for k in ("source", "topic"):
        if not px4[k].startswith("/"):
            raise RuntimeError("%s: px4_gt %s %s: an absolute topic name" % (path, k, px4[k]))
    if px4["source"] == px4["topic"]:
        raise RuntimeError("%s: px4_gt source and topic are both %s" % (path, px4["topic"]))
    if px4["period"] <= 0:
        raise RuntimeError("%s: px4_gt period must be > 0" % path)
    gnss = cfg["gnss"]
    if not gnss["topic"].startswith("/"):
        raise RuntimeError("%s: gnss topic %s: an absolute topic name" % (path, gnss["topic"]))
    if gnss["source"] != "um982" and not gnss["source"].startswith("/"):
        raise RuntimeError("%s: gnss source %s: um982, or an absolute topic name" % (path, gnss["source"]))
    if gnss["source"] == gnss["topic"]:
        raise RuntimeError("%s: gnss source and topic are both %s: the source is another topic, republished on "
                           "topic" % (path, gnss["topic"]))
    if gnss["period"] <= 0:
        raise RuntimeError("%s: gnss period must be > 0" % path)
    um982 = cfg["um982"]
    if min(um982["baud"], um982["reconnect"], um982["max_age"]) <= 0:
        raise RuntimeError("%s: um982 baud, reconnect and max_age must be > 0" % path)
    if not 0 <= um982["rtcm_udp_port"] <= 65535:
        raise RuntimeError("%s: um982 rtcm_udp_port %d: 0 (none) .. 65535" % (path, um982["rtcm_udp_port"]))
    if not all(isinstance(c, str) and c.strip() for c in um982["send_on_start"]):
        raise RuntimeError("%s: um982 send_on_start is %r, not a list of commands ([] for none)"
                           % (path, um982["send_on_start"]))
    if not um982["heading_types"] or not all(isinstance(t, str) and t for t in um982["heading_types"]):
        raise RuntimeError("%s: um982 heading_types is %r, not a list of UNIHEADINGA types"
                           % (path, um982["heading_types"]))
    return path, cfg


def camera_prefix(cfg):
    """The driver's topic prefix: /<namespace>/<name> (realsense2_camera_node's topics are under its node name)"""
    parts = [p for p in cfg["camera"]["namespace"].strip("/").split("/") + [cfg["camera"]["name"]] if p]
    return "/" + "/".join(parts)


def dds(cfg, who):
    """Actions setting the DDS environment for every process started after them, and a log line: ROS_DOMAIN_ID, and
    dds.localhost_only as the sourced ROS 2 (ROS_DISTRO) reads it: Humble ROS_LOCALHOST_ONLY 1 / 0; Jazzy
    ROS_AUTOMATIC_DISCOVERY_RANGE LOCALHOST / SUBNET, with ROS_LOCALHOST_ONLY unset (deprecated there: 1 would
    override the range and warn)"""
    domain, local = str(cfg["dds"]["domain_id"]), cfg["dds"]["localhost_only"]
    if os.environ.get("ROS_DISTRO") == "humble":
        env, unset = [("ROS_LOCALHOST_ONLY", "1" if local else "0")], []
    else:
        env, unset = [("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST" if local else "SUBNET")], ["ROS_LOCALHOST_ONLY"]
    env = [("ROS_DOMAIN_ID", domain)] + env
    shell = "%sexport %s" % ("".join("unset %s; " % u for u in unset), " ".join("%s=%s" % kv for kv in env))
    return ([SetEnvironmentVariable(k, v) for k, v in env] + [UnsetEnvironmentVariable(u) for u in unset] +
            [LogInfo(msg="[%s] %s. To look at the topics from another shell: %s; ros2 daemon stop"
                         % (who, ", ".join("%s %s" % kv for kv in env), shell))])


def flag(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ("true", "false"):
        raise RuntimeError("%s:=%s: true or false" % (name, value))
    return value == "true"


def choice(context, name, values):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in values:
        raise RuntimeError("%s:=%s: one of %s" % (name, value, ", ".join(values)))
    return value


def run_folder(context, cfg, path, keep, default_name):
    """(run_dir, bag_dir) for run:= (empty: default_name): <data_dir>/<run> if the run is kept, else <tmp_dir>/<run>.
    Refuses a kept run whose bag exists; copies the YAML into a kept run's folder"""
    run = LaunchConfiguration("run").perform(context) or default_name
    if "/" in run or run in (".", ".."):
        raise RuntimeError("run:=%s: a folder name, not a path" % run)
    run_dir = os.path.join(os.path.expanduser(cfg["files"]["data_dir" if keep else "tmp_dir"]), run)
    bag_dir = os.path.join(run_dir, "bag")
    if keep and os.path.exists(bag_dir):
        raise RuntimeError("%s exists already: give another run:=" % bag_dir)
    os.makedirs(run_dir, exist_ok=True)
    if keep:
        shutil.copyfile(path, os.path.join(run_dir, os.path.basename(path)))  # the settings this run used
    return run_dir, bag_dir


def start_time():
    return time.strftime("%Y-%m-%d_%H-%M-%S")


def openvins(cfg, run_dir, source):
    """openvins_start.py, which writes <run_dir>/openvins/ from the template and the camera (source: live, or a bag
    folder holding the camera's topics), then becomes OpenVINS's node; its end ends the launch"""
    ov = cfg["openvins"]
    return Node(
        package="holybro_vio", executable="openvins_start.py", namespace="ov_msckf", name="run_subscribe_msckf",
        arguments=["--template", resolve(ov["template"]), "--run-dir", run_dir, "--camera", ov["camera"],
                   "--camera-prefix", camera_prefix(cfg), "--source", source],
        parameters=[{"publish_global_to_imu_tf": ov["publish_tf"], "publish_calibration_tf": ov["publish_tf"],
                     "max_camera_queue": ov["max_camera_queue"]}],
        output="screen", emulate_tty=True, on_exit=Shutdown(reason="OpenVINS has ended"))


def letvins(cfg, run_dir, source):
    """letvins_start.py, which writes <run_dir>/letvins/ from the template and the camera (source: live, or a bag
    folder holding the camera's topics), then becomes let_vins_node (node let_vins_estimator); its end ends the
    launch. The images reliable and the IMU best effort, as the driver publishes them (and a bag player replays them)"""
    lv = cfg["letvins"]
    return Node(
        package="holybro_vio", executable="letvins_start.py", name="let_vins_estimator",
        arguments=["--template", resolve(lv["template"]), "--run-dir", run_dir, "--camera", lv["camera"],
                   "--camera-prefix", camera_prefix(cfg), "--source", source, "--front-end", lv["front_end"],
                   "--let-device", lv["let_device"], "--let-threads", str(lv["let_threads"]),
                   "--let-trt-fp16", str(lv["let_trt_fp16"]).lower(), "--let-trt-cache", lv["let_trt_cache"]],
        parameters=[{"max_image_queue": lv["max_image_queue"], "publish_tf": lv["publish_tf"], "publish_path": False,
                     "imu_reliable": False, "image_reliable": True}],
        output="screen", emulate_tty=True, on_exit=Shutdown(reason="LET-VINS has ended"))


def estimator(cfg, vio, run_dir, source):
    """The estimator vio:= picks (OpenVINS or LET-VINS) on source (live or a bag folder)"""
    return (openvins if vio == "openvins" else letvins)(cfg, run_dir, source)


def vio_pose(cfg, run_dir, sim_time, vio, mocap_topic):
    """vio_pose.py: the camera pose from the estimator's IMU pose, /tf global -> camera_link, the status line.
    sim_time: its clock (for the delay) is /clock (a replay's bag player) instead of this computer's. mocap_topic (a
    replay with ground_truth:=mocap; else None): it publishes the camera pose only while that mocap pose is there (at
    most ground_truth.max_age old)"""
    pose, gt = cfg["pose"], cfg["ground_truth"]
    return Node(
        package="holybro_vio", executable="vio_pose.py", name="vio_pose",
        arguments=["--estimator", vio, "--imu-pose-topic", IMU_POSE[vio],
                   "--extrinsics", os.path.join(run_dir, vio, EXTRINSICS[vio]),
                   "--camera-info-topic", camera_prefix(cfg) + "/infra1/camera_info",  # cam0 is infra1, stereo or not
                   "--topic", pose["topic"], "--period", str(pose["period"]),
                   "--mocap-topic", mocap_topic or "none",
                   "--mocap-max-age", str(gt["max_age"])],
        parameters=[{"use_sim_time": sim_time}],
        output="screen", emulate_tty=True)


def gt_pose(cfg, sim_time, mocap_topic):
    """gt_pose.py (a replay with ground_truth:=mocap): the mocap's pose of the drone (on mocap_topic) as the camera's
    pose in global on ground_truth.topic, placed on the VIO's first camera pose. sim_time: as vio_pose's"""
    gt = cfg["ground_truth"]
    return Node(
        package="holybro_vio", executable="gt_pose.py", name="gt_pose",
        arguments=["--mocap-topic", mocap_topic, "--vio-topic", cfg["pose"]["topic"], "--topic", gt["topic"],
                   "--max-rate", str(gt["max_rate"]), "--frame", gt["frame"],
                   "--xyz"] + [repr(float(v)) for v in gt["xyz"]]
        + ["--rpy"] + [repr(float(v)) for v in gt["rpy"]]
        + ["--max-age", str(gt["max_age"]), "--period", str(cfg["pose"]["period"])],
        parameters=[{"use_sim_time": sim_time}],
        output="screen", emulate_tty=True)


def px4_gt(cfg, source, sim_time):
    """px4_gt.py (the GT: live always, on px4_gt.source; replays with ground_truth:=px4, on the played topic): PX4's
    VehicleLocalPosition as nav_msgs/Odometry on px4_gt.topic. sim_time: as vio_pose's (PX4's stamps are compared with
    the node's clock). Raises unless px4_msgs is built: nothing starts without the GT"""
    try:
        get_package_prefix("px4_msgs")
    except Exception:  # PackageNotFoundError
        raise RuntimeError("the GT (PX4's local position) needs px4_msgs (the submodule ros2_ws/src/px4_msgs), and it "
                           "isn't in this workspace: build it (README \"The Jetson\")")
    g = cfg["px4_gt"]
    return Node(
        package="holybro_vio", executable="px4_gt.py", name="px4_gt",
        arguments=["--source", source, "--topic", g["topic"], "--frame-id", g["frame_id"],
                   "--child-frame-id", g["child_frame_id"], "--period", str(g["period"])],
        parameters=[{"use_sim_time": sim_time}],
        output="screen", emulate_tty=True)


def gnss_fix(cfg):
    """gnss_fix.py (gnss.source um982): the UM982 on um982.port as gps_msgs/GPSFix on gnss.topic (RTCM from
    um982.rtcm_udp_port to the receiver). Raises unless the port exists: a run asked to have the GNSS doesn't start
    without it"""
    g, u = cfg["gnss"], cfg["um982"]
    port = os.path.expanduser(u["port"])
    if not os.path.exists(port):
        by_id = "/dev/serial/by-id"
        found = sorted(os.listdir(by_id)) if os.path.isdir(by_id) else []
        raise RuntimeError("um982.port %s not found (the receiver unplugged, or the YAML not set). %s has: %s"
                           % (port, by_id, ", ".join(found) or "nothing"))
    return Node(
        package="holybro_vio", executable="gnss_fix.py", name="gnss_fix",
        arguments=["--port", port, "--baud", str(u["baud"]), "--reconnect", str(u["reconnect"]),
                   "--send"] + [c.strip() for c in u["send_on_start"]]
        + ["--topic", g["topic"], "--frame-id", g["frame_id"],
           "--heading-offset=%r" % float(u["heading_offset"]),  # "=": a negative value isn't taken for an option
           "--heading-types"] + u["heading_types"]
        + ["--max-age", str(u["max_age"]), "--rtcm-udp-port", str(u["rtcm_udp_port"]), "--period", str(g["period"])],
        output="screen", emulate_tty=True)


def gnss_relay(cfg):
    """gnss_relay.py (gnss.source a topic): that topic (GPSFix, NavSatFix or PX4's SensorGps) republished as
    gps_msgs/GPSFix on gnss.topic"""
    g = cfg["gnss"]
    return Node(
        package="holybro_vio", executable="gnss_relay.py", name="gnss_relay",
        arguments=["--source", g["source"], "--topic", g["topic"], "--frame-id", g["frame_id"],
                   "--period", str(g["period"])],
        output="screen", emulate_tty=True)


def gt_sources(cfg):
    """What a live run's bag records for the GTs, as received (the sources a replay's ground_truth:= takes): PX4's
    local position, and the mocap's pose (only there while the laptop's mocap client publishes it, in the lab)"""
    return [cfg["px4_gt"]["source"], cfg["ground_truth"]["mocap_topic"]]


def gt_output(cfg, ground_truth):
    """The GT topic drawn and recorded for ground_truth:= (None with none): px4_gt.py's or gt_pose.py's"""
    return {"px4": cfg["px4_gt"]["topic"], "mocap": cfg["ground_truth"]["topic"]}.get(ground_truth)


def gt_view(cfg, ground_truth):
    """pose_view.py's arguments for the GT of ground_truth:= (--gt, and --gt-topic but with none)"""
    topic = gt_output(cfg, ground_truth)
    return ["--gt", ground_truth] + ([] if topic is None else ["--gt-topic", topic])


def input_topics(cfg, vio):
    """The camera topics the estimator uses (<vio>.camera): each stream's images and camera_info, then the IMU"""
    prefix = camera_prefix(cfg)
    streams = STREAMS[cfg[vio]["camera"]]
    return [prefix + "/%s/%s" % (s, kind) for s in streams for kind in ("image_rect_raw", "camera_info")] + \
        [prefix + "/imu"]


def bag_record(cfg, bag_dir, topics):
    """ros2 bag record of topics into bag_dir. Jazzy takes the topics after --topics (positional ones are deprecated
    there); Humble has no --topics"""
    listed = topics if os.environ.get("ROS_DISTRO") == "humble" else ["--topics"] + topics
    return ExecuteProcess(
        cmd=["ros2", "bag", "record", "-s", cfg["record"]["storage"], "--max-cache-size",
             str(cfg["record"]["max_cache_size"]), "-o", bag_dir] + listed,
        name="bag_record", output="screen")


LIVE_ARGS = [
    ("config", "holybro_vio.yaml", "the settings: a file name in holybro_vio's config folder, or a path"),
    ("run", "", "the run's name (its folder); empty: the start time, e.g. 2026-12-01_14-05-09"),
    ("record", "poses", "poses: a bag of the VIO poses in <files.data_dir>/<run>/bag | all: also the input (images, "
                        "camera_info, IMU) | none: no bag, nothing kept"),
    ("gnss", "false", "true: the bag also records gnss.topic, the GNSS's GPSFix (gnss.launch.py publishes it from "
                      "gnss.source; holybro_vio.launch.py gnss:=true starts it)"),
]
RECORD = ("poses", "all", "none")


def live_run(context, vio):
    """openvins.launch.py's and letvins.launch.py's actions (LIVE_ARGS): the estimator on the live camera, vio_pose,
    px4_gt (the GT: PX4's local position, always) and the bag"""
    path, cfg = load(context)
    record = choice(context, "record", RECORD)
    gnss = flag(context, "gnss")
    installed("%s_start.py" % vio)  # before the run's folder is made
    installed("px4_gt.py")
    gt = px4_gt(cfg, cfg["px4_gt"]["source"], sim_time=False)  # refuses without px4_msgs, before the folder is made
    keep = record != "none"
    run_dir, bag_dir = run_folder(context, cfg, path, keep, start_time())
    actions = dds(cfg, vio) + [LogInfo(msg="[%s] run %s, record %s, camera %s (%s), GT PX4's %s -> %s, gnss %s"
                                       % (vio, run_dir, record, camera_prefix(cfg), cfg[vio]["camera"],
                                          cfg["px4_gt"]["source"], cfg["px4_gt"]["topic"],
                                          "recorded (%s)" % cfg["gnss"]["topic"] if gnss and keep
                                          else "not recorded"))]
    actions.append(estimator(cfg, vio, run_dir, "live"))
    actions.append(vio_pose(cfg, run_dir, False, vio, None))
    actions.append(gt)
    if keep:
        topics = [cfg["pose"]["topic"]] + pose_topics(vio) + gt_sources(cfg)
        if record == "all":
            topics += input_topics(cfg, vio)
        if gnss:
            topics.append(cfg["gnss"]["topic"])
        actions.append(bag_record(cfg, bag_dir, topics))
    return actions
