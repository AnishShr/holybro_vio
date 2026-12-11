"""What holybro_vio's launch files share: the YAML (config:=, every key required), the DDS settings for every process
they start, the run folder, and the estimator (OpenVINS or LET-VINS), vio_pose, gt_pose (ground_truth:=mocap),
gnss_fix (gnss.launch.py) and bag record actions (openvins.launch.py / letvins.launch.py live through live_run,
replay.launch.py from a bag). Not a launch file."""
import os
import shutil
import time

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import ExecuteProcess, LogInfo, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NUMBER = (int, float)
SCHEMA = {
    "dds": {"domain_id": int, "localhost_only": bool},
    "camera": {"namespace": str, "name": str, "parameters": dict},
    "openvins": {"camera": str, "template": str, "max_camera_queue": int, "publish_tf": bool},
    "letvins": {"camera": str, "template": str, "front_end": str, "let_device": str, "let_threads": int,
                "max_image_queue": int, "publish_tf": bool},
    "pose": {"topic": str, "period": NUMBER},
    "files": {"data_dir": str, "tmp_dir": str},
    "record": {"storage": str, "max_cache_size": int},
    "replay": {"start_delay": NUMBER, "end_wait": NUMBER, "clock": NUMBER},
    "view": {"period": NUMBER, "gnss_status": list},
    "ground_truth": {"topic": str, "mocap_topic": str, "max_rate": NUMBER, "frame": str, "xyz": list, "rpy": list,
                     "max_age": NUMBER},
    "gnss": {"topic": str, "frame_id": str, "port": str, "baud": int, "reconnect": NUMBER, "send_on_start": list,
             "heading_offset": NUMBER, "heading_types": list, "max_age": NUMBER, "rtcm_udp_port": int,
             "period": NUMBER},
}
GROUND_TRUTH = ("none", "mocap")  # the ground_truth:= launch arg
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
    if lv["front_end"] not in ("let", "klt") or lv["let_device"] not in ("cuda", "cpu"):
        raise RuntimeError("%s: letvins front_end %s, let_device %s: front_end let or klt, let_device cuda or cpu"
                           % (path, lv["front_end"], lv["let_device"]))
    if lv["let_threads"] < 0 or lv["max_image_queue"] < 0 or cfg["openvins"]["max_camera_queue"] < 0:
        raise RuntimeError("%s: letvins let_threads, max_image_queue and openvins max_camera_queue: 0 or more" % path)
    if cfg["pose"]["period"] <= 0:
        raise RuntimeError("%s: pose period must be > 0" % path)
    if not cfg["pose"]["topic"].startswith("/"):
        raise RuntimeError("%s: pose topic %s: an absolute topic name" % (path, cfg["pose"]["topic"]))
    replay = cfg["replay"]
    if replay["start_delay"] <= 0 or replay["end_wait"] < 0 or replay["clock"] <= 0:
        raise RuntimeError("%s: replay start_delay and clock must be > 0, end_wait >= 0" % path)
    view = cfg["view"]
    if view["period"] <= 0 or not view["gnss_status"] or not all(
            isinstance(s, int) and not isinstance(s, bool) for s in view["gnss_status"]):
        raise RuntimeError("%s: view period must be > 0, gnss_status a list of integers" % path)
    gt = cfg["ground_truth"]
    for k in ("xyz", "rpy"):
        if len(gt[k]) != 3 or not all(isinstance(v, NUMBER) and not isinstance(v, bool) for v in gt[k]):
            raise RuntimeError("%s: ground_truth %s is %r, not three numbers" % (path, k, gt[k]))
    for k in ("topic", "mocap_topic"):
        if not gt[k].startswith("/"):
            raise RuntimeError("%s: ground_truth %s %s: an absolute topic name" % (path, k, gt[k]))
    if gt["max_age"] <= 0 or gt["max_rate"] <= 0:
        raise RuntimeError("%s: ground_truth max_age and max_rate must be > 0" % path)
    gnss = cfg["gnss"]
    if not gnss["topic"].startswith("/"):
        raise RuntimeError("%s: gnss topic %s: an absolute topic name" % (path, gnss["topic"]))
    if min(gnss["baud"], gnss["reconnect"], gnss["max_age"], gnss["period"]) <= 0:
        raise RuntimeError("%s: gnss baud, reconnect, max_age and period must be > 0" % path)
    if not 0 <= gnss["rtcm_udp_port"] <= 65535:
        raise RuntimeError("%s: gnss rtcm_udp_port %d: 0 (none) .. 65535" % (path, gnss["rtcm_udp_port"]))
    if not all(isinstance(c, str) and c.strip() for c in gnss["send_on_start"]):
        raise RuntimeError("%s: gnss send_on_start is %r, not a list of commands ([] for none)"
                           % (path, gnss["send_on_start"]))
    if not gnss["heading_types"] or not all(isinstance(t, str) and t for t in gnss["heading_types"]):
        raise RuntimeError("%s: gnss heading_types is %r, not a list of UNIHEADINGA types"
                           % (path, gnss["heading_types"]))
    return path, cfg


def camera_prefix(cfg):
    """The driver's topic prefix: /<namespace>/<name> (realsense2_camera_node's topics are under its node name)"""
    parts = [p for p in cfg["camera"]["namespace"].strip("/").split("/") + [cfg["camera"]["name"]] if p]
    return "/" + "/".join(parts)


def dds(cfg, who):
    """Actions setting ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY for every process started after them, and a log line"""
    domain, local = str(cfg["dds"]["domain_id"]), "1" if cfg["dds"]["localhost_only"] else "0"
    return [SetEnvironmentVariable("ROS_DOMAIN_ID", domain), SetEnvironmentVariable("ROS_LOCALHOST_ONLY", local),
            LogInfo(msg="[%s] ROS_DOMAIN_ID %s, ROS_LOCALHOST_ONLY %s. To look at the topics from another shell: "
                        "export ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s; ros2 daemon stop"
                        % (who, domain, local, domain, local))]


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
                   "--let-device", lv["let_device"], "--let-threads", str(lv["let_threads"])],
        parameters=[{"max_image_queue": lv["max_image_queue"], "publish_tf": lv["publish_tf"], "publish_path": False,
                     "imu_reliable": False, "image_reliable": True}],
        output="screen", emulate_tty=True, on_exit=Shutdown(reason="LET-VINS has ended"))


def estimator(cfg, vio, run_dir, source):
    """The estimator vio:= picks (OpenVINS or LET-VINS) on source (live or a bag folder)"""
    return (openvins if vio == "openvins" else letvins)(cfg, run_dir, source)


def vio_pose(cfg, run_dir, sim_time, ground_truth, vio):
    """vio_pose.py: the camera pose from the estimator's IMU pose, /tf global -> camera_link, the status line.
    sim_time: its clock (for the delay) is /clock (a replay's bag player) instead of this computer's. ground_truth
    mocap: it publishes the camera pose only while the mocap is there (a pose at most ground_truth.max_age old)"""
    pose, gt = cfg["pose"], cfg["ground_truth"]
    return Node(
        package="holybro_vio", executable="vio_pose.py", name="vio_pose",
        arguments=["--estimator", vio, "--imu-pose-topic", IMU_POSE[vio],
                   "--extrinsics", os.path.join(run_dir, vio, EXTRINSICS[vio]),
                   "--camera-info-topic", camera_prefix(cfg) + "/infra1/camera_info",  # cam0 is infra1, stereo or not
                   "--topic", pose["topic"], "--period", str(pose["period"]),
                   "--mocap-topic", gt["mocap_topic"] if ground_truth == "mocap" else "none",
                   "--mocap-max-age", str(gt["max_age"])],
        parameters=[{"use_sim_time": sim_time}],
        output="screen", emulate_tty=True)


def gt_pose(cfg, sim_time):
    """gt_pose.py (ground_truth:=mocap): the mocap's pose of the drone as the camera's pose in global, placed on the
    VIO's first camera pose. sim_time: as vio_pose's"""
    gt = cfg["ground_truth"]
    return Node(
        package="holybro_vio", executable="gt_pose.py", name="gt_pose",
        arguments=["--mocap-topic", gt["mocap_topic"], "--vio-topic", cfg["pose"]["topic"], "--topic", gt["topic"],
                   "--max-rate", str(gt["max_rate"]), "--frame", gt["frame"],
                   "--xyz"] + [repr(float(v)) for v in gt["xyz"]]
        + ["--rpy"] + [repr(float(v)) for v in gt["rpy"]]
        + ["--max-age", str(gt["max_age"]), "--period", str(cfg["pose"]["period"])],
        parameters=[{"use_sim_time": sim_time}],
        output="screen", emulate_tty=True)


def gnss_fix(cfg):
    """gnss_fix.py: the UM982 on gnss.port as gps_msgs/GPSFix on gnss.topic (RTCM from gnss.rtcm_udp_port to the
    receiver). Raises unless the port exists: a run asked to have the GNSS doesn't start without it"""
    g = cfg["gnss"]
    port = os.path.expanduser(g["port"])
    if not os.path.exists(port):
        by_id = "/dev/serial/by-id"
        found = sorted(os.listdir(by_id)) if os.path.isdir(by_id) else []
        raise RuntimeError("gnss.port %s not found (the receiver unplugged, or the YAML not set). %s has: %s"
                           % (port, by_id, ", ".join(found) or "nothing"))
    return Node(
        package="holybro_vio", executable="gnss_fix.py", name="gnss_fix",
        arguments=["--port", port, "--baud", str(g["baud"]), "--reconnect", str(g["reconnect"]),
                   "--send"] + [c.strip() for c in g["send_on_start"]]
        + ["--topic", g["topic"], "--frame-id", g["frame_id"],
           "--heading-offset=%r" % float(g["heading_offset"]),  # "=": a negative value isn't taken for an option
           "--heading-types"] + g["heading_types"]
        + ["--max-age", str(g["max_age"]), "--rtcm-udp-port", str(g["rtcm_udp_port"]), "--period", str(g["period"])],
        output="screen", emulate_tty=True)


def gt_topics(cfg, ground_truth, raw):
    """What the bag records for ground_truth:= (none: nothing): the GT camera pose; raw: also the mocap's own pose
    (record:=all, so that a replay can place it again)"""
    if ground_truth == "none":
        return []
    return [cfg["ground_truth"]["topic"]] + ([cfg["ground_truth"]["mocap_topic"]] if raw else [])


def input_topics(cfg, vio):
    """The camera topics the estimator uses (<vio>.camera): each stream's images and camera_info, then the IMU"""
    prefix = camera_prefix(cfg)
    streams = STREAMS[cfg[vio]["camera"]]
    return [prefix + "/%s/%s" % (s, kind) for s in streams for kind in ("image_rect_raw", "camera_info")] + \
        [prefix + "/imu"]


def bag_record(cfg, bag_dir, topics):
    return ExecuteProcess(
        cmd=["ros2", "bag", "record", "-s", cfg["record"]["storage"], "--max-cache-size",
             str(cfg["record"]["max_cache_size"]), "-o", bag_dir] + topics,
        name="bag_record", output="screen")


LIVE_ARGS = [
    ("config", "holybro_vio.yaml", "the settings: a file name in holybro_vio's config folder, or a path"),
    ("run", "", "the run's name (its folder); empty: the start time, e.g. 2026-12-01_14-05-09"),
    ("record", "poses", "poses: a bag of the VIO poses in <files.data_dir>/<run>/bag | all: also the input (images, "
                        "camera_info, IMU) | none: no bag, nothing kept"),
    ("ground_truth", "none", "none | mocap: the mocap's camera pose (ground_truth in the YAML), started at the VIO's "
                             "first pose, on ground_truth.topic and in the bag"),
    ("gnss", "false", "true: the bag also records gnss.topic, the UM982's GPSFix (gnss.launch.py runs the receiver; "
                      "holybro_vio.launch.py gnss:=true starts it)"),
]
RECORD = ("poses", "all", "none")


def live_run(context, vio):
    """openvins.launch.py's and letvins.launch.py's actions (LIVE_ARGS): the estimator on the live camera, vio_pose,
    gt_pose with ground_truth:=mocap, and the bag"""
    path, cfg = load(context)
    record = choice(context, "record", RECORD)
    ground_truth = choice(context, "ground_truth", GROUND_TRUTH)
    gnss = flag(context, "gnss")
    installed("%s_start.py" % vio)  # before the run's folder is made
    if ground_truth == "mocap":
        installed("gt_pose.py")
    keep = record != "none"
    run_dir, bag_dir = run_folder(context, cfg, path, keep, start_time())
    actions = dds(cfg, vio) + [LogInfo(msg="[%s] run %s, record %s, camera %s (%s), ground truth %s, gnss %s"
                                       % (vio, run_dir, record, camera_prefix(cfg), cfg[vio]["camera"], ground_truth,
                                          "recorded (%s)" % cfg["gnss"]["topic"] if gnss and keep
                                          else "not recorded"))]
    actions.append(estimator(cfg, vio, run_dir, "live"))
    actions.append(vio_pose(cfg, run_dir, False, ground_truth, vio))
    if ground_truth == "mocap":
        actions.append(gt_pose(cfg, sim_time=False))
        if cfg["dds"]["localhost_only"]:
            actions.append(LogInfo(msg="[%s] dds.localhost_only is true: %s must be published on this computer; "
                                       "from a mocap client on another computer it needs localhost_only false"
                                       % (vio, cfg["ground_truth"]["mocap_topic"])))
    if keep:
        topics = [cfg["pose"]["topic"]] + pose_topics(vio) + gt_topics(cfg, ground_truth, record == "all")
        if record == "all":
            topics += input_topics(cfg, vio)
        if gnss:
            topics.append(cfg["gnss"]["topic"])
        actions.append(bag_record(cfg, bag_dir, topics))
    return actions
