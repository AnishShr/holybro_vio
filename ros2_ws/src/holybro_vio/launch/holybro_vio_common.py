"""What holybro_vio's launch files share: the YAML (config:=, every key required) and the DDS settings for every process
they start. Not a launch file."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import LogInfo, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration

NUMBER = (int, float)
SCHEMA = {
    "dds": {"domain_id": int, "localhost_only": bool},
    "camera": {"namespace": str, "name": str, "parameters": dict},
    "openvins": {"camera": str, "template": str, "max_camera_queue": int, "publish_tf": bool},
    "pose": {"topic": str, "period": NUMBER},
    "files": {"data_dir": str, "tmp_dir": str},
    "record": {"storage": str, "max_cache_size": int},
}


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
    if cfg["openvins"]["camera"] not in ("stereo", "infra1"):
        raise RuntimeError("%s: openvins camera %s: stereo or infra1" % (path, cfg["openvins"]["camera"]))
    if cfg["pose"]["period"] <= 0:
        raise RuntimeError("%s: pose period must be > 0" % path)
    if not cfg["pose"]["topic"].startswith("/"):
        raise RuntimeError("%s: pose topic %s: an absolute topic name" % (path, cfg["pose"]["topic"]))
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
