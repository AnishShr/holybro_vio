#!/usr/bin/env python3
"""Write this run's OpenVINS config from the D435i (live, or a recorded run's bag), then become OpenVINS (os.execv):
one launch node does both, and OpenVINS starts only once its config exists. ROS 2 Humble port of the OpenVINS part of
the Jackal's vio_start.py (vins_visual_inertial_odometry, stereo_vio). Started by launch/openvins.launch.py (live) and
launch/replay.launch.py (bag).

  openvins_start.py --template DIR --run-dir DIR --camera stereo|infra1 --camera-prefix /camera --source live|BAG
                    [--dry-run] [--ros-args ...]

--template       OpenVINS's settings folder (config/openvins: estimator_config.yaml + kalibr_imu_chain.yaml, no
                 kalibr_imucam_chain.yaml: the cameras come from the RealSense)
--run-dir        the run's folder; the config goes to <run-dir>/openvins/ (replaced at each start)
--camera         stereo: infra1 + infra2 + IMU | infra1: left infrared + IMU
--camera-prefix  the driver's topics: <prefix>/infra1/image_rect_raw, <prefix>/infra1/camera_info, <prefix>/imu
--source         live: from the running camera's topics | BAG: a bag folder (metadata.yaml) recorded with
                 record:=all, read directly (its first messages), so OpenVINS can be running before the bag plays
--dry-run        write the config and print OpenVINS's command, don't start it
--ros-args ...   from the launch (node name, namespace, parameters file): passed on to run_subscribe_msckf, with
                 config_path set to <run-dir>/openvins/estimator_config.yaml

Read from the camera (the first message of each topic, /tf_static latched; live, it waits for them and says every 5 s
what is still missing):
  camera_info   image size, pinhole intrinsics + plumb_bob (radtan) distortion: the factory calibration
  the images    each camera's frame (the image header's)
  the IMU       the IMU's frame
  /tf_static    T_imu_cam of each camera, up the static transforms to their common root (the factory extrinsics)
The time offset (timeshift_cam_imu) is the template's estimator_config.yaml value (Kalibr's).
"""
import argparse
import os
import re
import shutil
import sys
import time

import numpy as np
import yaml

NAME = "openvins_start"
CAMERAS = {"infra1": ["infra1"], "stereo": ["infra1", "infra2"]}
CONFIG = "estimator_config.yaml"
IMUCAM = "kalibr_imucam_chain.yaml"


def log(msg, *args):
    sys.stderr.write(NAME + ": " + (msg % args if args else msg) + "\n")
    sys.stderr.flush()


def fail(msg, *args):
    log(msg, *args)
    sys.exit(1)


def tf_matrix(tf):
    """4x4 matrix of a geometry_msgs/Transform"""
    q, t = tf.rotation, tf.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def add_tf(tree, msg):
    """A /tf_static message into tree {child: (parent, T_parent_child)}; logs a child two publishers disagree on"""
    for t in msg.transforms:
        new = (t.header.frame_id, tf_matrix(t.transform))
        old = tree.get(t.child_frame_id)
        if old is not None and (old[0] != new[0] or not np.allclose(old[1], new[1], atol=1e-6)):
            log("WARNING: /tf_static has %s twice: under %s and under %s (different values); the last one is used",
                t.child_frame_id, old[0], new[0])
        tree[t.child_frame_id] = new


def frame_pose(frame, tree):
    """(root frame, T_root_frame) up the static transforms from `frame`"""
    T = np.eye(4)
    seen = set()
    while frame in tree and frame not in seen:
        seen.add(frame)
        frame, T_parent = tree[frame]
        T = T_parent @ T
    return frame, T


def topic_types(info_topics, image_topics, imu_topic):
    from sensor_msgs.msg import CameraInfo, Image, Imu
    types = {t: CameraInfo for t in info_topics}
    types.update({t: Image for t in image_topics})
    types[imu_topic] = Imu
    return types


def still_missing(types, first, tree, image_topics, imu_topic):
    """What is still needed: topics without a first message, /tf_static, or the static links camera -> IMU"""
    left = [t for t in types if t not in first] + ([] if tree else ["/tf_static"])
    if left:
        return left
    imu_root = frame_pose(first[imu_topic].header.frame_id, tree)[0]
    return ["/tf_static linking %s to %s" % (first[t].header.frame_id, first[imu_topic].header.frame_id)
            for t in image_topics if frame_pose(first[t].header.frame_id, tree)[0] != imu_root]


def found(first, tree, info_topics, image_topics, imu_topic):
    return ({t: first[t] for t in info_topics}, {t: first[t].header.frame_id for t in image_topics},
            first[imu_topic].header.frame_id, tree)


def read_bag(bag, info_topics, image_topics, imu_topic):
    """read_live's result from a recorded run's bag (record:=all): the first message of each topic and the /tf_static
    messages up to 0.5 s (bag time) after the last of them"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    types = topic_types(info_topics, image_topics, imu_topic)
    types["/tf_static"] = TFMessage
    meta = yaml.safe_load(open(os.path.join(bag, "metadata.yaml")))["rosbag2_bagfile_information"]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=meta["storage_identifier"]),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    absent = sorted(set(types) - {t.name for t in reader.get_all_topics_and_types()})
    if absent:
        fail("the bag %s has no %s: was the run recorded with record:=all, and with the same openvins camera "
             "(stereo needs infra2)?", bag, ", ".join(absent))
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(types)))
    first, tree, t_done = {}, {}, None
    del types["/tf_static"]
    while reader.has_next():
        topic, data, t = reader.read_next()
        if t_done is not None and t > t_done:
            break
        if topic == "/tf_static":
            add_tf(tree, deserialize_message(data, TFMessage))
        elif topic not in first:
            first[topic] = deserialize_message(data, types[topic])
        if t_done is None and not still_missing(types, first, tree, image_topics, imu_topic):
            t_done = t + 500000000  # other /tf_static messages, if they come later
    left = still_missing(types, first, tree, image_topics, imu_topic)
    if left:
        fail("the bag %s ends without %s", bag, ", ".join(left))
    log("read from the bag %s: %d static transforms", bag, len(tree))
    return found(first, tree, info_topics, image_topics, imu_topic)


def read_live(info_topics, image_topics, imu_topic):
    """({info topic: CameraInfo}, {image topic: frame_id}, IMU frame_id, tf tree) from the live topics. Waits until it
    has the first message of each and /tf_static links each camera to the IMU"""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    types = topic_types(info_topics, image_topics, imu_topic)
    first, tree = {}, {}

    def missing():
        return still_missing(types, first, tree, image_topics, imu_topic)

    rclpy.init(args=[])  # its own name: the launch's remappings and parameters are OpenVINS's
    node = rclpy.create_node(NAME)
    subs = {}

    def on_first(msg, topic):
        first.setdefault(topic, msg)
        sub = subs.pop(topic, None)  # one message of each is all this needs
        if sub is not None:
            node.destroy_subscription(sub)

    # best effort hears reliable publishers too
    best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    for topic, cls in types.items():
        subs[topic] = node.create_subscription(cls, topic, lambda msg, topic=topic: on_first(msg, topic), best_effort)
    tf_sub = node.create_subscription(TFMessage, "/tf_static", lambda msg: add_tf(tree, msg), QoSProfile(
        depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    # The DDS settings this process has (the launch's dds: Humble ROS_LOCALHOST_ONLY, Jazzy ROS_AUTOMATIC_DISCOVERY_RANGE)
    dds = ", ".join("%s %s" % (k, os.environ[k]) for k in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY",
                                                         "ROS_AUTOMATIC_DISCOVERY_RANGE") if k in os.environ)
    log("waiting for %s and /tf_static (%s)", ", ".join(types), dds or "no DDS variables set")
    t0 = t_log = time.monotonic()
    try:
        while missing():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - t_log >= 5.0:
                t_log = time.monotonic()
                log("%.0f s, still waiting for %s. Is the camera running (realsense.launch.py), on the same "
                    "DDS settings (%s)?", t_log - t0, ", ".join(missing()), dds or "none set")
        t_end = time.monotonic() + 0.5  # other latched /tf_static publishers, if they come later
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        fail("stopped while waiting for %s", ", ".join(missing()) or "/tf_static")
    finally:
        node.destroy_subscription(tf_sub)
        node.destroy_node()
        rclpy.try_shutdown()
    log("all there after %.1f s; %d static transforms", time.monotonic() - t0, len(tree))
    return found(first, tree, info_topics, image_topics, imu_topic)


def pinhole(info):
    """camera_info as a Kalibr pinhole-radtan camera"""
    D = [float(x) for x in info.d] + [0.0] * 5
    if any(D) and (info.distortion_model != "plumb_bob" or D[4]):
        fail("distortion %s %s not supported (plumb_bob without k3: pinhole radtan)", info.distortion_model,
             list(info.d))
    K = info.k
    return {"intrinsics": [K[0], K[4], K[2], K[5]], "distortion_coeffs": D[:4],
            "resolution": [info.width, info.height]}


def camera_setup(camera, prefix, source):
    """(streams, cameras, extrinsics, image topics, IMU topic): each stream's pinhole camera and T_imu_cam
    (p_imu = T * p_cam) from /tf_static. Stops if the cameras differ in size or /tf_static and camera_info disagree on
    the stereo baseline"""
    streams = CAMERAS[camera]
    info_topics = ["%s/%s/camera_info" % (prefix, s) for s in streams]
    image_topics = ["%s/%s/image_rect_raw" % (prefix, s) for s in streams]
    imu_topic = prefix + "/imu"
    if source == "live":
        infos, frames, imu_frame, tree = read_live(info_topics, image_topics, imu_topic)
    else:
        infos, frames, imu_frame, tree = read_bag(source, info_topics, image_topics, imu_topic)
    imu_root, T_root_imu = frame_pose(imu_frame, tree)
    extrinsics = []
    for t in image_topics:
        root, T_root_cam = frame_pose(frames[t], tree)
        if root != imu_root:
            fail("/tf_static doesn't link %s (%s) to %s (%s)", frames[t], root, imu_frame, imu_root)
        extrinsics.append(np.linalg.inv(T_root_imu) @ T_root_cam)
    if camera == "stereo" and frames[image_topics[1]] == frames[image_topics[0]]:
        # some realsense2_camera versions stamp infra2 with infra1's optical frame; infra2's offset is then only in its
        # camera_info, by the ROS stereo convention P = [fx 0 cx Tx; 0 fy cy Ty; 0 0 1 0], Tx = -fx * baseline
        P = infos[info_topics[1]].p
        if not P[0] or not P[5]:
            fail("infra2's images carry infra1's frame %s, and its camera_info has no projection matrix for the "
                 "baseline", frames[image_topics[1]])
        T_0_1 = np.eye(4)
        T_0_1[0, 3], T_0_1[1, 3] = -P[3] / P[0], -P[7] / P[5]
        extrinsics[1] = extrinsics[0] @ T_0_1
        log("stereo: infra2's images carry infra1's frame (%s), so infra2 is placed by its camera_info: %.4f m along x",
            frames[image_topics[1]], T_0_1[0, 3])
    cameras = [pinhole(infos[t]) for t in info_topics]
    if cameras[-1]["resolution"] != cameras[0]["resolution"]:
        fail("the two cameras differ in size: %s", [c["resolution"] for c in cameras])
    for t, cam, T in zip(image_topics, cameras, extrinsics):
        log("%s: %dx%d, fx %.2f fy %.2f cx %.2f cy %.2f, distortion %s, camera at (%.4f, %.4f, %.4f) m in the IMU "
            "frame %s", t, *cam["resolution"], *cam["intrinsics"], cam["distortion_coeffs"], *T[:3, 3], imu_frame)
    if camera == "stereo":
        T_0_1 = np.linalg.inv(extrinsics[0]) @ extrinsics[1]
        P = infos[info_topics[1]].p
        baseline = -P[3] / P[0] if P[0] else 0.0
        log("stereo: infra2 at (%.4f, %.4f, %.4f) m from infra1; baseline %.4f m in camera_info", *T_0_1[:3, 3], baseline)
        if baseline and abs(np.linalg.norm(T_0_1[:3, 3]) - baseline) > 1e-3:
            fail("/tf_static and camera_info disagree on the stereo baseline")
    return streams, cameras, extrinsics, image_topics, imu_topic


def opencv_yaml(path):
    """An OpenCV YAML file (first line %YAML:1.0) parsed by PyYAML"""
    return yaml.safe_load(re.sub(r"\A%YAML:1.0[^\n]*\n", "", open(path).read())) or {}


def set_line(text, key, value, name, indented=False):
    """text with KEY's single line replaced by KEY: VALUE (no comment after it: OpenCV keeps a comment in an unquoted
    value, and reads the value as a map if the comment has a colon)"""
    line = re.compile(r"^(%s)%s\s*:.*$" % (r"[ \t]+" if indented else "", re.escape(key)), re.M)
    found = line.findall(text)
    if len(found) != 1:
        fail("%s has %s %s line", name, "no" if not found else "more than one", key)
    return line.sub(lambda m: "%s%s: %s" % (m.group(1), key, value), text)


def check_opencv(path, keys):
    """Reads `keys` back from `path` with OpenCV, as OpenVINS does: stops if one is missing or is a map"""
    import cv2
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    for key in keys:
        node = fs.getNode(key)
        if node.empty() or node.isMap():
            fail("OpenCV can't read %s from %s (a colon in a comment after the value?)", key, path)
    fs.release()


def write_openvins(a, streams, cameras, extrinsics, image_topics, imu_topic):
    """<run-dir>/openvins/: the template's files, estimator_config.yaml with the setup's values, the IMU topic in the
    IMU file and kalibr_imucam_chain.yaml from the camera. Returns estimator_config.yaml's path"""
    template = os.path.abspath(os.path.expanduser(a.template))
    config_in = os.path.join(template, CONFIG)
    if not os.path.isfile(config_in):
        fail("%s has no %s (openvins.template in the holybro_vio yaml)", template, CONFIG)
    if os.path.exists(os.path.join(template, IMUCAM)):
        fail("%s has a %s, but the cameras come from the RealSense", template, IMUCAM)
    text = open(config_in).read()
    parsed = opencv_yaml(config_in)
    td = parsed.get("timeshift_cam_imu")
    if not isinstance(td, (int, float)) or isinstance(td, bool):
        fail("%s: timeshift_cam_imu (td [s], image stamp + td = IMU clock) missing or not a number", config_in)
    imu_name = str(parsed.get("relative_config_imu", ""))
    if not os.path.isfile(os.path.join(template, imu_name)):
        fail("%s: relative_config_imu names %s, not in %s", config_in, imu_name or "nothing", template)
    if parsed.get("relative_config_imucam") != IMUCAM:
        fail("%s: relative_config_imucam must be %s (written here)", config_in, IMUCAM)

    out = os.path.join(a.run_dir, "openvins")
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(out)
    for name in sorted(os.listdir(template)):
        if os.path.isfile(os.path.join(template, name)) and name != CONFIG:
            shutil.copyfile(os.path.join(template, name), os.path.join(out, name))

    stereo = len(streams) == 2
    values = [("max_cameras", 2 if stereo else 1), ("use_stereo", "true" if stereo else "false"),
              ("record_timing_information", "false")]  # no text outputs: the run's poses go to its bag
    for k, v in values:
        text = set_line(text, k, v, config_in)
    text = re.sub(r"\A(%YAML:1.0[^\n]*\n)", lambda m: m.group(1) + "\n# Written by openvins_start.py from %s, "
                  "replaced at each start\n" % config_in, text)
    config = os.path.join(out, CONFIG)
    with open(config, "w") as f:
        f.write(text)

    imu_file = os.path.join(out, imu_name)
    imu_text = set_line(open(imu_file).read(), "rostopic", imu_topic, imu_name, indented=True)
    with open(imu_file, "w") as f:
        f.write(imu_text)
    if opencv_yaml(imu_file)["imu0"]["rostopic"] != imu_topic:
        fail("%s: imu0 rostopic isn't %s after writing it", imu_file, imu_topic)

    lines = ["%YAML:1.0 # OpenCV, which reads this, needs this first line", "",
             "# Written by openvins_start.py from %s, %s; replaced at each start"
             % ("the live camera" if a.source == "live" else "the bag " + a.source, time.strftime("%Y-%m-%d %H:%M:%S")),
             "# T_imu_cam: p_imu = T_imu_cam * p_cam. timeshift_cam_imu: image stamp + it = IMU clock (from %s)"
             % config_in]
    for i, (topic, cam, T) in enumerate(zip(image_topics, cameras, extrinsics)):
        lines += ["cam%d:" % i, "  T_imu_cam:"]
        lines += ["    - [%s]" % ", ".join("%.10f" % x for x in row) for row in T]
        if stereo:
            lines.append("  cam_overlaps: [%d]" % (1 - i))
        lines += ["  camera_model: pinhole",
                  "  distortion_coeffs: [%s]" % ", ".join(repr(float(x)) for x in cam["distortion_coeffs"]),
                  "  distortion_model: radtan",
                  "  intrinsics: [%s]" % ", ".join(repr(float(x)) for x in cam["intrinsics"]),
                  "  resolution: [%d, %d]" % tuple(cam["resolution"]),
                  "  rostopic: %s" % topic,
                  "  timeshift_cam_imu: %r" % float(td)]
    with open(os.path.join(out, IMUCAM), "w") as f:
        f.write("\n".join(lines) + "\n")

    check_opencv(config, [k for k, _ in values] + ["relative_config_imu", "relative_config_imucam"])
    log("wrote %s (%s, images %s, IMU %s, td %g s)", out, "stereo" if stereo else "mono", ", ".join(image_topics),
        imu_topic, td)
    return config


def main():
    argv = sys.argv[1:]
    cut = argv.index("--ros-args") if "--ros-args" in argv else len(argv)
    own, ros_args = argv[:cut], argv[cut:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--template", required=True)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--camera", required=True, choices=sorted(CAMERAS))
    ap.add_argument("--camera-prefix", required=True)
    ap.add_argument("--source", required=True, help="live, or a bag folder recorded with record:=all")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(own)
    if not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", a.camera_prefix):
        fail("--camera-prefix %s: a topic namespace like /camera", a.camera_prefix)
    if a.source != "live":
        a.source = os.path.abspath(os.path.expanduser(a.source))
        if not os.path.isfile(os.path.join(a.source, "metadata.yaml")):
            fail("--source %s: live, or a bag folder with a metadata.yaml", a.source)
    a.run_dir = os.path.abspath(os.path.expanduser(a.run_dir))
    os.makedirs(a.run_dir, exist_ok=True)

    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    try:
        exe = os.path.join(get_package_prefix("ov_msckf"), "lib", "ov_msckf", "run_subscribe_msckf")
    except PackageNotFoundError:
        fail("package ov_msckf not found: build it (colcon build --packages-up-to holybro_vio) and source the workspace")
    if not os.access(exe, os.X_OK):
        fail("%s not found or not executable", exe)

    config = write_openvins(a, *camera_setup(a.camera, a.camera_prefix, a.source))
    cmd = [exe] + ros_args + ["--ros-args", "-p", "config_path:=" + config]
    if a.dry_run:
        log("dry run, not starting: %s", " ".join(cmd))
        return
    log("starting %s", " ".join(cmd))
    sys.stdout.flush()
    os.execv(exe, cmd)


if __name__ == "__main__":
    main()
