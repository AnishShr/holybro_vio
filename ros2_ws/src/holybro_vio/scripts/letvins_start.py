#!/usr/bin/env python3
"""Write this run's LET-VINS config from the D435i (live, or a recorded run's bag), then become LET-VINS (os.execv):
one launch node does both, and let_vins_node starts only once its config exists. The LET-VINS twin of
openvins_start.py, whose camera reading it uses (the same camera_info, images, IMU and /tf_static, the same checks).
Started by launch/letvins.launch.py (live) and launch/replay.launch.py vio:=letvins (bag).

  letvins_start.py --template DIR --run-dir DIR --camera stereo|infra1 --camera-prefix /camera --source live|BAG
                   --front-end let|klt --let-device cuda|tensorrt|cpu --let-threads N --let-trt-fp16 true|false
                   --let-trt-cache DIR [--dry-run] [--ros-args ...]

--template       LET-VINS's settings folder (config/letvins: vins_settings.yaml, everything the camera doesn't give)
--run-dir        the run's folder; the config goes to <run-dir>/letvins/ (replaced at each start): vins.yaml,
                 cam0.yaml (+ cam1.yaml in stereo)
--camera         stereo: infra1 + infra2 + IMU | infra1: left infrared + IMU
--camera-prefix  the driver's topics: <prefix>/infra1/image_rect_raw, <prefix>/infra1/camera_info, <prefix>/imu
--source         live: from the running camera's topics | BAG: a bag folder recorded with record:=all
--front-end      let: KLT on LET-NET2's feature maps (LET-VINS, flow_type 2) | klt: VINS-Fusion's KLT on the images
                 (flow_type 0, no network: a plain VINS-Fusion run with the same back end)
--let-device     ONNX Runtime's provider for LET-NET2: cuda (the Jetson's GPU), tensorrt (TensorRT on it, CUDA behind
                 it for what TensorRT doesn't take) or cpu
--let-threads    CPU threads of ONNX Runtime (cpu); 0: its default
--let-trt-fp16   tensorrt: TensorRT may use FP16
--let-trt-cache  tensorrt: the folder of TensorRT's engine and timing caches (created if missing; kept across runs: the
                 first run at an image size builds the engine, minutes, the next ones load it)
--dry-run        write the config and print let_vins_node's command, don't start it
--ros-args ...   from the launch (node name, parameters): passed on to let_vins_node

Written into vins.yaml (the rest is the template's vins_settings.yaml, appended as it is):
  num_of_cam, imu_topic, image0_topic, image1_topic   the camera's topics
  image_width, image_height, cam0_calib, cam1_calib   camera_info: PINHOLE camodocal files (factory intrinsics,
                                                       plumb_bob = radtan distortion)
  body_T_cam0, body_T_cam1                            /tf_static: each camera in the IMU's frame (factory)
  output_path ""                                       no vio.csv (letvins_jetson.patch): the poses go to the bag
  flow_type, detect_on, draw_on, let_model,            --front-end, --let-device, --let-threads, --let-trt-fp16,
  let_device, let_threads, let_trt_fp16,               --let-trt-cache (absolute); let_model is LET-NET2's
  let_trt_cache                                        weight/letnet2_desc.onnx (setup_workspace.py copies it
                                                       there), relative to the LET-NET2 repository
  min_dist                                             the template's (for 640 px wide images) scaled to the camera
  timing_path ""                                       no timing file
"""
import argparse
import os
import re
import shutil
import sys
import time

import openvins_start as cam  # this folder's: the camera reading, shared with OpenVINS

NAME = "letvins_start"
SETTINGS = "vins_settings.yaml"
LET_MODEL = "weight/letnet2_desc.onnx"  # relative to the LET-NET2 repository (let_vins resolves it there)
# What this script writes; the template must not set them
WRITTEN = ["num_of_cam", "imu_topic", "image0_topic", "image1_topic", "image_width", "image_height", "cam0_calib",
           "cam1_calib", "body_T_cam0", "body_T_cam1", "output_path", "flow_type", "detect_on", "draw_on", "let_model",
           "let_device", "let_threads", "let_trt_fp16", "let_trt_cache", "timing_path"]


def camera_file(camera, name):
    """camodocal PINHOLE camera file of a pinhole-radtan camera (openvins_start.pinhole's form), as vio_humble's
    realsense_to_vins.py writes it"""
    fx, fy, cx, cy = camera["intrinsics"]
    k1, k2, p1, p2 = camera["distortion_coeffs"]
    w, h = camera["resolution"]
    return ("%%YAML:1.0\n---\n# Written by letvins_start.py from camera_info, replaced at each start\n"
            "model_type: PINHOLE\ncamera_name: %s\nimage_width: %d\nimage_height: %d\n"
            "distortion_parameters:\n   k1: %r\n   k2: %r\n   p1: %r\n   p2: %r\n"
            "projection_parameters:\n   fx: %r\n   fy: %r\n   cx: %r\n   cy: %r\n"
            % (name, w, h, k1, k2, p1, p2, fx, fy, cx, cy))


def matrix(name, T):
    rows = [", ".join("%.12f" % v for v in r) for r in T]
    return ("%s: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n   data: [%s]\n"
            % (name, ",\n           ".join(rows)))


def write_letvins(a, streams, cameras, extrinsics, image_topics, imu_topic):
    """<run-dir>/letvins/: vins.yaml (the camera's values, the front end's, then the template) and the camera files.
    Returns vins.yaml's path"""
    template = os.path.abspath(os.path.expanduser(a.template))
    settings_in = os.path.join(template, SETTINGS)
    if not os.path.isfile(settings_in):
        cam.fail("%s has no %s (letvins.template in the holybro_vio yaml)", template, SETTINGS)
    settings = re.sub(r"\A%YAML:1.0[^\n]*\n(---\n)?", "", open(settings_in).read())
    parsed = cam.opencv_yaml(settings_in)
    clash = [k for k in WRITTEN if k in parsed]
    if clash:
        cam.fail("%s sets %s, which letvins_start.py writes (from the camera or the holybro_vio yaml)", settings_in,
                 ", ".join(clash))
    for key in ("min_dist", "td", "acc_n", "gyr_n", "acc_w", "gyr_w", "multiple_thread"):
        if not isinstance(parsed.get(key), (int, float)) or isinstance(parsed.get(key), bool):
            cam.fail("%s: %s missing or not a number", settings_in, key)

    out = os.path.join(a.run_dir, "letvins")
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(out)
    w, h = cameras[0]["resolution"]
    let = a.front_end == "let"
    lines = ["%YAML:1.0", "",
             "# Written by letvins_start.py from %s and %s, %s; replaced at each start"
             % ("the live camera" if a.source == "live" else "the bag " + a.source, settings_in,
                time.strftime("%Y-%m-%d %H:%M:%S")),
             "# body_T_camN: p_imu = T * p_cam (the factory extrinsics from /tf_static)",
             "num_of_cam: %d" % len(streams), 'imu_topic: "%s"' % imu_topic]
    for i, (s, topic, camera) in enumerate(zip(streams, image_topics, cameras)):
        with open(os.path.join(out, "cam%d.yaml" % i), "w") as f:
            f.write(camera_file(camera, "realsense_" + s))
        lines += ['image%d_topic: "%s"' % (i, topic), 'cam%d_calib: "cam%d.yaml"' % (i, i)]
    lines += ["image_width: %d" % w, "image_height: %d" % h, 'output_path: ""', 'timing_path: ""']
    text = "\n".join(lines) + "\n" + "".join(matrix("body_T_cam%d" % i, T) for i, T in enumerate(extrinsics))
    text += "\n# The front end (holybro_vio.yaml letvins.front_end %s)\n" % a.front_end
    text += "flow_type: %d\n" % (2 if let else 0)
    text += 'detect_on: "%s"\ndraw_on: "%s"\n' % (("let", "let") if let else ("image", "image"))
    if let:
        text += 'let_model: "%s"\nlet_device: "%s"\nlet_threads: %d\n' % (LET_MODEL, a.let_device, a.let_threads)
        text += 'let_trt_fp16: %d\nlet_trt_cache: "%s"\n' % (a.let_trt_fp16 == "true", a.let_trt_cache)
    # min_dist: the template's is for 640 px wide images (vio_humble's convention), so its line is rewritten for the
    # camera's width (a second min_dist line would be a duplicate key)
    min_dist = max(1, int(round(float(parsed["min_dist"]) * w / 640.0)))
    settings = cam.set_line(settings, "min_dist", "%d" % min_dist, settings_in)
    text += "\n# From %s (min_dist scaled to %d px wide images)\n" % (settings_in, w) + settings
    config = os.path.join(out, "vins.yaml")
    with open(config, "w") as f:
        f.write(text)
    # read back with OpenCV, as let_vins does: a colon in a comment after a value turns it into a map
    cam.check_opencv(config, ["num_of_cam", "imu_topic", "image0_topic", "flow_type", "detector", "td", "min_dist",
                              "max_cnt", "show_track", "multiple_thread", "acc_n", "gyr_n", "acc_w", "gyr_w"])
    cam.log("wrote %s (%s, front end %s%s, images %s, IMU %s, td %g s, min_dist %d px)", out,
            "stereo" if len(streams) == 2 else "mono", a.front_end,
            " on %s" % a.let_device + (" (FP%d)" % (16 if a.let_trt_fp16 == "true" else 32)
                                       if a.let_device == "tensorrt" else "") if let else "",
            ", ".join(image_topics), imu_topic, parsed["td"], min_dist)
    return config


def main():
    cam.NAME = NAME  # the shared functions' log prefix
    argv = sys.argv[1:]
    cut = argv.index("--ros-args") if "--ros-args" in argv else len(argv)
    own, ros_args = argv[:cut], argv[cut:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--template", required=True)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--camera", required=True, choices=sorted(cam.CAMERAS))
    ap.add_argument("--camera-prefix", required=True)
    ap.add_argument("--source", required=True, help="live, or a bag folder recorded with record:=all")
    ap.add_argument("--front-end", required=True, choices=["let", "klt"])
    ap.add_argument("--let-device", required=True, choices=["cuda", "tensorrt", "cpu"])
    ap.add_argument("--let-threads", required=True, type=int)
    ap.add_argument("--let-trt-fp16", required=True, choices=["true", "false"])
    ap.add_argument("--let-trt-cache", required=True)
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(own)
    if a.let_threads < 0:
        cam.fail("--let-threads %d: 0 (ONNX Runtime's default) or more", a.let_threads)
    if not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", a.camera_prefix):
        cam.fail("--camera-prefix %s: a topic namespace like /camera", a.camera_prefix)
    if a.source != "live":
        a.source = os.path.abspath(os.path.expanduser(a.source))
        if not os.path.isfile(os.path.join(a.source, "metadata.yaml")):
            cam.fail("--source %s: live, or a bag folder with a metadata.yaml", a.source)
    a.run_dir = os.path.abspath(os.path.expanduser(a.run_dir))
    os.makedirs(a.run_dir, exist_ok=True)
    a.let_trt_cache = os.path.abspath(os.path.expanduser(a.let_trt_cache))
    if a.let_device == "tensorrt" and a.front_end == "let":
        os.makedirs(a.let_trt_cache, exist_ok=True)  # ONNX Runtime makes only the last folder of the path

    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    try:
        exe = os.path.join(get_package_prefix("let_vins"), "lib", "let_vins", "let_vins_node")
    except PackageNotFoundError:
        cam.fail("package let_vins not found: build it (setup_workspace.py ... build: let_vins needs ONNX Runtime, the "
                 "onnxruntime step) and source the workspace")
    if not os.access(exe, os.X_OK):
        cam.fail("%s not found or not executable", exe)

    config = write_letvins(a, *cam.camera_setup(a.camera, a.camera_prefix, a.source))
    cmd = [exe, config] + ros_args
    if a.dry_run:
        cam.log("dry run, not starting: %s", " ".join(cmd))
        return
    cam.log("starting %s", " ".join(cmd))
    sys.stdout.flush()
    os.execv(exe, cmd)


if __name__ == "__main__":
    main()
