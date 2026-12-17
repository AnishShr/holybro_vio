# CLAUDE.md

Branch `jetson_humble` of holybro_vio (from `jetson_jazzy` at ddcf912, 2026-12-17; jetson_jazzy came from
`jetson_x650` at 1cefeeb). The user's Jetson is an Orin NX on JetPack 7.2.2 (Ubuntu 24.04, no reflash); the user chose
ROS 2 Humble in a container there (`docker/jetson`, moved into the branch from ~/jetson_humble_docker at the user's
request: image `jetson_humble`, JetPack's CUDA/cuDNN/TensorRT bind-mounted at their paths by the generated
compose.override.yaml; the repo is ~/holybro_vio on the Jetson and in the container; the home is the volume
jetson_humble_home, like docker/'s holybro_vio_home). Priority (the user, 2026-12-17): the Orin NX;
the Orin Nano (JetPack 6) later, expected to need minor changes only. VIO and PX4 offboard tests on board the **Holybro
X650 with the Pixhawk Jetson Baseboard** (Pixhawk 6X + Jetson Orin NX, joined by the baseboard's Ethernet switch) and
a front RealSense D435i.
The Jetson runs the camera driver, the VIO (OpenVINS on the CPU or LET-VINS with LET-NET2 on the GPU, `vio:=`), the
VIO camera pose with a status line, the GT (always PX4's local position live), a GNSS on one topic (`gnss:=true`,
recorded only), a bag of the poses and the GTs' sources (of the input too with `record:=all`), PX4's uXRCE-DDS agent
and the offboard tests. `replay.launch.py` runs either estimator again on a recorded run, with the GT from the bag
(PX4's or the mocap's, any topic of that type). User docs: `README.md` (the only one). The user (2026-12-10, for
jetson_x650): the branch is for the X650 + its Jetson only: no other drone or companion in its files. The same
sources build on Humble (the Jetson's container, the x86 Docker image) and Jazzy (native, the laptop): keep both
working.

## Status (2026-12-17)

jetson_humble (2026-12-17): the container passed jetson_humble.py's checks on the Orin NX (GPU, cuDNN,
TensorRT 11.4.1 trtexec, ROS, D435i infra + IMU via RSUSB librealsense); this repo not built there yet (the user is
about to, after the push). Nothing has run on the X650. jetson_jazzy (2026-12-17, committed ddcf912 locally): built and replayed natively on the
laptop's Jazzy (x86-64, Ubuntu 24.04: Ceres 2.1 from the ceres step, ORT 1.29.1's x64 CUDA 13 release, TensorRT 10.16
+ cuDNN from NVIDIA's pip wheels in a scratch venv), OpenVINS and LET-VINS on cpu/cuda/tensorrt FP32/FP16 on
`hover_1`, and built on Humble in the vio_humble image (README "What has been checked"). Earlier
(jetson_x650): built and replayed in the laptop's vio_humble container (x86-64) with Ceres 2.1 and Ubuntu's 2.0. The
Jetson is aarch64: the ONNX Runtime build from source (with TensorRT), JetPack 7.2's CUDA/cuDNN/TensorRT paths, arm64
apt packages and librealsense on arm64 are unchecked. The Docker
image (`docker/`) is x86-64 only; the user built it on another x86 computer and it works there (2026-12-14). The
offboard tests in SITL on that computer (README "Offboard tests in SITL", pushed e420518): flown 2026-12-15, all
but rate_manual as intended (README "What has been checked"); rate_manual rose out of the band open loop, so
rate_keys got a height hold, flown in SITL 2026-12-15 (log 10_08_05 in data/sitl: height within 2 cm, i/k/h as
set; the session ended at the 4 m fence from horizontal drift + arrow taps, handed back, PX4 landed). Stage 4
(failures) otherwise not reported yet. rate_keys' angle mode added after that flight: ended at the 4 m fence
again (the user, no log). Then rate_manual_continuous_sitl.yaml (hold_last, sticky rates): raw p, q, r, T not
flyable from the keyboard (the user); then damped rates (keys.damping), held rate keys (keys.rates held) and a
roll / pitch limit (damping.tilt_max_deg 10 -> 5 -> 2, the user; brake_tilt_max_deg 5): works fine in SITL
(the user, 2026-12-15, at dd52854; no log). Then the X650's configs got damping (the user): level + brake with
the height hold, angle mode off, pulse keys; checked offline only, not flown in SITL (rate_manual_sitl.yaml).

## SITL validation (given to the user 2026-12-14; 2026-12-15: stages 0-3 pass, 4: only the fence abort seen)

In order, each stage only after the one before passes; each separates one link of the chain:
0. **Install**: `git pull`; in the container `./setup_workspace.py --config setup.yaml build`;
   `ros2_ws/install/px4_offboard_tests/share/px4_offboard_tests/config` lists the five `*_sitl.yaml`.
1. **PX4 alone**: `ROS_DOMAIN_ID=10 make px4_sitl gz_x500` → x500 in Gazebo, `pxh>`; `param show UXRCE_DDS_DOM_ID`
   = 10; QGC "Ready to fly" (`commander check` in `pxh>` if it won't arm).
2. **PX4 → agent** (uXRCE-DDS through Docker's `-p 127.0.0.1:8888:8888/udp`; works, the user 2026-12-15):
   `agent.launch.py config:=agent_sitl.yaml dry_run:=true` (no address warning), then for real → "session
   established" + topics created; another shell: `ros2 topic list | grep fmu` (`_v1` names), `ros2 topic hz
   /fmu/out/vehicle_local_position_v1`, `xy_valid`/`z_valid` true. Isolation: the host's
   `ROS_DOMAIN_ID=10 ros2 topic list` shows no `/fmu`. No session within ~10 s → the README's host-network
   fallback (domain 42 both sides); if that is what works, make it the documented default.
3. **The tools**, each `dry_run:=true` first (hover_and_move `--dry-run`: telemetry + plan, QGC stays disarmed):
   hover_test (arm, Offboard, 1.0 m, hold 3 s, land, disarm, no error); hover_and_move `-w 0.5 0 -w 0 0` (there and
   back, lands at the start); teleop (QGC take-off + Offboard, keys move it, keyboard Ctrl-C → brake and hold
   within 0.8 s); measure gz_x500's hover thrust (README steps) into the four `_sitl` files; rate_hover_test (all
   steps, no abort, hands back, lands; hover segment's mean thrust ≈ `hover_thrust`, else use the printed one and
   rerun); rate_teleop + twist_keys (numpad flies, letting go holds); vel_to_rates + twist_keys (active only in
   Offboard, `x` → Hold); rate_manual + rate_keys with the height hold (holds the hand-over height with no
   key, `i`/`k` climb/sink, `h` holds, `x` lands) and damped rates (level with no key, an arrow tap ~0.5° then
   level and stopped, a held arrow settles at 2° and brakes 0.6 s after release, `j`/`l` yaw).
4. **Failures** (README "Worth trying here first"): keyboard stopped, agent stopped, rate_teleop / rate_manual past
   the 4 m fence and out of the 0.5-3.0 m band → the tool's own brake-and-hold or abort-and-hand-back, the drone
   held or landed.

The user reports back: the agent's first lines (or its silence), each tool's last lines, and the rate tools' PX4
logs (`~/PX4-Autopilot/build/px4_sitl_default/rootfs/log/<date>/*.ulg`) copied to `~/holybro_vio/data/sitl/` to plot.

## Platform

- **Jetson Orin NX** (16 or 8 GB; job counts for 16: README "The Jetson"): JetPack 7.2.2 = L4T r39.2, Ubuntu 24.04
  arm64, CUDA 13.2 (SBSA-style), cuDNN 9.20, TensorRT 11.4.1 (repo.download.nvidia.com/jetson, not 10.16; trtexec in
  /usr/bin, no --fp16: strongly typed only). Everything runs in the `jetson_humble` container (Ubuntu 22.04, Humble,
  OpenCV 4.5, apt Ceres 2.0, CMake 3.31 at /opt/cmake off PATH, realsense2_camera 4.59.2 on librealsense 2.59.2 RSUSB
  from source in /opt/realsense_ws: JP 7.2.2's kernel has CONFIG_HID_SENSOR_HUB unset, so ROS's V4L librealsense gets
  no IMU). The image installs setup.yaml's apt list itself (docker/jetson/Dockerfile: keep them in step);
  `check` counts a ros-{distro}-X entry as there when ament finds X built from source. Ceres 2.1.0 from source
  (`ceres` step, `~/ceres`) on every setup: 24.04's apt Ceres 2.2 removed `LocalParameterization`, which ov_init and
  VINS-Fusion use; DENSE_SCHUR only, so no SuiteSparse/LAPACK/CUDA; `build` passes `-DCeres_DIR` and
  `CMAKE_INSTALL_RPATH_USE_LINK_PATH` (libceres.so.3). Its network address to the laptop
  isn't known yet: `companion.ssh` in setup.yaml and the address in `config/fastdds_laptop.xml` are `SET-ME` (sync and
  the mocap launch refuse until set).
- **PX4**: Pixhawk 6X, PX4 v1.17.0 (the user: stick with it; v1.17's docs recommend Humble), px4_msgs release/1.17
  (topics with `_v1` where the message version > 0). uXRCE-DDS over the baseboard's Ethernet: Jetson 10.41.10.1, PX4
  10.41.10.2, UDP 8888, `UXRCE_DDS_DOM_ID` 10, `MAV_2_CONFIG` 0; serial alternative TELEM2 → /dev/ttyTHS1
  (`MAV_1_CONFIG` 0, `UXRCE_DDS_CFG` 102). The X650 has no airframe of its own in v1.17.
- **Local position: PX4's GPS, outdoors** (the user, 2026-12-10): v1.17's defaults (`EKF2_GPS_CTRL` 7,
  `EKF2_HGT_REF` 1 = GPS), nothing set. The EKF origin is the first fix after power-on; vel_to_rates measures its
  height band and fence from it (power on at the take-off spot), the other tools from the take-off point. The VIO
  isn't fed to PX4. Indoors (mocap lab) PX4 has no position: RC flights in Stabilized/Altitude only.
- **Camera**: D435i on the Jetson's USB 3, infra1 + infra2 640x360x15, IMU ~200 Hz united, projector off, exposure
  6000 us / gain 16 (the lab's; outdoors may need less: td shifts by about -(change)/2).
- **Laptop**: QGC, the keyboards (twist_keys, teleop_twist_keyboard; rate_keys over ssh on the Jetson), the mocap
  client (Jazzy, `tools/mocap_laptop.launch.py`), copies of the runs, replays and plots. It sees the Jetson's
  topics on domain 10; if its multicast leaves by another network (the lab cable as default route), the profile
  `fastdds_laptop.xml` (unicast to the Jetson, `maxInitialPeersRange` 30, `non_blocking_send`) is the fix, not
  `ROS_STATIC_PEERS` (that only reaches the first 4 DDS participants on the other side).

## What the branch holds

- **LET-VINS**: submodule `ros2_ws/src/LET-NET2` (4713802) + `patches/letvins_ros2.patch` (the ROS 2 port from the
  laptop's vio_humble work, verbatim) + `patches/letvins_jetson.patch` (camera_models as an ament package,
  `ONNXRUNTIME_ROOTDIR` + RPATH, `output_path ""` = no vio.csv, `publish_tf`/`publish_path`/`max_image_queue` params,
  `subscribed:` log once warm) + `patches/letvins_jetson_jazzy.patch` (Jazzy's cv_bridge.hpp, let_device tensorrt,
  `let_net_check` executable, rosbag2_cpp depend); the model `models/letnet2_desc.onnx` is copied in by `sources`
  (setup.yaml `files:`). `scripts/letvins_start.py` writes `<run>/letvins/` (vins.yaml, cam0/1.yaml) from the camera
  like openvins_start.py (imports it), then execs let_vins_node. Template `config/letvins/vins_settings.yaml`: OpenCV
  YAML, no colon in trailing comments; IMU noise = OpenVINS's x10 values x sqrt(200). `vio_pose.py --estimator
  openvins|letvins --extrinsics`; LET-VINS's Odometry ("world") is republished in `global` (~90° yaw from OpenVINS's).
  `holybro_vio_common.live_run()` is shared by openvins/letvins.launch.py.
- **ONNX Runtime** for the Jetson's GPU is built from source in the container (`setup_workspace.py onnxruntime`,
  v1.29.1, sm_87, CUDA + TensorRT providers against JetPack's mounted libraries, `--cudnn_home`/`--tensorrt_home`
  /usr/lib/aarch64-linux-gnu, `onnxruntime.cmake` /opt/cmake/bin/cmake, ROS's env vars stripped like ceres/agent):
  there's no aarch64 CUDA C++ release, ORT < 1.24.4 doesn't build with CUDA 13, and 1.29 has the TensorRT 11 code
  (`NV_TENSORRT_MAJOR >= 11` guards; GCC >= 11.1 required, 22.04 has 11.4). Found by an x86 test build (2026-12-17,
  vio_humble + host CUDA 13.2 + NVIDIA's ubuntu2204 x86 debs of TensorRT 11.4.0 / cuDNN 9.20 unpacked in the
  scratchpad): the TensorRT EP includes NvInferPlugin.h (libnvinfer-headers-plugin-dev; the step now checks every header
  and library first, `ORT_PREREQ_*`), and 1.29.1 doesn't compile with onnxruntime_USE_MEMORY_EFFICIENT_ATTENTION=OFF
  (llm/attention.cc, also on main), so it is ON; flash-attention sources compile whatever its option says; with
  CUDA 13.2 the host compile of contrib_ops/cuda/math/bias_softmax_impl.cu fails on CCCL's
  cub/device/device_transform.cuh (`struct ::cuda::proclaims_copyable_arguments<...> :`, "global qualification of
  class name is invalid"; 111 other files with that header compile), and ORT's own fix (patched header copies in
  build/.../cccl_cuda13_fix) is gated to 13.3 <= CUDA < 13.4: `patches/onnxruntime_cuda132_cccl.patch` widens it to
  13.2, applied by the onnxruntime step (`onnxruntime.patches`; a patch in already is skipped).
- **TensorRT** (`letvins.let_device: tensorrt`, `let_trt_fp16`, `let_trt_cache`; `letvins_jetson_jazzy.patch`):
  ORT's TensorRT EP (V2 options: fp16, engine + timing cache in let_trt_cache) with the CUDA EP behind it; the engine
  is built at the warm-up. TensorRT 11 (the Jetson's): ORT ignores trt_fp16_enable with a warning (strongly typed
  only), so `let_trt_fp16: false` on this branch; FP16 would need an FP16 ONNX model (not made). Default stays `cuda` until the user has compared the two on a recorded run on the Jetson
  with `let_net_check` (maps from two providers on a bag) and two replays (README "TensorRT").
- **Jazzy vs Humble**: `openvins_jazzy.patch` / the jazzy patch use `cv_bridge.hpp` via `__has_include` (Humble only has
  `.h`), `.hpp` for image_transport and tf2_geometry_msgs (both have it); the launches set
  `ROS_AUTOMATIC_DISCOVERY_RANGE` and unset `ROS_LOCALHOST_ONLY` unless ROS_DISTRO is humble (`dds()`); `ros2 bag record
  --topics` unless humble (Humble has no `--topics`). setup.yaml `ros:` maps distro → path (the one installed is used),
  apt entries `ros-{distro}-...`.
- **The uXRCE-DDS agent** (`third_party/Micro-XRCE-DDS-Agent` v2.4.3) is built **outside** colcon
  (`setup_workspace.py agent`, superbuild with its own Fast-DDS 2.14 / Fast-CDR 2.2): in the workspace its colcon.pkg
  uses the system Fast-CDR, and Humble's is 1.0 (v2.4.3 needs 2); kept outside on Jazzy too (same build on both).
  `px4_offboard_tests/launch/agent.launch.py` runs it (`config/agent.yaml`).
- **px4_offboard_tests**: hover_test, hover_and_move, teleop, twist_keys, rate_supervisor/control/hover_test/teleop/
  manual/keys, vel_to_rates (from `~/px4_ros_uxrce_dds_ws`, flown there in SITL), X650 configs with v1.17 topics and
  open-field heights; `hover_thrust: SET-ME` in the rate configs makes the rate tools refuse until the X650's is
  measured (README "Hover thrust"). rate_keys' height hold (`keys.height_hold`, the user 2026-12-15, on in both
  configs; this branch only, the source package's rate_keys stays fully manual): while vehicle_control_mode is
  rates-only it sets T = hover_thrust x (1 + a / g) / cos(tilt), a = PX4's z loop (MPC_Z_P, MPC_Z_VEL_P/I_ACC
  defaults) on PX4's local position; `i`/`k` climb rate, `h` hold here; held height captured at the hand-over.
  Angle mode (`keys.angle_mode`, off in all configs since damping, the user 2026-12-15 after the hold's flight
  drifted into the fence): arrows set a sticky roll / pitch target (1°/tap, max 5°), `c` levels; p, q = 2 x
  attitude_p (MC_ROLL_P/MC_PITCH_P 4.0) x vec(q^-1 q_sp), q_sp = (targets, current heading); r stays the yaw
  keys' pulses; targets 0 until the hand-over.
  No xy hold on purpose (that is rate_teleop). Damped rates (`keys.damping`, the user 2026-12-15 after raw
  continuous p, q, r, T proved unflyable): T_out = (T - hover up/(g tau)) / cos tilt; free roll / pitch axes
  (held: key up; sticky: 0 steps; pulse: release_s after the last pulse) get level_p on the error to level or,
  with brake, to a lean of -brake_p v (body forward / right, at most brake_tilt_max); busy axes pass your
  rate within +-tilt_max_deg 2 (was 10, 5, the user; clamped to level_p x (limit -+ angle): settles there; the
  user: roll / pitch overshot vs yaw). X650's configs (the user 2026-12-15): level + brake + height hold, pulse
  keys (ssh: no X11 key state), tilt_max 2; continuous: vertical instead of the hold, held keys. Conflicts
  refused: level/brake + angle_mode, vertical + height_hold, brake without level. All holds: KeyState.command()
  checks PX4's data (`keys.telemetry_max_age_s`) and vehicle_control_mode first, sends nothing otherwise (so
  rate_manual doesn't hand over, or hands back). On the X650: rate_keys on the Jetson over ssh, not the laptop.
  Its long design notes stay in the source package's CLAUDE.md. Needs `ROS_DOMAIN_ID=10` in the shell.
  hover_and_move's `--config` is a path (cwd), not looked up in the package.
- **SITL** (the user, 2026-12-14; README "Offboard tests in SITL"): PX4 v1.17.0 `gz_x500` native on the x86 host
  (`ROS_DOMAIN_ID=10 make px4_sitl gz_x500`: v1.17's SITL rcS sets `UXRCE_DDS_DOM_ID` from it; it sends to
  127.0.0.1:8888); the agent and the tests in the Docker image started with `-p 127.0.0.1:8888:8888/udp`, so DDS
  stays in Docker's network (fallback: `docker run --network host` with another domain on both sides).
  `config/*_sitl.yaml`: `agent_sitl.yaml` (`jetson_address` 127.0.0.1) and the four rate tools' copies with
  gz_x500's own `hover_thrust` 0.7283 (rates-only hover mean thrust, log 10_08_05; the first estimate 0.72878 was
  0.0005 high and made the open-loop rate_manual climb, the user 2026-12-15); otherwise
  identical to the X650 files: a change to one goes into both. Exception, SITL only with no X650 file:
  `rate_manual_continuous_sitl.yaml` (the user 2026-12-15: continuous p, q, r, T, the fence rarely reached) =
  rate_manual_sitl.yaml + `rate_input.hold_last` true, `keys.rates` held (rate while the key is down, X11 key state
  via twist_keys.X11Keys; rate_dps 10 / 20; the user: rates 0 unless pressed, thrust kept), `thrust_step` 0.0005,
  height hold and angle mode off, `keys.damping` all on (vertical too), abort tilt 60°,
  height 0.3-30 m, fence 100 m; a change to rate_manual.yaml goes into it too. The X650 configs keep
  `hold_last: false` / `rates: pulse` / the height hold, with damping level + brake only.
  hover_test, hover_and_move, teleop fly their X650 configs in SITL.
- **Mocap** (replays only, `ground_truth:=mocap`; live runs just record `ground_truth.mocap_topic` when it comes):
  rigid body `holybro_x650` (to be created in Motive with `camera_link`'s axes;
  `rigid_body` in tools/mocap_laptop.yaml, `ground_truth.mocap_topic` in holybro_vio.yaml). The laptop's client
  (vrpn_mocap, update_freq 1000) publishes raw under `/vrpn_mocap_raw/` on the laptop only, and `topic_tools throttle`
  forwards the drone's body at <= 60 Hz: a client publishing 240 Hz straight over a congested Wi-Fi blocks and stamps
  late. Clocks: chrony, the Jetson following the laptop.
- **GT** (the user, 2026-12-11: "GT should always come from [VehicleLocalPosition] in live tests. In bag replays,
  there should be a way to replace the GT topic - either px4_msgs vehiclelocalposition or mocap"). Live: no
  `ground_truth:=` arg; `live_run` always starts `scripts/px4_gt.py` (refuses without px4_msgs, before the run folder)
  and the bag always records the GTs' sources raw: `px4_gt.source` (`/fmu/out/vehicle_local_position_v1`, 220 B) and
  `ground_truth.mocap_topic` (only there while the laptop's client runs). px4_gt: → nav_msgs/Odometry on
  `px4_gt.topic` (`/holybro_vio/px4_pose`): ENU (x = PX4's y, y = x, z = -z), yaw-only orientation (90° - heading),
  covariance from eph/epv/heading_var, only with xy_valid. Stamp = `timestamp_sample`: PX4's DDS client adds the
  agent time offset to `timestamp`/`timestamp_sample` with `UXRCE_DDS_SYNCT` 1 (default; Tools/msg/templates/ucdr),
  so it is the Jetson's clock; > 1 s off the node's clock → arrival time (replays: use_sim_time, the bag's clock).
  The laptop window draws only the Odometry (no px4_msgs there). Replays: `ground_truth:=px4` (default) | `mocap` |
  `none`, `gt_topic:=` overrides the source topic; the launch checks the bag's metadata type
  (`common.GT_TYPE`: px4_msgs/msg/VehicleLocalPosition, geometry_msgs/msg/PoseStamped) and lists matching topics.
  The player remaps the source to `replay.gt_play_topic` (`/holybro_vio/replay/gt_source`; replay_play.py `--remap`,
  its clash check uses the remapped names) so a live agent/mocap client can't mix in; px4_gt.py or gt_pose.py run on
  it; vio_pose's mocap gating only with mocap. GT quality = EKF2's: the kit's GPS has no RTK, heading from the
  magnetometer unless `EKF2_GPS_CTRL` bit 3 (dual antenna); indoors no GT live. plot_vio_gt.py and view.rviz draw
  only the mocap GT (`ground_truth.topic`, mocap replays).
- **GNSS** (`gnss.launch.py`, written, not run on hardware; the user: "the gnss topic can come from anywhere"): one
  topic, `gnss.topic` (`/holybro_vio/gnss_fix`, gps_msgs/GPSFix, `track` = the drone's heading), which the bag
  records (`gnss:=true`). Not a GT and not drawn (the window's GNSS mode was removed when the GT became PX4's).
  `gnss.source`: `um982` → `scripts/gnss_fix.py` reads a UM982 on the Jetson's USB (`um982:` section: port a
  `/dev/serial/by-id` path, refuses a port another process holds, writes nothing before the receiver's own sentences
  came; one GPSFix per GGA epoch, the dual-antenna heading in `track` +
  `heading_offset`, NaN unless the UNIHEADINGA type is in `heading_types`; uncertainty from GST; stamp = arrival,
  `time` = GNSS UTC; RTCM from UDP `rtcm_udp_port`); an absolute topic → `scripts/gnss_relay.py` republishes it
  by its type (GPSFix as is; NavSatFix: no heading; px4_msgs SensorGps: fix_type 2,3→0, 4→18, 5→20, 6→19, heading
  → track, stamp `timestamp` as px4_gt's). px4_msgs is not an exec_depend (colcon would need it built first: it
  sources exec_depends' package.sh); px4_offboard_tests builds it.
- **Docker** (the user: a Dockerfile so the image can be built elsewhere): `docker/Dockerfile` + `docker/compose.yaml`
  (README "Docker"), x86-64 + NVIDIA only. Machine-independent (the user, 2026-12-11): no machine-specific compile in it
  (no nvcc; workspace built in the container, generic flags), no laptop references; base `osrf/ros:humble-desktop` by
  its tag, not pinned (the user, 2026-12-11: a Jetson image would have another base anyway; vio_humble's tested base was
  digest fb07245b...); pinned = vio_humble's tested versions: CUDA 12.8 libs + cuDNN 9.28.1.4-1 by apt version, ORT
  1.22.0 x64 GPU at /opt/onnxruntime; ROS/Ubuntu apt packages float (packages.ros.org keeps no old versions). No
  SuperVINS parts; the apt layer installs setup.yaml's `apt:` list read from setup.yaml (context = the repo,
  `Dockerfile.dockerignore` sends only setup.yaml; `{distro}` = the base's ROS_DISTRO), and Ceres 2.1 comes from the
  `ceres` step inside, as on the Jetson. The image stays Humble for jetson_jazzy (the user: keep it as it is). HOME
  /home/holybro (1777, volume `holybro_vio_home`) with `~/onnxruntime` -> /opt/onnxruntime, so setup.yaml works
  unchanged and the onnxruntime step skips; the repo is mounted at `~/holybro_vio`; Docker's bridge network (replays
  stay off the drone's domain); `--rm --user`; the host's /etc/passwd and /etc/group mounted read only (the uid and the
  GPU devices' groups have names). Extra shells: `docker exec --user` (exec ignores run's --user; a root shell makes git
  refuse the repository).
- **The pose window** (`scripts/pose_view.py`; the user asked for a live pose view, not rviz, and top view only, no
  z): the VIO camera path (and the GT's) seen from above, planar status line, matplotlib TkAgg, best-effort
  subscriptions. The user's rule: VIO and GT both start at zero position and zero heading and each evolves on its
  own; no alignment or fit between them. VIO zero = its first received pose (camera optical z flattened = x); GT zero
  = its first sample at or after that (`--gt px4`: Odometry, yaw of its x axis; `mocap`: Odometry, camera optical z),
  on `--gt-topic`. Replays: `replay.launch.py view:=true` (default; `common.gt_view`); live runs (started on the
  Jetson over ssh): on the laptop, `tools/view_laptop.launch.py` (+ `view_laptop.yaml`; always `--gt px4` on
  `px4_gt.topic`; the drone's domain + fastdds_laptop.xml for its process, like mocap_laptop). Settings in
  holybro_vio.yaml `view:` (period); no display = one line and it ends.
  Ctrl-C in a terminal reaches it twice (terminal + launch): `stop()` ignores SIGINT first, or the second interrupts
  destroy_node with a traceback.

## Layout

- `ros2_ws/src/holybro_vio/`: the ament_cmake package (launch/, config/, scripts/, patches/, models/).
- `ros2_ws/src/open_vins`: **git submodule**, rpng/open_vins v2.7 (93adc24), + `openvins_drone_live.patch` and
  `openvins_jazzy.patch`; only ov_core, ov_init, ov_msckf are built.
- `ros2_ws/src/LET-NET2`, `ros2_ws/src/px4_msgs`, `third_party/Micro-XRCE-DDS-Agent`: git submodules (above).
- `ros2_ws/src/px4_offboard_tests`: the offboard tests.
- `setup.yaml` + `setup_workspace.py`: `sources | sync | check | ceres | onnxruntime | agent | build`, `--dry-run`.
- `tools/`: laptop-side, not part of the package (Jazzy): `mocap_laptop.launch.py` + `mocap_laptop.yaml` (the mocap
  client); `view_laptop.launch.py` + `view_laptop.yaml` (the live pose window); `plot_vio_gt.py <run> <out.png>`, the
  top view of the VIO and GT camera paths, legend GT / OpenVINS or LET-VINS (told by the IMU pose topic in the bag),
  and above it (the user asked for these): RMSE, max error (as anchored, GT at VIO stamp + offset), GT - VIO time
  offset (speed correlation), the estimator's mean rate. Nothing else. `bag_for_humble.py --bag --out [--dry-run]`
  (2026-12-17): Humble can't read Jazzy bags (metadata v9 → yaml-cpp bad conversion; its player can't parse Jazzy's
  named QoS enums, even after Humble's reindex), so it copies the sqlite3 files with the QoS in Humble's numeric form
  (topics table + a v5 metadata.yaml); Python sqlite3 + PyYAML only. Checked: a hover_1 re-recorded by Jazzy, converted,
  replayed through both estimators in vio_humble.
- `docker/`: the x86 Humble image (Humble also on jetson_jazzy). `docker/jetson/`: the Jetson's container
  (Dockerfile, compose.yaml, jetson_humble.py + .yaml: mounts/host/smoke on the Jetson, deps/gpu/tensorrt/ros/realsense
  in the container; smoke.root ../.. mounts the repo at /w; tensorrt.model is the package's model;
  compose.override.yaml and logs/ are per-Jetson, gitignored). The container's README was merged into README.md
  ("The Jetson (once)").
- `data/` (runs and bags) is not in git.

## Conventions

- **Existing repositories are added as git submodules**, never copied in: pin the tested commit, set
  `ignore = dirty` in `.gitmodules`, list it under `sources:` in `setup.yaml`. Changes to a submodule are patches in
  `ros2_ws/src/holybro_vio/patches/`, applied in order by `setup_workspace.py sources` (stamp `.holybro_vio_patched`).
  When a patch changes, check that it still applies to a clean upstream checkout (`git apply --check`).
- **Settings live in YAML** (`config/holybro_vio.yaml`, `config/openvins/`, `config/letvins/`, `setup.yaml`, the
  px4_offboard_tests configs), every key required, no defaults in code; unknown values are `SET-ME` and the tool
  refuses until set. Running things is done with launch files and launch args (`config:=`), not shell scripts.
  Scripts take their settings as required arguments and have `--dry-run` where they change things.
- Calibration is static: factory `camera_info` + `/tf_static`, read at each start; td fixed (Kalibr, at the camera's
  exposure, 0.004104 s); no online extrinsics/td/intrinsics.
- One TF tree: `vio_pose.py` hangs the driver's static tree under `global` (`global` → `camera_link`); the
  estimators' own tf is off.
- DDS: every process the launches start gets `dds.domain_id` / `dds.localhost_only` from the YAML (10, false).
- Outputs go to bags, never text files: a live run records the VIO poses to `~/holybro_vio/data/<run>/bag` by
  default (`record:=poses`), `record:=all` adds the input, `record:=none` keeps nothing (the estimator's config then
  goes to `/tmp/holybro_vio/<run>`). Replays are watched in their window (pose_view.py, draws only) and viewed in
  rviz (`config/view.rviz`) or a plotter reading the bag.
- Measure the Jetson's load (`top`, `tegrastats`) before raising rates or feature counts; keep per-image work in
  Python out of the loop (vio_pose.py handles poses only).
- Mocap GT (replays with `ground_truth:=mocap`, scripts/gt_pose.py): the VIO runs regardless, but vio_pose.py
  publishes the camera pose (+ its /tf) only while the mocap is there (newest at most `ground_truth.max_age` old,
  the whole replay; the user, earlier: "camera poses should not be published unless GT mocap is there"); the
  estimator's IMU pose isn't held. The mocap's rigid-body pose is turned into the camera's pose and placed on the
  VIO's first camera pose, full pose (GT and VIO start from the same pose, then each moves from there). It stays in
  `global` (z up), on its own topic, not on /tf. The camera's place on the rigid body is static YAML
  (`ground_truth: frame, xyz, rpy`), not measured. Live bags hold the raw mocap (light: 84 B at <= 60 Hz; the user
  wants light bags); the replay's bag the GT camera pose (at most `max_rate`).
- IMU noise: x10 OpenVINS's densities (kalibr_imu_chain.yaml; LET-VINS the same x sqrt(200)) for the propellers'
  vibration: with the stock values the filter rejects the camera's features and drifts on the IMU. The X650's
  vibration is unmeasured: replay a flight before changing it.
- OpenVINS publishes no poses while ZUPT holds it unless the patch's "poses at rest" change is built (VioManager.h).
- Changing behaviour means updating `README.md` in the same change.

## Working with the user

- Don't launch nodes, bags or builds on the hardware yourself, and don't ssh into the Jetson: give the commands; the
  user runs them and reports back. Read-only checks (reading code, `python3 -m py_compile`, `--dry-run`,
  `git apply --check`) are fine.
- No synthetic data: analyse the real bags and run folders the user provides. Exception (2026-12-10): Humble
  builds/tests in the `vio_humble` image (x86-64, not the Jetson): `docker run --rm --user $(id -u):$(id -g)` on a
  scratchpad copy of the repo after `sources`, with a test setup.yaml (onnxruntime.root /opt/onnxruntime, the image's
  x86 GPU build). New Docker images only with the user's OK.
- Commit or push only when asked.

## Checks without ROS

```bash
for f in ros2_ws/src/holybro_vio/scripts/*.py ros2_ws/src/holybro_vio/launch/*.py tools/*.py setup_workspace.py \
         ros2_ws/src/px4_offboard_tests/px4_offboard_tests/*.py ros2_ws/src/px4_offboard_tests/launch/*.py; do
  python3 -m py_compile $f; done
./setup_workspace.py --config setup.yaml --dry-run sources sync check ceres onnxruntime agent build
git -C ros2_ws/src/open_vins apply --check ../holybro_vio/patches/openvins_drone_live.patch   # on a clean submodule;
# openvins_jazzy.patch on top of it
git -C ros2_ws/src/LET-NET2 apply --check ../holybro_vio/patches/letvins_ros2.patch          # on a clean submodule;
# letvins_jetson.patch, then letvins_jetson_jazzy.patch, apply on top of it (check on a copy with the earlier ones
# applied)
docker build --check -f docker/Dockerfile . && docker compose -f docker/compose.yaml config --quiet
python3 -m py_compile docker/jetson/jetson_humble.py
docker build --check --platform linux/arm64 docker/jetson && docker compose -f docker/jetson/compose.yaml config --quiet
(cd docker/jetson && ./jetson_humble.py --config jetson_humble.yaml --dry-run mounts host)   # on the laptop: no JetPack
```
