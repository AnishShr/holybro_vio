# CLAUDE.md

OpenVINS v2.7 live on board the Holybro PX4 Vision Autonomy Development Kit: its companion computer runs the front
RealSense D435i's driver, OpenVINS (KLT + MSCKF, CPU only), the VIO camera pose with a status line, optionally the
mocap's camera pose as ground truth (`ground_truth:=mocap`), and a bag of the poses (of the input too with
`record:=all`), and with `gnss:=true` the dual-antenna UM982 RTK GNSS on its USB as `/gps/fix`. `replay.launch.py`
runs OpenVINS again on such a recorded run instead of the camera. User-facing docs: `README.md`.

## Branch `jetson_x650` (2026-12-10; written, not run on the X650 or a Jetson)

The user asked for this branch: the same VIO (OpenVINS and LET-VINS) on the **Holybro X650 kit with a Jetson Orin
Nano** (assumed: Pixhawk Jetson Baseboard = Pixhawk 6X + Orin Nano, JetPack 6.2 = Ubuntu 22.04 + Humble native,
D435i; PX4's baseboard page says its Orin Nano is the 4 GB one, so build jobs may need lowering), plus the offboard
tests (hover, cmd_vel velocity, body rates + thrust) talking to PX4. User docs:
`JETSON_X650.md` (README.md has a branch note on top; the rest of it is the PX4 Vision's). What differs from main:

- **LET-VINS**: submodule `ros2_ws/src/LET-NET2` (4713802) + `patches/letvins_ros2.patch` (vio_humble's port,
  verbatim) + `patches/letvins_jetson.patch` (camera_models as an ament package, `ONNXRUNTIME_ROOTDIR` + RPATH,
  `output_path ""` = no vio.csv, `publish_tf`/`publish_path`/`max_image_queue` params); the model
  `models/letnet2_desc.onnx` is copied in by `sources` (setup.yaml `files:`). `scripts/letvins_start.py` writes
  `<run>/letvins/` (vins.yaml, cam0/1.yaml) from the camera like openvins_start.py (imports it), then execs
  let_vins_node. Template `config/letvins/vins_settings.yaml`: OpenCV YAML, no colon in trailing comments; IMU
  noise = OpenVINS's x10 values x sqrt(200). `vio_pose.py --estimator openvins|letvins --extrinsics`; LET-VINS's
  Odometry ("world") is republished in `global`. `vio:=` in holybro_vio.launch.py and replay.launch.py;
  `holybro_vio_common.live_run()` is shared by openvins/letvins.launch.py.
- **ONNX Runtime** for the Jetson's GPU is built from source (`setup_workspace.py onnxruntime`, v1.22.0, sm_87):
  there's no aarch64 CUDA C++ release.
- **PX4**: v1.17 + `ros2_ws/src/px4_msgs` (release/1.17; topics with `_v1`). The uXRCE-DDS agent
  (`third_party/Micro-XRCE-DDS-Agent` v2.4.3) is built **outside** colcon (`setup_workspace.py agent`, superbuild
  with its own Fast-DDS 2.14 / Fast-CDR 2.2): in the workspace its colcon.pkg uses the system Fast-CDR, and
  Humble's is 1.0 (v2.4.3 needs 2). `px4_offboard_tests/launch/agent.launch.py` runs it (config/agent.yaml: udp4
  8888 over the baseboard's Ethernet, Jetson 10.41.10.1, PX4 10.41.10.2; or serial /dev/ttyTHS1).
- **px4_offboard_tests**: a subset of `~/px4_ros_uxrce_dds_ws/src/px4_offboard_tests` (hover_test, hover_and_move,
  teleop, twist_keys, rate_supervisor/control/hover_test/teleop/manual/keys, vel_to_rates), configs renamed
  without `_sitl`, v1.17 topics, open-field heights; `hover_thrust: SET-ME` in the rate configs makes the rate
  tools refuse until the X650's is measured (JETSON_X650.md "Hover thrust"). Its long design notes stay in the
  source package's CLAUDE.md. Needs `ROS_DOMAIN_ID=10` in the shell (PX4's `UXRCE_DDS_DOM_ID` 10).
  PX4's local position is its own GPS, outdoors (the user, 2026-12-10): v1.17's defaults (`EKF2_GPS_CTRL` 7,
  `EKF2_HGT_REF` 1 = GPS), nothing set; the EKF origin is the first fix after power-on, and vel_to_rates measures
  its height band and fence from it (power on at the take-off spot); the other tools use the take-off point.
  The VIO isn't fed to PX4.
- **Testing**: the user allowed the `vio_humble` image for Humble tests (2026-12-10): `docker run --rm --user
  $(id -u):$(id -g)` on a scratchpad copy of the repo after `sources`, with a test setup.yaml (onnxruntime.root
  /opt/onnxruntime, the image's x86 GPU build). x86, not the Jetson.
- **Docker** (2026-12-10, the user: a Dockerfile here so the image can be built elsewhere): `docker/Dockerfile` +
  `docker/compose.yaml` (JETSON_X650.md section 6). Derived from vio_humble's (base, CUDA 12.8 runtime, cuDNN 9,
  ORT 1.22.0 x64 GPU at /opt/onnxruntime) without its SuperVINS parts; the apt layer installs setup.yaml's `apt:` list
  read from setup.yaml (context = the repo, `Dockerfile.dockerignore` sends only setup.yaml), so Ceres is Ubuntu's
  2.0 as on the Jetson (vio_humble has 2.1 from source). HOME /home/holybro (1777, volume `holybro_vio_home`) with
  `~/onnxruntime` -> /opt/onnxruntime, so setup.yaml works unchanged and the onnxruntime step skips; the repo is
  mounted at `~/holybro_vio`; Docker's bridge network (replays stay off the drone's domain); `--rm --user`.
  The image itself hasn't been built here (a new image needs the user's OK).

## Platform

- Companion: UP Core (Atom x5-Z8350, 4 cores, 4 GB, no GPU), Ubuntu 22.04, ROS 2 Humble, native (no containers).
  `robot@192.168.4.2` on the `pixhawk4` Wi-Fi; no internet as a rule (`~/companion_internet/companion_internet.sh up`
  on the laptop shares it). The PX4 uXRCE-DDS agent there uses ROS_DOMAIN_ID 10.
- Laptop: edits this repository, prepares the sources and rsyncs them to `~/holybro_vio` on the companion
  (`setup_workspace.py sources sync`); the companion builds and runs (`check build`).
- No GPU, so no learned models on board. The Wi-Fi (ESP8266 relay, ~4-5 Mbit/s, shared with QGC) carries no images.
- **DDS between the laptop and the companion needs unicast (found 2026-12-04).** The laptop is on two networks: the lab
  cable (`enp12s0`, 172.17.36.x, its default route; the VRPN server 192.168.1.163 is reached that way) and the
  `pixhawk4` Wi-Fi (`wlp0s20f3`, 192.168.4.200), plus `tailscale0`. Its multicast leaves by the cable, so with default
  settings neither computer discovers the other on domain 10 (and `ros2 multicast send/receive` on the laptop tests
  the cable, not the Wi-Fi). Fix: in every laptop shell that must see the drone `export ROS_DOMAIN_ID=10
  FASTRTPS_DEFAULT_PROFILES_FILE=~/holybro_vio/ros2_ws/src/holybro_vio/config/fastdds_laptop.xml`, no
  `ROS_STATIC_PEERS`/`ROS_LOCALHOST_ONLY`; the mocap client's launch (`tools/mocap_laptop.launch.py`) sets this
  itself. The profile = initial peers 192.168.4.2 + 239.255.0.1:9900 with
  `maxInitialPeersRange` 30. `ROS_STATIC_PEERS=192.168.4.2` only reaches the companion's first 4 DDS participants:
  it showed the PX4 topics and `/camera/infra1/camera_info` on the laptop, but on 2026-12-07 the companion's
  `ros2 topic list` didn't see the laptop's mocap with it; with the profile it did. The companion side needs only
  `dds.localhost_only: false` (the default since 2026-12-04); no companion-side peer setting. Humble <-> Jazzy data is
  fine; the companion's one-off `sequence size exceeds remaining buffer` is the Gid size (24 vs 16 bytes) in
  `ros_discovery_info`, harmless.
- **The mocap client is `ros2 launch ~/holybro_vio/tools/mocap_laptop.launch.py`** (laptop, Jazzy; settings
  `tools/mocap_laptop.yaml`): vrpn_mocap (update_freq 1000) publishes raw under `/vrpn_mocap_raw/` on the laptop only,
  `topic_tools throttle` forwards the drone's rigid body to `ground_truth.mocap_topic` at <= 60 Hz, the only mocap
  topic crossing the Wi-Fi; the profile has `non_blocking_send`. Why (2026-12-07): with the client publishing 240 Hz
  straight over the congested Wi-Fi, the GT was stamped ~94 ms late on average (after chrony): 11 GT samples jump
  2-9 cm within 0.3-17 ms right after 0.1-0.5 s GT gaps = a backlog read and stamped late, most likely the client
  blocked in sending. Verified on `teleop_mocap_throttled` (2026-12-07): offset +0 ms, 0 late-stamped bursts, GT
  ~53 Hz, and OpenVINS back to 14.9 Hz (1 % of images dropped, delay ~50-60 ms in flight).
- **Clocks synced since 2026-12-07:** chrony on both; the laptop serves NTP on the Wi-Fi (`/etc/chrony/conf.d/
  pixhawk4.conf`: allow 192.168.4.0/24, local stratum 10), the companion follows it (`/etc/chrony/sources.d/
  laptop.sources`: server 192.168.4.200 iburst minpoll 0 maxpoll 4); 0.2 ms after the first sync. Before: 0.12 s
  (2026-11-10) and 0.66 s (2026-12-07) apart. README "Clock sync (chrony)".

## Layout

- `ros2_ws/src/holybro_vio/`: this project's ament_cmake package (launch/, config/, scripts/, patches/).
- `ros2_ws/src/open_vins`: **git submodule**, rpng/open_vins v2.7 (93adc24); only ov_core, ov_init, ov_msckf are
  built and synced.
- `setup.yaml` + `setup_workspace.py`: `sources | sync` (laptop), `check | build` (companion), `--dry-run`.
- `tools/`: laptop-side, not part of the package (Jazzy): `mocap_laptop.launch.py` + `mocap_laptop.yaml` (the mocap
  client, see Platform); `plot_vio_gt.py <run> <out.png>`, the top view of the VIO and GT camera paths, legend GT /
  OpenVINS (or LET-VINS: the estimator is told by its IMU pose topic in the bag, jetson_x650), and above it (the user
  asked for these, 2026-12-07): RMSE, max error (as anchored, GT at VIO stamp + offset), GT - VIO time offset (speed
  correlation), the estimator's mean rate (/ov_msckf/poseimu or /let_vins_estimator/odometry). Nothing else.
- `data/` (runs and bags on the companion) is not in git.
- `docker/`: the Humble image for x86 + NVIDIA (branch jetson_x650, see "Branch jetson_x650").

## Conventions

- **Existing repositories are added as git submodules**, never copied in: pin the tested commit, set
  `ignore = dirty` in `.gitmodules`, list it under `sources:` in `setup.yaml`. Changes to a submodule are patches in
  `ros2_ws/src/holybro_vio/patches/`, applied in order by `setup_workspace.py sources` (stamp `.holybro_vio_patched`).
  When a patch changes, check that it still applies to a clean upstream checkout (`git apply --check`).
- **Settings live in YAML** (`config/holybro_vio.yaml`, `config/openvins/`, `setup.yaml`), every key required, no
  defaults in code. Running things is done with launch files and launch args (`config:=`), not shell scripts.
  Scripts take their settings as required arguments and have `--dry-run` where they change things.
- Calibration is static: factory `camera_info` + `/tf_static`, read at each start; td fixed (Kalibr, at the camera's
  exposure); no online extrinsics/td/intrinsics.
- DDS: every process the launches start gets `dds.domain_id` / `dds.localhost_only` from the YAML (10, false since
  2026-12-04 so the laptop's mocap client reaches the companion; `true` keeps everything on the companion).
- Outputs go to bags, never text files (no TUM/timing .txt): a live run records the VIO poses to
  `~/holybro_vio/data/<run>/bag` by default (`record:=poses`), `record:=all` adds the input, `record:=none` keeps
  nothing (OpenVINS's config then goes to `/tmp/holybro_vio/<run>`). Replays are viewed in rviz (`config/view.rviz`)
  or a plotter reading the bag.
- The CPU is the constraint: keep per-image work in Python out of the loop (vio_pose.py handles poses only), and
  measure on the companion before raising rates or feature counts.
- Ground truth (`ground_truth:=mocap`, scripts/gt_pose.py): OpenVINS runs regardless, but vio_pose.py publishes the
  camera pose (+ its /tf) only while the mocap is there (newest at most `ground_truth.max_age` old, the whole run; the
  user: "camera poses should not be published unless GT mocap is there"); poseimu isn't held. The mocap's rigid-body
  pose is turned into the camera's pose
  and placed on the VIO's first camera pose, full pose (the user: GT and VIO start from the same pose, then each moves
  from there). It stays in `global` (z up), on its own topic, not on /tf. Where the camera sits on the rigid body is
  static YAML (`ground_truth: frame, xyz, rpy`), not measured yet. Its stamps are the mocap client's clock (the laptop
  over the Wi-Fi, so `dds.localhost_only: false` and `fastdds_laptop.xml`, see Platform). The bag records the GT (at
  most `max_rate`, 60 Hz; the user wants light bags); the raw mocap only with `record:=all`, which replays need to
  re-anchor it.
- RTK GNSS (2026-12-10, the user: a GPSFix on `/gps/fix` with the RTK coordinates and heading, in the bag;
  written, not run): `gnss.launch.py` -> `scripts/gnss_fix.py` (pyserial, gps_msgs) reads the UM982 on the companion's
  USB (`gnss.port`, a `/dev/serial/by-id` path; `/dev/ttyUSB0` is the FT231 to the flight controller, so the node
  refuses a port another process holds and writes nothing before the receiver's own sentences came). One GPSFix per
  GGA epoch; the dual-antenna heading goes in `track` (heading + `heading_offset`, NaN unless the epoch's UNIHEADINGA
  type is in `heading_types`), paired with the GGA by epoch (header GPS ms of week - leap s); uncertainty from GST
  (95 % in err_*, std² in the covariance); header.stamp = arrival on the companion, `time` = GNSS UTC. RTCM: UDP
  `gnss.rtcm_udp_port` -> the receiver (QGC "Forward corrections over UDP" to 192.168.4.2). `holybro_vio.launch.py
  gnss:=true` starts it, `openvins.launch.py gnss:=true` records the topic; default false (behaviour unchanged).
  PX4 doesn't get this GNSS.
- Changing behaviour means updating `README.md` in the same change.

## What the runs have shown (README "Results so far")

- `hover_1` (2026-12-03) is the reference run: recorded with `record:=all`, so it can be replayed
  (`replay.launch.py`). Test OpenVINS config changes on it at `rate:=0.5` before flying them; `rate:=0.5` also
  separates CPU problems from estimator problems.
- The propellers' vibration makes the D435i's IMU ~10x noisier than OpenVINS's values (13x accelerometer, 11x
  gyroscope in the hover, ~25x at touchdown, high-passed). With OpenVINS's values the SLAM features were dropped during
  the descent and the estimate ran on the IMU alone (10 m drift after landing). The noise densities are now x10 in
  `kalibr_imu_chain.yaml`: the replay keeps its features through touchdown and holds within 2 cm after landing.
- Ruled out: the CPU (same failure at half speed), the camera (an offline KLT keeps 150 inliers through touchdown),
  `fi_max_baseline` (no effect; accepted features are 4-5 m deep).
- Open: only ~2 MSCKF features per image in flight with either noise setting (cause unknown); the x10 noise hasn't
  been replayed at full speed.
- `teleop_with_mocap_gt` (2026-12-07, first GT run, teleop, `record:=poses`): GT path 56 m, VIO - GT as anchored RMS
  0.28 m, final 0.16 m; ~0.2 m except three peaks (to 1.0 m) exactly where the GT fell from 59 to 10-20 Hz (GT side:
  mocap loss or Wi-Fi, undecided). VIO 11.3 Hz (25 % images dropped), delay ~210 ms in motion: CPU short (teleop +
  240 Hz mocap in two Python nodes). Laptop clock ~0.66 s ahead of the companion (before chrony).
- OpenVINS publishes no poses while ZUPT holds it unless the patch's "poses at rest" change is built (VioManager.h).
- Analyses read the run's bag(s) on the laptop with rosbag2_py (poses, `/ov_msckf/points_*` counts, the recorded
  images); the scripts are throwaway, not part of the package, except `tools/plot_vio_gt.py` (the user runs it).

## Working with the user

- Don't launch nodes, bags or builds yourself, and don't ssh into the companion: give the commands; the user runs them
  and reports back. Read-only checks (reading code, `python3 -m py_compile`, `--dry-run`, `git apply --check`) are fine.
- No synthetic data or throwaway container runs: analyse the real bags and run folders the user provides. Exception
  (2026-12-10): Humble builds/tests in the `vio_humble` image, as in "Branch jetson_x650" above.
- Commit or push only when asked.

## Checks without ROS

```bash
for f in ros2_ws/src/holybro_vio/scripts/*.py ros2_ws/src/holybro_vio/launch/*.py tools/*.py setup_workspace.py \
         ros2_ws/src/px4_offboard_tests/px4_offboard_tests/*.py ros2_ws/src/px4_offboard_tests/launch/*.py; do
  python3 -m py_compile $f; done
./setup_workspace.py --config setup.yaml --dry-run sources sync check onnxruntime agent build
git -C ros2_ws/src/open_vins apply --check ../holybro_vio/patches/openvins_drone_live.patch   # on a clean submodule
git -C ros2_ws/src/LET-NET2 apply --check ../holybro_vio/patches/letvins_ros2.patch          # on a clean submodule;
# letvins_jetson.patch applies on top of it (check on a copy with letvins_ros2.patch applied)
docker build --check -f docker/Dockerfile . && docker compose -f docker/compose.yaml config --quiet
```
