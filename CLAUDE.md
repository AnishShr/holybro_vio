# CLAUDE.md

OpenVINS v2.7 live on board the Holybro PX4 Vision Autonomy Development Kit: its companion computer runs the front
RealSense D435i's driver, OpenVINS (KLT + MSCKF, CPU only), the VIO camera pose with a status line, optionally the
mocap's camera pose as ground truth (`ground_truth:=mocap`), and a bag of the poses (of the input too with
`record:=all`). `replay.launch.py` runs OpenVINS again on such a recorded run instead of the camera. User-facing
docs: `README.md`.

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
  the cable, not the Wi-Fi). Fix: in every laptop shell that must see the drone, including the mocap client,
  `export ROS_DOMAIN_ID=10 ROS_STATIC_PEERS=192.168.4.2` (Jazzy). Verified: the PX4 topics and
  `/camera/infra1/camera_info` at 15 Hz reach the laptop; Humble <-> Jazzy data is fine. The companion side also needs
  `dds.localhost_only: false` (the default since 2026-12-04). The user adds `ROS_STATIC_PEERS` on the laptop each
  time; there is no companion-side peer setting. Static peers reach only the companion's first ~4 DDS participants
  (PX4 agent, camera, ...): if `vio_pose` says `camera pose held: no mocap` at the start of a mocap run, the
  companion's processes need the laptop's address too: a Fast DDS profile with initial peers 192.168.4.200 +
  239.255.0.1:9900 (proposed as a `dds.peers` setting, not written).

## Layout

- `ros2_ws/src/holybro_vio/`: this project's ament_cmake package (launch/, config/, scripts/, patches/).
- `ros2_ws/src/open_vins`: **git submodule**, rpng/open_vins v2.7 (93adc24); only ov_core, ov_init, ov_msckf are
  built and synced.
- `setup.yaml` + `setup_workspace.py`: `sources | sync` (laptop), `check | build` (companion), `--dry-run`.
- `data/` (runs and bags on the companion) is not in git.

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
  over the Wi-Fi, so `dds.localhost_only: false` and `ROS_STATIC_PEERS`, see Platform). The bag records the GT (at
  most `max_rate`, 60 Hz; the user wants light bags); the raw mocap only with `record:=all`, which replays need to
  re-anchor it.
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
- Open: only ~2 MSCKF features per image in flight with either noise setting (cause unknown); no ground truth yet;
  the x10 noise hasn't been flown live or replayed at full speed.
- OpenVINS publishes no poses while ZUPT holds it unless the patch's "poses at rest" change is built (VioManager.h).
- Analyses read the run's bag(s) on the laptop with rosbag2_py (poses, `/ov_msckf/points_*` counts, the recorded
  images); the scripts are throwaway, not part of the package.

## Working with the user

- Don't launch nodes, bags or builds yourself, and don't ssh into the companion: give the commands; the user runs them
  and reports back. Read-only checks (reading code, `python3 -m py_compile`, `--dry-run`, `git apply --check`) are fine.
- No synthetic data or throwaway container runs: analyse the real bags and run folders the user provides.
- Commit or push only when asked.

## Checks without ROS

```bash
for f in ros2_ws/src/holybro_vio/scripts/*.py ros2_ws/src/holybro_vio/launch/*.py setup_workspace.py; do python3 -m py_compile $f; done
./setup_workspace.py --config setup.yaml --dry-run sources sync build
git -C ros2_ws/src/open_vins apply --check ../holybro_vio/patches/openvins_drone_live.patch   # on a clean submodule
```
