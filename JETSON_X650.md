# Branch `jetson_x650`: the Holybro X650 with a Jetson Orin Nano

This branch moves holybro_vio from the PX4 Vision (UP Core, main branch) to the Holybro X650 development kit with the
Pixhawk Jetson Baseboard: a Pixhawk 6X and a Jetson Orin Nano on one board, joined by an internal Ethernet switch.
The front RealSense D435i is on the Jetson's USB 3. On the Jetson it runs:

- **VIO**: OpenVINS (as on main, CPU) or **LET-VINS** (LET-NET2 + VINS-Fusion; LET-NET2 on the GPU through ONNX
  Runtime), chosen with `vio:=openvins|letvins`. The camera pose, status line, bag, mocap GT, GNSS and replays are the
  same for both (README "Run", "Replay").
- **PX4 over uXRCE-DDS**: the agent (`agent.launch.py`, over the baseboard's Ethernet) and the offboard tests from
  px4_offboard_tests: hover, cmd_vel velocity teleop, and body rates + thrust. They fly outdoors on PX4's own GPS
  (section 2, "The local position: GPS").

Status (2026-12-10): written, nothing run on the X650 or on a Jetson yet. Checked in the laptop's Humble container
(vio_humble image, x86): see "What has been checked". The sections of README.md about the PX4 Vision's hardware
(UP Core, the `pixhawk4` Wi-Fi, its install steps, its CPU limits) don't apply here; what they say about running,
the bag, the mocap GT, replays and OpenVINS's settings does.

## What's new on this branch

| | |
|---|---|
| `ros2_ws/src/LET-NET2` | submodule, linyicheng1/LET-NET2 4713802, with `patches/letvins_ros2.patch` (vio_humble's ROS 2 port) and `patches/letvins_jetson.patch` (camera_models as an ament package, ONNX Runtime path + RPATH, no result file, `publish_tf`/`publish_path`/`max_image_queue`); the model `models/letnet2_desc.onnx` is copied in by `sources` |
| `ros2_ws/src/px4_msgs` | submodule, PX4/px4_msgs `release/1.17`: the X650's PX4 must be v1.17 |
| `third_party/Micro-XRCE-DDS-Agent` | submodule, eProsima v2.4.3, built outside the workspace (`setup_workspace.py agent`) |
| `ros2_ws/src/px4_offboard_tests` | the offboard tests (from `~/px4_ros_uxrce_dds_ws`, flown there in SITL) with X650 configs and `agent.launch.py` |
| `holybro_vio`: `letvins.launch.py`, `scripts/letvins_start.py`, `config/letvins/vins_settings.yaml` | LET-VINS live and in replays; `vio:=` in `holybro_vio.launch.py` and `replay.launch.py` |
| `setup_workspace.py` | new steps `onnxruntime` (ONNX Runtime with CUDA from source) and `agent` |

## 1. The Jetson

1. **JetPack 6.2** (Ubuntu 22.04, CUDA 12.6, cuDNN 9), flashed with NVIDIA's SDK Manager or the baseboard's image
   (Holybro's docs). Then `sudo apt install nvidia-jetpack` if CUDA isn't there (`/usr/local/cuda/bin/nvcc`).
   Highest power mode: `sudo nvpmodel -q` shows it, JetPack 6.2 adds MAXN SUPER on the Orin Nano.
2. **ROS 2 Humble** from apt (`ros-humble-ros-base`), as on any Ubuntu 22.04 arm64.
3. **OpenCV**: keep Ubuntu's 4.5 (`libopencv-dev`), which `ros-humble-cv-bridge` is built against. If JetPack's
   OpenCV 4.8 (`nvidia-opencv`) is installed too, `check` warns: let_vins would mix two OpenCVs. Remove it
   (`sudo apt purge nvidia-opencv 'libopencv*' 'opencv-*'`), then
   `sudo apt install libopencv-dev python3-opencv ros-humble-cv-bridge`.
4. **Memory and swap.** PX4's page for the baseboard says it comes with the Orin Nano **4 GB** (or the Orin NX
   16 GB): check with `free -h`. setup.yaml's job counts are for 8 GB. On 4 GB use `--parallel 1` in
   `onnxruntime.build_args`, `agent.jobs` 2 and `colcon.jobs` 1, and 16 GB of swap. The ONNX Runtime build needs more
   than 8 GB, so add swap before it (8 GB on the 8 GB module):
   `sudo fallocate -l 8G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile`.
   A `Killed signal terminated program cc1plus` (or nvcc's) in a build is the memory: fewer jobs, more swap.
5. **The repository and the build.** The Jetson has internet (it needs it for apt and the two builds below), so the
   sources can be prepared on the Jetson itself:

   ```bash
   git clone -b jetson_x650 https://github.com/AnishShr/holybro_vio.git ~/holybro_vio && cd ~/holybro_vio
   ./setup_workspace.py --config setup.yaml sources   # submodules, patches, the LET-NET2 model
   ./setup_workspace.py --config setup.yaml check     # missing apt packages (prints the apt command), OpenCV, CUDA
   tmux                                               # the builds take hours: keep them going over ssh
   ./setup_workspace.py --config setup.yaml onnxruntime agent build
   ```

   Or as on the Vision: `sources sync` on the laptop (`companion.ssh` in setup.yaml = the Jetson), then
   `check onnxruntime agent build` on the Jetson. Each step has `--dry-run`.

   - `onnxruntime` (once, hours, ~10 GB in `~/onnxruntime_src`) builds ONNX Runtime v1.22.0 with its CUDA provider
     for the Orin's GPU (sm_87) into `~/onnxruntime`. There is no published C++ build of it for the Jetson. It needs
     CMake 3.28 or newer: `pip3 install --user "cmake>=3.28,<4"`.
   - `agent` (once, ~30 min) builds PX4's uXRCE-DDS agent with its own Fast-DDS into `~/microxrcedds_agent`. It
     isn't built in the colcon workspace: there it would use Humble's Fast-CDR 1.0, and v2.4.3 needs 2.
   - `build`: colcon, `holybro_vio`, `let_vins`, `px4_offboard_tests` and what they need, 3 jobs (8 GB; on the 4 GB
     Orin Nano use 1-2, `colcon.jobs`).
6. **RealSense**: `ros-humble-realsense2-camera` (in `check`'s list) and the udev rules (`check` says how). On the
   Jetson, apt's librealsense uses its RSUSB backend; check the IMU first (README step 4, "Camera alone"), and if it
   doesn't come, that is the first suspect.

## 2. PX4 (Pixhawk 6X)

Flash **PX4 v1.17.0** (QGC: Vehicle Setup > Firmware). px4_msgs is release/1.17: the message definitions must match
the firmware's.

**uXRCE-DDS over the baseboard's Ethernet.** The values are from PX4's docs for the Jetson baseboard; check them
there for your board revision.

| Parameter | Value | |
|---|---|---|
| `UXRCE_DDS_CFG` | 1000 | Ethernet |
| `UXRCE_DDS_AG_IP` | 170461697 | 10.41.10.1, the Jetson (int32 of the address) |
| `UXRCE_DDS_PRT` | 8888 | `agent.yaml udp_port` |
| `UXRCE_DDS_DOM_ID` | 10 | the ROS 2 domain (`holybro_vio.yaml dds.domain_id`) |
| `MAV_2_CONFIG` | 0 | MAVLink off the Ethernet port, so uXRCE-DDS can use it (PX4's baseboard docs) |

PX4's own address on the switch is 10.41.10.2. The Jetson's Ethernet interface to the switch needs 10.41.10.1/24
(`ip link` names it; NetworkManager):

```bash
sudo nmcli con add type ethernet ifname <interface> con-name px4 ipv4.method manual ipv4.addresses 10.41.10.1/24
sudo nmcli con up px4
ping 10.41.10.2        # the Pixhawk must be powered: the switch is on its side
```

Serial instead (TELEM2 to the Jetson's UART): `MAV_1_CONFIG` 0 (MAVLink off TELEM2), `UXRCE_DDS_CFG` 102,
`SER_TEL2_BAUD` 921600, and in `agent.yaml` `transport: serial` (`/dev/ttyTHS1`, user in the `dialout` group).

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch px4_offboard_tests agent.launch.py           # leave it running; "session established" = PX4 connected
# another terminal
export ROS_DOMAIN_ID=10
ros2 topic list | grep fmu
ros2 topic echo --once /fmu/out/vehicle_status_v1
```

**Safety parameters**, as on the Vision (px4_offboard_tests' notes):

| Parameter | Value | Why |
|---|---|---|
| `COM_RC_IN_MODE` | 0 | RC only; QGC's virtual joystick can otherwise lock out the RC's switches |
| `COM_RC_OVERRIDE` | 3 | sticks take over from Offboard |
| `COM_OF_LOSS_T` | 0.5 | Offboard loss → `COM_OBL_RC_ACT` sooner (default 1 s); for the rate tests |
| `COM_OBL_RC_ACT` | Position | after an Offboard loss, with RC |
| `NAV_RCL_ACT` | Return (default) or Land | Return needs the GPS, which these tests fly on |
| kill switch | on the RC | flipping it back within `COM_KILL_DISARM` restarts the motors |

**The local position: GPS.** Every offboard test needs PX4's local position to be valid (Offboard is refused
without it; the tools wait for `xy_valid` and `z_valid`). On the X650 it comes from the kit's GPS (on GPS1),
outdoors. PX4 v1.17's defaults already use it, so there is nothing to set: `EKF2_GPS_CTRL` 7 (position, altitude,
velocity) and `EKF2_HGT_REF` 1 (GPS height, with the barometer fused too).

- Calibrate the compass (QGC: Vehicle Setup > Sensors) away from metal: GPS fusion needs the heading.
- After power-on, PX4 starts using the GPS once its checks have passed for 10 s (`EKF2_REQ_GPS_H`; at least 6
  satellites, `EKF2_REQ_NSATS`, and EPH at most 3 m, `EKF2_REQ_EPH`). Check from the Jetson (agent running):

  ```bash
  ros2 topic echo --once /fmu/out/vehicle_gps_position      # fix_type 3 or more, satellites_used, eph
  ros2 topic echo --once /fmu/out/vehicle_local_position_v1  # xy_valid: true, z_valid: true
  ```

- **Power the X650 on at the take-off spot, on the ground.** PX4's local origin is where it first had a GPS fix, and it
  stays there until PX4 reboots. Most tools measure from the take-off point and don't mind. `vel_to_rates` measures
  its height band and fence from the origin: if the drone was carried after power-on, they are off by that much.
- GPS without RTK wanders, by up to a metre or so over a test. The abort limits and fences act on PX4's estimate, so
  the drone itself can be that far from where PX4 places it: keep the field clear beyond the fence, and watch the
  height on the low hovers (`hover_test` takes off to 1 m).

Indoors (no GPS) PX4 would need an external position instead (mocap or the VIO into
`/fmu/in/vehicle_visual_odometry`); this branch doesn't send one.

## 3. Hover thrust (before any rate flight)

The rate tools rate_hover_test, rate_teleop and vel_to_rates fly with their own controller and need the X650's
normalized hover thrust; rate_manual's keyboard rate_keys starts its thrust there. Their configs hold
`hover_thrust: SET-ME`, and they (rate_keys for rate_manual) refuse to start until it is a number. Measure it:

1. Fly a Position-mode hover with the RC, ~30 s, with the battery and payload of the tests.
2. During the hover, QGC > Analyze Tools > MAVLink Console: `listener hover_thrust_estimate`, or afterwards the
   log's `hover_thrust_estimate.hover_thrust` (Flight Review, PlotJuggler).
3. Put it in `controller.params.hover_thrust` of `rate_hover_test.yaml`, `rate_teleop.yaml`, `vel_to_rates.yaml`,
   and in `keys.hover_thrust` of `rate_manual.yaml` (px4_offboard_tests' `config/`).

In SITL a value 0.14 too low made the drone sink 0.31 m after the handover; `rate_hover_test` prints the mean thrust
of each segment: if the hover's differs, use that.

## 4. VIO

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch holybro_vio holybro_vio.launch.py                  # camera + OpenVINS
ros2 launch holybro_vio holybro_vio.launch.py vio:=letvins     # camera + LET-VINS
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 vio:=letvins   # LET-VINS on a run
```

Everything else is as in README.md ("Run", "Replay"). LET-VINS's settings: `letvins:` in `holybro_vio.yaml`
(`camera`, `front_end: let|klt`, `let_device: cuda|cpu`, `max_image_queue`) and `config/letvins/vins_settings.yaml`
(VINS-Fusion's tracker, solver, IMU noise, td). Notes:

- Poses: ~7.5 Hz from the 15 Hz camera (`multiple_thread 1`: the back end solves every second frame).
- Start-up: LET-NET2 is loaded and run once before let_vins_node subscribes. On the laptop that first run took
  37 s: ONNX Runtime 1.22 has no kernels for its Blackwell GPU, so CUDA compiled them first. The Jetson's build is
  for the Orin's GPU (sm_87), so it shouldn't wait that long; still, wait for `subscribed:` in its log (vio_pose
  says "no pose yet" until then) before taking off.
- LET-VINS's `global` has another yaw than OpenVINS's (~90 deg apart on hover_1): compare the two only after a yaw
  alignment; the mocap GT is anchored on each run's first pose, so it is unaffected.
- IMU noise: OpenVINS's values on the Vision (x10 for the propellers) as VINS-Fusion's discrete ones (x sqrt(200)).
  The X650's vibration is unknown: replay a flight with both before trusting either.
- td 0.004104 s (Kalibr, the same D435i's), fixed; the factory extrinsics from `/tf_static`, fixed.
- `vio_pose` publishes LET-VINS's pose in `global` like OpenVINS's (its own "world"); no covariance (`std -`).
- The camera stays 640x360x15 until the Jetson's load is measured (`top`, `tegrastats`).
- **Outdoors** (the GPS flights): the camera settings are the lab's: manual exposure 6000 us, gain 16
  (`camera.parameters` in `holybro_vio.yaml`). In sunlight the infrared images may saturate: record a short run on
  the field first (`record:=all`), look at the images, and lower `depth_module.exposure` until they don't. td was
  calibrated at 6000 us, and another exposure can shift it: if the VIO is off after the change, calibrate td again
  (Kalibr) at the new exposure. A D435i other than the Vision's needs its own td calibration in any case.

## 5. Offboard tests (px4_offboard_tests)

Outdoors on the GPS (section 2): powered on at the take-off spot, the local position valid. Every terminal:
`source ~/holybro_vio/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=10`, the agent running.
Each tool has `dry_run:=true` (sends nothing to PX4: telemetry, plan); the rate tools also `monitor:=true` (the
controller's output on the live state, props off, for hand tests).

| order | tool | flies | launch | keys |
|---|---|---|---|---|
| 1 | `hover_test` | Offboard take-off to 1 m, hover, land; PX4's position control | `hover_test.launch.py` | |
| 2 | `hover_and_move` | the same plus waypoints from the command line | `ros2 run px4_offboard_tests hover_and_move --config hover_and_move.yaml -w 0.5 0 -w 0 0` | |
| 3 | `teleop` | cmd_vel → PX4 velocity setpoints (you take off and switch to Offboard) | `teleop.launch.py` | `teleop_twist_keyboard` |
| 4 | `rate_hover_test` | take-off by PX4, then body rates + thrust from this package's controller: hover and steps, hand back, land | `rate_hover_test.launch.py` | |
| 5 | `rate_teleop` | the same take-off, then cmd_vel through the rate controller | `rate_teleop.launch.py` | `twist_keys --config rate_teleop.yaml` or `teleop_twist_keyboard` |
| 6 | `vel_to_rates` | cmd_vel → rates + thrust only while PX4 is in Offboard (RC takes off, switches, lands) | `vel_to_rates.launch.py` | `twist_keys --config vel_to_rates.yaml` |
| 7 | `rate_manual` | your p, q, r and T, no controller | `rate_manual.launch.py` | `rate_keys` |

Rates 4-7 need the hover thrust (section 3). The X650 configs: PX4 v1.17 topic names (`_v1`), take-off 1 m (hover)
or 1.5 m (teleop, manual), abort band 0.5-3.0 m above the take-off point and a 4 m fence (1.5 m for
rate_hover_test), for an open field. The keyboards (`twist_keys` reads the X11 key state) run on the laptop: only
cmd_vel crosses the Wi-Fi, and a lost stream brakes and holds (`cmd_vel.timeout_s`), or aborts for rate_manual
(0.3 s). Over ssh on the Jetson use `release: timing`. The laptop needs a Fast DDS profile with the Jetson's address
(a copy of `config/fastdds_laptop.xml` with it in place of 192.168.4.2).

## 6. Docker: the same setup on an x86 computer

`docker/` builds a ROS 2 Humble image for an x86 computer with an NVIDIA GPU (and the NVIDIA Container Toolkit), to
build the repository and replay runs off the Jetson. It holds only the dependencies: every apt package of
setup.yaml (read from setup.yaml itself), the CUDA 12.8 runtime with cuDNN 9, and ONNX Runtime 1.22.0's x64 GPU
release, which `~/onnxruntime` points to. The repository is mounted at `~/holybro_vio` as on the Jetson, so
setup.yaml and holybro_vio.yaml work unchanged. It derives from the vio_humble image this branch was first tested
in, without that image's SuperVINS-only parts, and with Ubuntu's Ceres 2.0 (the Jetson's) instead of 2.1.

```bash
cd ~/holybro_vio
docker compose -f docker/compose.yaml build        # once
docker compose -f docker/compose.yaml run --rm --user "$(id -u):$(id -g)" --name holybro_vio holybro_vio
# inside, once: the submodules, the agent, the workspace (onnxruntime has nothing to do in the image)
./setup_workspace.py --config setup.yaml sources check onnxruntime agent build
source ros2_ws/install/setup.bash
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 vio:=letvins   # a run copied into data/
```

- `--rm`: the container goes when its shell exits. `--user`: the files it writes into the repository are yours.
- The workspace's build and the runs stay in the repository (`ros2_ws/`, `data/`); the agent's build, the logs and
  CUDA's kernel cache in the volume `holybro_vio_home` (`docker volume rm holybro_vio_home` to start over).
- Docker's own network: a replay's topics stay in the container and don't reach the drone. rviz2 needs
  `xhost +local:` on the host first.
- `check` says `CUDA NOT found`, `cuDNN headers NOT found` and warns about the RealSense udev rules: expected here.
  The image has CUDA's and cuDNN's runtime libraries, which ONNX Runtime needs; nvcc and the headers are only for
  building ONNX Runtime (the onnxruntime step), which the image doesn't need.
- x86 only. On the Jetson everything runs natively (sections 1-5).

## What has been checked

In the laptop's Humble container (vio_humble image: x86, an RTX GPU, Ubuntu's OpenCV 4.5, Ceres 2.1, ONNX Runtime
1.22.0's x86 GPU release), 2026-12-10, on a copy of the repository:

- `sources`: both LET-VINS patches apply to LET-NET2 4713802 and the model is copied in. `check` reports as intended.
- `build`: all 8 packages build (camera_models, ov_core, ov_init, ov_msckf, holybro_vio, let_vins, px4_msgs,
  px4_offboard_tests), 7 min with 8 jobs. let_vins finds ONNX Runtime through its RPATH.
- `agent`: the standalone build (with ROS sourced in the shell) installs MicroXRCEAgent with its own Fast-DDS
  2.14.8; `agent.launch.py` starts it on UDP 8888.
- All 11 launch files parse; the offboard nodes import and run on Humble's rclpy (waiting for PX4's telemetry);
  rate_hover_test, rate_teleop and vel_to_rates refuse `hover_thrust: SET-ME`.
- Replays of `hover_1` (PX4 Vision, 120 s, `record:=all`) at 1x:

  | | poses | path | max height | final position |
  |---|---|---|---|---|
  | `vio:=openvins` | 14.9 Hz | 14.1 m | 1.63 m | (-0.19, 0.05, -0.05) m |
  | `vio:=letvins` | 7.5 Hz | 13.1 m | 1.47 m | (0.08, -0.36, -0.02) m |

  After a yaw-only alignment the two agree to 0.11 m RMS (max 0.26 m, height 0.04 m); LET-VINS's `global` is
  turned ~-92 deg in yaw from OpenVINS's (VINS-Fusion's world yaw convention; both are arbitrary, and the mocap GT
  is anchored on each run's first pose). No GT for hover_1, so this says they agree, not which is right.
  LET-VINS: LET-NET2 2 ms per image on that GPU, front end ~14 ms per stereo frame, 15 Hz kept, no drops. LET-NET2's
  first inference took 37 s (CUDA compiling kernels for the laptop's Blackwell GPU); the player waits for it.
- Found and fixed by these runs: `letvins_start.py` wasn't executable (with `--symlink-install` the installed script
  is the source file); px4_offboard_tests' package.xml had been left out.

## Not tested / open

- Everything on the X650 and the Jetson: the ONNX Runtime build (aarch64, CUDA), LET-NET2's speed on the Orin Nano,
  the D435i's IMU through apt's librealsense on the Jetson, the baseboard's Ethernet addresses.
- The X650's hover thrust, vibration (IMU noise), and the heights in the configs for your field.
- PX4 v1.17's message definitions against px4_msgs release/1.17 on the real firmware.
- The kit GPS's wander at these low heights and small fences (no RTK).
- The camera's exposure outdoors, and td at that exposure.
- Feeding the VIO to PX4: not needed while PX4 flies on its GPS; only for flights without GPS (indoors).
