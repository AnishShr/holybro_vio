# holybro_vio

Visual-inertial odometry on board the Holybro PX4 Vision Autonomy Development Kit. It runs
[OpenVINS](https://github.com/rpng/open_vins) v2.7 (MSCKF filter, KLT front end, CPU only) live on the kit's companion
computer with its front RealSense D435i. The camera's two infrared images and its IMU are used. Everything runs on
board; by default nothing goes over the Wi-Fi.

| | |
|---|---|
| Companion | UP Core: Intel Atom x5-Z8350 (4 cores), 4 GB RAM, no GPU |
| OS / ROS | Ubuntu 22.04, ROS 2 Humble (native) |
| Camera | Intel RealSense D435i, front: infra1 + infra2 640x360 at 15 Hz, IMU at ~200 Hz, IR projector off |
| Laptop | edits this repository and copies it to the companion over the `pixhawk4` Wi-Fi (companion `192.168.4.2`) |

It follows the Jackal's OpenVINS setup ([vins_visual_inertial_odometry](https://github.com/AnishShr/vins_visual_inertial_odometry),
ROS Noetic):
- the same stock front end and filter;
- static calibration: the driver's factory intrinsics and extrinsics, plus the Kalibr time offset;
- the config is written from the live camera at each start.

It is ported to ROS 2 and adjusted for a drone and a slow CPU.

## What runs

| launch | starts |
|---|---|
| `holybro_vio.launch.py` | the two below, from one YAML |
| `realsense.launch.py` | `realsense2_camera_node`: infra1 + infra2, fixed exposure 6000 us, projector off; IMU united at ~200 Hz |
| `openvins.launch.py` | `openvins_start.py` → `run_subscribe_msckf`; `vio_status.py`; optionally `ros2 bag record` |

- `openvins_start.py` waits for the camera (camera_info, images, IMU, `/tf_static`). It writes
  `<run_dir>/openvins/` from `config/openvins/` and the camera's calibration, then becomes OpenVINS's node
  (`/ov_msckf/...`).
- `vio_status.py` prints one line per second.
- The bag (`record:=true`) holds the input and the estimate.

## Layout

- `ros2_ws/src/holybro_vio/`: this repository's ROS 2 package:
  - `launch/`
  - `config/holybro_vio.yaml`: DDS, camera, which cameras OpenVINS uses, files
  - `config/openvins/`: OpenVINS's own tuning
  - `scripts/`
  - `patches/`
- `ros2_ws/src/open_vins`: git submodule, rpng/open_vins v2.7 (93adc24), with `patches/openvins_drone_live.patch`
  applied by `setup_workspace.py sources`.
- `setup.yaml` + `setup_workspace.py`: the setup steps `sources | sync` on the laptop and `check | build` on the
  companion, with `--dry-run`.
- `data/` (runs, bags, on the companion) is not in git.

## Installation

The companion has no internet as a rule, so the sources are prepared on the laptop and copied over. Only OpenVINS's
three packages go across (~2 MB rather than ~400 MB).

**1. On the laptop: clone, prepare the sources, copy them to the companion**

```bash
git clone --recursive git@github.com:AnishShr/holybro_vio.git ~/holybro_vio
cd ~/holybro_vio
./setup_workspace.py --config setup.yaml sources sync
```

- `sources` initialises the OpenVINS submodule and applies the patch.
- `sync` rsyncs the repository to `robot@192.168.4.2:holybro_vio/` (`companion` in `setup.yaml`). It excludes `.git`
  and OpenVINS's data, evaluation and docs. It leaves the companion's `build/`, `install/`, `log/` and `data/` alone.
- Run `sync` again after every change here.

**2. On the companion: packages**

```bash
cd ~/holybro_vio
./setup_workspace.py --config setup.yaml check
```

`check` prints the `sudo apt install ...` line for whatever is missing. Installing needs internet: run
`~/companion_internet/companion_internet.sh up` on the laptop first, and `down` afterwards. `check` also warns if the
RealSense udev rules are missing; without them the IMU fails with "Permission denied".

**3. On the companion: build**

```bash
tmux new -s build
cd ~/holybro_vio && ./setup_workspace.py --config setup.yaml build
```

The build is `colcon build --packages-up-to holybro_vio` with `MAKEFLAGS=-j2`. On the Atom it takes an hour or more,
so run it in tmux: the ssh link over the Wi-Fi may drop.

If it stops with `Killed signal terminated program cc1plus`, the build ran out of the 4 GB of memory. Set
`colcon.jobs: 1` in `setup.yaml` and run `build` again.

## Run (on the companion, over ssh)

Start with the drone on the ground, still, motors off. OpenVINS initialises once the IMU has been still for about
2 s, then you can arm and take off.

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch holybro_vio holybro_vio.launch.py                 # camera + OpenVINS + status line
ros2 launch holybro_vio holybro_vio.launch.py save:=true      # keep the run: ~/holybro_vio/data/<run>/
ros2 launch holybro_vio holybro_vio.launch.py record:=true    # + bag of the input and the estimate (saves too)
ros2 launch holybro_vio holybro_vio.launch.py run:=hover_1    # the run's folder name (default: the start time)
```

Or in two terminals, so OpenVINS can be restarted without restarting the camera:

```bash
ros2 launch holybro_vio realsense.launch.py
ros2 launch holybro_vio openvins.launch.py [save:=true] [record:=true]
```

All three take `config:=` (default `holybro_vio.yaml`): a file name in the package's `config/`, or a path.

The status line:

```
[vio_status] 15.0 Hz, delay 48 ms (max 71), at (0.12, -0.03, 0.85) m, std 0.02 m, 3.2 m travelled
```

| field | meaning |
|---|---|
| Hz | poses per second (one per processed image) |
| delay | now minus the newest pose's capture time |
| at | the IMU's position in OpenVINS's world frame `global` (z up, origin where it initialised) |
| std | the position's standard deviation from the filter |
| travelled | path length since initialisation |

Before initialisation the status line says that no pose has come yet.

**Topics:**
- `/ov_msckf/poseimu` (PoseWithCovarianceStamped, one per image)
- `/ov_msckf/odomimu` (Odometry at the IMU rate, computed only while someone subscribes)
- `/ov_msckf/pathimu`, `/ov_msckf/trackhist` (the tracking image, only while someone subscribes)

The pose is the IMU's (`camera_imu_optical_frame`: z forward, x right, y down).

**Files:**
- Without `save`/`record`: only OpenVINS's config, in `/tmp/holybro_vio/<run>/openvins/`.
- With them, in `~/holybro_vio/data/<run>/`:
  - `holybro_vio.yaml` (the settings used)
  - `openvins/` (the config)
  - `openvins_timing.txt` (OpenVINS's per-image timing)
  - `trajectory.txt` (TUM, from poseimu)
  - `bag/` (with `record`)

**DDS:** every process gets `ROS_DOMAIN_ID` 10 and `ROS_LOCALHOST_ONLY` 1 (`dds` in `holybro_vio.yaml`). To look at
the topics from another ssh shell:

```bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1; ros2 daemon stop
ros2 topic echo /ov_msckf/poseimu --once
```

With `localhost_only: false` the laptop can see the topics. Subscribe to poses only there, never images: the pixhawk4
relay carries ~4-5 Mbit/s, shared with QGC.

## CPU: if the Atom can't keep up

OpenVINS runs its whole update for an image inside the IMU callback. If an update takes longer than the time between
images, two things show:
- `delay` climbs above roughly 100-150 ms and stays there;
- OpenVINS prints `[holybro_vio]: the update is slower than the camera: N image(s) dropped`. The patch then drops the
  oldest waiting images (`max_camera_queue: 2`), so the estimate stays current instead of falling further behind.

Steps, cheapest in accuracy first:

1. `track_frequency: 8.0` in `config/openvins/estimator_config.yaml`: every second image (7.5 Hz).
2. `num_pts: 100` (now 150), `max_slam: 15` (now 25).
3. `depth_module.infra_profile: 480x270x15` in `holybro_vio.yaml`. Also set `min_px_dist: 11` (15 is for 640 px wide
   images).
4. `openvins: camera: infra1` (monocular). This is roughly half the tracking work, but scale then comes from the IMU
   alone.

Check with `top` on the companion (the driver and OpenVINS should leave some idle), and with `openvins_timing.txt`
(`save:=true`).

## Settings worth knowing

- **Time offset** `timeshift_cam_imu: 0.004104` (`config/openvins/estimator_config.yaml`): Kalibr on this D435i at
  exposure 6000 us. If you change `depth_module.exposure`, it changes by about minus half the exposure change (the
  image stamp is at the end of the exposure).
- **Initialisation:** static, with zero-velocity updates (`try_zupt`) until the first motion only
  (`zupt_only_at_beginning: true`). It needs the drone still, so start it before arming: idle propellers shake the
  IMU.
- **IMU noise** (`config/openvins/kalibr_imu_chain.yaml`): OpenVINS's D455/BMI055 values, as on the Jackal. If it
  drifts or diverges in flight but not when the drone is carried by hand, the propellers' vibration is the suspect:
  raise `accelerometer_noise_density` (e.g. x5) first.
- **Changes from the Jackal's OpenVINS config** are marked `holybro_vio` in `estimator_config.yaml`:
  - verbosity WARNING (INFO prints ~15 lines per image; INFO also shows the initialisation)
  - ZUPT only at the start
  - a smaller state (max_slam 25, max_msckf_in_update 30)
  - num_pts 150
  - track_frequency 16 (every image of the 15 Hz camera)
  - two OpenCV threads
- **OpenVINS's own tf** (global → imu at the IMU rate) is off (`openvins: publish_tf`): nothing on board uses it.
- Edits to `launch/` and `config/` need no rebuild (`--symlink-install`), but they do need a `sync` from the laptop.

## The OpenVINS patch

`ros2_ws/src/holybro_vio/patches/openvins_drone_live.patch` changes only `ov_msckf/src/ros/ROS2Visualizer.{cpp,h}`:

1. **IMU queue.** The IMU subscription keeps 1000 messages, as the ROS 1 node's queue does. Stock v2.7 uses
   `SensorDataQoS()`, which keeps 5. The update runs inside the IMU callback, and all of the node's callbacks share
   one mutually exclusive group, so IMU messages wait during an update. With 5 places, any update longer than 25 ms
   loses IMU data. On the laptop updates are shorter than that; on the Atom they won't be.
2. **Camera queue limit.** The node parameter `max_camera_queue` (from `holybro_vio.yaml`) caps the camera queue; 0
   means no limit, as in stock OpenVINS.

## Not done yet

- Feeding PX4 (`/fmu/in/vehicle_visual_odometry` through the uXRCE-DDS agent).
- A view on the laptop.
- Loop closure.
