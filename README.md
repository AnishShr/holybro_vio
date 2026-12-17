# holybro_vio: VIO and PX4 offboard tests on the Holybro X650 with a Jetson Orin NX (JetPack 7.2, ROS 2 Humble in a container)

Branch `jetson_humble` (from `jetson_jazzy`, which runs ROS 2 Jazzy natively on the same Jetson; `jetson_x650` is for
JetPack 6). Visual-inertial odometry on board the Holybro X650 development kit with the Pixhawk Jetson Baseboard: a
Pixhawk 6X and a Jetson on one board, joined by an internal Ethernet switch. The Jetson here is an Orin NX on JetPack
7.2.2 (Ubuntu 24.04), and ROS 2 Humble runs there in a container (`docker/jetson`, "The Jetson (once)") that
uses the Jetson's own CUDA, cuDNN and TensorRT. The front RealSense D435i is on the Jetson's USB 3; its two infrared
images and its IMU are used. On the Jetson, in that container, it runs:

- **VIO**: [OpenVINS](https://github.com/rpng/open_vins) v2.7 (MSCKF filter, KLT front end, CPU) or **LET-VINS**
  ([LET-NET2](https://github.com/linyicheng1/LET-NET2)'s features on the GPU through ONNX Runtime's CUDA or TensorRT
  provider, with VINS-Fusion's back end), chosen with `vio:=openvins|letvins`. The camera pose, the status line,
  the bag, the GT (PX4's local position live; in replays that or the mocap's), the GNSS and the replays are the same
  for both.
- **PX4 over uXRCE-DDS**: the agent, over the baseboard's Ethernet, and the offboard tests of `px4_offboard_tests`:
  hover, cmd_vel velocity teleop, and body rates + thrust. They fly outdoors on PX4's own GPS. The VIO rides along:
  it isn't fed to PX4.

| | |
|---|---|
| Flight controller | Pixhawk 6X on the Pixhawk Jetson Baseboard, PX4 v1.17.0 |
| Companion | Jetson Orin NX (16 GB or 8 GB: `free -h` tells), JetPack 7.2.2 (L4T r39.2: CUDA 13.2, cuDNN 9.20, TensorRT 11.4) |
| OS / ROS | Ubuntu 24.04 on the Jetson; ROS 2 Humble (Ubuntu 22.04) in the container `jetson_humble`, with JetPack's CUDA, cuDNN and TensorRT mounted in |
| Camera | Intel RealSense D435i, front: infra1 + infra2 640x360 at 15 Hz, IMU at ~200 Hz, IR projector off; driver built from source in the container (RSUSB) |
| GPU | LET-NET2 through ONNX Runtime 1.29.1 with its CUDA and TensorRT providers, built in the container for the Orin's GPU (sm_87) ("TensorRT") |
| PX4 link | uXRCE-DDS over the baseboard's switch: Jetson 10.41.10.1, PX4 10.41.10.2, UDP 8888, ROS domain 10 |
| Local position | PX4's EKF on the kit's GPS, outdoors |
| Laptop | QGC, the keyboards of the teleop tests, the mocap client; copies of the runs, replays and plots |

**Status (2026-12-17):** the container passes its checks on the Orin NX (GPU, TensorRT 11.4, ROS 2, the D435i's
infrared images and IMU); this repository hasn't been built there yet, and nothing has flown. Built and replayed on
the laptop (Jazzy natively, Humble in a container), including LET-NET2 on TensorRT: "What has been checked",
"Not tested / open".

## What runs

| launch | starts |
|---|---|
| `holybro_vio.launch.py` | the camera and the VIO (`vio:=openvins` or `letvins`) (+ `gnss.launch.py` with `gnss:=true`), from one YAML |
| `realsense.launch.py` | `realsense2_camera_node`: infra1 + infra2, fixed exposure 6000 us, projector off; IMU united at ~200 Hz |
| `openvins.launch.py` | `openvins_start.py` → `run_subscribe_msckf`; `vio_pose.py`; `px4_gt.py` (the GT: PX4's local position); `ros2 bag record` |
| `letvins.launch.py` | the same with `letvins_start.py` → `let_vins_node` (LET-VINS) |
| `gnss.launch.py` | the GNSS on `/holybro_vio/gnss_fix` (gps_msgs/GPSFix), from `gnss.source`: `gnss_fix.py` (a UM982 on the Jetson's USB) or `gnss_relay.py` (any GNSS topic, e.g. PX4's GPS) |
| `replay.launch.py` | the same, fed from a recorded run's bag instead of the camera (`replay_play.py` → `ros2 bag play`); `vio:=`; the GT from the bag (`ground_truth:=px4\|mocap\|none`, `gt_topic:=`: `px4_gt.py` or `gt_pose.py`); `pose_view.py`, a window with the path (`view:=true`) |
| `px4_offboard_tests` | `agent.launch.py` (PX4's uXRCE-DDS agent) and the offboard tests ("Offboard tests") |

- `openvins_start.py` waits for the camera (camera_info, images, IMU, `/tf_static`). It writes
  `<run_dir>/openvins/` from `config/openvins/` and the camera's calibration, then becomes OpenVINS's node
  (`/ov_msckf/...`).
- `letvins_start.py` does the same for LET-VINS: `<run_dir>/letvins/` from `config/letvins/`, then `let_vins_node`
  (`/let_vins_estimator/...`).
- `vio_pose.py` turns the estimator's IMU pose into the **VIO camera pose** (`/holybro_vio/camera_pose`). It hangs
  the camera driver's static TF tree under the VIO's world frame `global` (`/tf` `global` → `camera_link`: one
  tree), and prints one status line per second.
- `px4_gt.py` (every live run) republishes PX4's local position (EKF2's, from
  `/fmu/out/vehicle_local_position_v1`) as nav_msgs/Odometry on **`/holybro_vio/px4_pose`**: the GT of every live
  run ("Ground truth: PX4's local position").
- `gt_pose.py` (only in replays with `ground_truth:=mocap`) turns the recorded mocap pose of the drone into the **GT
  camera pose** (`/holybro_vio/gt_camera_pose`). It places it on the VIO's first camera pose, so both start at the same
  pose ("The mocap, for replays").
- The GNSS (`gnss.launch.py`, or `gnss:=true`) comes out on one topic, `/holybro_vio/gnss_fix` (gps_msgs/GPSFix),
  whatever gives it (`gnss.source`): `gnss_fix.py` reads a dual-antenna UM982 on the Jetson's USB (RTK position and
  heading), or `gnss_relay.py` republishes another GNSS topic, e.g. PX4's GPS ("GNSS").
- The bag records the VIO poses by default (`record:=poses`). `record:=all` adds the input (images, IMU) for replays
  through either estimator, and `record:=none` records nothing. It also records the GTs' sources as received: PX4's
  local position, and the mocap's pose while the laptop's mocap client publishes it (the lab). `gnss:=true` adds
  `/holybro_vio/gnss_fix`.
- `replay.launch.py` runs OpenVINS or LET-VINS again on such a run, with the current settings and at any speed
  ("Replay a run through the VIO"), with a GT from the bag: PX4's local position (the default) or the mocap's pose,
  from the recorded topic or another one (`gt_topic:=`). Its window (`pose_view.py`, `view:=true` by default) draws
  the camera path as it is estimated and the GT's, from zero position and heading. For a live run the same window
  runs on the laptop (`tools/view_laptop.launch.py`), with PX4's local position as the GT.
- No text files are written: what a run produces is in its bag, to replay and view in rviz (`config/view.rviz`) or a
  plotter of your own.

## Layout

- `ros2_ws/src/holybro_vio/`: this repository's ROS 2 package:
  - `launch/`
  - `config/holybro_vio.yaml`: DDS, camera, which cameras the VIO uses, the camera pose, files, the bag, replays,
    the GTs (PX4's, the mocap's), the GNSS
  - `config/openvins/`: OpenVINS's own tuning; `config/letvins/vins_settings.yaml`: LET-VINS's (VINS-Fusion's)
  - `config/view.rviz`: rviz view of the VIO poses and the GT (a replayed bag, or live)
  - `config/fastdds_laptop.xml`: the laptop's DDS profile ("DDS")
  - `scripts/`, `patches/`, `models/letnet2_desc.onnx` (LET-NET2's published weights as ONNX)
- `ros2_ws/src/open_vins`: git submodule, rpng/open_vins v2.7 (93adc24), with `patches/openvins_drone_live.patch` and
  `patches/openvins_jazzy.patch` (Jazzy's header names).
- `ros2_ws/src/LET-NET2`: git submodule, linyicheng1/LET-NET2 4713802, with `patches/letvins_ros2.patch` (the ROS 2
  port), `patches/letvins_jetson.patch` (camera_models as an ament package, the ONNX Runtime path + RPATH, no
  result file, `publish_tf`/`publish_path`/`max_image_queue`) and `patches/letvins_jetson_jazzy.patch` (Jazzy's header
  names, `let_device: tensorrt`, `let_net_check`).
- `ros2_ws/src/px4_msgs`: git submodule, PX4/px4_msgs `release/1.17` (the firmware must be v1.17).
- `ros2_ws/src/px4_offboard_tests`: the offboard tests with the X650's configs, their SITL copies (`*_sitl.yaml`,
  "Offboard tests in SITL") and `agent.launch.py`.
- `third_party/Micro-XRCE-DDS-Agent`: git submodule, eProsima v2.4.3, built outside the workspace (the `agent` step).
- `setup.yaml` + `setup_workspace.py`: the setup steps `sources | sync | check | ceres | onnxruntime | agent | build`,
  with `--dry-run`.
- `tools/`: on the laptop: the mocap client (`mocap_laptop.launch.py`), the live window (`view_laptop.launch.py`),
  `plot_vio_gt.py`, `bag_for_humble.py` (a bag recorded by Jazzy, for Humble; this branch's Jetson records Humble
  bags).
- `docker/`: a Humble image to build and replay off the Jetson, on an x86 computer with an NVIDIA GPU ("Docker"). The
  same sources build on Humble and Jazzy.
- `docker/jetson/`: the Jetson's container: its Dockerfile, compose file and `jetson_humble.py` (its setup and
  checks) ("The Jetson (once)").
- `data/` (runs, bags) is not in git.

## The Jetson (once)

ROS 2 Humble runs on the Jetson in a container: `docker/jetson`, image `jetson_humble`. The image brings Ubuntu 22.04
with Humble, OpenCV 4.5, Ceres 2.0, the D435i's driver (built from source, below) and CMake 3.31. It has no CUDA,
cuDNN or TensorRT: the container uses the Jetson's own, JetPack's, mounted read only at their usual paths by
`docker/jetson/compose.override.yaml`, which `jetson_humble.py mounts` writes on the Jetson (not in git; `docker
compose` reads it with `compose.yaml` by itself). The GPU driver comes in through the NVIDIA runtime. So nothing that
needs CUDA is built into the image: ONNX Runtime and the workspace are built in the container, against JetPack's
libraries.

**Why this works.** NVIDIA builds these libraries for older Linux systems. On the Jetson (JetPack 7.2.2: CUDA 13.2,
cuDNN 9.20, TensorRT 11.4), `mounts` found that the newest versions they need are glibc 2.34, libstdc++ GLIBCXX 3.4.30
and CXXABI 1.3.13 (all from libnvinfer), and Ubuntu 22.04 has 2.35, 3.4.30 and 1.3.13.

The repository is `~/holybro_vio`, on the Jetson and in the container (mounted). The container's home is the Docker
volume `jetson_humble_home`: what the setup builds outside the workspace (`~/ceres`, `~/onnxruntime`, which takes
hours, `~/microxrcedds_agent`), `~/.ros` and TensorRT's engines (`~/.cache`) stay there when the container goes. The
workspace build and the runs stay in the repository (`ros2_ws/`, `data/`). `docker volume rm jetson_humble_home`
starts the home over.

| `docker/jetson/` | |
|---|---|
| `Dockerfile` | `ros:humble-ros-base` (arm64), plus setup.yaml's apt list (keep the two in step); librealsense 2.59.2 with its RSUSB backend and `realsense2_camera` 4.59.2 against it in `/opt/realsense_ws`; CMake 3.31 in `/opt/cmake` (not on `PATH`) |
| `compose.yaml` | The GPU (`runtime: nvidia`), the Jetson's network and shared memory, devices, the udev rules, `ROS_DOMAIN_ID=10`, the repository at `~/holybro_vio`, the home volume |
| `jetson_humble.py` + `jetson_humble.yaml` | The container's setup and checks (below). Every setting is in the YAML; `--dry-run` writes and starts nothing |
| `checks/gpu_check.cu` | Runs a CUDA kernel, a cuBLAS SGEMM and a cuDNN ReLU on the GPU, and checks each result |

1. **JetPack 7.2.2** (L4T r39.2: Ubuntu 24.04, CUDA 13.2, cuDNN 9.20, TensorRT 11.4), as it is on the Jetson
   (`cat /etc/nv_tegra_release` says R39), with `sudo apt install nvidia-jetpack`: the container takes CUDA's compiler,
   cuDNN's and TensorRT's headers and libraries and `trtexec` from it. ONNX Runtime's build also needs TensorRT's
   plugin headers (`libnvinfer-headers-plugin-dev`, part of it). Highest power mode: `sudo nvpmodel -q` shows it,
   `sudo nvpmodel -m 0` sets MAXN.
2. **Docker with the nvidia runtime**, on the Jetson: `docker info | grep -i runtimes` must list `nvidia`. If Docker
   isn't there, install Docker's own packages (`docker-ce docker-ce-cli containerd.io docker-buildx-plugin
   docker-compose-plugin`, from Docker's apt repository); Ubuntu's `docker-compose-v2` clashes with Docker's
   `docker-compose-plugin` when that is installed. Then `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl
   restart docker`, and your user into the `docker` group: `sudo usermod -aG docker $USER`, then log in again. Also
   `sudo apt install python3-yaml git` (`jetson_humble.py` runs on the Jetson itself too).
3. **The RealSense udev rules**, on the Jetson (the container reads them from there). Without them only root can open
   the D435i:

   ```bash
   sudo curl -fsSL https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules \
        -o /etc/udev/rules.d/99-realsense-libusb.rules
   sudo udevadm control --reload-rules && sudo udevadm trigger      # then replug the camera
   ```

4. **Memory and swap**: `free -h` (the Orin NX has 16 GB or 8 GB; the container shares it). setup.yaml's job counts
   are for 16 GB (`--parallel 4` in `onnxruntime.build_args`, `ceres.jobs` 4, `agent.jobs` 4, `colcon.jobs` 4). On
   8 GB use `--parallel 2`, `colcon.jobs` 3. Add swap before the ONNX Runtime build (8 GB; 16 GB on the 8 GB module):
   `sudo fallocate -l 8G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile`.
   A `Killed signal terminated program cc1plus` (or nvcc's) in a build is the memory: fewer jobs, more swap.
5. **The laptop and the Jetson.** The laptop reaches the Jetson by ssh, over a network they share (the Jetson's
   Wi-Fi, or a cable on the bench): `ssh <user>@<jetson>` below. The Jetson needs internet for the setup (the image,
   the clones, the ONNX Runtime and agent builds). Builds and runs go inside **tmux** on the Jetson, a container shell
   in each window, so a dropped connection only ends the ssh session, not the container, the build or the run:

   | to | do |
   |---|---|
   | start a session | `tmux new -s <name>` |
   | leave it running (detach) | Ctrl-b, then d |
   | come back to it | `tmux attach -t <name>` (`tmux ls` lists the sessions) |
   | open a second window | Ctrl-b, then c |
   | switch windows | Ctrl-b, then n |
   | scroll back | Ctrl-b, then [ ; arrow keys or PgUp; q to stop |

6. **The repository**, on the Jetson: `git clone -b jetson_humble https://github.com/AnishShr/holybro_vio.git
   ~/holybro_vio`. Later changes: `git -C ~/holybro_vio pull`.
7. **The container, checked step by step.** On the Jetson, in tmux:

   ```bash
   cd ~/holybro_vio/docker/jetson
   ./jetson_humble.py --config jetson_humble.yaml mounts host smoke     # before building anything
   docker compose build                                                  # ~30 min the first time
   docker compose run --rm --user "$(id -u):$(id -g)" --name jetson_humble jetson_humble
   # now in the container, in ~/holybro_vio; the D435i plugged in
   cd docker/jetson && ./jetson_humble.py --config jetson_humble.yaml deps gpu tensorrt ros realsense
   ```

   | step | where | what it shows |
   |---|---|---|
   | `mounts` | Jetson | Which JetPack files the container gets, and that none needs a newer glibc or libstdc++ than Ubuntu 22.04 has; writes `compose.override.yaml` |
   | `host` | Jetson | JetPack, the driver's CUDA vs the toolkit's, Docker with the nvidia runtime, the free disk, the udev rules |
   | `smoke` | Jetson, in the base image | JetPack's CUDA (a kernel, cuBLAS, cuDNN) and TensorRT run in Ubuntu 22.04, before the build (pulls `ros:humble-ros-base`, ~250 MB; the repository mounted read only) |
   | `deps` | container | ROS 2 Humble, Ceres, OpenCV, `realsense2_camera` and the other packages and Python modules are there |
   | `gpu` | container | The same GPU check, in the built image |
   | `tensorrt` | container | TensorRT builds an LET-NET2 engine at 640x360 (the package's model) and times it. FP32 only: TensorRT 11 takes the precision from the model |
   | `ros` | container | DDS works between processes: `ros2 topic echo` receives what the script publishes |
   | `realsense` | container | The D435i with this branch's camera settings: both infrared streams at about 15 Hz and the IMU at about 200 Hz |

   Each step ends PASS, WARN or FAIL, then a summary. The full output of every program the steps run is in
   `docker/jetson/logs/`. After a JetPack update, run `mounts` again (the file names carry version numbers), then start
   a new container. To check the network to the laptop too: `ros.hold` 60 in `jetson_humble.yaml`, the `ros` step
   again, and on the laptop (domain 10, the drone's DDS profile: "DDS") `ros2 topic echo /jetson_humble_check`.
   If one fails:
   - `mounts`: "... need a newer glibc or libstdc++ than Ubuntu 22.04's": JetPack's libraries can't be used from a
     Humble container (the fallback is branch `jetson_jazzy`: Jazzy natively). "none of ... is installed": step 1.
   - `smoke`: "no /usr/bin/trtexec": find it with `dpkg -L libnvinfer-bin`, set `tensorrt.trtexec` and its folder in
     `mounts.prefixes`, then `mounts` again.
   - `smoke` or `gpu`: `gpu_check` fails with a CUDA error, or `nvcc` can't find a header or library: the logs
     (`smoke_gpu_check.log`, `gpu_nvcc.log`).
   - `gpu` or `tensorrt`: "isn't mounted": `compose.override.yaml` was missing when the container started: `mounts`
     on the Jetson, then a new container.
   - `realsense`: "nothing on /camera/imu" but the images arrive: the driver isn't the image's RSUSB build (below).
     `ldd $(ros2 pkg prefix realsense2_camera)/lib/librealsense2_camera.so | grep realsense2` should point to
     `/usr/local/lib`. "No RealSense devices" in `logs/realsense_driver.log`: the udev rules (3.), the USB cable and
     port (USB 3), `lsusb`.
8. **Shells in the container.** The first window starts it (`docker compose run ...` in `~/holybro_vio/docker/jetson`,
   as above), the others join it:

   ```bash
   docker exec -it --user "$(id -u):$(id -g)" jetson_humble bash
   ```

   Every shell has Humble and the camera driver sourced, and `ROS_DOMAIN_ID` 10, and starts in `~/holybro_vio`. The
   container goes when its first shell exits (`--rm`): close that one last. `--user`: what it writes stays yours
   (without it the shell is root, and git refuses the repository). It uses the Jetson's network and shared memory, so
   PX4's agent, the laptop and the mocap see its topics as the Jetson's. From here on, **"on the Jetson" means in such
   a shell**, unless it says the Jetson's host (tmux, `docker`, `nvpmodel`, swap, udev rules, `tegrastats`). After a
   change to `docker/jetson/Dockerfile` (a `git pull` that brings one), `docker compose build` again on the host:
   only the layers from the change on are rebuilt.
9. **The workspace**, in the container (inside tmux: the builds take hours):

   ```bash
   ./setup_workspace.py --config setup.yaml sources   # submodules, patches, the LET-NET2 model
   ./setup_workspace.py --config setup.yaml check     # what is missing; CUDA, cuDNN, TensorRT, the camera driver
   ./setup_workspace.py --config setup.yaml ceres onnxruntime agent build
   ```

   - **`sources`** initialises the submodules at their pinned commits, applies the patches and copies the LET-NET2
     model in. Expect `... patch(es) applied` the first time and `patched already` after that. If a patch has changed
     since a submodule was patched, `sources` stops and prints the command that resets the submodule; run it, then
     `sources` again, and `build` again (a patch change needs a rebuild).
   - **`check`** installs nothing. It reports the ROS 2 it uses (Humble), the apt packages that are missing, the Python
     modules it can't import, the RealSense udev rules, OpenCV's version, CUDA, cuDNN and TensorRT, whether Ceres,
     ONNX Runtime and the agent are installed, and the memory, swap and cores. In the container everything is there:
     `realsense2_camera: built from source (/opt/realsense_ws/...)`, the Jetson's udev rules (mounted), CUDA 13.2,
     cuDNN 9.20 and TensorRT 11.4 (JetPack's, mounted). A missing package means the image is older than
     `docker/jetson/Dockerfile`: `docker compose build` again on the host. `WARNING: the onnxruntime step needs ...`
     names the JetPack packages to install on the host (then `mounts` and a new container).
   - **`ceres`** (once, ~15 min) builds Ceres 2.1.0 into `~/ceres`, without CUDA, LAPACK or SuiteSparse (the
     estimators solve with DENSE_SCHUR). The image has Ubuntu 22.04's 2.0 too, which would do; `build` uses 2.1
     (`-DCeres_DIR`), the version of every setup of this branch, and the programs find `libceres.so.3` by their RPATH.
   - **`onnxruntime`** (once, hours, ~10 GB in `~/onnxruntime_src`) builds ONNX Runtime v1.29.1 with its CUDA and
     TensorRT providers for the Orin's GPU (sm_87) into `~/onnxruntime`, against JetPack's CUDA 13.2, cuDNN 9.20 and
     TensorRT 11.4 as mounted in the container, with the image's CMake (`/opt/cmake`: ONNX Runtime needs 3.28 or newer,
     Ubuntu 22.04's is 3.22), without ROS's environment. It first checks every header and library it needs, and
     applies this repository's patch to the checkout (`onnxruntime.patches`): ONNX Runtime's workaround for a CUDA
     header that GCC rejects (`cub/device/device_transform.cuh`: "global qualification of class name is invalid") is
     on for CUDA 13.3 only, and 13.2 needs it too. There is no published C++ build of it for the Jetson; versions
     before 1.24.4 don't build with CUDA 13.
   - **`agent`** (once, ~30 min) builds PX4's uXRCE-DDS agent with its own Fast-DDS into `~/microxrcedds_agent`. It
     isn't built in the colcon workspace, so it brings the Fast-DDS and Fast-CDR v2.4.3 was released with (Humble's
     Fast-CDR is 1.0, too old for it).
   - **`build`**: `colcon build --packages-up-to holybro_vio let_vins px4_offboard_tests` (and what they need), 4
     jobs (`colcon.jobs`; 3 on the 8 GB module). **Done:** `Summary: 8 packages finished`, then
     `[setup] built; in each terminal: source .../install/setup.bash`. Any other error: copy the first error message
     (scroll back in tmux) and stop there.
   - Detach from tmux during the builds (Ctrl-b, then d) and come back with `tmux attach -t <name>`. `ceres`,
     `onnxruntime` and `agent` skip once installed (in the home volume). Each step has `--dry-run`.
   - A rebuild is needed after changes to a submodule or a patch, and after a new file in the package (a new script,
     launch or config file) or a change to its `CMakeLists.txt`. Edits to existing launch, config and script files
     need none (`--symlink-install`).
   - Or prepare the sources on the laptop and copy them over: set `companion.ssh` in setup.yaml to `<user>@<jetson>`,
     then `./setup_workspace.py --config setup.yaml sources sync` on the laptop and `check ceres onnxruntime agent
     build` in the container. `sync` rsyncs the repository into `~/holybro_vio` on the Jetson without `.git`,
     OpenVINS's data and docs and LET-NET2's unbuilt parts, and leaves the Jetson's `build/`, `install/`, `log/` and
     `data/` alone; it overwrites edits made on the Jetson (and `git pull` there no longer works: no `.git`).

10. **RealSense**: the container's `realsense2_camera` (4.59.2) runs on librealsense 2.59.2 built with its RSUSB
    backend, which reads the camera's images and IMU over USB. ROS's apt librealsense reads the IMU through the
    kernel's HID sensor drivers, and JetPack 7.2.2's kernel has none (`CONFIG_HID_SENSOR_HUB is not set`): with it
    the images come but the IMU never does. The `realsense` check (7.) has already run the driver with this branch's
    camera settings.

## PX4 (Pixhawk 6X)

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

**Safety parameters:**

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
`/fmu/in/vehicle_visual_odometry`); this branch doesn't send one. Indoors, fly by RC in a mode that needs no position
(Stabilized, Altitude), and no offboard tests.

## Hover thrust (before any rate flight)

The rate tools rate_hover_test, rate_teleop and vel_to_rates fly with their own controller and need the X650's
normalized hover thrust; so does rate_manual's keyboard rate_keys, for its height hold. Their configs hold
`hover_thrust: SET-ME`, and they (rate_keys for rate_manual) refuse to start until it is a number. Measure it:

1. Fly a Position-mode hover with the RC, ~30 s, with the battery and payload of the tests (the first flight, step 5
   below, can be it).
2. During the hover, QGC > Analyze Tools > MAVLink Console: `listener hover_thrust_estimate`, or afterwards the
   log's `hover_thrust_estimate.hover_thrust` (Flight Review, PlotJuggler).
3. Put it in `controller.params.hover_thrust` of `rate_hover_test.yaml`, `rate_teleop.yaml`, `vel_to_rates.yaml`,
   and in `keys.hover_thrust` of `rate_manual.yaml` (px4_offboard_tests' `config/`).

In SITL a value 0.14 too low made the drone sink 0.31 m after the handover; `rate_hover_test` prints the mean thrust
of each segment: if the hover's differs, use that. SITL has its own configs, with the simulated drone's value
("Offboard tests in SITL").

## Testing on the X650, step by step

Go in this order and only move on when the step before looks right. Each step separates one possible cause from the
others:
- **step 1:** the camera alone, on the Jetson's USB;
- **step 2:** the VIO starting, with the drone still: OpenVINS, then LET-VINS (ONNX Runtime and the GPU);
- **step 3:** the VIO while moving, which is the real load, with a full bag to replay on the laptop;
- **step 5:** propeller vibration, outdoors, in flight with RC only;
- **step 6:** the Jetson shared with the agent and the offboard tests.

The steps run on the Jetson, over ssh, inside tmux, each window a shell in the container ("The Jetson (once)", 3.).
In every new shell there, first:

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
```

With a GNSS (outdoors, as it needs the sky; the UM982 on the Jetson's USB, or another source: "GNSS"): set it up
once, check it alone with `ros2 launch holybro_vio gnss.launch.py` (the UM982's status line should reach RTK_FIXED
with the corrections forwarded from QGC), then add `gnss:=true` to the launches of steps 2, 3, 5 and 6. Without
`gnss:=true` no GNSS is read or recorded.

### Step 1. Camera alone (bench)

```bash
tmux new -s vio
pgrep -af realsense          # must print nothing: another driver would hold the camera
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch holybro_vio realsense.launch.py
```

**In its log, check:**
- `Device USB type: 3.x`. If it says 2.x, the camera is on a USB 2 port or cable: move it to a USB 3 port.
- `RealSense Node Is Up!`
- No warning about `depth_module.infra_profile`. If 640x360 at 15 Hz isn't accepted, the driver falls back to another
  profile.
- No `Permission denied` (the udev rules, "The Jetson" item 7).

**Check the rates** in a second tmux window (Ctrl-b, then c):

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY                         # the launch files' settings (dds in holybro_vio.yaml, "DDS")
export ROS_DOMAIN_ID=10 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 daemon stop                                 # a daemon started with other settings sees nothing
ros2 topic hz /camera/imu                        # about 200; Ctrl-C after a few lines
ros2 topic hz /camera/infra1/camera_info         # about 15: one per image; Ctrl-C
ros2 topic hz /camera/infra2/camera_info         # about 15; Ctrl-C
```

No IMU, or an IMU far from 200 Hz, with the images fine: apt's librealsense (RSUSB backend) on the Jetson is the first
suspect. Then stop the camera with Ctrl-C in window 1 (Ctrl-b, then n switches windows).

### Step 2. Bench test: the VIO with the drone still (motors off)

The drone stands on the table and nobody touches it. Each run records its VIO poses to `~/holybro_vio/data/<run>/bag`
(the default, `record:=poses`). First OpenVINS:

```bash
ros2 launch holybro_vio holybro_vio.launch.py run:=bench_ov_1
```

**What should come, in order:**
1. The camera driver's start-up (as in step 1).
2. `openvins_start: waiting for /camera/infra1/camera_info, ...`, then `all there after ... s`.
3. `openvins_start: /camera/infra1/image_rect_raw: 640x360, fx ...`: fx about 318 at 640x360. Then the same for
   infra2 and `stereo: infra2 at (0.0500, ...) m from infra1`.
4. `openvins_start: wrote .../bench_ov_1/openvins (stereo, ..., td 0.004104 s)` and `starting ...run_subscribe_msckf`.
5. `[vio_pose] no pose yet (...)` every few seconds until OpenVINS has initialised. That should take a few seconds
   with the drone still. From then on the poses come while it stands still (the patch's change 3).
6. `[vio_pose] cam0 at (...) m in the IMU frame`: the left infrared camera's offset from the IMU, about 1-2 cm.
7. Then one line per second, e.g. `[vio_pose] 15.0 Hz, delay 48 ms (max 71), camera at (0.01, 0.00, -0.01) m, ...`.

**Let it run for 60 s.** In a second tmux window, look at the load:

```bash
top          # press 1 to show each core; note %CPU of realsense2_camera_node and run_subscribe_msckf; q quits
tegrastats   # JetPack's: RAM, each core's load, GR3D_FREQ (the GPU's); Ctrl-C
```

Then stop the launch with Ctrl-C in window 1, and do the same with LET-VINS:

```bash
ros2 launch holybro_vio holybro_vio.launch.py vio:=letvins run:=bench_let_1
```

- `letvins_start` waits for and reads the camera the same way, then `wrote .../bench_let_1/letvins (stereo, front
  end let, ...)` and `starting ...let_vins_node`.
- let_vins_node loads LET-NET2 and runs it once before it subscribes; wait for `subscribed: IMU ..., images ...`. On
  the laptop that first run took 0.3 s with ONNX Runtime 1.29.1 (37 s with 1.22 in the Docker image, CUDA compiling
  kernels for its GPU); the Jetson's build is for its own GPU. `vio_pose` says "no pose yet" until then.
- Then `[vio_pose] 15.0 Hz, ...` if LET-VINS keeps up: with `multiple_thread 0` (`config/letvins/vins_settings.yaml`)
  its front and back end run on every image of the 15 Hz camera, one after the other. `std -`: it publishes no
  covariance. Fewer Hz with LET-VINS's `images dropped` warnings: it doesn't keep up ("Load").
- In `tegrastats`, GR3D_FREQ shows the GPU working.

**What to note**, for both:
- Hz: about 15 for both, the camera's rate.
- delay: steady, not climbing.
- Warnings that the estimator is slower than the camera: OpenVINS's `[holybro_vio]: the update is slower than the
  camera`, LET-VINS's `images dropped in 5 s: the front end is slower than the camera`.
- `camera at (...)` should stay where it starts, within a cm or two of (0, 0, 0): the origin is the IMU's position
  at initialisation, and the camera sits next to it.
- `top` and `tegrastats` while each runs.

For OpenVINS the zero-velocity update holds the estimate while the drone hasn't moved, and it also skips OpenVINS's
feature update. So its load here is **lower** than in motion; step 3 shows the real load.

**If no pose ever comes:**
- The start script still waiting for something means the camera topics aren't there (go back to step 1).
- The start script stopping with a message: send me that message (Ctrl-b, then [ scrolls back in tmux).
- LET-VINS without `subscribed:`: it is still loading or warming up LET-NET2 (with `let_device: tensorrt` the first
  start builds TensorRT's engine: "TensorRT"), or ONNX Runtime failed (its error is in the log; `let_device: cpu` in
  `holybro_vio.yaml` tells whether the GPU provider is the cause).
- The estimator running but no pose: the drone must be completely still for ~2 s. Even a hand resting on it can be
  too much.

### Step 3. Hand-held bag: the VIO moving, recorded

Put a tape mark on the floor or table where the drone stands, so it can go back to exactly the same spot. A walk of
60-90 s records about 0.5-0.6 GB (about 7 MB/s): check that there is at least 1 GB free.

```bash
df -h ~
ros2 launch holybro_vio holybro_vio.launch.py record:=all run:=handheld_1      # add vio:=letvins for LET-VINS
```

`record:=all` records the camera's input too, so the run can be replayed through either estimator afterwards
("Replay a run through the VIO"): one walk tests both.

1. Leave the drone on the mark until the `[vio_pose] ... Hz` lines appear, then 5 s more.
2. Pick it up and walk for 60-90 s at walking pace:
   - a loop around the room, with turns and some up and down;
   - camera forward, at textured surroundings rather than a blank wall up close;
   - no fast shaking.
3. Put it back on the mark, with the same heading, and hold it still for 5 s.
4. Stop with Ctrl-C.

**What to note:**
- The last status line. Its `camera at (...)` is the end point; the true end point is the start point (step 2's
  value), so its distance from there is the drift over the walk. The bag has it too.
- How Hz and delay behaved while walking (scroll back in tmux: Ctrl-b, then [).
- Any dropped-image warnings.

`~/holybro_vio/data/handheld_1/` now holds:
- `holybro_vio.yaml` (the settings used)
- `openvins/` or `letvins/` (the estimator's config, with the calibration it was given)
- `bag/`: the VIO poses (`/holybro_vio/camera_pose`, `/tf`, the estimator's IMU pose), `/tf_static`, and with
  `record:=all` both images, their camera_info and the IMU

The rate, the delay and dropped images are in the bag as well: it stores when each pose arrived, next to the image
time the pose is stamped with.

### Step 4. Laptop: copy the runs back

```bash
mkdir -p ~/holybro_vio/data
rsync -a --info=progress2 <user>@<jetson>:holybro_vio/data/ ~/holybro_vio/data/
```

- This copies every run in the Jetson's `data/`; runs copied before are skipped.
- A `record:=all` run is ~7 MB per second of recording; a poses-only run is a few MB. Over a slow Wi-Fi, copy with
  the drone on the bench.

Then send me the notes from steps 2 and 3. I analyse the runs (rate, delay and drops from the bags, drift, and both
estimators replayed on the bag) to tune the settings before the first flight. To look at a run yourself: "Replay and
view a run".

### Step 5. First flight: outdoors, RC in Position mode, the VIO riding along

Only after step 3 looks right, with PX4 set up ("PX4": the GPS local position valid). Fly the way you normally do
with the RC, in Position mode. No offboard tests yet. This flight can also give the hover thrust ("Hover thrust").

The camera's exposure is the lab's (6000 us, gain 16). Outdoors, record a short run on the field first
(`record:=all`) and look at the images: in sunlight they may saturate ("Settings worth knowing", outdoors).

```bash
ros2 launch holybro_vio holybro_vio.launch.py record:=all run:=flight_1     # vio:=letvins for LET-VINS
```

1. The drone stands on the ground, motors off, until the `[vio_pose] ... Hz` lines appear.
   - Start the launch **before arming**: idle propellers shake the IMU, and the VIO can't initialise then.
   - If the launch is stopped later, it has to be restarted with the drone on the ground, disarmed.
2. Arm with the RC and take off. Hover for a bit, then fly gently for 1-2 min.
3. Land and disarm, wait 5 s, then stop the launch with Ctrl-C, **before** unplugging the battery. Ctrl-C closes
   the bag; a power cut loses its last ~10 s and its `metadata.yaml` (see "If a bag wasn't closed").
   - Check the poses after touchdown: once the drone has moved, no zero-velocity update holds OpenVINS's estimate
     when it stops, only the camera does. If it slides on the ground, the IMU noise is too low for the X650's
     vibration ("IMU noise" under "Settings worth knowing").

Copy `flight_1` back as in step 4 and send me the notes. If the VIO is fine hand-held but drifts or diverges in
flight, the X650's propeller vibration on the IMU is the first suspect ("IMU noise" under "Settings worth knowing").

### Step 6. Offboard tests, the VIO riding along

Only once step 5 shows load to spare: idle left on the cores in `top`, no dropped-image warnings. The agent and the
tests run on the same Jetson ("Offboard tests"); if the load starves them, PX4 leaves Offboard for its failsafe. That
isn't dangerous with the RC as backup, but it ends the test.

1. Start the VIO launch as in step 5 (`record:=all run:=offboard_1`), with the drone on the ground, disarmed.
2. Start the agent and the test in other tmux windows ("Offboard tests").
3. Keep the RC in hand, with the Offboard switch ready to flip back.
4. Copy the run back as in step 4.

## Offboard tests (px4_offboard_tests)

Outdoors on the GPS ("PX4"): powered on at the take-off spot, the local position valid. Every terminal:
`source ~/holybro_vio/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=10`, the agent running.
Each tool has `dry_run:=true` (sends nothing to PX4: telemetry, plan; hover_and_move, without a launch file:
`--dry-run`); the rate tools also `monitor:=true` (the controller's output on the live state, props off, for hand
tests). Fly each one in SITL first ("Offboard tests in SITL").

| order | tool | flies | launch | keys |
|---|---|---|---|---|
| 1 | `hover_test` | Offboard take-off to 1 m, hover, land; PX4's position control | `hover_test.launch.py` | |
| 2 | `hover_and_move` | the same plus waypoints from the command line | `ros2 run px4_offboard_tests hover_and_move -w 0.5 0 -w 0 0` (the package's `hover_and_move.yaml`; `--config` takes a path) | |
| 3 | `teleop` | cmd_vel → PX4 velocity setpoints (you take off and switch to Offboard) | `teleop.launch.py` | `teleop_twist_keyboard` |
| 4 | `rate_hover_test` | take-off by PX4, then body rates + thrust from this package's controller: hover and steps, hand back, land | `rate_hover_test.launch.py` | |
| 5 | `rate_teleop` | the same take-off, then cmd_vel through the rate controller | `rate_teleop.launch.py` | `twist_keys --config rate_teleop.yaml` or `teleop_twist_keyboard` |
| 6 | `vel_to_rates` | cmd_vel → rates + thrust only while PX4 is in Offboard (RC takes off, switches, lands) | `vel_to_rates.launch.py` | `twist_keys --config vel_to_rates.yaml` |
| 7 | `rate_manual` | p, q, r, T from rate_keys: rate pulses and a climb rate (its height hold), released roll / pitch level and brake (its damped rates), or the rates and T; no controller | `rate_manual.launch.py` | `rate_keys` |

- Rates 4-7 need the hover thrust ("Hover thrust").
- The X650 configs: PX4 v1.17 topic names (`_v1`), take-off 1 m (hover) or 1.5 m (teleop, manual), abort band
  0.5-3.0 m above the take-off point and a 4 m fence (1.5 m for rate_hover_test), for an open field.
- The keyboards (`twist_keys` reads the X11 key state) run on the laptop: only cmd_vel crosses the Wi-Fi, and a lost
  stream brakes and holds (`cmd_vel.timeout_s`), or aborts for rate_manual (0.3 s). Over ssh on the Jetson use
  `release: timing`. The laptop must see the Jetson's topics ("DDS").
- rate_keys' holds. PX4 still gets only body rates and thrust from rate_keys; the holds are loops rate_keys closes
  itself on PX4's data while PX4 flies rates only. The X650's configs (`rate_manual.yaml`, `rate_manual_sitl.yaml`;
  the user, 2026-12-15): the height hold and damped rates' level + brake; angle mode off (it can't run with them):
  - Height hold (`keys.height_hold`): no fixed T holds a height for long (0.001 off leaves the 0.5-3.0 m band in
    12-15 s), so rate_keys sets T from PX4's height and vertical speed (PX4's altitude control); `i`/`k` set a
    climb rate, `h` holds the height it is at. `enabled: false`: T is yours again (`thrust_step`).
  - Angle mode (`keys.angle_mode`): rate pulses leave the tilt where they put it, and the drone keeps accelerating;
    instead the arrows set a roll / pitch angle that stays (1° per tap, at most 5°), `c` levels, and rate_keys
    turns the angle error into p, q from PX4's attitude (PX4's attitude control, as in Stabilized). `j`/`l` stay
    yaw-rate pulses. It holds the tilt, not the position: speed the drone has stays until you lean against it.
    Off in the X650's configs (one flight in SITL, to the fence); `enabled: true` needs `damping.level` and
    `brake` off.
  - Damped rates (`keys.damping`): p, q, r, T stay yours, with leveling and braking of axes you leave free and
    damping on the vertical speed ("Offboard tests in SITL", 7b). The X650's configs use `level` and `brake`
    (the height hold keeps the height, so `vertical` is off): the arrows are rate pulses (30°/s for 0.1 s), the
    tilt stays within ±2° (`tilt_max_deg`; a tap gives ~0.5°, a held key settles at 2°), and 0.6 s after the last
    pulse (`release_s`) the drone levels and leans up to 5° against its speed until it stops. A 3 s hold covers
    about 3 m before it stops (the fence is 4 m). Pulses, not held keys: over ssh there is no X11 key state.
  - They close their loops where rate_keys runs: on the X650 start it on the Jetson over ssh (it reads the ssh
    terminal's keys), not on the laptop over the Wi-Fi. With PX4's data older than `keys.telemetry_max_age_s`
    it sends nothing, and rate_manual hands back.

## Run (on the Jetson, in its container, over ssh)

Start with the drone on the ground, still, motors off. The VIO initialises once the IMU has been still for about 2 s,
then you can arm and take off.

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch holybro_vio holybro_vio.launch.py                 # camera + OpenVINS + camera pose; bag of the poses
ros2 launch holybro_vio holybro_vio.launch.py vio:=letvins    # camera + LET-VINS, the same otherwise
ros2 launch holybro_vio holybro_vio.launch.py record:=all     # the bag also holds the input (images, IMU)
ros2 launch holybro_vio holybro_vio.launch.py record:=none    # no bag, nothing kept
ros2 launch holybro_vio holybro_vio.launch.py run:=hover_1    # the run's folder name (default: the start time)
ros2 launch holybro_vio holybro_vio.launch.py gnss:=true            # + the GNSS on /holybro_vio/gnss_fix, in the bag
```

Or in two terminals (three with the GNSS), so the VIO can be restarted without restarting the camera:

```bash
ros2 launch holybro_vio realsense.launch.py
ros2 launch holybro_vio gnss.launch.py                              # only for the GNSS
ros2 launch holybro_vio openvins.launch.py [record:=all|none] [gnss:=true]
ros2 launch holybro_vio letvins.launch.py  [record:=all|none] [gnss:=true]   # or LET-VINS
```

All of them take `config:=` (default `holybro_vio.yaml`): a file name in the package's `config/`, or a path. A run name
that already has a bag is refused: give another `run:=`.

The status line:

```
[vio_pose] 15.0 Hz, delay 48 ms (max 71), camera at (0.12, -0.03, 0.85) m, std 0.02 m, 3.2 m travelled
```

| field | meaning |
|---|---|
| Hz | poses per second (one per processed image) |
| delay | now minus the newest pose's capture time |
| camera at | the camera's position in the VIO's world frame `global` (z up, origin = the IMU where it initialised) |
| std | the position's standard deviation from the filter (OpenVINS; `-` for LET-VINS) |
| travelled | path length since initialisation |

Before initialisation the status line says that no pose has come yet.

**Topics:**
- `/holybro_vio/camera_pose` (nav_msgs/Odometry, one per processed image): the **VIO camera pose**, i.e. the pose of
  the left infrared camera's optical frame (the estimator's cam0: z forward, x right, y down) in `global`.
  - `header.stamp` is the image's capture time; `child_frame_id` is the camera's own frame,
    `camera_infra1_optical_frame` (from its camera_info).
  - The pose covariance is OpenVINS's filter's, moved to the camera: position in `global`, orientation in the
    camera's frame (zeros for LET-VINS). The twist is not filled (zeros).
  - It is computed from the estimator's IMU pose with the extrinsics it was given (in the run's `openvins/` or
    `letvins/`).
- `/tf`: `global` → `camera_link`, one per pose (see "The TF tree" below).
- OpenVINS: `/ov_msckf/poseimu` (PoseWithCovarianceStamped, one per image), its own output, the IMU's pose
  (`camera_imu_optical_frame`); `/ov_msckf/odomimu` (Odometry at the IMU rate, computed only while someone
  subscribes); `/ov_msckf/pathimu`, `/ov_msckf/trackhist` (the tracking image, only while someone subscribes).
- LET-VINS: `/let_vins_estimator/odometry` (VINS-Fusion's IMU pose and velocity, its world "world", which `vio_pose`
  republishes in `global`), `/let_vins_estimator/imu_propagate` (at the IMU's rate), `/let_vins_estimator/point_cloud`.

The topic name is `pose.topic` in `holybro_vio.yaml`.

**The TF tree** is one tree, with nothing disjoint and no frames added:

```
global                                  the VIO's world (z up, origin = the IMU where it initialised)
└── camera_link                         /tf, from vio_pose.py, one per pose
    ├── camera_infra1_frame             /tf_static, from the RealSense driver
    │   └── camera_infra1_optical_frame = /holybro_vio/camera_pose
    ├── camera_infra2_frame
    │   └── camera_infra2_optical_frame
    └── camera_gyro_frame, camera_accel_frame, ...
        └── camera_imu_optical_frame    = the estimator's IMU pose
```

- `vio_pose.py` walks `/tf_static` up from the camera's frame to the root of the driver's tree (`camera_link`).
  It publishes `global` → that root, placed so that `camera_infra1_optical_frame` comes out exactly at the VIO camera
  pose.
- The driver's static frames (both cameras, the IMU) then follow, so they all have a pose in `global`. Their
  extrinsics are the same factory ones the estimator was given.
- If a static `base_link` → `camera_link` is added one day (the drone's body, e.g. for PX4), the root becomes
  `base_link` and `vio_pose.py` attaches that instead, so the tree stays one.
- The estimators' own tf (`openvins: publish_tf`, `letvins: publish_tf`) is off. Turned on, it would hang a second,
  redundant branch.
- To check it live, from a second shell with the DDS settings below:
  ```bash
  ros2 run tf2_ros tf2_echo global camera_imu_optical_frame    # prints transforms: linked; Ctrl-C
  ```

**Files** (no text outputs; everything the run produces is in its bag):
- `record:=poses` (default) or `all`, in `~/holybro_vio/data/<run>/`:
  - `holybro_vio.yaml` (the settings used)
  - `openvins/` or `letvins/` (the estimator's config)
  - `bag/`, sqlite3:

    | topic | poses | all |
    |---|---|---|
    | `/holybro_vio/camera_pose`, `/tf`, the estimator's IMU pose, `/tf_static` | yes | yes |
    | `/camera/infra1/image_rect_raw` + `camera_info`, the same for infra2, `/camera/imu` | | yes |
    | PX4's local position, `/fmu/out/vehicle_local_position_v1` (`px4_gt.source`) | yes | yes |
    | the mocap's pose, `ground_truth.mocap_topic` (while the laptop's mocap client publishes it) | yes | yes |
    | `/holybro_vio/gnss_fix` (with `gnss:=true`) | yes | yes |
    | size | ~20 KB/s, + ~12 KB/s of PX4's position at 50 Hz, + ~7 KB/s of mocap at 60 Hz | ~7 MB/s |
- `record:=none`: only the estimator's config, in `/tmp/holybro_vio/<run>/`.

### The live window on the laptop

Over ssh the Jetson has no screen, so for a live run the window a replay opens (`pose_view.py`, "Replay a run through
the VIO") runs on the laptop. It draws the VIO camera path seen from above as the Jetson publishes it, with the GT of
every live run: PX4's local position (`/holybro_vio/px4_pose`, "Ground truth: PX4's local position"). On the laptop
(Jazzy, nothing to build, no px4_msgs needed), in its own terminal, once the DDS profile has the Jetson's address
("DDS"):

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/holybro_vio/tools/view_laptop.launch.py                              # OpenVINS + PX4's GT
ros2 launch ~/holybro_vio/tools/view_laptop.launch.py vio:=letvins run:=hover_2    # names only
```

**Both start at zero position and zero heading, then each moves on its own**: nothing is fitted to the other, so
the gap between the two lines is the VIO's drift (plus what is listed below). The axes are those of the start: x
the direction the camera looked in (forward), y its left.
- The VIO starts at the first pose the window receives: start the window before the VIO initialises, or it starts
  wherever the drone is when the window opens.
- PX4's GT starts at its first pose at or after the VIO's start, turned by PX4's heading there: an error in that
  heading (the magnetometer's, with v1.17's defaults) turns the whole GT path about the start. Its x is the drone's
  forward axis, taken as the camera's (the D435i looks forward); the lever arm from the flight controller to the
  camera (some cm) is not taken into account.
- Indoors PX4 has no position: the line says the GT has nothing yet, and only the VIO is drawn. The mocap is
  recorded for replays ("The mocap, for replays").
- The line above the plot: the VIO's rate, time, position, distance from its start and path length; the GT's rate,
  `eph` and distance from its start, and VIO - GT now and as the RMS over the run, each GT sample paired with the
  VIO's position at its stamp (both on the Jetson's clock).
- `vio:=` and `run:=` only name the line and the window: say what the Jetson runs.
- Like `mocap_laptop.launch.py`, it sets the drone's domain and the profile `config/fastdds_laptop.xml` for its own
  process (not the terminal's), and refuses while the profile's address is `SET-ME`.
- Only the poses cross the Wi-Fi (15 Hz, the GT at most 50 Hz), received best effort: a lost one is a gap in the
  line, and the Jetson never resends one for it.
- Start it for each run: a new run on the Jetson would continue the old line. Closing it or Ctrl-C leaves the run on
  the Jetson alone.
- Not `ssh -X` with the window on the Jetson: it would draw on the CPU the VIO needs and send the window over the
  Wi-Fi.
- `tools/view_laptop.yaml`: the holybro_vio.yaml and DDS profile it reads. From `holybro_vio.yaml` (the laptop's copy
  of the repository: keep it the same as the Jetson's): the domain, the topics (`pose`, `px4_gt`) and `view:` (the
  redraw period).

### DDS

Every process the launches start gets `ROS_DOMAIN_ID` 10 (PX4's `UXRCE_DDS_DOM_ID`) and DDS discovery beyond the
Jetson (`dds` in `holybro_vio.yaml`: `localhost_only: false`, so the laptop can see the topics and send the mocap). On
Humble (the Jetson's container, the Docker image) that is `ROS_LOCALHOST_ONLY` 0; on Jazzy
`ROS_AUTOMATIC_DISCOVERY_RANGE` SUBNET, with `ROS_LOCALHOST_ONLY` unset (deprecated in Jazzy, and it would override
the range). Each launch prints the line for another shell. On the Jetson (the container has the Jetson's network, so
this is the Jetson's DDS):

```bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0                  # 1 if you set localhost_only: true
ros2 daemon stop
ros2 topic echo /holybro_vio/camera_pose --once
```

`localhost_only: true` keeps everything on the Jetson (no mocap from the laptop then).

**The laptop** sees the topics on domain 10. Subscribe to poses only there, never images: the Wi-Fi is shared with
QGC, and DDS sends a topic over it only when something there subscribes to it.
- If a laptop shell on domain 10 doesn't see the Jetson's topics, the laptop's multicast most likely leaves by another
  network (the lab's cable, its default route). Then give DDS the Jetson's address with the profile
  `config/fastdds_laptop.xml`: put the Jetson's address in place of `SET-ME` in its `initialPeersList`, and in every
  laptop shell that should see the drone:

  ```bash
  unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
  export ROS_DOMAIN_ID=10 FASTRTPS_DEFAULT_PROFILES_FILE=~/holybro_vio/ros2_ws/src/holybro_vio/config/fastdds_laptop.xml
  ros2 daemon stop
  ros2 topic hz /camera/infra1/camera_info      # 15 Hz when the camera runs
  ```

- For that terminal only: a new terminal needs the three lines again. `RMW_IMPLEMENTATION` unset (Fast DDS): another
  RMW ignores the profile. The Jetson needs no setting of its own: it learns the laptop's address from the profile's
  announcements and answers.
- Not `ROS_STATIC_PEERS=<jetson>`: it announces the laptop to the Jetson's first 4 DDS processes only, and the Jetson
  runs more (the agent, the camera, the VIO, `vio_pose`, `gt_pose`, the recorder, the tests). The profile announces
  to the first 30.
- Jazzy says `ROS_LOCALHOST_ONLY is deprecated` when that variable is set at all: leave it out on the laptop. The
  Jetson's Humble processes may print `sequence size exceeds remaining buffer` once when they first meet the laptop's
  Jazzy ones: harmless (Humble and Jazzy describe their DDS participants differently; no topic data is lost).

## Ground truth: PX4's local position

The GT of every live run is PX4's own estimate of where the drone is: EKF2's local position. PX4 flies on its GPS and
the VIO isn't fed to it, so the two are independent. Nothing to ask for: every live launch starts `px4_gt.py`. It
needs the agent ("PX4"); without it, or before PX4 has a position, it says it waits and the VIO runs anyway.

```bash
ros2 launch px4_offboard_tests agent.launch.py                     # the agent, if it isn't running yet ("PX4")
ros2 launch holybro_vio holybro_vio.launch.py record:=all run:=flight_1   # the GT comes with every run
```

`px4_gt.py` takes `/fmu/out/vehicle_local_position_v1` (px4_msgs/VehicleLocalPosition, `px4_gt: source`) and
republishes it as nav_msgs/Odometry on **`/holybro_vio/px4_pose`** (`px4_gt: topic`), which the laptop's window
draws without px4_msgs there. The bag records PX4's message as received (~12 KB/s at 50 Hz); a replay runs `px4_gt.py`
again on it ("Replay a run through the VIO"). The launch refuses to start if px4_msgs isn't built.

| Odometry | from VehicleLocalPosition |
|---|---|
| `header.stamp` | `timestamp_sample`, which PX4's DDS client puts on the Jetson's clock (`UXRCE_DDS_SYNCT` 1, the default). More than 1 s off the node's clock (sync off): the arrival time, and the status line says so. In a replay the node's clock is the bag's |
| `header.frame_id` (`px4_local_enu`) | ENU from EKF2's origin (the first GPS fix after power-on): x = PX4's y (east), y = PX4's x (north), z = -PX4's z |
| `child_frame_id` (`px4_body`) | the drone: x forward, y left, z up |
| orientation | the heading alone, a yaw about z (90° - PX4's heading): the message has no roll or pitch |
| covariance | x, y `eph`²; z `epv`²; yaw `heading_var` |

Only messages with `xy_valid` and a finite position and heading are published: nothing before EKF2 has a position
(outdoors, before the GPS checks pass: "PX4"). Not on `/tf`: it isn't part of the drone's tree. One status line per
second:

```
[px4_gt] /fmu/out/vehicle_local_position_v1 -> /holybro_vio/px4_pose: 50.0 Hz, (E, N) (1.23, -4.56) m, heading
157.3 deg, eph 0.02 m, epv 0.05 m
```

followed, when they happen, by messages not valid, dead reckoning, EKF2's position resets (the GT jumps with them)
and stamps from the arrival time.

**It is as good as what EKF2 fuses:**
- Position: PX4's GPS. The kit's GPS has no RTK: a metre or two, wandering over a test (`eph` is EKF2's own
  estimate of it). With an RTK GPS on PX4 (corrections from QGC), centimetres.
- Heading: with v1.17's defaults (`EKF2_GPS_CTRL` 7) the magnetometer's, a few degrees off near motors and metal. A
  dual-antenna GPS on PX4 gives a heading (`GPS_YAW_OFFSET`), but EKF2 fuses it only with `EKF2_GPS_CTRL` bit 3 set
  (15). The window turns the GT by its heading at the VIO's start, so that error turns the whole GT path.
- The lever arm from the flight controller to the camera (some cm) isn't taken into account.
- Indoors PX4 has no position (no GPS): no GT live. In the lab, the mocap's pose is recorded instead, for replays.

## The mocap, for replays (`ground_truth:=mocap`)

In the lab, indoors: PX4 has no GPS there, so fly by RC in a mode that needs no position ("PX4"), and the live GT
(PX4's) has nothing. A live run records the mocap's pose of the drone as it arrives (`ground_truth.mocap_topic`,
~7 KB/s at 60 Hz) whenever the laptop's mocap client publishes it; a replay then takes it as its GT:

```bash
# Jetson, with the laptop's mocap client running (below)
ros2 launch holybro_vio holybro_vio.launch.py record:=all run:=mocap_hover_1
# then, the VIO again on that run with the mocap as the GT
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/mocap_hover_1 ground_truth:=mocap
```

**The X650's rigid body.** Create it in Motive as `holybro_x650`, with `camera_link`'s axes (x forward, z up): the
name in `rigid_body` (`tools/mocap_laptop.yaml`) and in `ground_truth.mocap_topic` (`holybro_vio.yaml`,
`/vrpn_mocap/holybro_x650/pose`). Another name: change both.

**No GT, no camera pose** (in the replay). The VIO starts, initialises and runs as without the GT. But `vio_pose`
publishes the VIO camera pose (`/holybro_vio/camera_pose` and its `/tf`) only while the mocap is there: its newest
pose at most `ground_truth.max_age` (0.5 s) old. This holds for the whole replay, not only at the start.
- Without the mocap, the poses are held: not published, not in the replay's bag. `vio_pose` says when that starts and
  stops, and its status line counts them: `...; NOT PUBLISHED: 15 (no mocap on /holybro_vio/replay/gt_source for
  2.4 s)`.
- So every camera pose in the replay's bag has the mocap next to it. The GT is anchored on the first published one.
- The estimator's own IMU pose is not held: the bag records it, mocap or not.

In the replay, `gt_pose.py` turns the mocap's pose of the drone into the camera's pose, in the VIO's frame, starting
from the same pose as the VIO:

1. The mocap gives the rigid body's pose in the mocap's world (`ground_truth.mocap_topic` in the bag, or the topic
   `gt_topic:=` names; geometry_msgs/PoseStamped from vrpn_mocap). It starts wherever the drone stands.
2. `gt_pose.py` moves it to the camera: from the rigid body to `camera_link` with `ground_truth.frame`, `xyz` and
   `rpy` in `holybro_vio.yaml`, then down the driver's `/tf_static` to `camera_infra1_optical_frame`.
3. When the VIO's first camera pose comes, it takes the newest mocap pose and places the mocap's camera exactly on
   the VIO camera (position and orientation). The drone stands still then: the VIO only initialises when it does.
4. From then on, the mocap poses are published as the **GT camera pose** `/holybro_vio/gt_camera_pose`, in
   `global`, at most `ground_truth.max_rate` per second (60). Both started at the same pose, and each moves from there.

The VIO camera pose starts within ~1 cm of `global`'s origin, but not with zero angles: the camera's frame is an
optical one (z forward, x right, y down), and `global` is z up. So the GT starts at the VIO's first pose, not at
(0, 0, 0, 0, 0, 0). A plot that wants both from zero can take each one's first pose off. LET-VINS's `global` has
another yaw than OpenVINS's; the GT is anchored on each run's first pose, so it is unaffected.

**Topic** `/holybro_vio/gt_camera_pose` (nav_msgs/Odometry, `ground_truth.topic`). It has the same frames as
`/holybro_vio/camera_pose`: `global` and `camera_infra1_optical_frame`. The covariance and the twist are zeros. The
stamp is the mocap message's. Nothing goes on `/tf`: the GT is not part of the tree. ~740 bytes per message: ~45 KB/s
in the replay's bag at 60 Hz.

**The mocap client runs on the laptop** (Jazzy; once: `sudo apt install ros-jazzy-vrpn-mocap ros-jazzy-topic-tools`):
the VRPN server (the mocap PC, 192.168.1.163) is on the lab network.

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/holybro_vio/tools/mocap_laptop.launch.py
```

- vrpn_mocap's client reads the mocap PC and publishes every rigid body at the mocap's rate (~240 Hz) under
  `/vrpn_mocap_raw/`: on the laptop only.
- `topic_tools throttle` forwards the drone's rigid body to `ground_truth.mocap_topic` at most 60 times a second: the
  only mocap topic that crosses the Wi-Fi.
- Settings: `tools/mocap_laptop.yaml` (server and port, rigid body, rate, the DDS profile; `config:=` for another
  file). The domain and the topic come from `holybro_vio.yaml`. The launch sets `ROS_DOMAIN_ID` 10 and the profile
  (`dds_profile`) for its own two processes, whatever the shell has: with the profile, set the Jetson's address in it
  first ("DDS").
- It prints `Created new tracker holybro_x650`. `VRPN connection is bad`, over and over, means the connection to the
  mocap PC broke: restart it, and run only one mocap client at a time.

**Check on the laptop**, in a second terminal while the mocap launch runs (the launch prints the `unset` and `export`
line for it):

```bash
ros2 topic hz /vrpn_mocap_raw/holybro_x650/pose       # ~240 Hz: the client reads the mocap PC
ros2 topic hz /vrpn_mocap/holybro_x650/pose           # ~50-60 Hz: what goes to the drone
ros2 topic echo /vrpn_mocap/holybro_x650/pose --once  # frame_id world, the rigid body's position in metres
```

- The raw topic at 0 Hz: the client gets nothing from the mocap PC (the server and port, the rigid body tracked and
  streamed in Motive). The raw topic fine but `/vrpn_mocap/...` at 0 Hz: the throttle isn't running.
- **On the Jetson**, before the launch: `unset ROS_LOCALHOST_ONLY; export ROS_DOMAIN_ID=10
  ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET; ros2 daemon stop; ros2 topic hz /vrpn_mocap/holybro_x650/pose` shows ~50-60 Hz
  (if nothing, again after ~5 s; if still nothing: "DDS"). The run's bag records what arrives: check after the run with
  `ros2 bag info` (the mocap topic's message count).

**Clocks:** the GT's stamps are the laptop's clock (vrpn_mocap stamps when it receives a pose, unless
`use_vrpn_timestamps`), the VIO's the Jetson's. An offset doesn't change the anchoring (the drone is still then) or
the paths, but it shifts the GT against the VIO in a plot over time, and in the replay it decides which mocap pose
`vio_pose` and `gt_pose` see as current. Sync the Jetson to the laptop with chrony, once
per computer (chrony replaces `systemd-timesyncd`):

```bash
# laptop: keeps syncing from the internet and answers the Jetson
sudo apt install chrony
printf 'allow <the network the laptop shares with the Jetson, as address/prefix>\nlocal stratum 10\n' \
  | sudo tee /etc/chrony/conf.d/drone.conf
sudo systemctl restart chrony
# Jetson
sudo apt install chrony
echo 'server <laptop address> iburst minpoll 0 maxpoll 4' | sudo tee /etc/chrony/sources.d/laptop.sources
sudo systemctl restart chrony
```

- `local stratum 10`: the laptop keeps answering without internet. `minpoll 0 maxpoll 4`: the Jetson asks every
  1-16 s, so chrony can keep the samples with the least Wi-Fi delay.
- A clock more than 1 s off is stepped only in chrony's first 3 updates, so let it sync **before** starting a launch.
- **Check on the Jetson before a run:** `chronyc tracking`: `Reference ID` the laptop and `System time` a few ms at
  most. On the laptop, `sudo chronyc clients` lists the Jetson.

**Where the camera sits on the rigid body** (`ground_truth: frame, xyz, rpy`) is not measured: now `camera_link` at
the rigid body's origin, with its axes. A wrong rotation turns the whole GT path; a wrong `xyz` moves the GT by about
|xyz| times the rotation since the start (10 cm and 30° of yaw: 5 cm). At the anchor (in the replay), `gt_pose`
prints a tilt check: the angle between the mocap's z and the VIO's gravity, seen from the camera. It should be a few
degrees at most; more means `rpy`'s roll or pitch is wrong. Yaw and `xyz` it can't check.

**Status line** (in the replay), once a second:

```
[gt_pose] mocap 60 Hz, GT 55 Hz, GT camera at (0.10, -0.02, 0.84) m, VIO - GT 0.04 m (largest 0.07)
```

`VIO - GT` is the newest VIO pose minus the newest GT pose, when the VIO pose arrives. It is rough: the VIO's delay
times the speed comes in.

## GNSS (`gnss:=true`)

Optional, recorded only: not a GT (that is PX4's local position). Whatever gives the fixes, they come out on one
topic, **`/holybro_vio/gnss_fix`** (`gnss: topic`, gps_msgs/GPSFix, `track` = the drone's heading). The run's bag
records that topic (`gnss:=true`, ~8 KB/s at 20 Hz), so it doesn't change with the source. `gnss: source` in
`holybro_vio.yaml` says where the fixes come from:

| `gnss: source` | node | the fixes |
|---|---|---|
| `um982` | `gnss_fix.py` | a dual-antenna UM982 on the Jetson's USB, read directly: RTK position and the drone's heading ("The UM982 on the Jetson's USB") |
| a topic, e.g. `/fmu/out/vehicle_gps_position` | `gnss_relay.py` | that topic republished: `gps_msgs/GPSFix` as it is, `sensor_msgs/NavSatFix` (another driver; no heading), `px4_msgs/SensorGps` (PX4's GPS, with the uXRCE-DDS agent running; a heading only from a dual-antenna GPS) |

```bash
ros2 launch holybro_vio gnss.launch.py                     # alone, to check it: nothing recorded
ros2 launch holybro_vio holybro_vio.launch.py gnss:=true   # camera + VIO + GNSS; /holybro_vio/gnss_fix in the bag
```

**Another GNSS topic** (`gnss_relay.py`): it waits for the topic to appear, reads its type and republishes each
message. One status line per second:

```
[gnss_relay] /fmu/out/vehicle_gps_position (px4_msgs/msg/SensorGps) -> /holybro_vio/gnss_fix: 10.0 Hz, RTK fixed,
heading 157.3 deg (10/10)
```

- **PX4's GPS** (`px4_msgs/SensorGps`, `/fmu/out/vehicle_gps_position`, which v1.17 publishes by default): stamped
  with its `timestamp`, which PX4's DDS client puts on the Jetson's clock (`UXRCE_DDS_SYNCT` 1, the default; more
  than 1 s off, e.g. with it 0: the arrival time), `frame_id` = `gnss: frame_id`. `fix_type` →
  `status.status`: 2D and 3D 0, RTCM code differential 18, RTK float 20, RTK fixed 19, none -1. `heading` → `track`,
  degrees from north, clockwise (PX4 has applied `GPS_YAW_OFFSET`; NaN without a dual-antenna GPS). Also `vel_m_s`
  (speed), `time_utc_usec`, satellites, HDOP, VDOP; not `eph`/`epv`. The kit's GPS has no RTK.
- **`sensor_msgs/NavSatFix`** (another driver): its header (the driver's stamp), status (0 fix, 1 SBAS, 2 GBAS: many
  drivers report RTK as 2), position and covariance. It has no heading.
- **`gps_msgs/GPSFix`**: as it is.
- Anything else: said once, nothing published. A source stamped on another computer needs its clock synchronised
  with the Jetson's (chrony), to be compared with the VIO's poses by stamp.

**Comparing the VIO with it** is not written yet: the VIO's poses are in `global` (origin where it initialised, yaw
arbitrary), `/holybro_vio/gnss_fix` is the antenna in WGS84. It needs latitude/longitude/altitude → local ENU around
the first RTK-fixed fix, the lever arm antenna → camera (measured on the drone), RTK_FIXED fixes only, and an SE3
alignment; both are stamped on the Jetson's clock. `replay.launch.py` neither plays nor records
`/holybro_vio/gnss_fix`: the recorded run's bag has it.

### The UM982 on the Jetson's USB (`gnss: source: um982`)

A dual-antenna UM982 plugs into one of the Jetson's USB ports, not into the flight controller: PX4 keeps the kit's
GPS. `scripts/gnss_fix.py` reads it and publishes `/holybro_vio/gnss_fix`, one message per position epoch (GGA; 20 Hz
on the Jackal's UM982). Settings: `um982` in `holybro_vio.yaml` (and `gnss: frame_id`, `period`). Written 2026-12-10,
not run yet.

**Once, on the Jetson:** `ros-humble-gps-msgs` and `python3-serial` are in the container (`check`'s list). With the
UM982 plugged in, `ls -l /dev/serial/by-id/` names it (`-> ../../ttyUSB0` or `ttyACM0`; the container sees the
Jetson's `/dev`).

- Put that `/dev/serial/by-id/...` path in `um982: port` (the launch refuses to start until it exists): ttyUSB numbers
  follow the plugging order. The node also refuses a port another process has open, and writes nothing to its port
  (commands, RTCM) before the receiver's own sentences have come from it.
- `baud`: the rate of the UM982 port behind its USB (115200 on the Jackal).
- The device appears and vanishes again (`sudo dmesg | tail` shows `ch341` and `brltty`): Ubuntu's braille
  daemon has taken it. `sudo apt remove brltty`, then plug it in again.
- `Permission denied`: `sudo usermod -aG dialout $USER`, then log in again.

Run it as above (outdoors, clear sky). The status line, once per second:

```
[gnss_fix] 20.0 Hz RTK_FIXED, 31 sats, std n/e/u 0.008/0.007/0.015 m, corr age 1.0 s, heading 157.32 deg (NARROW_INT,
std 0.48 deg, baseline 0.631 m, 20/20), RTCM in 410 B/s, stamp - UTC 38 ms
```

| field | meaning |
|---|---|
| Hz | GPSFix messages per second |
| RTK_FIXED | the fix type: SINGLE (no corrections), DGNSS, RTK_FLOAT, RTK_FIXED (cm level) |
| std n/e/u | the receiver's standard deviations (GST); `no GST` if it doesn't send GST |
| corr age | the age of the corrections the receiver uses; `no corrections`: no RTCM reaches it |
| heading | the drone's heading (offset applied), its type and std, the antenna baseline (should be the measured spacing), and how many of the period's fixes had a heading |
| RTCM in | bytes per second from QGC written to the receiver (`rtcm_udp_port`) |
| stamp - UTC | arrival on the Jetson minus the fix's GNSS time: the receiver's output delay + transfer + the clock's offset |

**What `gnss_fix.py` publishes:**

| field | value |
|---|---|
| `header.stamp` | when the fix arrived on the Jetson (its clock): later than the fix's epoch by the status line's "stamp - UTC" |
| `header.frame_id` | `gnss: frame_id`, `gnss_ant1`: the position is ANT1's (the UM982's primary antenna). Not on `/tf` |
| `status.status` | 19 RTK fixed, 20 RTK float, 18 DGNSS, 0 single, -1 no fix (GGA's quality) |
| `latitude`, `longitude` | WGS84, degrees |
| `altitude` | metres above mean sea level (GGA's) |
| `track` | **the drone's heading from the two antennas**: the UM982's ANT1 → ANT2 heading + `heading_offset`, degrees from true north, clockwise. Not the course over ground. NaN unless that epoch's heading is fixed (`heading_types`, default `NARROW_INT`). ENU yaw = 90° − track |
| `err_track` | 95 % of the heading: 1.96 x its std |
| `position_covariance` | ENU diagonal from GST (std², m²), `DIAGONAL_KNOWN`; zeros and `UNKNOWN` without GST |
| `err_horz`, `err_vert`, `err` | 95 % (the message's convention) from the same std; NaN without GST |
| `speed` | speed over ground (RMC), m/s |
| `time` | the fix's UTC time, Unix seconds (RMC's date + GGA's time) |
| `hdop`, `pdop`, `vdop` | GGA's, GSA's; -1 when unknown |

The rest (`climb`, `pitch`, `roll`, ...) is NaN. Each heading is paired with the position of the same epoch (the
UNIHEADINGA log's GPS time of week minus its leap seconds = GGA's UTC time).

- **`heading_offset`:** 0 if ANT2 is straight ahead of ANT1 on the drone, 180 if ANT1 is ahead, 90 if ANT2 is to the
  left of ANT1, -90 if to the right.
- **No GST** (the Jackal's UM982 didn't send it): no uncertainty in the messages. To turn it on without
  reconfiguring the receiver: `um982: send_on_start: ["GPGST COM1 0.05"]` with the COM port behind the USB. The
  receiver's reply (`response: OK`) is printed; it forgets the command at power-off unless `SAVECONFIG` follows.

**RTK corrections.** Without RTCM from a base station the fix stays SINGLE (~1-2 m).
- From QGC on the laptop: its RTK corrections page, the NTRIP caster, and **Forward corrections over UDP**: address
  the Jetson's, port `13330` (`um982: rtcm_udp_port`). The node writes every datagram to the receiver; its status
  line then shows `RTCM in ... B/s`, then `corr age`, and the fix goes SINGLE → RTK_FLOAT → RTK_FIXED. Older QGC
  builds without that option can't forward.
- Or the receiver's own NTRIP client (its SIM), with nothing forwarded by QGC. Use one source, not both: two
  streams from different bases would be interleaved.
- `RTCM in` > 0 but no `corr age` ever: the receiver doesn't take RTCM on that port (check its port configuration in
  the UM982 manual).

## Replay and view a run (laptop)

Copy the run back first (step 4). The bags are plain ROS 2 bags (Humble, sqlite3), which the laptop's ROS 2 (Jazzy)
plays as they are; nothing needs to be built there.

**In rviz**, two terminals, both **without** the drone's environment (`ROS_DOMAIN_ID` 10, the laptop profile): with
it, a replay sends its poses and `/tf` to the drone too, if it is on. A new terminal, or
`unset ROS_DOMAIN_ID FASTRTPS_DEFAULT_PROFILES_FILE`.

```bash
# terminal 1: rviz with the view (start it first, so it sees the run from the beginning)
rviz2 -d ~/holybro_vio/ros2_ws/src/holybro_vio/config/view.rviz
# terminal 2
ros2 bag info ~/holybro_vio/data/handheld_1/bag      # topics, message counts, duration
ros2 bag play ~/holybro_vio/data/handheld_1/bag      # add -r 4 to play 4x faster; space pauses
```

- Fixed frame `global`: the VIO's world, z up, origin where it initialised, on a 1 m grid.
- **Camera trail:** every camera pose at least 5 cm or 0.1 rad from the last one, as small axes (blue = where the
  camera looks, red = its right, green = down). It keeps them all until the display is reset (Displays panel, Reset
  button at the bottom), e.g. before playing the bag again.
- **Camera:** the current camera pose (`camera_infra1_optical_frame` on `/tf`), as bigger axes.
- **GT trail** (replays with `ground_truth:=mocap`): the GT camera poses, kept the same way, as yellow arrows along the
  camera's x (its right). Where VIO and GT agree, they lie on the camera trail's red axes.
- **TF** (off; tick it in the Displays panel): the whole tree, every frame under `global`.
- The same view works live, on the laptop with `localhost_only: false` (and, if needed, the profile: "DDS").

**VIO against GT, top view** (replays with `ground_truth:=mocap`): `tools/plot_vio_gt.py` draws the GT (black) and the
VIO (yellow; OpenVINS or LET-VINS, told by the estimator's topic in the bag) camera paths with a line of numbers above
them, prints the numbers, saves the figure and shows it:

```bash
source /opt/ros/jazzy/setup.bash
run=~/holybro_vio/data/mocap_hover_1_replay_2026-12-11_15-00-00   # a replay with ground_truth:=mocap (its folder)
~/holybro_vio/tools/plot_vio_gt.py $run $run/vio_vs_gt.png
```

- Both paths are plotted as recorded, without alignment: both are in `global` and start at the same pose.
- **GT - VIO time offset:** how much later the GT is stamped than the VIO for the same instant, found by lining up
  the two paths' speeds: the clocks' difference plus the mocap's own delay. With chrony running it should be small.
- **RMSE, max error:** the distance between the VIO and the GT position at each VIO camera pose, the GT taken at the
  VIO's stamp plus the offset. No spatial alignment.
- **Rate:** the estimator's poses per second on its IMU pose topic (all of them, also those `vio_pose` held for
  missing mocap), first to last.
- The topics come from the run's own `holybro_vio.yaml`. Runs without the GT are refused with a message.

**In a plotter of your own**, read `/holybro_vio/camera_pose` straight from the bag with `rosbag2_py`:

```python
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
import rosbag2_py

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri="data/handheld_1/bag", storage_id="sqlite3"),
            rosbag2_py.ConverterOptions("cdr", "cdr"))
reader.set_filter(rosbag2_py.StorageFilter(topics=["/holybro_vio/camera_pose"]))
while reader.has_next():
    topic, data, t_received = reader.read_next()      # t_received: when the bag got it [ns]
    m = deserialize_message(data, Odometry)
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9   # the image's capture time
    p, q = m.pose.pose.position, m.pose.pose.orientation   # camera in global; q is x, y, z, w
```

`t_received` minus the stamp is the delay behind the camera, pose by pose; gaps between stamps of more than one pose
period are images the estimator dropped or skipped. The GT (`/holybro_vio/gt_camera_pose`) reads the same way; its
stamps are on the mocap client's clock.

**If a bag wasn't closed** (the power went before Ctrl-C), `metadata.yaml` is missing and `ros2 bag play` refuses it.
Rebuild it on the laptop after copying the run back: `ros2 bag reindex -s sqlite3 ~/holybro_vio/data/<run>/bag`. The
last ~10 s before the cut (`record.max_cache_size`) are lost.

## Replay a run through the VIO (Jetson, or the Docker image)

A run recorded with `record:=all` holds everything the VIO used: the images, the IMU, `camera_info` and `/tf_static`.
`replay.launch.py` feeds it to OpenVINS or LET-VINS again instead of the camera. A replay is a new run of its own,
`<data_dir>/<recorded run>_replay_<start time>` (or `run:=`), with the same contents as a live run's folder. Use it:
- to try changes to `config/openvins/` or `config/letvins/` on a run you already have, without flying again;
- to run the other estimator on the same flight;
- to tell whether the load is the problem: at `rate:=0.5` the estimator gets twice the time per image.

It runs where the workspace is built: on the Jetson, in its container (the run in `~/holybro_vio/data/` there), or
on an x86 computer in the Docker image ("Docker"). Both are Humble, as the Jetson's bags are: they play as they are.
**Stop the camera driver first:** the bag plays the camera's topics, and
`replay_play.py` refuses to start if something else already publishes them.

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/flight_1                 # OpenVINS, at 1x, PX4's GT
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/flight_1 vio:=letvins    # LET-VINS
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/flight_1 rate:=0.5       # half speed
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/flight_1 run:=flight_1_noise10   # its own name
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/flight_1 record:=none    # keep nothing
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/flight_1 view:=false     # no window
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/mocap_hover_1 ground_truth:=mocap   # the mocap's
ros2 launch holybro_vio replay.launch.py bag:=... ground_truth:=mocap gt_topic:=/vrpn_mocap/other_body/pose
ros2 launch holybro_vio replay.launch.py bag:=... gt_topic:=/fmu/out/vehicle_local_position  # another PX4 topic
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 ground_truth:=none  # a bag without a GT
```

**The GT** comes from a topic of the bag, played with the camera's (`ground_truth:=`, `gt_topic:=`):

| `ground_truth:=` | the bag's topic (`gt_topic:=` names another) | type | in the replay |
|---|---|---|---|
| `px4` (default) | `/fmu/out/vehicle_local_position_v1` (`px4_gt: source`), in every live run's bag | px4_msgs/VehicleLocalPosition | `px4_gt.py` → `/holybro_vio/px4_pose`, as live ("Ground truth: PX4's local position") |
| `mocap` | `/vrpn_mocap/holybro_x650/pose` (`ground_truth: mocap_topic`), in the lab's bags | geometry_msgs/PoseStamped | `gt_pose.py` → `/holybro_vio/gt_camera_pose`, placed on the replay's first VIO pose ("The mocap, for replays") |
| `none` | | | no GT |

- `gt_topic:=` replaces the topic: another rigid body, a PX4 topic of another name, a bag recorded by something
  else. The launch refuses a topic the bag doesn't have, or of another type, and lists the bag's topics of the right
  type.
- The player publishes it as `/holybro_vio/replay/gt_source` (`replay: gt_play_topic`), not under its recorded name:
  a replay on the Jetson while PX4's agent (or a mocap client) runs gets only the bag's GT. The player may say so
  with `[WARN] ... [rcl]: Found remap rule '...:=/holybro_vio/replay/gt_source'. This syntax is deprecated` (Humble's
  does): harmless, the remap works.
- A bag without a GT (e.g. `hover_1`): `ground_truth:=none`.

**The window** (`pose_view.py`, `view:=true`, the default) draws the VIO camera path as it is estimated, seen from
above (no height), from zero position and heading: x the camera's forward direction at its first pose, y its left,
the start as a grey dot and the camera now as a yellow one. It draws the GT too (thick black; not with
`ground_truth:=none`), started the same way from its own first pose. The line above it, planar too: the pose rate,
the time, the camera's (x, y) in `global`, its distance from the first pose, the path length and VIO - GT. It is
redrawn every `view: period` s (`holybro_vio.yaml`). Closing it ends only the window; the replay goes on.
- It needs a display: on the Jetson over ssh it says `no display` and ends, and the replay runs as before. On the
  Jetson's own desktop, use `view:=false` when the replay measures the load: drawing takes CPU time.
- For a live run the same window runs on the laptop: "The live window on the laptop".

**What happens:**
1. The start script reads the camera's calibration from the bag itself, writes the replay's `openvins/` or `letvins/`
   from the current settings, and starts the estimator.
2. `replay_play` waits until the estimator has subscribed to the IMU and the images (LET-VINS: after LET-NET2's
   warm-up), then plays the bag from its first message: the camera topics the estimator uses, `/tf_static` and the
   GT's topic, not the run's old outputs. It also publishes `/clock` (the bag's time).
3. The `[vio_pose]` lines come as in a live run. Its clock is the bag's, so `Hz` counts poses per second of camera
   time, and `delay` is in the bag's time (the real delay times the rate).
4. When the bag has played, the launch ends `replay.end_wait` s later, and the replay's bag is closed.

**The replay's bag** has the replay's poses as a live run's (`record:=poses`), its GT (`/holybro_vio/px4_pose` or
`/holybro_vio/gt_camera_pose`), plus the features each update used: `/ov_msckf/points_msckf` and
`/ov_msckf/points_slam` (OpenVINS), `/let_vins_estimator/point_cloud` (LET-VINS). Their count per image shows whether
the camera updates are working.

**What the rate changes, and what it doesn't:** the estimators use the images' and IMU's own stamps, so with enough
CPU the estimate is the same at any rate. The rate only changes how much time each image gets. If a replay at
`rate:=0.5` still goes wrong where the flight did, the load wasn't the cause.

`hover_1` (a 120 s D435i hover recorded with `record:=all`) is the replay both estimators have run on so far ("What
has been checked"); it tests the software, not the X650's settings.

## Docker: the same setup on an x86 computer

`docker/` builds a ROS 2 Humble image for an x86 computer with an NVIDIA GPU (and the NVIDIA Container Toolkit), to
build the repository and replay runs off the Jetson. Humble, as the Jetson's container is, so the Jetson's runs
replay here as they are. It holds only the
dependencies: every apt package of setup.yaml (read from setup.yaml itself, `{distro}` = humble), the CUDA 12.8 runtime
with cuDNN 9, and ONNX Runtime 1.22.0's x64 GPU release, which `~/onnxruntime` points to. The repository is mounted at
`~/holybro_vio` as on the Jetson, so setup.yaml and holybro_vio.yaml work unchanged. Ceres 2.1 is built inside by the
`ceres` step, as on the Jetson, into the volume (`~/ceres`). The image has no TensorRT: `let_device` `cuda` or `cpu`
here.

Nothing in it depends on the computer it is built or run on, as long as that is x86-64 with an NVIDIA GPU:
- No CUDA is compiled (no nvcc). LET-NET2 runs on ONNX Runtime's prebuilt kernels; for GPUs newer than that
  release (Blackwell) the driver compiles them at the first run (~40 s), and keeps them in `holybro_vio_home`.
- Ceres, the workspace and the agent are compiled in the container, on the computer that runs it, with generic flags
  (no `-march=native`).
- Fixed versions: CUDA 12.8, cuDNN 9.28.1.4, ONNX Runtime 1.22.0: those the branch was built and replayed with
  ("What has been checked"). The base image (`osrf/ros:humble-desktop`, by its tag) and the apt packages (Ubuntu's,
  ROS's) are the newest at build time: ROS's repository keeps no older ones. Docker reuses a base image it already
  has: `docker compose -f docker/compose.yaml build --pull` fetches the newest.
- The host needs the NVIDIA Container Toolkit and a driver for CUDA 12.8 (570 or newer).

```bash
cd ~/holybro_vio
docker compose -f docker/compose.yaml build        # once
docker compose -f docker/compose.yaml run --rm --user "$(id -u):$(id -g)" --name holybro_vio holybro_vio
# inside, once: the submodules, Ceres, the agent, the workspace (onnxruntime has nothing to do in the image)
./setup_workspace.py --config setup.yaml sources check ceres onnxruntime agent build
source ros2_ws/install/setup.bash
# a run copied into data/ from the Jetson (Humble): played as it is
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/flight_1 vio:=letvins
```

- **Bags recorded by Jazzy need `tools/bag_for_humble.py` here** (the Jetson's are Humble on this branch; a bag
  re-recorded on the laptop's Jazzy, or one from jetson_jazzy, is Jazzy). Humble's rosbag2 refuses Jazzy's (metadata
  version 9: `yaml-cpp: ... bad conversion`): its player can't parse the QoS profiles Jazzy records
  (`reliability: reliable` where Humble expects a number). The tool writes a copy with the same messages, the QoS in
  Humble's form and a version 5 `metadata.yaml`, and leaves the original as it is (Python only, runs on the laptop
  too; `--dry-run`): `tools/bag_for_humble.py --bag <run>/bag --out <run>_humble/bag`. It takes the space of the bag
  again (a `record:=all` minute ~0.5 GB): delete the copy after the replays.

- `--rm`: the container goes when its shell exits. `--user`: the files it writes into the repository are yours.
- The host's `/etc/passwd` and `/etc/group` are mounted read only, so your uid has its name in the container
  (the prompt says `you@<container>`, not `I have no name!`), and so do the GPU devices' groups (`render`).
- More shells in it: `docker exec -it --user "$(id -u):$(id -g)" holybro_vio bash`. Without `--user` (in `run` or
  `exec`) the shell is root: git then refuses the repository (`detected dubious ownership`) and what it writes
  belongs to root. The same message as your own user means the repository belongs to another uid (copied from
  another computer): `sudo chown -R $(id -u):$(id -g) ~/holybro_vio` on the host.
- The workspace's build and the runs stay in the repository (`ros2_ws/`, `data/`); Ceres, the agent's build, the logs
  and CUDA's kernel cache in the volume `holybro_vio_home` (`docker volume rm holybro_vio_home` to start over).
- Docker's own network: a replay's topics stay in the container and don't reach the drone. SITL forwards only PX4's
  uXRCE-DDS port into it ("Offboard tests in SITL").
- The replay's window (`pose_view.py`) and rviz2 open on the host's screen through `/tmp/.X11-unix`. As your own user
  (`--user`) the X server lets them in; in a root shell they fail with `couldn't connect to display`. If a shell
  with your uid still can't open one, run `xhost +si:localuser:$USER` on the host. `$DISPLAY` in the container is
  the host's when `run` started it: start the container from a terminal on that desktop, not over ssh.
- `check` says `CUDA NOT found, cuDNN NOT found, TensorRT NOT found` and warns about the RealSense udev rules:
  expected here. The image has CUDA's and cuDNN's runtime libraries, which ONNX Runtime needs; nvcc and the headers
  are only for building ONNX Runtime (the onnxruntime step), which the image doesn't need.
- x86 only. The Jetson's container is another image (`docker/jetson`): arm64, with JetPack's CUDA, cuDNN and
  TensorRT mounted instead of its own.

## Offboard tests in SITL (x86, the Docker image)

Each offboard test can fly in PX4's simulator before it flies on the X650: PX4 v1.17.0's SITL with Gazebo
(`gz_x500`) on the host of an x86 computer, the agent and the tests in the Docker image ("Docker"). The split is the
X650's: PX4 on one side, Humble with the agent and the tests on the other, joined by uXRCE-DDS over UDP 8888. Only
that port goes into the container: the tests' DDS stays in Docker's network, so their `/fmu/in/...` can't reach a
drone on the same network.

**The host, once:** PX4 v1.17.0 (the version px4_msgs release/1.17 matches: the `_v1` topic names) and Gazebo
Harmonic, which PX4's setup script installs (`gz sim --version`; `gz_x500` doesn't run on Gazebo Classic). And
QGroundControl: SITL has no RC, so QGC takes off, switches to Offboard and lands where a tool leaves that to you
(PX4's shell can too: `commander takeoff`, `commander mode offboard`, `commander land`).

```bash
git clone --recursive -b v1.17.0 https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh
```

**The container, once:** the `agent` step ("Docker"), and after pulling the SITL configs a `build`, which installs
them (`./setup_workspace.py --config setup.yaml agent build`).

**Each session:**

```bash
# host, terminal 1: PX4 and Gazebo; the terminal becomes PX4's shell (pxh>)
cd ~/PX4-Autopilot && ROS_DOMAIN_ID=10 make px4_sitl gz_x500
# host: QGroundControl (it connects by itself)
# host, terminal 2: the container, with PX4's port forwarded into it
cd ~/holybro_vio
docker compose -f docker/compose.yaml run --rm --user "$(id -u):$(id -g)" -p 127.0.0.1:8888:8888/udp \
  --name holybro_vio holybro_vio
source ros2_ws/install/setup.bash
ros2 launch px4_offboard_tests agent.launch.py config:=agent_sitl.yaml   # "session established", then the topics
# more shells: docker exec -it --user "$(id -u):$(id -g)" holybro_vio bash, then source ros2_ws/install/setup.bash
ros2 topic echo --once /fmu/out/vehicle_status_v1
```

- `ROS_DOMAIN_ID=10` on `make`: v1.17's SITL sets `UXRCE_DDS_DOM_ID` from it at every start (0 without it), and the
  container's shells are on 10 (compose.yaml). Without it the agent connects, but no shell sees `/fmu/...`.
- PX4's SITL sends to 127.0.0.1:8888 (its `UXRCE_DDS_AG_IP` default). `-p 127.0.0.1:8888:8888/udp` forwards that port
  of the host, for the host itself only, into the container. `agent_sitl.yaml` is `agent.yaml` with that address.
- If the agent never logs "session established" (the forwarding worked on 2026-12-15), start the container on the
  host's network instead, with another ROS 2 domain on both sides, so that the tests' topics can't reach a drone
  on the computer's network: `ROS_DOMAIN_ID=42 make px4_sitl gz_x500`, and

  ```bash
  docker run --rm -it --user "$(id -u):$(id -g)" --network host -e ROS_DOMAIN_ID=42 -e DISPLAY -e QT_X11_NO_MITSHM=1 \
    -v holybro_vio_home:/home/holybro -v "$PWD":/home/holybro/holybro_vio -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v /etc/passwd:/etc/passwd:ro -v /etc/group:/etc/group:ro --name holybro_vio holybro_vio_humble bash
  ```

- Gazebo slower than real time (its real-time factor below 1): the tools' timeouts are wall-clock (take-off 15 s)
  and can trip. `HEADLESS=1 make px4_sitl gz_x500` runs it without Gazebo's window.
- gz_x500 sets `NAV_DLL_ACT` 2: if QGC closes during a flight, PX4 flies Return.

**The configs.** hover_test, hover_and_move and teleop fly with their X650 configs: nothing in them is the X650's
own. The agent and the rate tools have SITL copies in px4_offboard_tests' `config/`: `agent_sitl.yaml` (PX4 at
127.0.0.1), and `rate_hover_test_sitl.yaml`, `rate_teleop_sitl.yaml`, `vel_to_rates_sitl.yaml`,
`rate_manual_sitl.yaml`, which hold gz_x500's hover thrust. Otherwise each is the same as its X650 file: a change to
one goes into both. One more, SITL only, with no X650 file: `rate_manual_continuous_sitl.yaml` (below).

**gz_x500's hover thrust**, once, before the rate tools (they refuse `SET-ME`), as "Hover thrust" does on the X650:

1. In `pxh>`: `param set MIS_TAKEOFF_ALT 1.5` (QGC's take-off climbs to it), then take off from QGC and let it hover
   ~30 s.
2. In `pxh>`: `listener hover_thrust_estimate`, its `hover_thrust`. PX4 starts from gz_x500's `MPC_THR_HOVER` 0.60.
   Land.
3. Put it in `controller.params.hover_thrust` of `rate_hover_test_sitl.yaml`, `rate_teleop_sitl.yaml` and
   `vel_to_rates_sitl.yaml`, and in `keys.hover_thrust` of `rate_manual_sitl.yaml`
   (`ros2_ws/src/px4_offboard_tests/config/`). The build links the installed configs to these files
   (`--symlink-install`): no build needed after an edit.

In the configs: 0.7283, the mean thrust of the rates-only hover in log 10_08_05 (2026-12-15; PX4's estimate then
0.7284). The first reading, 0.72878, came before PX4's estimate had settled: 0.0005 high, so the open-loop
rate_manual climbed 1 m in ~17 s. Read `hover_thrust_estimate` after a hover of a minute or more, and measure
again if PX4 or the model changes.

**Flying them:** the order of "Offboard tests", each one first with `dry_run:=true` (hover_and_move: `--dry-run`).
Every shell in the container: `source ros2_ws/install/setup.bash`.

| order | tool | in SITL |
|---|---|---|
| 1 | `hover_test` | `ros2 launch px4_offboard_tests hover_test.launch.py` |
| 2 | `hover_and_move` | `ros2 run px4_offboard_tests hover_and_move -w 0.5 0 -w 0 0` |
| 3 | `teleop` | take off from QGC; `teleop.launch.py`; `ros2 run teleop_twist_keyboard teleop_twist_keyboard`; QGC: Offboard |
| 4 | `rate_hover_test` | `rate_hover_test.launch.py config:=rate_hover_test_sitl.yaml` |
| 5 | `rate_teleop` | `rate_teleop.launch.py config:=rate_teleop_sitl.yaml`; `ros2 run px4_offboard_tests twist_keys --config rate_teleop_sitl.yaml` |
| 6 | `vel_to_rates` | take off from QGC; `vel_to_rates.launch.py config:=vel_to_rates_sitl.yaml`; `twist_keys --config vel_to_rates_sitl.yaml`; QGC: Offboard; land from QGC |
| 7 | `rate_manual` | `rate_manual.launch.py config:=rate_manual_sitl.yaml`; `ros2 run px4_offboard_tests rate_keys --config rate_manual_sitl.yaml` |
| 7b | `rate_manual`, continuous (SITL only) | `rate_manual.launch.py config:=rate_manual_continuous_sitl.yaml`; `rate_keys --config rate_manual_continuous_sitl.yaml`, or `ros2 topic pub` (below) |

`twist_keys` reads the X11 key state: the container uses the host's screen ("Docker": `$DISPLAY`, `xhost`).

**Worth trying here first, not on the X650:**
- The keyboard stopped (Ctrl-C) in flight: teleop, rate_teleop and vel_to_rates brake and hold after
  `cmd_vel.timeout_s`; rate_manual aborts after 0.3 s.
- The agent stopped (Ctrl-C) in flight: the tool reports its telemetry lost (`timeouts_s.telemetry`) and PX4 takes
  its Offboard-loss failsafe. SITL has no RC, so what PX4 does then isn't what the X650 does (`COM_OBL_RC_ACT`, "PX4").
- rate_teleop and rate_manual flown to the fence (4 m) and out of the height band (0.5-3.0 m): the tool aborts and
  hands back to PX4.
- rate_hover_test's mean thrust per segment against `hover_thrust`.
- rate_manual with the height hold: it holds the hand-over height with no key pressed, `i`/`k` climb and sink at
  `climb_step_mps` per press, `h` stops and holds; with `enabled: false` it leaves the band within ~15 s.
- rate_manual with damped rates (the X650's setup, `rate_manual_sitl.yaml`): it stays level with no key pressed;
  an arrow tap tilts it ~0.5° and it levels and stops again; a held arrow settles at 2°, and 0.6 s after it is
  let go the drone brakes to a stop; `c` stops the turning at once. Hold an arrow no longer than ~3 s: the fence
  is 4 m.

**Continuous body rates and thrust (7b; the user, 2026-12-15).** `rate_manual_continuous_sitl.yaml` is
`rate_manual_sitl.yaml` with:
- `rate_input.hold_last: true`: the last p, q, r, T keeps flying until a new command. It has no 0.3 s abort, and
  one message is enough.
- `keys.rates: held` (the user, 2026-12-15): an arrow or `j`/`l` turns that rate while it is held down (10°/s
  roll / pitch, 20°/s yaw: `keys.rate_dps`), 0 once let go. It reads the X11 key state, as `twist_keys`, so
  rate_keys needs the host's screen (`$DISPLAY`), not ssh. Thrust is the exception: `i`/`k` step T by 0.0005 and
  it stays, `h` sets the hover thrust. (`sticky` instead: a rate key steps that rate and it stays on until `c`.)
- The height hold off: `keys.damping.vertical` on instead (below). Level and brake as in the X650's configs.
- Wide abort limits that a test rarely reaches: tilt 60°, height 0.3-30 m, fence 100 m.

Without damping it couldn't be flown from the keyboard (the user, 2026-12-15): nothing pulls the drone back, so
every error grows (T 0.0005 off: 1 m of height in ~17 s; a leftover 1° tilt: 0.17 m/s² sideways). **Damped
rates** keep p, q, r and T yours and add damping on what they leave drifting, while PX4 flies rates only (PX4
still gets only body rates and thrust):
- `vertical`: T is the vertical thrust, and a vertical speed decays in 1 s. T above the hover thrust gives a
  steady climb (0.0067 m/s per `i`), not a growing one; a tilt doesn't cost height.
- `level`: on an axis with no rate of yours (held: its key up), roll / pitch go back to level. An axis with your
  rate on gets your rate, kept within ±2° (`tilt_max_deg`): near the limit the rate fades, so a held key settles
  the tilt there instead of rolling on.
- `brake`: the free axes lean against the horizontal speed (at most 5°), so a released drone stops where it is.
  There is no position hold.

Let go of every key and the drone levels, stops and stays near its height (`h` first if T isn't at hover). Each part
can be switched off in `keys.damping`: all off is the raw mode. The status line shows `damped: levels+brakes` (or
which axes are yours, e.g. `your p, pitch levels+brakes`) and `T yours`, your T before the damping; p, q, r there in
deg/s. It ends on `x`, `session.max_s` (300 s) or an abort limit; rate_keys' Ctrl-C asks for the landing first. A
roll or pitch rate kept on (a held key, a published command) keeps rotating the drone until the 60° tilt
abort; a yaw rate spins it in place. Without
the keyboard, a few messages are enough:

```bash
ros2 topic pub -t 5 -r 10 /rate_manual/cmd px4_msgs/msg/VehicleRatesSetpoint \
  "{yaw: 0.2, thrust_body: [0.0, 0.0, -0.7283]}"         # 11°/s yaw at the hover thrust, until the next command
ros2 topic pub --once /rate_manual/land std_msgs/msg/Empty  # end: PX4 holds, then lands
```

Never on the X650: its configs keep `hold_last: false`, `rates: pulse` and the field's limits.

**What SITL doesn't check:** the link to the Pixhawk (the baseboard's Ethernet) and the agent on the Jetson, the
X650's dynamics and hover thrust, the GPS's wander (SITL's barely wanders), the Jetson's load with the VIO running.

## Load: if the Jetson can't keep up

OpenVINS runs on the CPU; LET-VINS runs LET-NET2 on the GPU and its tracking and back end on the CPU. The camera
stays at 640x360x15 until the Jetson's load is measured (`top`, `tegrastats`): 30 Hz
(`depth_module.infra_profile: 640x360x30`) is the next step if there is room, and the time offset holds as long as
the exposure does.

When an estimator is slower than the camera, two things show:
- `delay` climbs above roughly 100-150 ms and stays there;
- the dropped-image warnings. OpenVINS's patch then drops the oldest waiting images (`openvins: max_camera_queue: 2`),
  LET-VINS's the same (`letvins: max_image_queue: 2`), so the estimate stays current instead of falling further
  behind.

First check the power mode (`sudo nvpmodel -q`: the highest), then, for OpenVINS, cheapest in accuracy first:

1. `track_frequency: 8.0` in `config/openvins/estimator_config.yaml`: every second image (7.5 Hz).
2. `num_pts: 100` (now 150), `max_slam: 15` (now 25).
3. `depth_module.infra_profile: 480x270x15` in `holybro_vio.yaml`. Also set `min_px_dist: 11` (15 is for 640 px wide
   images).
4. `openvins: camera: infra1` (monocular). This is roughly half the tracking work, but scale then comes from the IMU
   alone.

For LET-VINS, first `multiple_thread: 1` in `config/letvins/vins_settings.yaml`: the back end then solves every
second image in its own thread (VINS-Fusion's default), ~7.5 poses per second. Then `max_cnt` (150 features) there,
`letvins: camera: infra1` (mono initialises from motion only); `letvins: front_end: klt` tells whether LET-NET2 or
the back end is the slow part.

Try settings on a recorded run first ("Replay a run through the VIO"), and check with the run's bag: the delay of each
pose (when the bag received it minus its stamp) and the gaps between poses.

## TensorRT: LET-NET2 on `let_device: tensorrt`

`letvins.let_device` in `holybro_vio.yaml` picks how ONNX Runtime runs LET-NET2:
- `cuda` (the default): ONNX Runtime's CUDA kernels.
- `tensorrt`: ONNX Runtime hands the model to TensorRT (JetPack's), which builds an engine for this GPU; the CUDA
  provider stays behind it for any part TensorRT doesn't take. `let_trt_fp16` stays `false` on the Jetson: JetPack
  7.2.2's TensorRT 11 builds a network only in the precisions its model has (FP32 for LET-NET2's), and ONNX Runtime
  ignores the FP16 flag with `[TensorRT EP] ... precision flags (BF16 / FP16 / INT8) have been removed and no longer
  have an effect`. FP16 there needs an FP16 copy of the model. With TensorRT 10 (the laptop's, below) the flag works.
- `cpu`: no GPU, to tell whether the GPU is the problem.

TensorRT builds the engine at LET-NET2's first run (the warm-up, before `subscribed:`) and keeps it in
`let_trt_cache` (`~/.cache/holybro_vio/tensorrt`, made if missing: in the container's home volume, kept); later
starts load it from there. The first start
prints `[TensorRT EP] Could not read timing cache ... A new timing cache will be generated`: expected. On the laptop
the build took 3.2 s and a start from the cache 13 ms; on the Orin the build will be slower (not measured yet). An
engine is for one TensorRT version and one GPU: delete the folder after a JetPack update.

**Check it on the Jetson before you fly it**, on a run recorded with `record:=all`:

1. LET-NET2's maps from both providers on every image of the run, and the time of each:

   ```bash
   ros2 run let_vins let_net_check --model ~/holybro_vio/ros2_ws/src/LET-NET2/weight/letnet2_desc.onnx \
     --bag ~/holybro_vio/data/<run>/bag --topic /camera/infra1/image_rect_raw --frames 0 \
     --a cuda --b tensorrt --trt-fp16 false --trt-cache ~/.cache/holybro_vio/tensorrt
   ```

   It prints the time per image for each, and how many 8-bit levels the two maps differ by: the mean, the maximum and
   the share of values off by more than one level. It also leaves the engine in the cache, so the VIO's first start
   loads it.
2. The run replayed through LET-VINS twice ("Replay a run through the VIO"): with `let_device: cuda`, then
   `tensorrt` (a copy of `holybro_vio.yaml`, `config:=`). Compare `poses` Hz and `delay` in the status lines, and the
   paths: with a GT, `tools/plot_vio_gt.py` on both bags.

On the laptop (2026-12-17, RTX 5060 Laptop, ONNX Runtime 1.29.1, TensorRT 10.16; `hover_1`, 1786 images):

| `--a` vs `--b` | ms per image | map difference: mean | max | values off by > 1 level |
|---|---|---|---|---|
| cpu vs cuda | 2.21 vs 1.31 | 0.035 | 1 | 0 |
| cuda vs tensorrt FP32 | 1.25 vs 0.79 | 0.053 | 3 | 0.006 % |
| cuda vs tensorrt FP16 | 1.25 vs 0.73 | 0.123 | 4 | 0.016 % |

On the Orin the result should be of the same order: a mean well under one level and almost no value off by more than
one. The replays: the same Hz and delay, and paths that differ no more than two replays with one setting do. On the
laptop two FP16 replays of `hover_1` differed by 0.09 m RMS and CUDA vs FP16 by 0.03-0.10 m ("What has been
checked"). Then set `let_device: tensorrt` for flights.

## Settings worth knowing

**Both estimators**
- **Time offset** 0.004104 s (`timeshift_cam_imu` in `config/openvins/estimator_config.yaml`, `td` in
  `config/letvins/vins_settings.yaml`), fixed: Kalibr at exposure 6000 us, for the D435i it was calibrated on. If you
  change `depth_module.exposure`, it changes by about minus half the exposure change (the image stamp is at the end of
  the exposure). Another D435i unit needs its own td calibration.
- **Extrinsics and intrinsics**: the driver's factory ones, from `camera_info` and `/tf_static`, read at each start,
  fixed. No online calibration.
- **Outdoors:** the camera settings are the lab's: manual exposure 6000 us, gain 16 (`camera.parameters` in
  `holybro_vio.yaml`). In sunlight the infrared images may saturate: record a short run on the field first
  (`record:=all`), look at the images, and lower `depth_module.exposure` until they don't. td was calibrated at
  6000 us, and another exposure can shift it: if the VIO is off after the change, calibrate td again (Kalibr) at the
  new exposure.
- **IMU noise:** x10 OpenVINS's D455/BMI055 noise densities in `config/openvins/kalibr_imu_chain.yaml` (the random
  walks unchanged), and the same values as VINS-Fusion's discrete ones (x sqrt(200)) in `vins_settings.yaml`. The x10
  is for the propellers' vibration: with the stock values the filter trusts the shaken IMU too much, rejects the
  camera's features as outliers and drifts on the IMU alone (after landing, for one). The X650's vibration is
  unknown: replay a flight with both estimators before trusting either. If the estimate gets noisy or jumpy, the
  noise is now too high; if the camera's features are dropped in flight (few per image) and it drifts on the IMU, too
  low. The lasting fix is mechanical: damp the camera's mount.

**OpenVINS**
- **Initialisation:** static, with zero-velocity updates (`try_zupt`) until the first motion only
  (`zupt_only_at_beginning: true`). It needs the drone still, so start it before arming.
  - While it stands still after initialising, the zero-velocity update holds it, and the poses come at 15 Hz (the
    patch's change 3).
  - After the first motion there are no zero-velocity updates: when the drone stops again (after landing), only the
    camera holds the estimate. A steady hover can look as still to the camera as the ground does (OpenVINS's test is
    less than 0.5 px of image motion between frames), so zero-velocity updates in flight could stop the estimate in
    the air. That is why they stay off after the start.
- **Changes from the Jackal's OpenVINS config** are marked `holybro_vio` in `estimator_config.yaml`: verbosity WARNING
  (INFO prints ~15 lines per image), ZUPT only at the start, a smaller state (max_slam 25, max_msckf_in_update 30),
  num_pts 150, track_frequency 16 (every image of the 15 Hz camera), two OpenCV threads.
- **OpenVINS's own tf** (global → imu at the IMU rate) is off (`openvins: publish_tf`): nothing on board uses it.

**LET-VINS** (`letvins:` in `holybro_vio.yaml`, `config/letvins/vins_settings.yaml`)
- `front_end: let` (KLT on LET-NET2's feature maps) or `klt` (VINS-Fusion's KLT on the images: a plain VINS-Fusion
  with the same back end, for comparison); `let_device: cuda`, `tensorrt` ("TensorRT") or `cpu`; `max_image_queue`.
- `multiple_thread: 0` (`vins_settings.yaml`): the back end solves every image, in the image thread right after the
  front end, so poses come at the camera's 15 Hz if both fit in one frame time (~66 ms); otherwise images queue and
  the oldest are dropped (`max_image_queue`). `1` (VINS-Fusion's default): the back end in its own thread on every
  second image, ~7.5 Hz, less CPU.
- Its `global` has another yaw than OpenVINS's (~90° apart on `hover_1`: VINS-Fusion's world yaw convention; both
  are arbitrary): compare the two only after a yaw alignment.
- `vio_pose` publishes its pose in `global` like OpenVINS's; no covariance (`std -`).

Edits to `launch/` and `config/` need no rebuild (`--symlink-install`).

## The patches

**`patches/openvins_drone_live.patch`** changes `ov_msckf/src/ros/ROS2Visualizer.{cpp,h}` and one line of
`ov_msckf/src/core/VioManager.h`:

1. **IMU queue.** The IMU subscription keeps 1000 messages, as the ROS 1 node's queue does. Stock v2.7 uses
   `SensorDataQoS()`, which keeps 5. The update runs inside the IMU callback, and all of the node's callbacks share
   one mutually exclusive group, so IMU messages wait during an update. With 5 places, any update longer than 25 ms
   loses IMU data.
2. **Camera queue limit.** The node parameter `max_camera_queue` (from `holybro_vio.yaml`) caps the camera queue; 0
   means no limit, as in stock OpenVINS.
3. **Poses at rest.** `VioManager::initialized()` is true as soon as the initialiser has succeeded. Stock OpenVINS
   also waits for its first feature update, which needs 5 clones; a drone that initialises standing still gets
   zero-velocity updates instead, which add none. So stock OpenVINS publishes nothing until the drone first moves.
   With the change the poses come on the ground, so you can see that the VIO is up before arming.

**`patches/openvins_jazzy.patch`** (applied after it): Jazzy's header names. `cv_bridge/cv_bridge.hpp` (Jazzy has
only that, Humble only `.h`: chosen with `__has_include`), `image_transport/image_transport.hpp` and
`tf2_geometry_msgs/tf2_geometry_msgs.hpp` (Humble has both names). No change in behaviour.

**`patches/letvins_ros2.patch`** is the ROS 2 port of LET-NET2's VINS-Fusion with ONNX Runtime (from the laptop's
vio_humble work, unchanged). **`patches/letvins_jetson.patch`** on top of it: camera_models as an ament package, the
ONNX Runtime path (`ONNXRUNTIME_ROOTDIR`) + RPATH, no result file, and the parameters `publish_tf`, `publish_path`
and `max_image_queue`; it also prints `subscribed: ...` once LET-NET2 is warm and the subscriptions are up.
**`patches/letvins_jetson_jazzy.patch`** on top of both: the same cv_bridge include for Jazzy and Humble;
`let_device: tensorrt` (ONNX Runtime's TensorRT provider with FP16 and the engine cache, `let_trt_fp16` and
`let_trt_cache` in `vins.yaml`, which `letvins_start.py` writes; `let_image_node`'s `trt_fp16` and `trt_cache`
parameters); and `let_net_check`, which compares LET-NET2's maps from two providers on a bag ("TensorRT").

## What has been checked

**jetson_humble, 2026-12-17.** On the Orin NX (JetPack 7.2.2), the container alone, by `jetson_humble.py`'s checks
(run then from `~/jetson_humble_docker`: the same files before CMake 3.31 and the home volume; now `docker/jetson`): JetPack's CUDA 13.2, cuBLAS and cuDNN 9.20 work in Ubuntu 22.04; TensorRT 11.4.1 builds an FP32 LET-NET2
engine at 640x360 (1.84 ms per image); ROS 2 topics pass between processes; the D435i with this branch's camera
settings gives both infrared streams and the IMU (the RSUSB driver; ROS's apt driver gave no IMU). This repository
hasn't been built there yet. On the laptop (x86), in the vio_humble image:
- `check` on Humble with `realsense2_camera` built from source and not from apt: counted (`built from source`).
- Both patch sets apply on clean submodules; the `ceres` step builds Ceres 2.1.0.
- ONNX Runtime 1.29.1 built as the `onnxruntime` step builds it, with Ubuntu 22.04's GCC 11.4 and CMake 3.31.12,
  against CUDA 13.2 and NVIDIA's x86 TensorRT 11.4.0 and cuDNN 9.20 (sm_87 + the laptop's sm_120). It found the
  TensorRT plugin header missing (now checked first) and that 1.29.1 doesn't compile with memory-efficient attention
  off (now on). Its TensorRT provider compiles against TensorRT 11.4.

**jetson_jazzy, 2026-12-17**, natively on the laptop's ROS 2 Jazzy (x86-64, Ubuntu 24.04, an RTX 5060 Laptop GPU,
driver 595, CUDA 13.2), on copies of the repository. This checks the Jazzy port, Ceres from source and the TensorRT
code on x86-64; the Jetson's own parts (aarch64, JetPack 7.2's libraries, the ONNX Runtime build from source) are
untested ("Not tested / open").
- `sources` on a fresh clone: all five patches apply on clean checkouts (OpenVINS 2, LET-NET2 3). `check` reports
  Jazzy, Ubuntu's OpenCV 4.6.0+dfsg, CUDA 13.2, and that cuDNN and TensorRT headers aren't there (none on the laptop).
- `ceres`: Ceres 2.1.0 builds and installs (52 s with 16 jobs; Eigen 3.4, glog 0.6, no LAPACK/SuiteSparse/CUDA).
- `agent` and `build` on the fresh clone: the agent builds; all 8 packages build (8 min 43 s with 12 jobs) against
  Microsoft's x64 ONNX Runtime 1.29.1 release for CUDA 13 (`onnxruntime.root` pointed at it: the same version the
  Jetson builds from source, with the same providers). The programs find `libceres.so.3` and `libonnxruntime.so.1`
  by their RPATH, without `LD_LIBRARY_PATH`.
- Replays of `hover_1` (a Humble bag: Jazzy plays it as it is) at 1x. TensorRT 10.16.1 and cuDNN 9 came from
  NVIDIA's pip wheels (the laptop has no apt TensorRT), put on `LD_LIBRARY_PATH` for these runs:

  | | poses | path | final position | LET-NET2 warm-up: first run, then |
  |---|---|---|---|---|
  | `vio:=openvins` | 15.0 Hz | 14.1 m | (-0.19, 0.04, -0.06) m | |
  | `vio:=letvins`, `let_device: cpu` | 15.0 Hz | 14.4 m | (0.07, -0.43, -0.07) m | 5 ms, 4.3 ms |
  | `let_device: cuda` | 15.0 Hz | 14.5 m | (0.11, -0.42, -0.03) m | 309 ms, 1.4 ms |
  | `let_device: tensorrt`, FP32 | 15.0 Hz | 13.7 m | (0.08, -0.32, 0.01) m | 3145 ms (engine built), 0.8 ms |
  | `let_device: tensorrt`, FP16 | 15.0 Hz | 13.5 m | (0.07, -0.41, -0.06) m | 3213 ms (engine built), 0.8 ms |
  | the same again (engine from the cache) | 15.0 Hz | 14.1 m | (0.02, -0.44, -0.07) m | 13 ms, 0.8 ms |

  Camera paths compared pose by pose (by stamp, no alignment): cuda vs cpu 0.035 m RMS, cuda vs FP32 0.10 m, cuda vs
  FP16 0.03 and 0.10 m, the two FP16 replays 0.09 m. The providers differ no more than two replays with one setting
  do: when the estimator initialises varies by a few images from replay to replay. `let_net_check` on the 1786
  infra1 images: the table in "TensorRT".
- The DDS settings on Jazzy: the launches set `ROS_AUTOMATIC_DISCOVERY_RANGE` and unset `ROS_LOCALHOST_ONLY`;
  `ros2 bag record --topics` without the deprecation warning. Recorded bags: version 9, sqlite3.
- Humble, in the vio_humble image, on the same patched sources: `check ceres build` pass (Ceres 2.1.0 built in it,
  all 8 packages in 8 min 11 s, `let_net_check` too), and the `hover_1` replays: OpenVINS 15.0 Hz, 14.1 m;
  LET-VINS (`cuda`, ONNX Runtime 1.22.0) 15.0 Hz, 14.4 m, 0.005 m RMS from the Jazzy `cuda` replay. Humble refuses
  the Jazzy bags (`yaml-cpp: ... bad conversion`; after Humble's own `ros2 bag reindex` it reads them, but its player
  still can't parse their QoS), hence `tools/bag_for_humble.py`. Checked on `hover_1` recorded again by Jazzy's
  `ros2 bag record` while played (all 9 topics, 33280 messages), converted, then replayed in the image: OpenVINS
  15.0 Hz, 14.1 m, final (-0.19, 0.05, -0.05) m as from the original bag; LET-VINS 15.0 Hz, 14.5 m.
- `let_net.cpp` (with the TensorRT code) also compiles against ONNX Runtime 1.22.0's headers (the Docker image's).

**jetson_x650, 2026-12-10:** in the laptop's Humble container (vio_humble image: x86, an RTX GPU, Ubuntu's OpenCV
4.5, Ceres 2.1, ONNX Runtime 1.22.0's x86 GPU release), on a copy of the repository. This checks the code, the
patches and the build on x86-64; the Jetson is aarch64 (ARM), and its own parts are untested ("Not tested / open"):

- `sources`: both LET-VINS patches apply to LET-NET2 4713802 and the model is copied in. `check` reports as intended.
- `build`: all 8 packages build (camera_models, ov_core, ov_init, ov_msckf, holybro_vio, let_vins, px4_msgs,
  px4_offboard_tests), 7 min with 8 jobs. let_vins finds ONNX Runtime through its RPATH.
- `agent`: the standalone build (with ROS sourced in the shell) installs MicroXRCEAgent with its own Fast-DDS
  2.14.8; `agent.launch.py` starts it on UDP 8888.
- All 11 launch files parse; the offboard nodes import and run on Humble's rclpy (waiting for PX4's telemetry);
  rate_hover_test, rate_teleop and vel_to_rates refuse `hover_thrust: SET-ME`.
- Replays of `hover_1` (a 120 s D435i hover, `record:=all`) at 1x:

  | | poses | path | max height | final position |
  |---|---|---|---|---|
  | `vio:=openvins` | 14.9 Hz | 14.1 m | 1.63 m | (-0.19, 0.05, -0.05) m |
  | `vio:=letvins` | 7.5 Hz | 13.1 m | 1.47 m | (0.08, -0.36, -0.02) m |

  After a yaw-only alignment the two agree to 0.11 m RMS (max 0.26 m, height 0.04 m); LET-VINS's `global` is
  turned ~-92° in yaw from OpenVINS's. No GT for hover_1, so this says they agree, not which is right.
  LET-VINS: LET-NET2 2 ms per image on that GPU, front end ~14 ms per stereo frame, 15 Hz kept, no drops. LET-NET2's
  first inference took 37 s (CUDA compiling kernels for the laptop's Blackwell GPU); the player waits for it.
  LET-VINS ran with `multiple_thread 1` then (the back end on every second image: 7.5 Hz); it is 0 now (every image),
  and these replays haven't been repeated with it.
- Found and fixed by these runs: `letvins_start.py` wasn't executable (with `--symlink-install` the installed script
  is the source file); px4_offboard_tests' package.xml had been left out.
- Again with Ubuntu's Ceres 2.0 (the Jetson's apt version, and the Docker image's) instead of 2.1, on a fresh clone
  of the pushed branch, set up as the Docker image is (setup.yaml's apt list, `~/onnxruntime` linked to the release):
  `sources check onnxruntime agent build` pass, all 8 packages build (11 min), and the `hover_1` replays give the
  same: OpenVINS 15 Hz, 14.1 m, final (-0.19, 0.05, -0.05) m; LET-VINS 7-8 Hz, 13.1 m, final (0.08, -0.39, -0.02) m.
- The GT, 2026-12-11 (same container, plus the laptop's Jazzy):
  - A live launch (no camera) starts `px4_gt.py`, which waits for PX4; the bag records
    `/fmu/out/vehicle_local_position_v1` and `/vrpn_mocap/holybro_x650/pose` with the poses. Without px4_msgs built
    the launch refuses before making the run folder.
  - Replays refuse, with the bag's topics of the right type: `hover_1` with the default `ground_truth:=px4` (no
    VehicleLocalPosition in it), a `gt_topic:=` of another type (a px4_msgs VehicleOdometry for `px4`), a missing
    mocap topic, `gt_topic:=` with `ground_truth:=none`.
  - A mocap replay end to end on a real handheld D435i bag with mocap (another rigid body: `gt_topic:=`), with
    OpenVINS initialising dynamically for that test (the bag never stands still; the drone's settings wait for it):
    the GT arrives as `/holybro_vio/replay/gt_source` at ~240 Hz, `gt_pose` anchors it on the first VIO pose (tilt
    check 2.0°), the replay's bag holds 723 camera poses and 2953 GT poses, `tools/plot_vio_gt.py` on it: RMSE
    0.20 m, max 0.37 m.
  - `px4_gt.py` and the laptop's window (no `gt:=`), Jazzy: a real ground robot's odometry published both as the VIO
    pose and as VehicleLocalPosition (the frame turned 40°): the window draws PX4's line on the VIO's, VIO - PX4
    0.00 m over 95 m. A replay with `ground_truth:=px4` has not run: no bag with PX4's position and the camera yet.
- SITL, 2026-12-15, on the user's other x86 computer ("Offboard tests in SITL": PX4 v1.17.0 `gz_x500` on the
  host, the agent and the tools in the Docker image; the agent reached PX4 through `-p 127.0.0.1:8888:8888/udp`):
  hover_test, hover_and_move, teleop, rate_hover_test, rate_teleop and vel_to_rates fly as intended (the user).
  rate_hover_test: PX4 confirmed rates-only control after 288 ms; the hover's mean thrust 0.728 (PX4's
  `hover_thrust_estimate` 0.72878); the 0.3 m steps up, forward and right and back stayed within 0.36 m and 2.5° of
  tilt, the 30° yaw step and back within 1.5° of tilt; it handed back and landed. rate_manual, with rate_keys
  sending the hover thrust and no key pressed, rose out of the band: open loop, no fixed T holds a height (hence
  rate_keys' height hold). With the hold (log 10_08_05): the hand-over height 1.48 m held for 17 s with no key
  (0.5 cm SD, 2 cm range); `i` climbed at +0.102 m/s, `k` sank at -0.104, `h` stopped within 2 cm; arrow taps up to
  6° of tilt moved the height by at most 1.6 cm; the mean thrust 0.7284 = PX4's hover estimate. Nothing holds it
  horizontally: 1.5 m of drift in 45 s while level, then the taps took it to the 4 m fence 52 s after the hand-over;
  rate_manual handed back, PX4 held 3 s and landed. `rate_manual_continuous_sitl.yaml` (continuous p, q, r, T):
  raw, not flyable from the keyboard; with damped rates, held rate keys and roll / pitch held within 2° it flies
  fine (the user; no log).

## Not tested / open

- This repository in the Jetson's container: the ONNX Runtime 1.29.1 build on aarch64 (checked on x86 only), the Ceres
  and agent builds on arm64, the workspace build, LET-NET2's speed on the Orin NX (CUDA and TensorRT 11.4, the
  engine's build time), the baseboard's Ethernet addresses.
- `let_device: tensorrt` on the Orin: `let_net_check` and the replays ("TensorRT") decide; `cuda` until then.
  LET-NET2 in FP16 on TensorRT 11 needs an FP16 model, not made.
- The container against PX4's agent and the laptop (Humble on the Jetson, Jazzy on the laptop).
- The container runs privileged with the Jetson's whole `/dev`: to be narrowed down to the camera and serial ports.
- The X650's hover thrust, vibration (IMU noise), and the heights in the configs for your field.
- PX4 v1.17's message definitions against px4_msgs release/1.17 on the real firmware.
- The kit GPS's wander at these low heights and small fences (no RTK).
- The camera's exposure outdoors, and td at that exposure.
- The X650's mocap rigid body, and where the camera sits on it.
- VIO vs RTK GNSS (`/holybro_vio/gnss_fix`): local ENU, the antenna → camera lever arm, RTK_FIXED only ("GNSS").
- `gnss_relay.py` on a real source (PX4's `SensorGps` on the X650, a NavSatFix driver).
- `px4_gt.py` on the X650's PX4, and how good that GT is there: the kit's GPS without RTK, the magnetometer's
  heading.
- A plot of the VIO against PX4's GT afterwards: `tools/plot_vio_gt.py` and `config/view.rviz` draw only the mocap's
  GT (`/holybro_vio/gt_camera_pose`, a replay's); PX4's is drawn only by the window.
- Feeding the VIO to PX4 (`/fmu/in/vehicle_visual_odometry`): not needed while PX4 flies on its GPS; only for
  flights without GPS (indoors).
- rate_keys' height hold: flown in SITL only (2026-12-15), not on the X650: wind, the GPS height's noise and
  rate_keys over ssh on the Jetson are untried. Its angle mode (2026-12-15, now off in the X650's configs):
  checked offline (signs, any heading, limits, stale data, hand-over on a simulated rigid body); its one SITL
  flight ended at the 4 m fence again (the user; no log yet, so whether the drift or the keys took it there is
  open).
- Damped rates: flown only in SITL with `rate_manual_continuous_sitl.yaml` (2026-12-15, works fine, the user).
  The X650's setup (height hold + level + brake, pulse keys; `rate_manual_sitl.yaml` in SITL, 2026-12-15) is
  checked offline only, on a simulated rigid body with the hover thrust 0.002 off: the hand-over height held
  with no key, an arrow tap 0.65° then level and stopped (0.13 m moved), a 3 s hold (the keyboard's auto-repeat)
  settles at 2.00° without overshoot, height unchanged, and stops 3.1 s after release, 3 m from where the key went
  down; `i` +0.10 m/s, `h` holds; `c` stops. Not flown in SITL, not on the X650. Sticky keys with damping have not
  flown either.
- Loop closure.
