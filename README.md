# holybro_vio

> **Branch `jetson_x650`**: the same VIO, plus LET-VINS (LET-NET2 + VINS-Fusion on the GPU) and PX4 offboard tests
> (hover, cmd_vel velocity teleop, body rates + thrust; flown outdoors on PX4's own GPS), for the **Holybro X650 with
> a Jetson Orin Nano** (Pixhawk Jetson Baseboard). Its setup, PX4 parameters and GPS, the hover thrust, LET-VINS and
> the offboard tests: **[JETSON_X650.md](JETSON_X650.md)**. Below is the PX4 Vision's README (main branch): its
> hardware and install sections (UP Core, `pixhawk4` Wi-Fi, steps 1-3) don't apply to the X650; running, the bag, the
> mocap GT, replays and OpenVINS's settings
> do, with `vio:=letvins` for LET-VINS where a launch takes `vio:=`. `docker/` builds a Humble image for building and
> replaying on an x86 computer with an NVIDIA GPU (JETSON_X650.md section 6).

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
| `holybro_vio.launch.py` | the camera and the VIO (`vio:=openvins` or `letvins`) (+ `gnss.launch.py` with `gnss:=true`), from one YAML |
| `realsense.launch.py` | `realsense2_camera_node`: infra1 + infra2, fixed exposure 6000 us, projector off; IMU united at ~200 Hz |
| `openvins.launch.py` | `openvins_start.py` → `run_subscribe_msckf`; `vio_pose.py`; `gt_pose.py` (`ground_truth:=mocap`); `ros2 bag record` |
| `letvins.launch.py` | (jetson_x650) the same with `letvins_start.py` → `let_vins_node` (LET-VINS) |
| `gnss.launch.py` | `gnss_fix.py`: the UM982 RTK GNSS on the companion's USB → `/gps/fix` (gps_msgs/GPSFix) |
| `replay.launch.py` | the same, fed from a recorded run's bag instead of the camera (`replay_play.py` → `ros2 bag play`); `vio:=` |
| px4_offboard_tests | (jetson_x650) `agent.launch.py` (PX4's uXRCE-DDS agent) and the offboard tests: JETSON_X650.md |

- `openvins_start.py` waits for the camera (camera_info, images, IMU, `/tf_static`). It writes
  `<run_dir>/openvins/` from `config/openvins/` and the camera's calibration, then becomes OpenVINS's node
  (`/ov_msckf/...`).
- (jetson_x650) `letvins_start.py` does the same for LET-VINS: `<run_dir>/letvins/` from `config/letvins/`, then
  `let_vins_node` (`/let_vins_estimator/...`).
- `vio_pose.py` turns OpenVINS's (or LET-VINS's) IMU pose into the **VIO camera pose** (`/holybro_vio/camera_pose`).
  It hangs the camera driver's static TF tree under OpenVINS's world frame `global` (`/tf` `global` → `camera_link`:
  one tree), and prints one status line per second.
- `gt_pose.py` (only with `ground_truth:=mocap`) turns the mocap's pose of the drone into the **GT camera pose**
  (`/holybro_vio/gt_camera_pose`). It places it on the VIO's first camera pose, so both start at the same pose (see
  "Ground truth from mocap").
- `gnss_fix.py` (`gnss.launch.py`, or `gnss:=true`) reads the dual-antenna UM982 on the companion's USB and publishes
  its position (RTK with corrections) and heading on `/gps/fix` (see "RTK GNSS").
- The bag records the VIO poses by default (`record:=poses`). `record:=all` adds the input (images, IMU) for replays
  through estimators, and `record:=none` records nothing. `gnss:=true` adds `/gps/fix`.
- `replay.launch.py` runs OpenVINS again on such a run, with the current settings and at any speed (see "Replay a run
  through OpenVINS").
- No text files are written: what a run produces is in its bag, to replay and view in rviz (`config/view.rviz`) or a
  plotter of your own.

## Layout

- `ros2_ws/src/holybro_vio/`: this repository's ROS 2 package:
  - `launch/`
  - `config/holybro_vio.yaml`: DDS, camera, which cameras OpenVINS uses, the camera pose, files, the bag, replays,
    the mocap GT, the GNSS
  - `config/openvins/`: OpenVINS's own tuning
  - `config/view.rviz`: rviz view of the VIO poses and the GT (a replayed bag, or live)
  - `scripts/`
  - `patches/`
- `ros2_ws/src/open_vins`: git submodule, rpng/open_vins v2.7 (93adc24), with `patches/openvins_drone_live.patch`
  applied by `setup_workspace.py sources`.
- (jetson_x650) `ros2_ws/src/LET-NET2` (+ `patches/letvins_*.patch`, `models/letnet2_desc.onnx`,
  `config/letvins/`), `ros2_ws/src/px4_msgs` (release/1.17), `ros2_ws/src/px4_offboard_tests`,
  `third_party/Micro-XRCE-DDS-Agent`: JETSON_X650.md "What's new on this branch".
- `setup.yaml` + `setup_workspace.py`: the setup steps `sources | sync` on the laptop and `check | build` on the
  companion, with `--dry-run`.
- `data/` (runs, bags, on the companion) is not in git.

## Installation

The companion has no internet as a rule, so the sources are prepared on the laptop and copied over. Only OpenVINS's
three packages go across (~2 MB rather than ~400 MB). Steps 1-3 are done once, and step 1's `sync` again after every
change.

### Before you start

- **Wi-Fi:** the laptop is on the `pixhawk4` Wi-Fi with its static address `192.168.4.200`. NetworkManager sometimes
  falls back to `eduroam`, so check the network first:
  ```bash
  nmcli -t -f active,ssid dev wifi | grep '^yes'      # must print yes:pixhawk4
  ping -c 3 192.168.4.2                               # the companion answers
  ```
- **ssh:** `ssh robot@192.168.4.2` logs in. Every `ssh`, `scp` and `rsync` to the companion asks for the `robot`
  password. If ping answers but ssh is refused, look for an address clash: `ip -br addr` on the laptop must not show
  `192.168.4.2`.
- **tmux on the companion:** the build and every run go inside tmux. A Wi-Fi drop then only ends the ssh session,
  not the build or the run. `check` (step 2) lists tmux if it is missing.

  | to | do |
  |---|---|
  | start a session | `tmux new -s <name>` |
  | leave it running (detach) | Ctrl-b, then d |
  | come back to it | `tmux attach -t <name>` (`tmux ls` lists the sessions) |
  | open a second window | Ctrl-b, then c |
  | switch windows | Ctrl-b, then n |
  | scroll back | Ctrl-b, then [ ; arrow keys or PgUp; q to stop |

### Step 1. Laptop: prepare the sources and copy them to the companion

```bash
git clone --recursive git@github.com:AnishShr/holybro_vio.git ~/holybro_vio    # only if it isn't cloned yet
cd ~/holybro_vio
./setup_workspace.py --config setup.yaml sources sync
```

- **`sources`** initialises the OpenVINS submodule at v2.7 and applies `openvins_drone_live.patch`. Expect
  `ros2_ws/src/open_vins: 1 patch(es) applied` the first time, and `patched already` after that.
  - If the patch has changed since this clone's submodule was patched, `sources` stops and prints the command that
    resets the submodule; run it, then `sources sync` again.
  - After a patch change the companion has to build again (step 3): `sync` alone keeps the old OpenVINS.
- **`sync`** rsyncs the repository to `robot@192.168.4.2:holybro_vio/` (`companion` in `setup.yaml`) and ends with
  rsync's statistics.
  - A file whose content changed gets the companion's time when it arrives, so the next `build` sees it as new. (A
    copy with the laptop's times could look older than the companion's last build, and the build would skip it.)
  - It leaves out `.git` and OpenVINS's data, evaluation and docs.
  - On the companion it leaves `build/`, `install/`, `log/` and `data/` alone.
- `--dry-run` before the steps prints the commands without running them.
- Edit files on the laptop only, then `sync` again. A `sync` overwrites changes made on the companion.
- If `sync` says `bash: rsync: command not found`, rsync is missing on the companion. Install it as in step 2
  (`sudo apt install rsync`, with the internet shared), then `sync` again.

### Step 2. Companion: system packages and the RealSense udev rules

```bash
ssh robot@192.168.4.2
cd ~/holybro_vio
./setup_workspace.py --config setup.yaml check
```

`check` reports four things:
- the apt packages that are missing, as one `sudo apt install ...` line;
- the Python modules it can't import;
- whether the RealSense udev rules are there;
- the memory, swap and core count.

Nothing is installed by `check` itself.

**If packages are missing:** the companion needs internet for apt, which the laptop shares only while you need it.

```bash
# laptop, a second terminal
~/companion_internet/companion_internet.sh up
# companion
sudo apt update
sudo apt install <the packages check printed>
./setup_workspace.py --config setup.yaml check     # run it again until it passes
# laptop
~/companion_internet/companion_internet.sh down
```

`companion_internet.sh status` shows both sides if apt can't reach the internet.

**If `check` warns that there are no RealSense udev rules:** without them the driver starts, but the IMU fails with
`Permission denied`. Copy the laptop's rules over:

```bash
# laptop
scp /lib/udev/rules.d/60-librealsense2-udev-rules.rules robot@192.168.4.2:/tmp/
# companion
sudo cp /tmp/60-librealsense2-udev-rules.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Then unplug the D435i and plug it back in, into the companion's **USB 3** port.

### Step 3. Companion: build

```bash
tmux new -s build
cd ~/holybro_vio
./setup_workspace.py --config setup.yaml build
```

- It runs `colcon build --packages-up-to holybro_vio` with `MAKEFLAGS=-j2`, which builds ov_core, ov_init, ov_msckf
  and holybro_vio.
- On the Atom this takes an hour or more. Detach (Ctrl-b, then d) and come back with `tmux attach -t build`.
- **Done:** `Summary: 4 packages finished`, then `[setup] built; in each terminal: source .../install/setup.bash`.
- **`Killed signal terminated program cc1plus`:** the build ran out of the 4 GB of memory. Set `colcon.jobs: 1` in
  `setup.yaml` on the laptop, `sync`, and run `build` again; it continues where it stopped.
- **Any other error:** copy the first error message (scroll back in tmux) and stop there.
- A rebuild is needed after changes to OpenVINS or the patch, and after a new file in the package (a new script,
  launch or config file) or a change to its `CMakeLists.txt`. Changes to existing files need only a `sync`.

## Testing on the drone, step by step

Go in this order and only move on when the step before looks right. Each step separates one possible cause from the
others:
- **step 4:** the camera alone;
- **step 5:** OpenVINS starting, with the drone still;
- **step 6:** OpenVINS while moving, which is the real CPU load, with a full bag to replay on the laptop;
- **step 8:** propeller vibration, in flight with RC only;
- **step 9:** the CPU shared with the teleop.

OpenVINS doesn't feed PX4 (yet), so in steps 8 and 9 it only rides along. PX4 flies on its own estimator.

Steps 4-6 and 8-9 run on the companion, over ssh, inside tmux. In every new shell there, first:

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
```

**If the UM982 RTK GNSS is plugged in** (the companion's USB 2.0 port; outdoors, as it needs the sky):
1. Set it up once: its packages, `gnss: port` and `heading_offset` in `holybro_vio.yaml` ("RTK GNSS" below).
2. Check it alone with `ros2 launch holybro_vio gnss.launch.py`: its status line should reach RTK_FIXED with the
   corrections forwarded from QGC.
3. Then add `gnss:=true` to the launches of steps 5, 6, 8 and 9, and the run's bag holds `/gps/fix` too.

Without `gnss:=true` the receiver isn't read, plugged in or not.

### Step 4. Camera alone (bench)

```bash
tmux new -s vio
pgrep -af realsense          # must print nothing: another driver (e.g. an old realsense_wifi launch) would hold the camera
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch holybro_vio realsense.launch.py
```

**In its log, check:**
- `Device USB type: 3.x`. If it says 2.x, the camera is on a USB 2 port or cable: move it to the USB 3 port.
- `RealSense Node Is Up!`
- No warning about `depth_module.infra_profile`. If 640x360 at 15 Hz isn't accepted, the driver falls back to another
  profile.
- No `Permission denied` (step 2's udev rules).

**Check the rates** in a second tmux window (Ctrl-b, then c):

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0     # the launch files' settings (dds in holybro_vio.yaml)
ros2 daemon stop                                 # a daemon started with other settings sees nothing
ros2 topic hz /camera/imu                        # about 200; Ctrl-C after a few lines
ros2 topic hz /camera/infra1/camera_info         # about 15: one per image; Ctrl-C
ros2 topic hz /camera/infra2/camera_info         # about 15; Ctrl-C
```

Then stop the camera with Ctrl-C in window 1 (Ctrl-b, then n switches windows).

### Step 5. Bench test: OpenVINS with the drone still (motors off)

The drone stands on the table and nobody touches it. The run records its VIO poses to
`~/holybro_vio/data/bench_1/bag` (the default, `record:=poses`).

```bash
ros2 launch holybro_vio holybro_vio.launch.py run:=bench_1
```

**What should come, in order:**
1. The camera driver's start-up (as in step 4).
2. `openvins_start: waiting for /camera/infra1/camera_info, ...`, then `all there after ... s`.
3. `openvins_start: /camera/infra1/image_rect_raw: 640x360, fx ...`: fx about 318 at 640x360. Then the same for
   infra2 and `stereo: infra2 at (0.0500, ...) m from infra1`.
4. `openvins_start: wrote .../bench_1/openvins (stereo, ..., td 0.004104 s)` and `starting ...run_subscribe_msckf`.
5. `[vio_pose] no pose yet (...)` every few seconds until OpenVINS has initialised. That should take a few seconds
   with the drone still. From then on the poses come while it stands still (the patch's change 3; stock OpenVINS
   publishes nothing until the drone first moves).
6. `[vio_pose] cam0 at (...) m in the IMU frame`: the left infrared camera's offset from the IMU, about 1-2 cm.
7. Then one line per second, e.g. `[vio_pose] 15.0 Hz, delay 48 ms (max 71), camera at (0.01, 0.00, -0.01) m, ...`.

**Let it run for 60 s.** In a second tmux window, look at the CPU:

```bash
top          # press 1 to show each core; note %CPU of realsense2_camera_node and run_subscribe_msckf, and %id (idle); q quits
```

Then stop the launch with Ctrl-C in window 1.

**What to note:**
- Hz: about 15.
- delay: steady, not climbing.
- Any `[holybro_vio]: the update is slower than the camera` warnings.
- `camera at (...)` should stay where it starts, within a cm or two of (0, 0, 0): the origin is the IMU's position
  at initialisation, and the camera sits next to it. While the drone hasn't moved, the zero-velocity update holds it
  there.

That zero-velocity update also skips OpenVINS's feature update. So the CPU load here is **lower** than in motion;
step 6 shows the real load.

**If no pose ever comes:**
- `openvins_start` still waiting for something means the camera topics aren't there (go back to step 4).
- `openvins_start` stopping with a message: send me that message (Ctrl-b, then [ scrolls back in tmux).
- OpenVINS running but no pose: the drone must be completely still for ~2 s. Even a hand resting on it can be too
  much.
- Poses only once the drone is moved (or the motors start): the companion's OpenVINS was built without the patch's
  change 3. `sources sync` on the laptop, then `build` on the companion (steps 1 and 3).

### Step 6. Hand-held bag: OpenVINS moving, recorded

Put a tape mark on the floor or table where the drone stands, so it can go back to exactly the same spot. A walk of
60-90 s records about 0.5-0.6 GB (about 7 MB/s): check that there is at least 1 GB free.

```bash
df -h ~
ros2 launch holybro_vio holybro_vio.launch.py record:=all run:=handheld_1
```

1. Leave the drone on the mark until the `[vio_pose] ... Hz` lines appear, then 5 s more.
2. Pick it up and walk for 60-90 s at walking pace:
   - a loop around the room, with turns and some up and down;
   - camera forward, at textured surroundings rather than a blank wall up close;
   - no fast shaking.
3. Put it back on the mark, with the same heading, and hold it still for 5 s.
4. Stop with Ctrl-C.

**What to note:**
- The last status line. Its `camera at (...)` is the end point; the true end point is the start point (step 5's
  value), so its distance from there is the drift over the walk. The bag has it too.
- How Hz and delay behaved while walking (scroll back in tmux: Ctrl-b, then [).
- Any `image(s) dropped` warnings.

If someone can watch the laptop's ssh window during the walk, `top` in a second window shows the CPU in motion.

`~/holybro_vio/data/handheld_1/` now holds:
- `holybro_vio.yaml` (the settings used)
- `openvins/` (OpenVINS's config, with the calibration it was given)
- `bag/`: the VIO poses (`/holybro_vio/camera_pose`, `/tf`, `/ov_msckf/poseimu`), `/tf_static`, and with
  `record:=all` both images, their camera_info and the IMU

The rate, the delay and dropped images are in the bag as well: it stores when each pose arrived, next to the image
time the pose is stamped with.

### Step 7. Laptop: copy the runs back

```bash
mkdir -p ~/holybro_vio/data
rsync -a --info=progress2 robot@192.168.4.2:holybro_vio/data/ ~/holybro_vio/data/
```

- This copies every run in the companion's `data/`; runs copied before are skipped.
- Through the `pixhawk4` relay (~0.5 MB/s) a 0.6 GB run (`record:=all`) takes about 15-25 min; a poses-only run is a
  few MB.
- QGC's telemetry is slow while it copies, so do it with the drone on the bench.
- `data/` is not in git.

Then send me the notes from steps 5 and 6. I analyse `~/holybro_vio/data/bench_1` and `handheld_1`: rate, delay and
drops from the bags, drift, and OpenVINS replayed on the bag on the laptop to tune its settings. To look at a run
yourself, see "Replay and view a run" below. Before the first flight, the settings
may change: tuned settings come as a commit to `sync`.

### Step 8. First flight: RC in Position mode, OpenVINS riding along

Only after step 6 looks right. Fly the way you normally do with the RC (Taranis, Position mode). Run nothing else on
the companion: no px4_controller teleop or offboard scripts.

```bash
ros2 launch holybro_vio holybro_vio.launch.py record:=all run:=flight_1
```

1. The drone stands on the ground, motors off, until the `[vio_pose] ... Hz` lines appear.
   - Start the launch **before arming**: idle propellers shake the IMU, and OpenVINS can't initialise then.
   - If the launch is stopped later, it has to be restarted with the drone on the ground, disarmed.
2. Arm with the RC and take off. Hover for a bit, then fly gently for 1-2 min.
3. Land and disarm, wait 5 s, then stop the launch with Ctrl-C, **before** unplugging the battery. Ctrl-C closes
   the bag; a power cut loses its last ~10 s and its `metadata.yaml` (see "If a bag wasn't closed").
   - Check the poses after touchdown: once the drone has moved, no zero-velocity update holds the estimate when it
     stops, only the camera does. With the IMU noise x10 the `hover_1` replay held still after landing (2 cm); with
     OpenVINS's values it slid 9 m (see "Results so far").

Copy `flight_1` back as in step 7 and send me the notes. If OpenVINS is fine hand-held but drifts or diverges in
flight, the propellers' vibration on the IMU is the first suspect (see "IMU noise" under "Settings worth knowing").

### Step 9. Teleoperated flight (later)

Only once steps 6 and 8 show CPU to spare: `top` with idle left on the cores, and no `image(s) dropped` warnings. The
px4_controller teleop runs on the same companion and streams the Offboard setpoints. If the CPU starves it, PX4
leaves Offboard for its failsafe. That isn't dangerous with the RC as backup, but it ends the test.

1. Start the launch as in step 8 (`record:=all run:=teleop_1`), with the drone on the ground, disarmed.
2. Start the teleop as you normally do, in another tmux window.
3. Keep the RC in hand, with the Offboard switch ready to flip back.
4. Copy the run back as in step 7.

## Run (on the companion, over ssh)

Start with the drone on the ground, still, motors off. OpenVINS initialises once the IMU has been still for about
2 s, then you can arm and take off.

If the UM982 RTK GNSS is plugged into the companion's USB, add `gnss:=true` to the launch: the run's bag then holds
its fixes on `/gps/fix`. It needs `gnss: port` set once first ("RTK GNSS" below).

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch holybro_vio holybro_vio.launch.py                 # camera + OpenVINS + camera pose; bag of the poses
ros2 launch holybro_vio holybro_vio.launch.py record:=all     # the bag also holds the input (images, IMU)
ros2 launch holybro_vio holybro_vio.launch.py record:=none    # no bag, nothing kept
ros2 launch holybro_vio holybro_vio.launch.py run:=hover_1    # the run's folder name (default: the start time)
ros2 launch holybro_vio holybro_vio.launch.py ground_truth:=mocap   # + the GT from mocap (below)
ros2 launch holybro_vio holybro_vio.launch.py gnss:=true            # + the UM982 RTK GNSS on /gps/fix, in the bag
```

On `jetson_x650`, `vio:=letvins` runs LET-VINS instead of OpenVINS (`letvins.launch.py` in the two-terminal form);
the arguments, the status line and the bag are the same.

Or in two terminals (three with the GNSS), so OpenVINS can be restarted without restarting the camera:

```bash
ros2 launch holybro_vio realsense.launch.py
ros2 launch holybro_vio gnss.launch.py                              # only for the GNSS
ros2 launch holybro_vio openvins.launch.py [record:=all|none] [ground_truth:=mocap] [gnss:=true]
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
| camera at | the camera's position in OpenVINS's world frame `global` (z up, origin = the IMU where it initialised) |
| std | the position's standard deviation from the filter |
| travelled | path length since initialisation |

Before initialisation the status line says that no pose has come yet.

**Topics:**
- `/holybro_vio/camera_pose` (nav_msgs/Odometry, one per processed image): the **VIO camera pose**, i.e. the pose of
  the left infrared camera's optical frame (OpenVINS's cam0: z forward, x right, y down) in `global`.
  - `header.stamp` is the image's capture time; `child_frame_id` is the camera's own frame,
    `camera_infra1_optical_frame` (from its camera_info).
  - The pose covariance is the filter's, moved to the camera: position in `global`, orientation in the camera's
    frame. The twist is not filled (zeros).
  - It is computed from `/ov_msckf/poseimu` with the extrinsics OpenVINS was given (`openvins/kalibr_imucam_chain.yaml`
    in the run's folder).
- `/tf`: `global` → `camera_link`, one per pose (see "The TF tree" below).
- `/ov_msckf/poseimu` (PoseWithCovarianceStamped, one per image): OpenVINS's own output, the IMU's pose
  (`camera_imu_optical_frame`).
- `/ov_msckf/odomimu` (Odometry at the IMU rate, computed only while someone subscribes)
- `/ov_msckf/pathimu`, `/ov_msckf/trackhist` (the tracking image, only while someone subscribes)

The topic name is `pose.topic` in `holybro_vio.yaml`.

**The TF tree** is one tree, with nothing disjoint and no frames added:

```
global                                  OpenVINS's world (z up, origin = the IMU where it initialised)
└── camera_link                         /tf, from vio_pose.py, one per pose
    ├── camera_infra1_frame             /tf_static, from the RealSense driver
    │   └── camera_infra1_optical_frame = /holybro_vio/camera_pose
    ├── camera_infra2_frame
    │   └── camera_infra2_optical_frame
    └── camera_gyro_frame, camera_accel_frame, ...
        └── camera_imu_optical_frame    = /ov_msckf/poseimu
```

- `vio_pose.py` walks `/tf_static` up from the camera's frame to the root of the driver's tree (`camera_link`).
  It publishes `global` → that root, placed so that `camera_infra1_optical_frame` comes out exactly at the VIO camera
  pose.
- The driver's static frames (both cameras, the IMU) then follow, so they all have a pose in `global`. Their
  extrinsics are the same factory ones OpenVINS was given, so `camera_imu_optical_frame` matches `/ov_msckf/poseimu`.
- If a static `base_link` → `camera_link` is added one day (the drone's body, e.g. for PX4), the root becomes
  `base_link` and `vio_pose.py` attaches that instead, so the tree stays one.
- OpenVINS's own tf (`openvins: publish_tf`, frames `imu`, `cam0`) is off. Turned on, it would hang a second, redundant
  branch under `global`.
- To check it live, from a second shell with the DDS settings above:
  ```bash
  ros2 run tf2_ros tf2_echo global camera_imu_optical_frame    # prints transforms: linked; Ctrl-C
  ```

### Ground truth from mocap (`ground_truth:=mocap`)

```bash
ros2 launch holybro_vio holybro_vio.launch.py ground_truth:=mocap record:=all run:=mocap_hover_1
```

**No GT, no camera pose.** OpenVINS starts, initialises and runs as without the GT. But `vio_pose` publishes the VIO
camera pose (`/holybro_vio/camera_pose` and its `/tf`) only while the mocap is there: its newest pose at most
`ground_truth.max_age` (0.5 s) old. This holds for the whole run, not only at the start.
- Without the mocap, the poses are held: not published, not in the bag. `vio_pose` says when that starts and stops,
  and its status line counts them: `...; NOT PUBLISHED: 15 (no mocap on /vrpn_mocap/holybro_px4/pose for 2.4 s)`.
- So every camera pose in the bag has the mocap next to it. The GT is anchored on the first published one.
- OpenVINS's own `/ov_msckf/poseimu` is not held: OpenVINS publishes it, and the bag records it, mocap or not.
- `vio_pose` only notes when each mocap message arrives, without reading it.

`gt_pose.py` turns the mocap's pose of the drone into the camera's pose, in the VIO's frame, starting from the same
pose as the VIO:

1. The mocap gives the rigid body's pose in the mocap's world (`ground_truth.mocap_topic`, default
   `/vrpn_mocap/holybro_px4/pose`, geometry_msgs/PoseStamped from vrpn_mocap). It starts wherever the drone stands.
2. `gt_pose.py` moves it to the camera: from the rigid body to `camera_link` with `ground_truth.frame`, `xyz` and
   `rpy` in `holybro_vio.yaml`, then down the driver's `/tf_static` to `camera_infra1_optical_frame`.
3. When the VIO's first camera pose comes, it takes the newest mocap pose and places the mocap's camera exactly on
   the VIO camera (position and orientation). The drone stands still then: OpenVINS only initialises when it does.
4. From then on, the mocap poses are published as the **GT camera pose** `/holybro_vio/gt_camera_pose`, in
   `global`, at most `ground_truth.max_rate` per second (60). Both started at the same pose, and each moves from there.

The VIO camera pose starts within ~1 cm of `global`'s origin, but not with zero angles: the camera's frame is an
optical one (z forward, x right, y down), and `global` is z up. In `hover_1` the first pose was roll -91°, pitch -1°,
yaw -90°. So the GT starts at the VIO's first pose, not at (0, 0, 0, 0, 0, 0). In `global`, z is up for both, which
keeps heights readable. A plot that wants both from zero can take each one's first pose off.

**Topic** `/holybro_vio/gt_camera_pose` (nav_msgs/Odometry, `ground_truth.topic`). It has the same frames as
`/holybro_vio/camera_pose`: `global` and `camera_infra1_optical_frame`. The covariance and the twist are zeros. The
stamp is the mocap message's. Nothing goes on `/tf`: the GT is not part of the tree.
- **Rate:** the GT is published at most `ground_truth.max_rate` (60) times per second, the first mocap pose in each
  1/60 s. The laptop's launch sends the mocap at most 60 Hz too (the mocap itself runs at ~240 Hz), so the GT comes
  at ~50-60 Hz. Each GT message is 740 bytes: ~45 KB/s in the bag at 60 Hz, next to ~18 KB/s for the VIO's poses.
- **In the bag:** the GT always. The mocap's own pose (`/vrpn_mocap/holybro_px4/pose`) only with `record:=all`, which
  a replay with `ground_truth:=mocap` needs to place it again.

**Where the mocap comes from:**
- The topic must reach the companion on `ROS_DOMAIN_ID` 10.
- The VRPN server (192.168.1.163) is on the lab network, not the `pixhawk4` Wi-Fi, so the client runs on the laptop
  (Jazzy; once: `sudo apt install ros-jazzy-vrpn-mocap ros-jazzy-topic-tools`):
  ```bash
  source /opt/ros/jazzy/setup.bash
  ros2 launch ~/holybro_vio/tools/mocap_laptop.launch.py
  ```
  - vrpn_mocap's client reads the mocap PC and publishes every rigid body at the mocap's rate (~240 Hz) under
    `/vrpn_mocap_raw/`: on the laptop only.
  - `topic_tools throttle` forwards the drone's rigid body to `ground_truth.mocap_topic`
    (`/vrpn_mocap/holybro_px4/pose`) at most 60 times a second: the only mocap topic that crosses the Wi-Fi. That is
    4x fewer packets over the Wi-Fi and 4x less Python work on the companion.
  - The client never sends over the Wi-Fi itself, so a congested Wi-Fi can't hold it up. Before (2026-12-07), it
    did: the client stopped reading the mocap PC for 0.1-0.5 s at a time and stamped the queued poses late, the GT
    ~94 ms late on average.
  - Settings: `tools/mocap_laptop.yaml` (server and port, rigid body, rate, ...; `config:=` for another file). The
    domain and the topic come from `holybro_vio.yaml`, the profile `fastdds_laptop.xml` (see "The laptop and the
    companion" under DDS below) is set for both processes, whatever the shell has.
  - It prints `Created new tracker holybro_px4`. `VRPN connection is bad`, over and over, means the connection to
    the mocap PC broke: restart it, and run only one mocap client at a time.
- The companion then needs `dds: localhost_only: false` in `holybro_vio.yaml` (the default). The launch says so when
  it is `true`.
  With `false`, the laptop sees every topic: subscribe to poses only, never images.

**The environment, for the GT to cross the Wi-Fi.** Both sides must be on domain 10 and the laptop must find the
companion (its multicast leaves by the lab cable: "The laptop and the companion" under DDS below):
- **Laptop, the mocap launch:** nothing to set. It sets `ROS_DOMAIN_ID` 10 and `FASTRTPS_DEFAULT_PROFILES_FILE`
  (`fastdds_laptop.xml`) for its own two processes and unsets `ROS_STATIC_PEERS`, `ROS_LOCALHOST_ONLY` and
  `ROS_AUTOMATIC_DISCOVERY_RANGE` for them, whatever the shell has. Only for them: the terminal itself is unchanged.
- **Laptop, every other terminal** that reads the mocap or the drone's topics (checks, rviz on live topics): set the
  same in that terminal, as below. A plain terminal (Jazzy's domain 0, no profile) sees neither the mocap launch's
  topics nor the drone's. The settings last for that terminal only: repeat them in each new one.
- **Companion:** the launches set domain 10 and `localhost_only: false` from `holybro_vio.yaml`; a plain ssh shell
  needs `export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0` (check below).
- **Both:** `RMW_IMPLEMENTATION` unset (or `rmw_fastrtps_cpp`): Fast DDS, the default on Humble and Jazzy. The profile
  is a Fast DDS file; another RMW ignores it.
- **Clocks:** chrony, below.

**Check on the laptop**, in a second terminal while the mocap launch runs (the launch prints the same `unset` and
`export` line):
```bash
source /opt/ros/jazzy/setup.bash
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
export ROS_DOMAIN_ID=10 FASTRTPS_DEFAULT_PROFILES_FILE=~/holybro_vio/ros2_ws/src/holybro_vio/config/fastdds_laptop.xml
ros2 daemon stop                                       # a daemon started with other settings sees nothing
ros2 topic list | grep vrpn                            # /vrpn_mocap/... and /vrpn_mocap_raw/... (holybro_px4/pose)
ros2 topic hz /vrpn_mocap_raw/holybro_px4/pose         # ~240 Hz: the client reads the mocap PC
ros2 topic hz /vrpn_mocap/holybro_px4/pose             # ~50-60 Hz: what goes to the drone
ros2 topic echo /vrpn_mocap/holybro_px4/pose --once    # frame_id world, the rigid body's position in metres
ros2 topic list | grep holybro_vio                     # the drone's topics: only while its launch runs
```
- These subscriptions stay on the laptop: neither topic crosses the Wi-Fi for them.
- The raw topic at 0 Hz: the client gets nothing from the mocap PC (the server and port, the rigid body tracked and
  streamed in Motive). The raw topic fine but `/vrpn_mocap/...` at 0 Hz: the throttle isn't running
  (`ros-jazzy-topic-tools` installed?).
- The mocap topics there but no `/holybro_vio/...` while the drone's launch runs: the laptop doesn't find the
  companion (on the `pixhawk4` Wi-Fi? the export in this terminal?).
- **Check on the companion**, before starting the launch:
  ```bash
  export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0; ros2 daemon stop
  ros2 topic list | grep vrpn          # /vrpn_mocap/holybro_px4/pose; if empty, again after ~5 s
  ```
- **Check before arming:**
  - `[vio_pose] the mocap is there: camera pose published` means the mocap arrives.
  - `[vio_pose] camera pose held: no mocap on ... yet` means it doesn't reach the companion's processes: is the
    laptop's client running, with the profile?

**Clocks:** the GT's stamps are from the computer running the mocap client: the laptop's clock, if vrpn_mocap runs
there. vrpn_mocap stamps when it receives a pose, unless `use_vrpn_timestamps` is set. The VIO's stamps are the
companion's clock.
- **Sync the companion to the laptop** with chrony (below). Without it the two were ~116 ms apart in `mocap_calm_1`
  (2026-11-10) and ~0.66 s in `teleop_with_mocap_gt` (2026-12-07). With it: ~0.2 ms right after the first sync.
- An offset doesn't change the anchoring (the drone is still then) or the paths in rviz or `tools/plot_vio_gt.py`.
  It does shift the GT against the VIO in a plot over time.

**Clock sync (chrony), once per computer.** The laptop serves NTP on the `pixhawk4` Wi-Fi; the companion follows it.
chrony replaces `systemd-timesyncd` on both.

```bash
# laptop: chrony keeps syncing the laptop from the internet and answers the companion
sudo apt install chrony
printf 'allow 192.168.4.0/24\nlocal stratum 10\n' | sudo tee /etc/chrony/conf.d/pixhawk4.conf
sudo systemctl restart chrony
# companion (apt needs the internet shared: companion_internet.sh up on the laptop, down afterwards)
sudo apt update && sudo apt install chrony
echo 'server 192.168.4.200 iburst minpoll 0 maxpoll 4' | sudo tee /etc/chrony/sources.d/laptop.sources
sudo systemctl restart chrony
```

- `local stratum 10`: the laptop keeps answering without internet. `minpoll 0 maxpoll 4`: the companion asks every
  1-16 s, so chrony can keep the samples with the least Wi-Fi delay.
- It starts at boot: the companion syncs once the laptop is on the Wi-Fi. A clock more than 1 s off is stepped only in
  chrony's first 3 updates, so let it sync **before** starting a launch (a step while nodes run is a time jump).
- **Check on the companion before a run:** `chronyc tracking`: `Reference ID ... (192.168.4.200)` and `System time`
  a few ms at most. `Skew` and `Root dispersion` are huge for the first minutes after chrony starts; that's normal.
  On the laptop, `sudo chronyc clients` lists 192.168.4.2.

**Where the camera sits on the rigid body** (`ground_truth: frame, xyz, rpy`) is not measured.
- Now: `camera_link` at the rigid body's origin, with its axes. In `mocap_calm_1` (2026-11-10) the rigid body
  `holybro_px4` had `camera_link`'s axes (x forward, z up) within ~1°. If it has been created again since, check.
- A wrong rotation turns the whole GT path. A wrong `xyz` moves the GT by about |xyz| times the rotation since the
  start (10 cm and 30° of yaw: 5 cm).
- At the anchor, `gt_pose` prints a tilt check: the angle between the mocap's z and OpenVINS's gravity, seen from the
  camera. If the mocap's world is z up (vrpn_mocap here is), it should be a few degrees at most. More means `rpy`'s
  roll or pitch is wrong. Yaw and `xyz` it can't check.

**Status line**, once a second:

```
[gt_pose] mocap 60 Hz, GT 55 Hz, GT camera at (0.10, -0.02, 0.84) m, VIO - GT 0.04 m (largest 0.07)
```

`VIO - GT` is the newest VIO pose minus the newest GT pose, when the VIO pose arrives. It is rough: the VIO's delay
(~50 ms) times the speed comes in.

**CPU:** `gt_pose.py` and `vio_pose.py` handle each mocap pose in Python on the Atom: ~60 per second each with the
laptop's launch. With the mocap at 240 Hz (and the teleop running), OpenVINS fell to 11-14 Hz with ~200 ms delay in
flight (2026-12-07); whether the mocap was the cause isn't known yet. Check that the `[vio_pose]` delay doesn't climb.

**Files** (no text outputs; everything the run produces is in its bag):
- `record:=poses` (default) or `all`, in `~/holybro_vio/data/<run>/`:
  - `holybro_vio.yaml` (the settings used)
  - `openvins/` (OpenVINS's config)
  - `bag/`, sqlite3:

    | topic | poses | all |
    |---|---|---|
    | `/holybro_vio/camera_pose`, `/tf`, `/ov_msckf/poseimu`, `/tf_static` | yes | yes |
    | `/camera/infra1/image_rect_raw` + `camera_info`, the same for infra2, `/camera/imu` | | yes |
    | `/holybro_vio/gt_camera_pose` (with `ground_truth:=mocap`) | yes | yes |
    | `/vrpn_mocap/holybro_px4/pose` (with `ground_truth:=mocap`) | | yes |
    | size | ~20 KB/s (+ ~45 KB/s with the GT at 60 Hz) | ~7 MB/s |
- `record:=none`: only OpenVINS's config, in `/tmp/holybro_vio/<run>/openvins/`.

**DDS:** every process gets `ROS_DOMAIN_ID` 10 and `ROS_LOCALHOST_ONLY` 0 (`dds` in `holybro_vio.yaml`:
`localhost_only: false`, so the mocap client on the laptop can reach the companion). To look at the topics from another
ssh shell:

```bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0; ros2 daemon stop   # 1 if you set localhost_only: true
ros2 topic echo /ov_msckf/poseimu --once
```

The laptop can see the topics too. Subscribe to poses only there, never images: the pixhawk4 relay carries ~4-5
Mbit/s, shared with QGC. DDS sends a topic over the Wi-Fi only when something there subscribes to it.
`localhost_only: true` keeps everything on the companion (no mocap from the laptop then).

**The laptop and the companion:** the laptop is on two networks, the lab cable and the `pixhawk4` Wi-Fi. Its
multicast goes out by the cable, so with default settings the two computers don't find each other's topics. In every
laptop shell that should see the drone (and for the mocap client), give DDS the companion's address with the profile
`config/fastdds_laptop.xml`:

```bash
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
export ROS_DOMAIN_ID=10 FASTRTPS_DEFAULT_PROFILES_FILE=~/holybro_vio/ros2_ws/src/holybro_vio/config/fastdds_laptop.xml
ros2 daemon stop
ros2 topic hz /camera/infra1/camera_info      # 15 Hz when the camera runs
```

- For that terminal only: a new terminal needs the three lines again. `RMW_IMPLEMENTATION` unset (Fast DDS): another
  RMW ignores the profile.

- Why not `ROS_STATIC_PEERS=192.168.4.2`: it announces the laptop to the companion's first 4 DDS processes only. The
  companion runs more (PX4 agent, camera, OpenVINS, `vio_pose`, `gt_pose`, the recorder, `ros2` commands), and the
  later ones never find the laptop. On 2026-12-07 the companion didn't see the mocap with it; with the profile it did.
  The profile announces to the first 30.
- Jazzy says `ROS_LOCALHOST_ONLY is deprecated` when that variable is set at all: leave it out on the laptop.
- The companion may print `sequence size exceeds remaining buffer` once when it first meets a Jazzy laptop process.
  It's harmless: Humble and Jazzy describe their DDS participants differently, which costs the companion the laptop's
  node names, not any topic data.
- `ros2 multicast send/receive` on the laptop tests the cable, not the Wi-Fi, so it fails even when the topics work.

## RTK GNSS: the UM982 on the companion's USB (`gnss:=true`)

The dual-antenna UM982 plugs into one of the UP Core carrier's USB 2.0 ports (5-pin, likely JST-GH: a GH → USB-A lead
and an A → USB-C adapter; check the pinout first), not into the flight controller: PX4 keeps its own GPS.
`scripts/gnss_fix.py` reads it and publishes `/gps/fix` (gps_msgs/GPSFix), one message per position epoch (GGA; 20 Hz
on the Jackal's UM982). With `gnss:=true` the run's bag records it (~8 KB/s), as ground truth for the VIO outdoors.
Settings: `gnss` in `holybro_vio.yaml`. Written 2026-12-10, not run yet.

**Once, on the companion** (apt needs the internet shared: `companion_internet.sh up` on the laptop):

```bash
sudo apt install ros-humble-gps-msgs python3-serial    # setup_workspace.py check lists them if missing
# then sources sync on the laptop and build on the companion (steps 1 and 3): gnss_fix.py is a new script
ls -l /dev/serial/by-id/                               # UM982 plugged in: its name -> ../../ttyUSB1 (or ttyACM0)
```

- Put that `/dev/serial/by-id/...` path in `gnss: port` (the launch refuses to start until it exists). **Not
  `/dev/ttyUSB0`:** on the Vision that is the FT231 to the flight controller (PX4's uXRCE-DDS agent), and the ttyUSB
  numbers follow the plugging order. The node also refuses a port another process has open, and writes nothing to
  its port (commands, RTCM) before the receiver's own sentences have come from it.
- `baud`: the rate of the UM982 port behind its USB (115200 on the Jackal).
- The device appears and vanishes again (`sudo dmesg | tail` shows `ch341` and `brltty`): Ubuntu 22.04's braille
  daemon has taken it. `sudo apt remove brltty`, then plug it in again.
- `Permission denied`: `sudo usermod -aG dialout $USER`, then log in again.

**Run** (outdoors, clear sky):

```bash
ros2 launch holybro_vio gnss.launch.py                  # alone, to check the receiver: nothing recorded
ros2 launch holybro_vio holybro_vio.launch.py gnss:=true   # camera + OpenVINS + GNSS; /gps/fix in the run's bag
```

The status line, once per second:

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
| stamp - UTC | arrival on the companion minus the fix's GNSS time: the receiver's output delay + transfer + the clock's offset |

**What is in `/gps/fix`:**

| field | value |
|---|---|
| `header.stamp` | when the fix arrived on the companion (its clock, chrony-synced): later than the fix's epoch by the status line's "stamp - UTC" |
| `header.frame_id` | `gnss_ant1`: the position is ANT1's (the UM982's primary antenna). Not on `/tf` |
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
  left of ANT1, -90 if to the right (as `~/gnss_nmea/nmea_monitor.yaml`).
- **No GST** (the Jackal's UM982 didn't send it): no uncertainty in the messages. To turn it on without
  reconfiguring the receiver: `send_on_start: ["GPGST COM1 0.05"]` with the COM port behind the USB. The receiver's
  reply (`response: OK`) is printed; it forgets the command at power-off unless `SAVECONFIG` follows.

**RTK corrections.** Without RTCM from a base station the fix stays SINGLE (~1-2 m). The companion has no internet,
so the laptop's QGC (internet over the lab cable) passes them on:
- QGC's RTK corrections page: the NTRIP caster as before, and **Forward corrections over UDP**: address
  `192.168.4.2`, port `13330` (`gnss: rtcm_udp_port`). The node writes every datagram to the receiver; its status
  line then shows `RTCM in ... B/s`, then `corr age`, and the fix goes SINGLE → RTK_FLOAT → RTK_FIXED. Older QGC
  builds without that option can't forward.
- Or the receiver's own NTRIP client (its SIM), with nothing forwarded by QGC. Use one source, not both: two
  streams from different bases would be interleaved.
- `RTCM in` > 0 but no `corr age` ever: the receiver doesn't take RTCM on that port (Unicore ports normally accept
  RTCM input in their default mode; check its port configuration in the UM982 manual).

**Comparing the VIO with it** (not written yet): the VIO's poses are in OpenVINS's `global` (origin where it
initialised, yaw arbitrary), `/gps/fix` is ANT1 in WGS84. It needs latitude/longitude/altitude → local ENU around the
first RTK-fixed fix, the lever arm ANT1 → camera (measured on the drone), RTK_FIXED fixes only, and an SE3 alignment;
both are stamped on the companion's clock. `replay.launch.py` neither plays nor records `/gps/fix`: the recorded
run's bag has it.

## Replay and view a run (laptop)

Copy the run back first (step 7). The bags are plain ROS 2 bags (Humble, sqlite3), which the laptop's ROS 2 (Jazzy)
plays as they are; nothing needs to be built there.

**In rviz**, two terminals, both **without** the drone's environment (`ROS_DOMAIN_ID` 10 and the laptop profile,
"The environment, for the GT to cross the Wi-Fi"): with it, a replay sends its poses and `/tf` to the drone too, if
it is on. A new terminal, or `unset ROS_DOMAIN_ID FASTRTPS_DEFAULT_PROFILES_FILE`.

```bash
# terminal 1: rviz with the view (start it first, so it sees the run from the beginning)
rviz2 -d ~/holybro_vio/ros2_ws/src/holybro_vio/config/view.rviz
# terminal 2
ros2 bag info ~/holybro_vio/data/handheld_1/bag      # topics, message counts, duration
ros2 bag play ~/holybro_vio/data/handheld_1/bag      # add -r 4 to play 4x faster; space pauses
```

- Fixed frame `global`: OpenVINS's world, z up, origin where it initialised, on a 1 m grid.
- **Camera trail:** every camera pose at least 5 cm or 0.1 rad from the last one, as small axes (blue = where the
  camera looks, red = its right, green = down). It keeps them all until the display is reset (Displays panel, Reset
  button at the bottom), e.g. before playing the bag again.
- **Camera:** the current camera pose (`camera_infra1_optical_frame` on `/tf`), as bigger axes.
- **GT trail** (runs with `ground_truth:=mocap`): the GT camera poses, kept the same way, as yellow arrows along the
  camera's x (its right). Where VIO and GT agree, they lie on the camera trail's red axes.
- **TF** (off; tick it in the Displays panel): the whole tree, every frame under `global`. The camera's frames are
  only a few cm apart, so their names overlap.
- The same view works live, on the companion's screen or on the laptop with `localhost_only: false` (and the profile
  `fastdds_laptop.xml` on the laptop, see "The laptop and the companion" under Run).

**VIO against GT, top view** (runs with `ground_truth:=mocap`): `tools/plot_vio_gt.py` draws the GT (black) and
OpenVINS (yellow) camera paths with a line of numbers above them, prints the numbers, saves the figure and shows it:

```bash
source /opt/ros/jazzy/setup.bash
run=~/holybro_vio/data/teleop_with_mocap_gt
~/holybro_vio/tools/plot_vio_gt.py $run $run/vio_vs_gt.png
```

- Both paths are plotted as recorded, without alignment: both are in `global` and start at the same pose.
- **GT - VIO time offset:** how much later the GT is stamped than the VIO for the same instant, found by lining up
  the two paths' speeds. It is the clocks' difference plus the mocap's own delay (the GT is stamped when the laptop
  receives each pose). With chrony running it should be small; `teleop_with_mocap_gt` (before chrony): +666 ms.
- **RMSE, max error:** the distance between the VIO and the GT position at each VIO camera pose, the GT taken at the
  VIO's stamp plus the offset. No spatial alignment.
- **OpenVINS rate:** its poses per second on `/ov_msckf/poseimu` (all of them, also those `vio_pose` held for missing
  mocap), first to last. The camera gives 15.
- The topics come from the run's own `holybro_vio.yaml` (`pose.topic`, `ground_truth.topic`).
- Runs without the GT are refused with a message.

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

`t_received` minus the stamp is the delay behind the camera, pose by pose; gaps between stamps of more than one image
period (1/15 s) are images OpenVINS dropped or skipped. The GT (`/holybro_vio/gt_camera_pose`, runs with
`ground_truth:=mocap`) reads the same way; its stamps are on the mocap client's clock ("Ground truth from mocap").

**If a bag wasn't closed** (the power went before Ctrl-C), `metadata.yaml` is missing and `ros2 bag play` refuses it.
Rebuild it on the laptop after copying the run back: `ros2 bag reindex -s sqlite3 ~/holybro_vio/data/<run>/bag`. The
last ~10 s before the cut (`record.max_cache_size`) are lost.

## Replay a run through OpenVINS (companion)

A run recorded with `record:=all` holds everything OpenVINS used: the images, the IMU, `camera_info` and
`/tf_static`. `replay.launch.py` feeds it to OpenVINS again instead of the camera. A replay is a new run of its own,
`<data_dir>/<recorded run>_replay_<start time>` (or `run:=`), with the same contents as a live run's folder. Use it:
- to try changes to `config/openvins/` on a run you already have, without flying again;
- to tell whether the CPU is the problem: at `rate:=0.5` OpenVINS gets twice the time per image.

It runs on the companion, where OpenVINS is built. The recorded run must still be in `~/holybro_vio/data/` there;
`sync` doesn't remove it. **Stop the camera driver first:** the bag plays the camera's topics, and `replay_play.py`
refuses to start if something else already publishes them.

```bash
source ~/holybro_vio/ros2_ws/install/setup.bash
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1               # as fast as it was recorded
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 rate:=0.5     # half speed
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 run:=hover_1_noise10  # its own name
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 record:=none     # keep nothing
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/mocap_hover_1 ground_truth:=mocap
ros2 launch holybro_vio replay.launch.py bag:=~/holybro_vio/data/hover_1 vio:=letvins  # (jetson_x650) LET-VINS
```

`ground_truth:=mocap` replays the run's mocap pose too, and `gt_pose` places it on the replay's first VIO pose, as in
a live run. The run must have been recorded with `ground_truth:=mocap` (and `record:=all`); the launch refuses a bag
without the mocap's topic.

**What happens:**
1. `openvins_start` reads the camera's calibration from the bag itself, writes the replay's `openvins/` from the
   current `config/openvins/`, and starts OpenVINS.
2. `replay_play` waits until OpenVINS has subscribed to the IMU and the images, then plays the bag from its first
   message: the camera topics OpenVINS uses and `/tf_static`, not the run's old outputs. It also publishes `/clock`
   (the bag's time).
3. The `[vio_pose]` lines come as in a live run. Its clock is the bag's, so `Hz` counts poses per second of camera
   time (15 if OpenVINS keeps up), and `delay` is in the bag's time (the real delay times the rate).
4. When the bag has played, the launch ends `replay.end_wait` s later, and the replay's bag is closed.

**The replay's bag** has the same topics as a live run's (`record:=poses`, with the GT's if `ground_truth:=mocap`),
plus `/ov_msckf/points_msckf` and `/ov_msckf/points_slam`: the features each update used. Their count per image shows
whether OpenVINS's camera updates are working. OpenVINS publishes them only when something subscribes, so recording
them costs some CPU. `record:=none` keeps nothing (OpenVINS's config goes to `/tmp/holybro_vio/<run>`).

**What the rate changes, and what it doesn't:** OpenVINS uses the images' and IMU's own stamps, so with enough CPU
the estimate is the same at any rate. The rate only changes how much CPU time each image gets. If a replay at
`rate:=0.5` still goes wrong where the flight did, the CPU wasn't the cause.

Copy a replay back and view it like any run (step 7, then "Replay and view a run").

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

Check with `top` on the companion (the driver and OpenVINS should leave some idle), and with the run's bag: the delay
of each pose (when the bag received it minus its stamp) and the gaps between poses. Settings can be tried on a recorded
run first (`replay.launch.py`, "Replay a run through OpenVINS").

## Settings worth knowing

- **Time offset** `timeshift_cam_imu: 0.004104` (`config/openvins/estimator_config.yaml`): Kalibr on this D435i at
  exposure 6000 us. If you change `depth_module.exposure`, it changes by about minus half the exposure change (the
  image stamp is at the end of the exposure).
- **Initialisation:** static, with zero-velocity updates (`try_zupt`) until the first motion only
  (`zupt_only_at_beginning: true`). It needs the drone still, so start it before arming: idle propellers shake the
  IMU.
  - While it stands still after initialising, the zero-velocity update holds it, and the poses come at 15 Hz (the
    patch's change 3).
  - After the first motion there are no zero-velocity updates. When the drone stops again (after landing), only the
    camera holds the estimate. In `hover_1` (2026-12-03), with OpenVINS's IMU noise, the camera updates had stopped
    during the descent and the estimate drifted 10 m in the 15 s on the ground; replayed with the IMU noise x10 it
    stayed within 2 cm ("Results so far"). A steady hover can
    look as still to the camera as the ground does (OpenVINS's test is less than 0.5 px of image motion between
    frames), so zero-velocity updates in flight could stop the estimate in the air. That is why they stay off after
    the start.
- **IMU noise** (`config/openvins/kalibr_imu_chain.yaml`): the accelerometer's and gyroscope's noise densities are 10x
  OpenVINS's D455/BMI055 values (the Jackal uses them as they are); the random walks are unchanged.
  - Why: the propellers shake the IMU. In `hover_1` (2026-12-03) its noise above ~10 Hz was 13x (accelerometer) and
    11x (gyroscope) OpenVINS's values in the hover, ~25x at touchdown. With OpenVINS's values, OpenVINS trusted its
    IMU prediction too much and rejected the camera's features as outliers: ~2 per image in flight, none from the
    descent on, after which it ran on the IMU alone. The camera tracked fine throughout.
  - If the estimate gets noisy or jumpy, the noise is now too high. The lasting fix is mechanical: damp the camera's
    mount, so the propellers shake it less.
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

`ros2_ws/src/holybro_vio/patches/openvins_drone_live.patch` changes `ov_msckf/src/ros/ROS2Visualizer.{cpp,h}` and one
line of `ov_msckf/src/core/VioManager.h`:

1. **IMU queue.** The IMU subscription keeps 1000 messages, as the ROS 1 node's queue does. Stock v2.7 uses
   `SensorDataQoS()`, which keeps 5. The update runs inside the IMU callback, and all of the node's callbacks share
   one mutually exclusive group, so IMU messages wait during an update. With 5 places, any update longer than 25 ms
   loses IMU data. On the laptop updates are shorter than that; on the Atom they won't be.
2. **Camera queue limit.** The node parameter `max_camera_queue` (from `holybro_vio.yaml`) caps the camera queue; 0
   means no limit, as in stock OpenVINS.
3. **Poses at rest.** `VioManager::initialized()` is true as soon as the initialiser has succeeded.
   - **Stock behaviour:** stock OpenVINS also waits for its first feature update. That update needs 5 clones (stored
     past camera poses). A drone that initialises standing still gets zero-velocity updates instead, and those add no
     clones. So stock OpenVINS publishes nothing until the drone first moves.
   - **Seen in `hover_1` (2026-12-03):** 60 s on the ground without a pose, although OpenVINS had initialised. The
     first pose came 1.8 s after the motors started.
   - **With the change:** the poses come on the ground. You can see that OpenVINS is up before arming, and PX4 will
     need vision data before arming once OpenVINS feeds it.

## Results so far

### `hover_1` (2026-12-03): hover at ~1.1 m in a classroom, RC Position mode, `record:=all`

Live, and replayed on the companion at `rate:=0.5` (plots in `data/hover_1_replay_2026-12-03_17-00-05/` and
`data/hover_1_noise10/` on the laptop):

| | live (OpenVINS's IMU noise) | replay, same settings | replay, IMU noise x10 |
|---|---|---|---|
| poses on the ground before take-off | none (before the patch's change 3) | from +2 s, held at 0 | from +2 s, held at 0 |
| hover height | 0.9 m | 1.12 m | 1.13 m |
| height at touchdown | −0.6 m | −0.37 m | −0.05 m |
| drift in the 15 s on the ground after landing | 10 m | 9.3 m | 0.02 m |
| SLAM features from touchdown on | (not recorded) | 0 | 22-25 |

- **The CPU wasn't the cause.** At half speed OpenVINS processed every image and still went wrong where the flight
  did. At full speed the Atom is slower (150-220 ms delay in flight, 38 images skipped) but gives the same estimate
  within 0.3 m.
- **The camera wasn't the cause.** An offline KLT tracker on the recorded images kept 150 features, almost all of them
  RANSAC inliers, through the descent and touchdown.
- **The IMU noise was.** The propellers' vibration made the IMU ~10x noisier than OpenVINS's values (see "IMU
  noise" under "Settings worth knowing"). OpenVINS then trusted the IMU too much, dropped its SLAM features during
  the descent and ran on the IMU alone from there. With the noise x10 it keeps them through touchdown.
- **No effect:** `fi_max_baseline: 200` (triangulation limit). The features OpenVINS used were already 4-5 m away.
- **Open:**
  - Only ~2 MSCKF features per image in flight, with either noise setting. The cause is unknown, and it doesn't
    seem to hurt.
  - No ground truth: the estimate's hover height and landing spot (0.2 m from take-off) are unchecked. The PX4 log
    or mocap would settle them. `ground_truth:=mocap` (2026-12-04) records the mocap's camera pose with the run; not
    flown yet.
  - The x10 noise is tested in replays at half speed only. Next: a replay at `rate:=1.0`, then a flight with
    `record:=all`.

## Not done yet

- VIO vs RTK GNSS (`/gps/fix`): local ENU, the ANT1 → camera lever arm, RTK_FIXED only ("RTK GNSS").
- Feeding PX4 (`/fmu/in/vehicle_visual_odometry` through the uXRCE-DDS agent).
- A live view on the laptop over the Wi-Fi (replays are viewed with `config/view.rviz`).
- Loop closure.
