# CLAUDE.md

OpenVINS v2.7 live on board the Holybro PX4 Vision Autonomy Development Kit: its companion computer runs the front
RealSense D435i's driver, OpenVINS (KLT + MSCKF, CPU only), a status line and optional bags. User-facing docs:
`README.md`.

## Platform

- Companion: UP Core (Atom x5-Z8350, 4 cores, 4 GB, no GPU), Ubuntu 22.04, ROS 2 Humble, native (no containers).
  `robot@192.168.4.2` on the `pixhawk4` Wi-Fi; no internet as a rule (`~/companion_internet/companion_internet.sh up`
  on the laptop shares it). The PX4 uXRCE-DDS agent there uses ROS_DOMAIN_ID 10.
- Laptop: edits this repository, prepares the sources and rsyncs them to `~/holybro_vio` on the companion
  (`setup_workspace.py sources sync`); the companion builds and runs (`check build`).
- No GPU, so no learned models on board. The Wi-Fi (ESP8266 relay, ~4-5 Mbit/s, shared with QGC) carries no images.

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
- DDS: every process the launches start gets `dds.domain_id` / `dds.localhost_only` from the YAML (10, localhost).
- No files by default: OpenVINS's config goes to `/tmp/holybro_vio/<run>`; `save:=true` / `record:=true` write
  `~/holybro_vio/data/<run>`.
- The CPU is the constraint: keep per-image work in Python out of the loop (vio_status.py reads poses only), and
  measure on the companion before raising rates or feature counts.
- Changing behaviour means updating `README.md` in the same change.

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
