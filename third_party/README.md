# Local dependencies

Run `scripts/setup/onnxruntime.sh` from the repository root. It selects the Linux CPU release for x86_64 or aarch64. An existing 1.22.0 archive in this directory, the home directory or the current directory takes precedence over downloading. For offline use, pass `--tarball /path/to/archive.tgz`. The x64 1.22.0 archive is checked against the pinned SHA-256. Only this `README.md` and `COLCON_IGNORE` are tracked in Git.

CMake uses `third_party/onnxruntime` by default. Override with `-DONNXRUNTIME_ROOT=/absolute/path` or the environment variable of the same name.

For Unitree ROS 2 messages (`unitree_api`, `unitree_go`, `unitree_hg`), run `src/legged_ros2/scripts/setup/unitree_msgs.sh` from the workspace root. It fetches the pinned `unitree_ros2` revision from `deps.repos` into `third_party/unitree_ros2` and builds the message packages directly into the workspace `install/` directory while keeping `third_party/COLCON_IGNORE` intact. After that, plain `colcon build --symlink-install` only builds this repository's packages.

For [MID-360 localization](../docs/zh/mapping/perception.md), run `src/legged_ros2/scripts/setup/perception.sh` from the workspace root. It selects only Livox-SDK2, livox_ros_driver2 and FAST_LIO from `deps.repos`. The script keeps the vendor checkouts here and writes build products to the workspace `build/` and `install/` directories. After building, source the workspace `install/setup.bash` to use the driver and FAST-LIO. FAST-LIO links Livox message libraries even for standard PointCloud2 input. G1 onboard mode uses this build without starting a second driver.

The SDK build uses [livox_sdk.map](../scripts/setup/livox_sdk.map) to keep the bundled spdlog and fmt symbols private while exporting the C API. This avoids conflicts with ROS 2 logging at shutdown.

For GPU elevation, run `src/legged_ros2/scripts/setup/elevation_venv.sh` separately from the workspace root. It creates `.venv_elevation` beside `src/` and runs a GPU smoke test.

## MuJoCo 4 and Studio

From the workspace root, run `src/legged_ros2/scripts/setup/mujoco4.sh` and `src/legged_ros2/scripts/setup/mujoco_models.py` before building. The optional `src/legged_ros2/scripts/setup/mujoco_studio.sh` builds the C++ frontend against MuJoCo 4.1.0 source and stages its executable, assets and matching library in `third_party/legged-studio-4.1.0/`. This build is independent of colcon and needs no Python Studio environment. See the [Studio launch and controls](../docs/mujoco4.md).

## Unitree Sim2Sim

The optional [unitree_sim.repos](../unitree_sim.repos) pins the simulator and SDK separately from the ROS message dependencies in [deps.repos](../deps.repos). Use Bash or Zsh on Linux x86_64 or aarch64. The simulator needs an OpenGL display. Run these commands from the repository root.

```bash
sudo apt install cmake build-essential git pkg-config libyaml-cpp-dev libspdlog-dev libboost-all-dev libglfw3-dev python3-vcstool ros-humble-rmw-cyclonedds-cpp
./scripts/setup/unitree_sim.sh
./scripts/sim/run_unitree.sh g1 --elastic-band
```

Setup looks for `mujoco-3.3.6-linux-<arch>.tar.gz` in `third_party/`, `$HOME`, `$HOME/下载`, `$HOME/Downloads` and the current directory, then downloads from the upstream release with curl or wget. Use `--mujoco-tarball PATH` to choose an archive. The x86_64 archive is SHA-256 checked. Fully offline setup also needs both Git checkouts at the pinned revisions under `third_party/`. Re-running the script reuses them and rebuilds incrementally. Set `JOBS` to limit build parallelism.

MuJoCo lives in `mujoco-3.3.6/`, the SDK in `unitree_sdk2/install/` and the executable in `unitree_mujoco/simulate/build/` under this directory. The build uses local library paths and `COLCON_IGNORE` markers. No global SDK or MuJoCo installation is needed.

### Launch options

`scripts/sim/run_unitree.sh [g1|go2] [scene.xml] [--elastic-band] [extra args...]` defaults to G1 and `scene_29dof.xml`. Go2 uses `scene.xml`. Relative scene names resolve inside the corresponding `unitree_robots/<robot>/` directory. Use an absolute path for an external scene. The simulator reads `unitree_mujoco/simulate/config.yaml` with `domain_id: 1` and `interface: "lo"`. The optional band flag sets `enable_elastic_band: 1` in a build-local copy for supported scenes. In the viewer, 8 lengthens the band, 7 shortens it and 9 toggles support.

### ROS 2 control

Build the ROS workspace first using the [installation guide](../docs/installation.md). In each separate Bash or Zsh ROS terminal, run `source scripts/sim/env_unitree.sh` from the repository root. It loads Humble and the workspace, selects CycloneDDS on loopback and preserves an existing `ROS_DOMAIN_ID` (default 1). To use another isolated domain, pass the same ID to the simulator, e.g. `./scripts/sim/run_unitree.sh g1 --elastic-band -i 42`, and export `ROS_DOMAIN_ID=42` before sourcing the script.

With the vendor message workspace built separately, plain `colcon list` excludes the vendor checkouts under `third_party/`. If the pinned `unitree_ros2` checkout already exists here, include the three message packages for hardware and the lidar CLI explicitly for a Humble-only build. From the **workspace root** run

```bash
source /opt/ros/humble/setup.bash  # In Zsh, use setup.zsh
vendor=src/legged_ros2/third_party/unitree_ros2/cyclonedds_ws/src/unitree
colcon list --base-paths src "$vendor"/unitree_{api,go,hg}
colcon build --symlink-install --base-paths src "$vendor"/unitree_{api,go,hg}
```

For the tested standing, controller switch and velocity sequence, see the [G1 Sim2Sim guide](../docs/zh/getting-started/quick-start-g1.md#unitree-sim2sim).
