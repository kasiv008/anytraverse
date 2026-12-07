# AnyTraverse ROS2 Containers

This project provides a containerized solution to run AnyTraverse experiments using ROS2 and Docker Compose.

## Installation

> [!NOTE]
> Install Docker and Docker compose before continuing with the setup

1. Clone the repo to the your machine
2. Recursively initialize the submodules
  ```bash
  git submodule update --init --recursive
  ```
3. Build the basic images required
  ```bash
  docker compose build anytraverse zenoh navigation
  ```

## Usage

### Configuration

- To configure the pipeline for your robot, refer to the `config` folder.
- Create a folder for your robot in that folder, e.g. `myrobot`.
- `config/myrobot/nav2_params.yaml` should contain the Nav2 configuration for your robot.
- `config/myrobot/anytraverse.yaml` contains the AnyTraverse configuration.
- `config/myrobot/pipelines` contains presets for the AnyTraverse ROS2 wrapper
- While running for the first time, ensure the models for AnyTraverse are downloaded from Huggingface by disabling `TRANSFORMERS_OFFLINE` and `HF_HUB_OFFLINE` and starting the `anytraverse` service (This may fail to publish any topics if camera node is not active, but that is alright).
  ```bash
  HF_HUB_OFFLINE=0 TRANSFORMERS_OFFLINE=0 docker compose up anytraverse
  ```
- The models are stored in a Docker volume which is mounted automatically on every `docker compose up`. Subsequent runs do not need the offline flags.

> For more information on configuring AnyTraverse ROS2 parameters, refer to [`sattwik-sahu/anytraverse_ros`](https://github.com/sattwik-sahu/anytraverse_ros)

### Quick Start

By default, the project supports starting up the basic Docker Compose services required to run the experiments:
- `anytraverse`: The AnyTraverse perception pipeline
- `navigation`: The Nav2 navigation stack
- `zenoh`: The Zenoh router to ensure communication between the containers

Start the entire stack with
```bash
docker compose up
```

> [!TIP]
> Additionally, the project comes with an option to visualize your data with Foxglove. This requires starting the Foxglove bridge service with Docker Compose by enabling the `viz` profile. You can do so with
> ```bash
> docker compose --profile viz up anytraverse navigation up
> ```
>
> - After starting the Foxglove bridge, you could connect to your robot's computer and visualize the topics by going to [`app.foxglove.dev`](https://app.foxglove.dev/) and connecting to websocket `<myrobot-ip>:8765`.
> - It is recommended to use [this foxglove layout](https://gist.github.com/sattwik-sahu/dbef1d561722357f4a4b910981b9c503) and updating the topic names and other parameters in the panels, according to your setup.


## Simulation (Warthog simulator)

`docker-compose.sim.yml` runs the stack against the Warthog simulator (`sim.x86_64`, Phoenix
`warthog1` naming) on the same machine. It is standalone and does not use zenoh: the simulator
speaks plain DDS, so every container uses `rmw_fastrtps_cpp` (UDP only, so root-in-container and
host processes can exchange data).

| Service | What it does |
|---|---|
| `slam` | VECTR SLAM (`src/localization/`): lidar-inertial odometry from the sim Ouster + IMU. Publishes TF `warthog1/map -> warthog1/odom -> warthog1/base_link` and `/vectr_slam/odom_node/odom` |
| `anytraverse` | Front MultiSense image -> `/trav_map`, `/unc_map`, `/state`. Gates `/cmd_vel` -> `/warthog1/cmd_vel` |
| `navigation` | Nav2 in `warthog1/odom`, segmentation costmap from `/trav_map` + the sim lidar |
| `foxglove` | Optional (`--profile viz`), `ws://localhost:8765` |

```bash
# 1. Start the simulator, check:  ros2 topic list | grep warthog1
# 2. Build the images (the anytraverse image takes a while the first time)
docker compose -f docker-compose.sim.yml build
# 3. Run it. The first run downloads the AnyTraverse models into the hf-cache volume.
docker compose -f docker-compose.sim.yml up
# 4. Send a goal in warthog1/odom (from rviz2/Foxglove, or):
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: warthog1/odom}, pose: {position: {x: 20.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

Config is in `config/warthog_sim/` and is bind-mounted, so a restart picks up changes:
- `vectr_slam.yaml`: SLAM extrinsics, measured from the simulator's `/tf_static`. The sim IMU reports
  gravity as -9.81 at rest, so `gravity: -9.81`.
- `anytraverse.yaml`: camera and cmd_vel topics.
- `nav2_params.yaml`: a copy of `config/warthog/nav2/nav2_params.warthog.yaml` with the sim frames and
  topics. MPPI and velocity limits come from phoenix-r2 `arl_mppi/config/warthog.yaml`
  (`mppi_guided_search`). See [`config/warthog_sim/NAV2_TUNING.md`](config/warthog_sim/NAV2_TUNING.md)
  for the MPPI `prune_distance` and global planner (`SmacPlanner2D`) changes and why they were needed.

Environment overrides (shell or `.env`): `INIT_PROMPT`, `OFFLINE` (default `0` here),
`SIM_CONFIG_DIR`, `ROS_DOMAIN_ID`.

Foxglove: start with `--profile viz`, connect to `ws://localhost:8765` and import
`config/warthog_sim/foxglove_layout.json`. It is the [AnyTraverse layout](https://gist.github.com/sattwik-sahu/dbef1d561722357f4a4b910981b9c503)
with the sim's camera, lidar and frames (`warthog1/odom`, `warthog1/base_link`) filled in. Its Teleop
panel publishes straight to `/warthog1/cmd_vel` and bypasses the velocity gate.
