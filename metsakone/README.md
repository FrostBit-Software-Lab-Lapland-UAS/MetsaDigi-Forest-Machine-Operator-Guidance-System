# metsakone

The ROS 2 Humble stack that runs on the forest machine's NVIDIA Jetson AGX, in Docker: the sensor drivers, localization, the stand-density analysis and the operator's HUD. It is part of [MetsaDigi_Sense](../README.md); the overall architecture and the ROS 2 topics shared with path-assistant are described there.

## Contents

```
metsakone/
├── docker-compose.yml        all the containers on the machine
├── Dockerfile                image for the robot and data_analyzer containers: ROS 2 Humble and ros2_ws
├── sickLidar.Dockerfile      image for the SICK LiDAR driver
├── microros.Dockerfile       image for the micro-ROS agent of the corridor button
├── ros_entrypoint.sh         sources ROS 2 and the workspace inside the containers
├── cyclonedds-config.xml     DDS network settings, shared by the containers and RViz
├── drivers/src/              driver forks, as git submodules: ouster-ros, arena_camera_ros2, sbg_ros2_driver
├── ros2_ws/src/
│   ├── robot/                URDF, localization, GNSS to map frame, RViz configurations
│   ├── data_analyzer/        stand density (tree_counter_node) and the G1 HUD (g1_hud_node)
│   └── navigator/            Nav2 and SLAM settings, not started by default
└── systemctls/               systemd units and the shell setup for RViz
```

## Hardware

The diagram shows how the sensors and the computer are connected on the machine. The Jetson, the network equipment and the SBG sit in the driver's cab. The LiDARs and cameras connect through a network switch, the SBG connects to the Jetson over serial/USB, and the machine gets internet through Starlink or 5G.

![How the hardware is connected on the machine](../Documents/Images/metsakone%20hardware%20diagram.png)

| Part | Purpose | ROS 2 driver |
|---|---|---|
| Ouster LiDAR | point cloud for tree detection and RViz | `ouster-ros` (fork, submodule) |
| SICK multiScan LiDAR | second point cloud | `sick_scan_xd` |
| 2 × LUCID Arena cameras | camera images | `arena_camera_ros2` (fork, submodule) |
| SBG Ellipse-D INS/GNSS, dual antenna | position, heading and odometry; RTK corrections over NTRIP | `sbg_ros2_driver` (fork, submodule) |
| NVIDIA Jetson AGX | runs the metsakone stack | |
| ESP32 board with a push button and an LED | corridor start and stop | `corridor_creater` firmware |
| Even Realities G1 glasses | operator HUD | `g1_hud_node`, over Bluetooth LE |

## Containers

| Service | What it runs | Image |
|---|---|---|
| `robot` | `robot`'s `run.launch.py`: URDF, EKF, GNSS to map frame, NTRIP client, aerial map relay | `robot-ros2-image`, built from `Dockerfile` |
| `data_analyzer` | `data_analyzer.launch.py`: `tree_counter_node` and `g1_hud_node` | `robot-ros2-image` |
| `ouster_lidar_driver` | Ouster driver, publishing `/ouster/points` | `ouster-lidar:ros2-humble-cyclonedds`, from the `ouster-ros` submodule |
| `sick_lidar` | SICK multiScan driver | `sick-lidar:ros2-humble-cyclonedds`, built from `sickLidar.Dockerfile` |
| `sbg-ros2` | SBG Ellipse-D driver, publishing `/imu/nav_sat_fix` and `/imu/odometry` | `sbg-driver-image`, from the `sbg_ros2_driver` submodule |
| `lucid_vision_1`, `lucid_vision_2` | the two LUCID cameras | `lucid-vision-driver-image`, from the `arena_camera_ros2` submodule |
| `corridor-button-microros-udp` | micro-ROS agent for the ESP32 corridor button, on UDP port 8888 | built from `microros.Dockerfile` |

All the containers use host networking, so DDS works as if the nodes ran directly on the Jetson. Two more services are in `docker-compose.yml` but commented out: `nav2`, for the navigator package, and `corridor-button-microros-serial`, the micro-ROS agent over USB serial instead of WiFi.

`ros2_ws` is built into the image, so after changing code there, rebuild with `docker compose up --build`.

## ROS 2 packages

### robot

The machine's description and localization. `launch/run.launch.py` starts:

| Node | What it does |
|---|---|
| `robot_state_publisher` | publishes the URDF (`urdf/metsakone.urdf.xacro`) and the sensor mounts as transforms |
| `ekf_node` (`robot_localization`) | turns `/imu/odometry` into `odom` → `base_footprint`; settings in `config/robot_localization.yaml` |
| `gps_map_odom_tf_node` | publishes `map` → `odom`, so the machine sits at its GNSS position in the `map` frame |
| `ntrip_client` | fetches RTK corrections over NTRIP and passes them to the SBG on `/ntrip_client/rtcm` |
| `aerial_map_fix_relay.py` | republishes the GNSS fix in the `aerial_map_link` frame, so RViz's aerial map lies just below the ground |

The RViz configurations are `rviz/metsakone.rviz`, the main view, and `rviz/monitor_sensors.rviz`, for checking the sensors. The package also has `imu_bias_correction_node`, `wheel_odom_publisher.py` and `robot_debug.py`, and `urdf/carla.urdf.xacro` for the simulated vehicle; none of these are launched.

### data_analyzer

| Node | Reads | Publishes |
|---|---|---|
| `tree_counter_node` | `/ouster/points` | stems per hectare, basal area and trees in the 11 m plot on `/forest_density/stems_per_ha`, `/forest_density/basal_area` and `/forest_density/trees_in_plot`; trees and the plot on `/forest_density/markers` |
| `g1_hud_node` | `/nearby_corridors`, the stand density, and the machine's pose from TF | the left and right corridor distances, stems/ha and basal area, to the Even Realities G1 glasses over Bluetooth LE |

The HUD shows `--` instead of a value it doesn't have, or that has gone stale.

`launch/data_analyzer.launch.py` starts both nodes and takes these arguments:

| Argument | Default | Meaning |
|---|---|---|
| `lidar_topic` | `/ouster/points` | the point cloud the tree counter reads |
| `apply_beam_correction` | `false` | corrects stem diameters for the Ouster's beam width. Set it to `true` on the real sensor, and leave it `false` in CARLA |
| `hud_dry_run` | `false` | `true` logs the HUD values instead of connecting to the glasses |

The HUD needs a Bluetooth adapter on the Jetson, with `bluetoothd` running; `bluetoothctl list` shows the adapter. The container reaches it through the host's D-Bus. Close the Even Realities phone app first, so the glasses are free to connect.

To check the HUD layout or the glasses without ROS, for example on a laptop, run these from `ros2_ws/src/data_analyzer`:

```bash
python3 -m data_analyzer.g1_display --preview    # draws one frame to preview.png
python3 -m data_analyzer.g1_display --simulate   # shows changing test values on the glasses
```

### navigator

Nav2 and slam_toolbox settings and maps, carried over from earlier robots in this lab. The package isn't started by default: the `nav2` service in `docker-compose.yml` is commented out.

## Setup

### 1. What you need

- **Ubuntu 22.04 with Docker Engine and Docker Compose v2.** Use Docker Engine, not Docker Desktop, which has problems with serial devices; see [Troubleshooting](#troubleshooting).
- **This repository, cloned with its submodules**; see the [main README](../README.md#1-clone-with-the-driver-submodules).
- **For RTK:** an NTRIP account. `run.launch.py` is set up for the National Land Survey of Finland's caster, `opencaster.nls.fi`.
- **For the HUD:** a Bluetooth adapter, as described in [data_analyzer](#data_analyzer).

### 2. Fill in the placeholders

Addresses, paths and credentials are left as placeholders in this repository:

| Placeholder | Replace with | Where |
|---|---|---|
| `/path_to_repository` | the folder that contains `MetsaDigi_Sense` | `systemctls/services/*.service`, `systemctls/scripts/ros2_config.bash`, the URDF mesh paths |
| `computer-ip-address` | this computer's IP address on the sensor network | `cyclonedds-config.xml`, `docker-compose.yml` (SICK) |
| `peer-ip-address` | the IP address of the other ROS 2 computer | `cyclonedds-config.xml` |
| `sensor-ip-address` | the LiDAR's IP address (Ouster and SICK) | `docker-compose.yml` |
| `123456789` | the serial number of each LUCID camera | `docker-compose.yml` (`lucid_vision_1`, `lucid_vision_2`) |
| empty `username` and `password` | your NTRIP account | `ros2_ws/src/robot/launch/run.launch.py` |

The `map` frame is anchored at a fixed GNSS position (66.480397 N, 25.720337 E). To work somewhere else, change `datum_lat` and `datum_lon` of `gps_map_odom_tf_node` in `run.launch.py`, and the same two values in path-assistant's `MapProjection.java`. The two must match, or path-assistant's markers won't line up with the machine in RViz.

### 3. Build the driver images

Each driver submodule has its own `docker-compose.yml`, which builds the image that `docker-compose.yml` here expects. From `metsakone/`:

```bash
(cd drivers/src/ouster-ros && docker compose build)
(cd drivers/src/sbg_ros2_driver && docker compose build)
(cd drivers/src/arena_camera_ros2 && docker compose build)
```

The LUCID image includes LUCID's Arena SDK for ARM64, so it is meant to be built on the Jetson.

### 4. Start the stack

```bash
docker compose up --build
```

This builds the robot image and the SICK and micro-ROS images, then starts all the containers. To start only some of them, name them, for example `docker compose up robot data_analyzer`. To follow one container's output, use `docker compose logs -f data_analyzer`.

On the real Ouster, add `apply_beam_correction:=true` to the `data_analyzer` command in `docker-compose.yml`.

### 5. Open RViz

RViz runs on the Jetson's desktop, or on another Ubuntu 22.04 computer on the same network with ROS 2 Humble Desktop, `ros-humble-rmw-cyclonedds-cpp` and `ros-humble-rviz-satellite` installed. From `metsakone/`:

```bash
source systemctls/scripts/ros2_config.bash
rviz2 -d ros2_ws/src/robot/rviz/metsakone.rviz
```

`ros2_config.bash` puts RViz on CycloneDDS with the same `cyclonedds-config.xml` as the containers. On another computer, set that computer's own address in `cyclonedds-config.xml`.

- **The machine's 3D model isn't included** in this repository, so RViz shows the sensors and markers without the machine's body.
- **The aerial map needs internet**, for the OpenStreetMap tiles.
- **Open RViz before starting path-assistant.** Some markers are sent only once; see path-assistant's [Good to know](../path-assistant/README.md#good-to-know).

### 6. Start the stacks at boot

The two Docker stacks run as system services:

```bash
sudo cp systemctls/services/metsadigi-core-ros2.service systemctls/services/metsadigi-pathassis-ros2.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now metsadigi-core-ros2.service metsadigi-pathassis-ros2.service
```

`metsadigi-core-ros2` runs `docker compose up` here, and `metsadigi-pathassis-ros2` runs it in `path-assistant/`, which starts the Kafka stack. These units don't start path-assistant's Spring Boot service; start it as its [README](../path-assistant/README.md) describes. PostgreSQL starts at boot as its own system service.

RViz needs a desktop session, so it runs as a user service:

```bash
mkdir -p ~/.config/systemd/user
cp systemctls/services/metsadigi-rviz-metsakone.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now metsadigi-rviz-metsakone.service
```

It starts when the user logs in to the desktop. To have RViz on screen at power-on, turn on automatic login for that user.

To follow the logs, use `journalctl -u metsadigi-core-ros2.service -f` or `journalctl --user -u metsadigi-rviz-metsakone.service -f`.

## Running with the simulator

With CARLA, the simulator publishes `/imu/nav_sat_fix`, `/imu/odometry` and `/ouster/points` in place of the sensor drivers. Start the stack's own containers without the drivers:

```bash
docker compose up --build robot data_analyzer corridor-button-microros-udp
```

Keep `apply_beam_correction` at `false` for the simulated LiDAR. The main README describes the [simulation setup](../README.md#simulation-with-carla).

## Troubleshooting

- **Serial devices don't work under Docker Desktop.** The SBG and the serial micro-ROS agent then fail with errors like these:
  ```
  error | TermiosAgentLinux.cpp | init | open device error | device: /dev/ttyUSB0, errno: 21
  Serial port not found. | device: /dev/ttyUSB0, error 2, waiting for connection...
  ```
  Use Docker Engine instead. If you find a way to make Docker Desktop work, please update this README.
- **`docker compose` not found:** older installations only have Compose v1; use `docker-compose` instead.
- **Topics from another computer don't show up:** check `cyclonedds-config.xml` on both computers. With multicast turned off, each computer has to list the other under `Peers`. For path-assistant's side, see its [ROS 2 networking](../path-assistant/README.md#ros-2-networking).
- **The glasses aren't found:** close the Even Realities app, or turn off Bluetooth on the phone, and check `bluetoothctl list` on the Jetson. Run `data_analyzer` with `hud_dry_run:=true` to check the values without the glasses.
