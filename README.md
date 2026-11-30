# MetsaDigi_Sense

Software for the forest machine (*metsäkone*) of the MetsäDigi project at Lapland University of Applied Sciences. ROS 2 nodes on the machine read its LiDARs, cameras and RTK-corrected GNSS/INS. A Spring Boot service records the strip roads the machine drives along, and the operator gets live guidance in RViz and on Even Realities G1 smart glasses: how far the nearest strip roads are on each side, and how dense the stand is around the machine.

The same stack also runs against the [CARLA](https://carla.org/) simulator for development and testing.

## What it does

- **Strip-road recording.** The operator presses a button at the start and at the end of a strip road (a *corridor* in the code). The GNSS track in between is saved as that corridor in PostgreSQL.
- **Corridor guidance.** While the machine works, the three nearest recorded corridors within 60 m are kept up to date. RViz draws a line to each with its distance, and the glasses show the nearest corridor on the machine's left and on its right.
- **Stand density for thinning.** Tree stems are detected in the LiDAR point cloud and mapped around the machine. Stems per hectare and basal area (m²/ha) in an 11 m radius plot are updated live, and felled trees are detected.
- **Operator HUD.** The G1 glasses show the left and right corridor distances, stems/ha and basal area.
- **Map view.** RViz shows the machine on OpenStreetMap tiles, together with the operating-area boundaries, the machine's trail, the corridors and the detected trees.

### In this video, we demonstrate the corridor path assistant for the Ponsse Scorpion harvester

Click the thumbnail below to watch the demo video:
[![Watch the video](Documents/Images/path_assistant.png)](https://www.youtube.com/watch?v=9vViUSCJZjk)

## Repository layout

```
.
├── metsakone/           ROS 2 stack that runs on the machine (Docker, ROS 2 Humble)
│   ├── drivers/src/     sensor driver forks (git submodules)
│   ├── ros2_ws/src/     robot, data_analyzer and navigator packages
│   └── systemctls/      systemd units that start the stack at boot
├── path-assistant/      Spring Boot service: corridors, GNSS storage, Kafka pipeline
├── corridor_creater/    ESP32 firmware for the corridor start/stop button
└── Documents/Images/    pictures used in the READMEs
```

Each folder has its own README with the details for building and running that part.

## How the parts fit together

```
┌───────────────────────── metsakone: ROS 2 on the machine ──────────────────────────┐
│                                                                                    │
│   sensor drivers             robot                     data_analyzer               │
│   Ouster + SICK LiDAR        URDF and TF tree          tree_counter_node           │
│   2 LUCID cameras      ──>   EKF localization    ──>   (stems/ha, basal area)      │
│   SBG INS/GNSS + RTK         GNSS -> map frame         g1_hud_node --BLE--> G1     │
│                                                                                    │
└──────────────────────────────────────────┬─────────────────────────────────────────┘
                                           │ ROS 2 topics over DDS
              ┌────────────────────────────┼────────────────────────────┐
              │                            │                            │
┌─────────────┴────────────┐ ┌─────────────┴────────────┐ ┌─────────────┴────────────┐
│ corridor_creater         │ │ path-assistant           │ │ RViz                     │
│ ESP32 start/stop button  │ │ Spring Boot + jros2      │ │ aerial map, corridors,   │
│ micro-ROS over WiFi      │ │ PostgreSQL -> Kafka      │ │ distances, trees         │
└──────────────────────────┘ └──────────────────────────┘ └──────────────────────────┘
```

1. The **sensor drivers** publish LiDAR, camera and GNSS/INS data, with RTK corrections arriving over NTRIP. The **robot** package places the machine in a `map` frame anchored at a fixed GNSS position, so every part agrees on where things are.
2. **path-assistant** stores the GNSS track and records a corridor between the button's `start` and `end`. After every metre driven, it finds the nearest corridors and publishes them, both as RViz markers and as plain data for other nodes.
3. **data_analyzer** runs two nodes. `tree_counter_node` estimates the stand density from the LiDAR. `g1_hud_node` works out which corridor is on the left and which is on the right from the machine's live heading, and sends the picture to the glasses over Bluetooth LE.
4. Inside path-assistant, new GNSS rows also flow from PostgreSQL through Debezium and Kafka into Kafka Streams, which draws the machine's trail in RViz.

The ROS 2 nodes communicate over CycloneDDS, configured in `metsakone/cyclonedds-config.xml`. path-assistant is written in Java and joins the same ROS 2 network directly through IHMC's jros2 library.

## ROS 2 interfaces

The topics the parts use to talk to each other:

| Topic | Type | Published by | Used by |
|---|---|---|---|
| `/imu/nav_sat_fix` | `sensor_msgs/NavSatFix` | SBG driver | path-assistant, `gps_map_odom_tf_node`, NTRIP client, `aerial_map_fix_relay` |
| `/imu/odometry` | `nav_msgs/Odometry` | SBG driver | EKF (`robot_localization`) |
| `/ouster/points` | `sensor_msgs/PointCloud2` | Ouster driver | `tree_counter_node`, RViz |
| `/corridor_creator` | `std_msgs/String`: `start` or `end` | button, or the command line | path-assistant |
| `/corridor_ack` | `std_msgs/Bool`, 5 Hz | path-assistant | button LED |
| `/nearby_corridors` | `geometry_msgs/PoseArray` | path-assistant | `g1_hud_node` |
| `/forest_density/stems_per_ha`, `/forest_density/basal_area` | `std_msgs/Float32` | `tree_counter_node` | `g1_hud_node` |
| `/corridor_distance`, `/corridor_path`, `/boundries` | `visualization_msgs/MarkerArray` | path-assistant | RViz |
| `/vehicle_path` | `visualization_msgs/Marker` | path-assistant | RViz |
| `/forest_density/markers` | `visualization_msgs/MarkerArray` | `tree_counter_node` | RViz |
| `/aerial_map/fix` | `sensor_msgs/NavSatFix` | `aerial_map_fix_relay` | RViz aerial map |

The transforms come from `robot_state_publisher` (the URDF), the EKF (`odom` → `base_footprint`) and `gps_map_odom_tf_node` (`map` → `odom`).

## Getting started

### 1. Clone with the driver submodules

```bash
git clone --recurse-submodules <repository-url>
```

The driver submodules are cloned over SSH from GitHub, so your GitHub account needs an SSH key.

### 2. Set up each part

Each part has its own README with the full steps:

| Part | Runs on | What its README covers |
|---|---|---|
| [metsakone](metsakone/) | the machine's NVIDIA Jetson AGX | the hardware, the placeholders (addresses, paths, NTRIP account), the driver images, the Docker stack, RViz, starting at boot |
| [path-assistant](path-assistant/) | the Jetson, or another computer on the same network | PostgreSQL, Kafka in Docker, the Spring Boot service |
| [corridor_creater](corridor_creater/) | the ESP32 button | the WiFi settings, building and flashing |

Start metsakone and RViz first, then path-assistant, so that RViz receives the markers path-assistant sends only once. The button connects through metsakone's micro-ROS agent whenever it's powered on.

### Recording a corridor without the button

```bash
ros2 topic pub --once -w 1 /corridor_creator std_msgs/msg/String "{data: start}"
ros2 topic pub --once -w 1 /corridor_creator std_msgs/msg/String "{data: end}"
ros2 topic echo /corridor_ack    # true while a corridor is being recorded
```

A corridor only collects points while the machine moves, one point per metre driven. A corridor that ends without any points is discarded.

## Simulation with CARLA

For development, the sensor data can come from CARLA instead of the machine. A bridge script, `metsadigi_simulation.py`, which isn't part of this repository, publishes CARLA's GNSS, odometry and LiDAR on the same topics as the real drivers (`/imu/nav_sat_fix`, `/imu/odometry` and `/ouster/points`), so the rest of the stack runs unchanged.

The diagram below shows how the simulation connects to the ROS 2 stack, and what happens inside path-assistant.

![How the simulation connects to the ROS 2 stack and path-assistant](Documents/Images/mets%C3%A4digi%20simulation%20architecture.png)

![CARLA and ROS 2](Documents/Images/carla_ros.png)
![CARLA](Documents/Images/carla.png)

## Partners and funders

![MetsäDigi partners and funders](Documents/Images/Project_funders.jpg)

## License

[MIT](LICENSE), © 2025 Lapland University of Applied Sciences. The driver forks under `metsakone/drivers/src/` are separate repositories with their own licenses.
