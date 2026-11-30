# path-assistant

The Spring Boot service of [MetsaDigi_Sense](../README.md). It records the strip roads the machine drives along (*corridors*), keeps the machine's GNSS track in PostgreSQL, and publishes corridor guidance back to ROS 2 for RViz and the operator's HUD.

path-assistant talks to ROS 2 directly through IHMC's jros2 library (`us.ihmc:jros2`), which runs Fast DDS inside the JVM. The computer that runs path-assistant doesn't need ROS 2 installed.

The GNSS data also streams through Apache Kafka. Debezium turns every new GNSS row in PostgreSQL into an event, and Kafka Streams processes those events live. The stream can be replayed, and it leaves room to grow from one machine to a fleet; see [Why Kafka](#why-kafka).

## How it works

| When | What path-assistant does | Main classes |
|---|---|---|
| A GNSS fix arrives on `/imu/nav_sat_fix` and the machine has moved at least 1 m since the last saved point | Saves the point, and links it to the corridor being recorded. Then it finds the three nearest finished corridors within 60 m and publishes `/corridor_distance`, `/corridor_path` and `/nearby_corridors`. | `GnssCoordinateSubscriber`, `CorridorProximityService`, `CorridorDistanceVisualizer` |
| `start` or `end` arrives on `/corridor_creator` | Opens or closes a corridor. On `end`, it stores the corridor's start, end and mid points; a corridor without any points is deleted. The recording state goes out on `/corridor_ack` five times a second. | `CorridorCreatorSubscriber`, `CorridorService`, `CorridorAckPublisher` |
| A new row lands in the `gnss_coordinate` table | Debezium streams the row through Kafka, and Kafka Streams adds a tile to the machine's trail on `/vehicle_path` for every 6 m driven. | `GnssStreamTopology` |
| path-assistant starts | Registers the Debezium connector with Kafka Connect if it's missing, and publishes the boundary polygons on `/boundries`. | `ConnectorInitializer`, `KafkaConnectService`, `PolygonMaker` |

The distance to a corridor is measured to the closest point on its recorded track, which usually lies between two recorded points. path-assistant doesn't decide which corridor is on the left or the right: `g1_hud_node` in metsakone does that from the machine's live heading.

The trail takes this route, with Kafka Streams running inside path-assistant:

```
ROS 2 ─jros2─► path-assistant ─JPA─► PostgreSQL ─Debezium─► Kafka ─► Kafka Streams ─jros2─► ROS 2
```

## Why Kafka

[Apache Kafka](https://kafka.apache.org/) is an event-streaming platform: a durable, ordered log of events that many applications can write to and read from independently. Here, Debezium watches PostgreSQL's change log and turns every new GNSS row into an event on a Kafka topic, and Kafka Streams processes those events as they arrive.

What this gives the project:

- **Data keeps growing.** A machine works for months, and path-assistant saves a GNSS point for every metre driven, so one vehicle alone collects millions of rows over time.
- **The database shouldn't do replays.** Reading months of history back out of PostgreSQL every time someone looks at a past drive would load the same database the live system depends on, or need separate batch jobs.
- **Low latency, and easy to scale.** Kafka itself adds only milliseconds, so the data reaches its consumers in near real time. Kafka splits a topic into partitions, which can be spread over several servers and read in parallel. With the events keyed by vehicle, each machine's data stays in order, so more machines means more partitions and consumers rather than one bigger database. Today the pipeline serves one vehicle on a single partition.
- **One stream, two speeds.** The driver sees the data in near real time, while a teacher can replay a drive later at their own pace, from the same stream.
- **PostgreSQL stays the source of truth.** Debezium reads PostgreSQL's change log and streams every new row to Kafka, so the app never has to write to two places. New consumers can be added without touching the app, and if Kafka is down, PostgreSQL keeps the changes until Debezium catches up.
- **Replay is built in.** Every consumer keeps track of its own position in the log. To start again from the beginning, reset a consumer's offsets or start a new consumer; the live view keeps its place. Kafka keeps the events for as long as the topic's retention allows: 7 days by default, or forever with `retention.ms` set to `-1`. When the Debezium connector is first registered, it also streams the rows already in the database.
- **Typed data that can evolve.** The events are encoded with Avro, and their schemas are kept in Schema Registry, so the data format can change without breaking existing consumers.

## ROS 2 topics

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/imu/nav_sat_fix` | `sensor_msgs/NavSatFix` | in | GNSS fixes |
| `/corridor_creator` | `std_msgs/String` | in | `start` or `end`, from the corridor button or the command line |
| `/corridor_ack` | `std_msgs/Bool` | out | 5 Hz; `true` while a corridor is being recorded |
| `/corridor_distance` | `visualization_msgs/MarkerArray` | out | a line and a distance label to each nearby corridor |
| `/corridor_path` | `visualization_msgs/MarkerArray` | out | the recorded tracks of the nearby corridors |
| `/nearby_corridors` | `geometry_msgs/PoseArray` | out | the closest point on each nearby corridor, nearest first; empty when none is within 60 m |
| `/vehicle_path` | `visualization_msgs/Marker` | out | the machine's trail, one tile per 6 m |
| `/boundries` | `visualization_msgs/MarkerArray` | out | the boundary polygons, published once at startup |

Everything path-assistant publishes is in the `map` frame.

## What you need

- **JDK 25.** Gradle builds with a Java 25 toolchain and doesn't download one for you. The Gradle wrapper is included.
- **PostgreSQL** with logical replication.
- **Docker with Docker Compose**, for Kafka.
- **A network connection to the ROS 2 computers**; see [ROS 2 networking](#ros-2-networking).

## Setup

### 1. Start Kafka

```bash
cd path-assistant
docker compose up --build
```

This starts ZooKeeper, Kafka, Schema Registry, REST Proxy, Kafka Connect and Kafka UI; see [Ports](#ports). Each time it starts, the Kafka Connect container installs the Debezium PostgreSQL connector from Confluent Hub, so it needs internet access.

### 2. Prepare PostgreSQL

Create a user and the database:

```sql
CREATE ROLE metsadigi WITH SUPERUSER LOGIN PASSWORD 'choose-a-password';
CREATE DATABASE metsadigi OWNER metsadigi;
```

The user needs to be a superuser because Debezium, by default, creates a publication for all tables, and only a superuser can do that.

Then enable logical replication, and let the Kafka Connect container connect to the database:

- In `postgresql.conf`, set `wal_level = logical` and `listen_addresses = '*'`.
- In `pg_hba.conf`, add a line for the Docker network Kafka Connect runs in, for example `host  metsadigi  metsadigi  172.21.0.0/16  md5`. You can find the network's subnet with `docker network inspect path-assistant_default`.

Restart PostgreSQL afterwards.

### 3. Configure path-assistant

[`src/main/resources/application.yaml`](src/main/resources/application.yaml) has two empty username and password pairs. Fill in both with the user from step 2:

| Setting | Used by |
|---|---|
| `spring.datasource.username` and `password` | path-assistant itself, through `localhost:5432` |
| `kafka.connect.connector-config.database.user` and `database.password` | Debezium, from inside Docker through `host.docker.internal:5432` |

For the first pair, you can set the `SPRING_DATASOURCE_USERNAME` and `SPRING_DATASOURCE_PASSWORD` environment variables instead of editing the file.

The `map` frame's origin is set by `DATUM_LAT` and `DATUM_LON` in [`MapProjection.java`](src/main/java/fi/lapinamk/metsadigi/path_assistant/util/MapProjection.java). They must match `datum_lat` and `datum_lon` of `gps_map_odom_tf_node` in [`run.launch.py`](../metsakone/ros2_ws/src/robot/launch/run.launch.py), or the markers won't line up with the machine in RViz.

### 4. Run it

```bash
./gradlew bootRun
```

To run it from a jar instead:

```bash
./gradlew bootJar
java -jar build/libs/path-assistant-0.0.1-SNAPSHOT.jar
```

At startup, path-assistant creates or updates the database tables (Hibernate `ddl-auto: update`). It also registers the Debezium connector `gnss-postgres-source`, retrying while Kafka Connect is still starting, and joins the ROS 2 network.

To run path-assistant in Docker, build the jar first. The [`Dockerfile`](Dockerfile) packages it, and the `ros2_java` service in [`docker-compose.yaml`](docker-compose.yaml) is commented out; uncomment it to run path-assistant with the Kafka stack. That service uses host networking, so DDS discovery works the same as outside Docker.

### 5. Add the vehicle

path-assistant stores every GNSS point for vehicle 1, and nothing is saved until that vehicle exists. Add it after the first start, which creates the tables:

```sql
INSERT INTO vehicle (id, name, make, model, description)
VALUES (1, 'harvester', 'make', 'model', 'the machine path-assistant records');
```

Optionally, add boundary polygons for vehicle 1. path-assistant reads them only at startup, so restart it afterwards:

```sql
INSERT INTO polygon (id, name, color, description)   -- color: "r,g,b,a", each from 0 to 1
VALUES (1, 'Stand 1', '0.12,0.53,0.90,1.0', 'operating area');
INSERT INTO polygon_point (id, polygon_id, sequence, latitude, longitude, altitude) VALUES
  (1, 1, 0, 66.4800, 25.7200, 0), (2, 1, 1, 66.4800, 25.7250, 0),
  (3, 1, 2, 66.4820, 25.7250, 0), (4, 1, 3, 66.4820, 25.7200, 0);
INSERT INTO vehicle_polygon (id, vehicle_id, polygon_id) VALUES (1, 1, 1);
```

## Ports

| Service | Port | Notes |
|---|---|---|
| path-assistant | 8090 | Spring MVC is included, but there are no HTTP endpoints yet |
| Kafka | 9092 | advertised as `127.0.0.1`; set `DOCKER_HOST_IP` if path-assistant runs on a different computer |
| ZooKeeper | 2181 | |
| Schema Registry | 8081 | Avro schemas of the Debezium messages |
| REST Proxy | 8082 | |
| Kafka Connect | 8083 | runs the Debezium connector |
| Kafka UI | 8080 | browse the topics at http://localhost:8080 |

## ROS 2 networking

path-assistant uses Fast DDS, through jros2. It works with the CycloneDDS nodes in metsakone because both speak the same DDS wire protocol.

- **Domain:** 0 by default. You can change it with the `ROS_DOMAIN_ID` environment variable, the JVM property `-Dros.domain.id`, or `jros2.ros.domain.id` in `~/.ihmc/jros2.properties`.
- **Network interfaces:** all of them by default. To restrict DDS to one network, for example on a computer with Wi-Fi, Ethernet and a VPN, list the IP addresses (comma-separated) in `FASTDDS_INTERFACE_WHITELIST`, `-Dfastdds.interface.whitelist`, or `jros2.fastdds.interface.whitelist` in the same file.
- **Discovery** uses multicast. If metsakone's `cyclonedds-config.xml` turns multicast off, list this computer under its `Peers` so the two can find each other.

## Tests

```bash
./gradlew test --tests '*CorridorProximityServiceTest' --tests '*PolylineGeometryTest'   # no database needed
./gradlew build -x test                                                                  # build without the tests
```

A plain `./gradlew test` also runs `PathAssistantApplicationTests`, which starts the whole application and needs PostgreSQL.

## Good to know

- **Vehicle 1 is hard-coded** in `GnssCoordinateSubscriber` and `PolygonMaker`, and it must exist in the database; see [setup step 5](#5-add-the-vehicle).
- **Nothing updates while the machine stands still.** Points are only saved, and distances only recomputed, after 1 m of movement.
- **Start RViz before path-assistant.** RViz's marker displays don't keep any history. The boundaries are sent once at startup, each trail tile once, and the corridor tracks only when the set of nearby corridors changes, so a display opened later misses them.
- **The Schema Registry URL is set in two places**: in `application.yaml`, and hard-coded in `GnssStreamTopology` (`http://localhost:8081`). If you move Schema Registry, change both.
- **`/chatter`:** `ROS2TestSubscriberService` prints every `std_msgs/String` on `/chatter`. It's a leftover connectivity test.

## Code layout

```
src/main/java/fi/lapinamk/metsadigi/path_assistant/
├── ros2_dds/     ROS 2 subscribers: GNSS, corridor commands, the /chatter test
├── service/      corridors, the nearest-corridor search, RViz markers, boundaries,
│                 Kafka Streams and the Kafka Connect client
├── entity/       JPA entities: gnss_coordinate, corridor, vehicle, polygon,
│                 polygon_point, vehicle_polygon
├── repository/   Spring Data repositories
├── config/       Kafka Streams and Kafka Connect configuration
├── init/         registers the Debezium connector at startup
└── util/         map projection (UTM), distances and polyline geometry
src/main/java/sbg_driver/msg/dds/   jros2 message classes for the SBG driver's /sbg/ekf_nav,
                                    an alternative GNSS input that isn't used at the moment
```
