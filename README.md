# jetson_SONARWS (ROS 2 workspace)

This repository is a **ROS 2 (Humble)** workspace. Documentation below covers **only the `src/` packages** (the large `.83p` files in `src/` are sample data and are intentionally not documented here).

## Packages (under `src/`)

### `nav_interfaces`
ROS 2 interface package (messages/services/actions) used by navigation and networking components.

- **Provides**: `msg/`, `srv/`, and `action/` definitions (no runtime node, no parameters).

### `message_bridge`
TCP bridge to a sonar head. It sends a **Model 837 Switch Data Command** and receives **reply packet(s)**, publishes:
- Per-packet data as `message_bridge/msg/SonarPacket`
- Aggregated scan as `message_bridge/msg/SonarEcho`

**Node**
- **Executable**: `sonar_bridge_node`
- **Node name**: `sonar_bridge`

**Topics**
- **Subscribes**:
  - `sonar/enable` (`std_msgs/Bool`): start/stop streaming
- **Publishes** (configurable):
  - `sonar/packet` (`message_bridge/msg/SonarPacket`)
  - `sonar/echo` (`message_bridge/msg/SonarEcho`)

**Parameters**
| Name | Type | Default | Notes |
|---|---:|---:|---|
| `sonar_ip` | string | `192.168.81.78` | Sonar TCP endpoint |
| `sonar_port` | int | `4040` | Sonar TCP port |
| `data_points` | int | `8` | Valid: `8` or `16` |
| `packets` | int | `8` | Typical: `8` (IUX) or `16` (IVX) |
| `frequency` | int | `86` | Sonar frequency selector |
| `absorption` | int | `10` | Sonar absorption setting |
| `range` | int | `5` | Sonar range setting |
| `start_gain` | int | `10` | Sonar start gain |
| `pulse_length10us` | int | `12` | Pulse length in 10µs units |
| `packet_interval_ms` | int | `120` | Delay between consecutive packet requests |
| `scan_timeout_ms` | int | `2000` | Timeout waiting for late packets in a scan |
| `auto_start` | bool | `true` | Start streaming automatically at node startup |
| `start_delay_sec` | int | `0` | Delay before auto-start (if enabled) |
| `publish_packet_topic` | string | `sonar/packet` | Output topic for `SonarPacket` |
| `publish_echo_topic` | string | `sonar/echo` | Output topic for `SonarEcho` |
| `save_raw` | bool | `true` | Saves raw packet buffers and assembled scans |
| `save_dir` | string | `progressive` | Output directory for saved `.bin` files |

### `sonar_83p_reader`
End-to-end sonar processing pipeline: reads Model 83P sonar data, converts it to `LaserScan`, detects and tracks obstacles, and publishes ROS visualization and obstacle messages.

**Launch**
- `launch/sonar_pipeline.launch`:
  - Starts `sonar_83p_live` (TCP reader → `LaserScan` + visualization)
  - Starts `obj_sonar_83p` (obstacle clustering / tracking → obstacle outputs)
  - Includes `ugv_net_bridge/launch/ugv_net_bridge.launch.py` to forward obstacles/NAV over UDP

**Node: `sonar_83p_live` (`src/sonar_83p_live.cpp`)**
- **Transport / decoding**
  - Opens a TCP server socket on port **4040**, accepts one sonar client (`accept()`).
  - For each ping:
    - Reads a **256‑byte 83P header**.
    - Extracts:
      - `num_beams` (beam count)
      - `range_max` (acoustic range, meters)
      - `sector_size` (sector width, degrees)
      - `intensity_enabled` flag
      - `range_resolution_mm` (range step, mm)
    - Reads `num_beams` range samples (and, if enabled, `num_beams` intensity samples).
- **Publishes**
  - `sonar_scan` (`sensor_msgs/LaserScan`)
    - `frame_id`: `sonar_frame`
    - `angle_min` / `angle_max`: ±60° (\(\pm \pi/3\))
    - `angle_increment`: derived from `num_beams`
    - `range_min`: `0.2`
    - `range_max`: from the header
    - `ranges[i]`: `range_raw[i] * range_resolution_mm / 1000.0`
    - `intensities[i]`: raw intensity (0 if intensity is disabled)
  - `sonar_lines` (`visualization_msgs/Marker`, `LINE_LIST`)
    - Short line segments between adjacent beams for close targets; gaps are filtered by a small angular-span heuristic.
  - `sonar_static_markers` (`visualization_msgs/MarkerArray`)
    - Fixed **FOV outline** (±60°) and multiple **range rings + text labels** (e.g. 5m, 10m, …, 50m) for RViz.

**Node: `obj_sonar_83p` (`src/obj_sonar_83p.cpp`)**
- **Input**
  - Subscribes to `/sonar_scan` (`sensor_msgs/LaserScan`) produced by `sonar_83p_live`.
- **Processing pipeline**
  - **Spatial clustering (per scan)**:
    - Walks the `LaserScan` ranges and intensities.
    - Forms a cluster (candidate obstacle) when:
      - Range is within `[range_min, range_max]`, and
      - Intensity is above a fixed threshold (e.g. `> 20.0`).
    - For each cluster:
      - Computes centroid in Cartesian coordinates (x, y).
      - Estimates radius based on cluster size.
      - Computes average intensity and confidence.
  - **Temporal filtering / tracking**:
    - Maintains a list of **persistent obstacles**.
    - On each scan:
      - Matches current clusters to existing obstacles within a distance gate (~0.6 m).
      - Uses a weighted exponential filter to smooth position and radius.
      - Updates intensity and confidence; decays confidence over time.
      - Removes obstacles whose confidence falls below a threshold.
  - **Velocity and kinematic checks**:
    - For obstacles with previous position, estimates radial **velocity** from position change over a fixed \(\Delta t\).
    - Rejects candidates whose apparent motion is inconsistent with their spatial extent (spurious hits).
- **Outputs**
  - `/sonar_obstacles` (`visualization_msgs/MarkerArray`)
    - 3‑D spheres at obstacle positions.
    - Radius encodes obstacle size; alpha encodes confidence.
  - `/sonar_obstacle_tracks` (`std_msgs/Float32MultiArray`)
    - Flattened array: for each confident obstacle, `(range, bearing)` in pairs.
  - `/sonar_obstacles_array` (`message_bridge/msg/SonarObstacles`)
    - Normalized obstacle list for downstream consumers (including `ugv_net_bridge`):
      - `range_max_m`, `fov_rad`, `beam_count`, `range_bins`, `data_points_mode`
      - For each obstacle:
        - `id`, `range_m`, `bearing_rad`, `x_m`, `y_m`
        - `range_extent_m`, `bearing_extent_rad`
        - `peak_intensity`, `confidence`, `velocity_mps`, `heading_rad`

**Parameters**
- `sonar_83p_live` and `obj_sonar_83p` use **fixed topic names and internal constants** (no ROS parameters are currently declared for these nodes).

### `ugv_net_bridge`
ROS 2 node that loads one or more **bridge “service plugins”** (via `pluginlib`) to exchange messages over UDP with an external system (GIS/MPS). Plugins are configured through ROS parameters.

**Launch**
- `launch/ugv_net_bridge.launch.py` starts:
  - **Executable**: `ugv_net_bridge_node`
  - **Node name**: `ugv_net_bridge_node`
  - **Parameter file**: `param/ugv_net_bridge_params.yaml`

**Node parameter**
| Name | Type | Default | Notes |
|---|---:|---:|---|
| `plugin_classes` | string[] | `["ugv_net_bridge::RteRxServicePlugin","ugv_net_bridge::NavTxServicePlugin"]` | Which plugins to load/start |

**Plugin: `ugv_net_bridge::RteRxServicePlugin` (RTE receiver)**
- **Publishes**:
  - `mps/rte_summary` (`std_msgs/String`)
  - `mps/waypoints` (`nav_interfaces/msg/Goals`)
- **Parameters**:
  - `rte.bind_ip` (string, default `0.0.0.0`)
  - `rte.bind_port` (int, default `4500`)
  - `rte.accept_ip` (string, default `192.168.2.12`) — source filter
  - `rte.accept_port` (int, default `0`) — source port filter (0 = any)
  - `rte.enable_encryption` (bool, default `false`)

**Plugin: `ugv_net_bridge::NavTxServicePlugin` (NAV sender)**
- **Subscribes**:
  - `nav.odom_topic` (`nav_msgs/Odometry`, QoS: SensorData)
  - `terrain/depth_under_vehicle_m` (`std_msgs/Float64`)
  - `terrain/clearance_m` (`std_msgs/Float64`)
  - `terrain/clearance_safe_m` (`std_msgs/Float64`)
  - `terrain/clearance_ahead_m` (`std_msgs/Float64`)
- **Parameters**:
  - `nav.local_ip` (string, default `192.168.2.16`)
  - `nav.gis_ip` (string, default `192.168.2.12`)
  - `nav.gis_port` (int, default `4501`)
  - `nav.odom_topic` (string, default `/eca_a9/odometry`)
  - `nav.target_frame` (string, default `world`) — TF transform target
  - `nav.min_publish_period_ms` (int, default `0`) — throttle; `0` = send every message
  - `nav.utm_zone` (int, default `43`)
  - `nav.utm_north` (bool, default `true`)
  - `nav.enable_encryption` (bool, default `true`) — drops packets until handshake completes

**Plugin: `ugv_net_bridge::SonarTxServicePlugin` (SON sender)**
- **Subscribes**:
  - `son.topic` (`message_bridge/msg/SonarObstacles`, QoS: SensorData)
- **Parameters**:
  - `son.topic` (string, default `sonar/obstacles`)
  - `son.local_ip` (string, default empty) — optional bind address
  - `son.server_ip` (string, default `192.168.2.12`)
  - `son.server_port` (int, default `4510`)
  - `son.min_publish_period_ms` (int, default `0`)
  - `son.enable_encryption` (bool, default `false`) — drops packets until handshake completes

## Build (workspace)

From the workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build 
source install/setup.bash
```

## Run (common)

- Start the sonar pipeline (reader + obstacle detector + net bridge):

```bash
ros2 launch sonar_83p_reader sonar_pipeline.launch
```

- Start only the network bridge (uses `ugv_net_bridge/param/ugv_net_bridge_params.yaml`):

```bash
ros2 launch ugv_net_bridge ugv_net_bridge.launch.py
```


