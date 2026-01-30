# ugv_net_comm

**ROS 2 package providing lightweight UDP networking utilities and two nodes:**

- **RTE receiver (MPS side):** receives and parses Route messages from GIS  
- **NAV sender (MPS side):** subscribes to Odometry and sends a 256-byte NAV telemetry message per ICD  

This package is designed to be modular, with reusable headers for message formats, serialization/deserialization, and a small UDP socket wrapper.

---

## Features

### UDP socket wrapper with:
- `bind/connect`, `send`, `recv_from`
- `SO_REUSEADDR/REUSEPORT`, `CLOEXEC`
- `recv` timeout support (non-blocking shutdown)

### RTE message:
- Big-endian serialization/deserialization  
- Variable-length payload with waypoints  

### NAV message:
- Exactly 256 bytes, big-endian, IEEE-754 floats/doubles  
- ENU-to-NED mapping for velocities and heave  

### ROS 2 nodes:
- **`rte_receiver_node`**: UDP listener that parses and logs Route messages  
- **`nav_sender_node`**: subscribes to `nav_msgs/Odometry` and sends NAV datagrams  

---

## Directory Layout

.
├── CMakeLists.txt
├── include
│   └── ugv_net_comm
│       ├── nav_message.hpp          # NAV struct (ICD)
│       ├── nav_serializer.hpp       # NAV -> 256B buffer (big-endian)
│       ├── rte_deserializer.hpp     # Buffer -> Route (big-endian)
│       ├── rte_message.hpp          # Route, Waypoint structs
│       ├── rte_receiver.hpp         # Threaded UDP receiver wrapper for Route
│       └── udp_socket.hpp           # Minimal UDP socket RAII wrapper
├── package.xml
└── src
    ├── mps_nav_sender_node.cpp      # NAV sender node (subscribes Odometry)
    └── mps_rte_receiver_node.cpp    # RTE receiver node

# Build and Run Instructions for `ugv_net_comm`

## Build

**Prerequisites:** ROS 2 (`rclcpp`), `std_msgs`, `nav_msgs`, `tf2`, `tf2_geometry_msgs`, `colcon`, `ament_cmake`.

From your workspace root:

```bash
rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash
```

#### Run
##### RTE receiver (listens for Route datagrams):

```bash
ros2 run ugv_net_comm rte_receiver_node --ros-args -p bind_ip:=0.0.0.0 -p bind_port:=4500
```

##### NAV sender (subscribes to Odometry and sends NAV):

```bash
ros2 run ugv_net_comm nav_sender_node --ros-args -p local_ip:=0.0.0.0 -p local_port:=4000 -p gis_ip:=192.168.2.20 -p gis_port:=4000 -p odom_topic:=/odom -p min_publish_period_ms:=0
```

If you don’t have Odometry yet, publish a dummy:
- ros2 topic pub /odom nav_msgs/msg/Odometry "{}"

# ugv_net_comm

Lightweight ROS 2 package that provides UDP networking helpers and two nodes
for exchanging Route (RTE) and Navigation (NAV) messages with a GIS server.

**Developer:** Stephen Billigraham (stephen@mgtechsoft.com)

Features
--------
- Minimal UDP socket wrapper (`UdpSocket`) with bind/connect, send, recv,
    non-blocking shutdown and small portability helpers (CLOEXEC, SO_REUSEADDR).
- RTE support: big-endian deserialization of route fragments and reassembly.
- NAV support: 256-byte fixed telemetry packet serialization (big-endian,
    IEEE-754 floats/doubles).
- Two example nodes:
    - `rte_receiver_node`: listens for RTE route fragments, reassembles routes
        and publishes waypoints.
    - `nav_sender_node`: subscribes to `nav_msgs/msg/Odometry` and sends NAV
        telemetry packets to GIS.

Repository layout (important files)
----------------------------------
```
ugv_net_comm/
├─ CMakeLists.txt
├─ package.xml
├─ include/ugv_net_comm/
│  ├─ nav_message.hpp        # NAV struct (ICD)
│  ├─ nav_serializer.hpp     # NAV -> 256B big-endian buffer
│  ├─ rte_message.hpp        # Route, Waypoint structs
│  ├─ rte_deserializer.hpp   # Buffer -> Route (big-endian)
│  ├─ rte_receiver.hpp       # Threaded UDP receiver + reassembly
│  └─ udp_socket.hpp         # Lightweight UDP socket wrapper
└─ src/
     ├─ mps_nav_sender_node.cpp
     └─ mps_rte_receiver_node.cpp
```

Build
-----
Prerequisites: ROS 2 Humble toolchain, `colcon`, and dependencies declared in
`package.xml`.

From your workspace root:

```bash
# clean optional
rm -rf build/ install/ log/
colcon build --symlink-install --packages-select ugv_net_comm
source install/setup.bash
```

Run
---
RTE receiver (listens for route fragments):

```bash
ros2 run ugv_net_comm mps_rte_receiver_node --ros-args \
    -p bind_ip:=0.0.0.0 -p bind_port:=4500 \
    -p remote_ip:=192.168.2.11 -p remote_port:=4500
```

NAV sender (subscribes to odometry and transmits NAV packets):

```bash
ros2 run ugv_net_comm mps_nav_sender_node --ros-args \
    -p local_ip:=0.0.0.0 -p local_port:=0 \
    -p gis_ip:=192.168.2.11 -p gis_port:=4501 \
    -p odom_topic:=/odometry/gps_utm -p min_publish_period_ms:=0
```

If you need a quick odometry publisher for testing:

```bash
ros2 topic pub --once /odometry/gps_utm nav_msgs/msg/Odometry "{}"
```

Parameters
----------

RTE receiver (`mps_rte_receiver_node`):

| Parameter   | Type   | Default   | Description                                 |
|-------------|--------|-----------|---------------------------------------------|
| bind_ip     | string | `0.0.0.0` | IP address to bind the receiver.            |
| bind_port   | int    | `4500`    | Port to bind the receiver.                  |
| remote_ip   | string | `""`     | Optional remote IP filter (empty = any).    |
| remote_port | int    | `0`       | Optional remote port filter (0 = any).      |

NAV sender (`mps_nav_sender_node`):

| Parameter               | Type    | Default           | Description                                              |
|-------------------------|---------|-------------------|----------------------------------------------------------|
| local_ip                | string  | `"0.0.0.0"`      | Local IP address to bind (use empty or 0 for ephemeral). |
| local_port              | int     | `0`               | Local port to bind when specified (0 = ephemeral).       |
| gis_ip                  | string  | `"192.168.2.11"` | GIS server IP to send NAV packets to.                    |
| gis_port                | int     | `4501`            | GIS server UDP port.                                     |
| odom_topic              | string  | `/odometry/gps_utm` | Odometry topic to subscribe to.                        |
| min_publish_period_ms   | int     | `0`               | Throttle NAV sends; 0 = send on every odom.             |
| use_fixed_geodetic      | bool    | `false`           | Use fixed lat/lon/alt values instead of converting UTM.  |
| fixed_lat_deg           | float   | `0.0`             | Fixed latitude (used when `use_fixed_geodetic=true`).    |
| fixed_lon_deg           | float   | `0.0`             | Fixed longitude (used when `use_fixed_geodetic=true`).   |
| fixed_alt_m             | float   | `0.0`             | Fixed altitude (used when `use_fixed_geodetic=true`).    |

ICD summary (brief)
-------------------

RTE (Route reply) — fragment format (big-endian):

- Header fields (first 40 bytes): ASCII `R`,`T`,`E`, version (u8), total_len
    (u16), message_type (u8 = 0x02), flags (u8), sequence (u32), epoch_seconds
    (u32), epoch_millis_residual (u32), source_ipv4 (4B, network order),
    source_port (u16), dest_ipv4 (4B, network order), dest_port (u16),
    route_id (u16), reserved/fragmentation bytes (bytes 34..38 include
    fragment_index and fragment_count).

- Waypoint count: uint16 at bytes 39..40 (big-endian) — NOTE: older
    representations used a single byte; code supports the uint16 format.

- Each waypoint (23 bytes):
    - `serial_no` (u16)
    - `mission_type` (u8)
    - `waypoint_tag` (u8)
    - `latitude_deg` (double, 8 bytes, IEEE-754 big-endian)
    - `longitude_deg` (double, 8 bytes, IEEE-754 big-endian)
    - `running_depth_m` (u16)
    - `speed_mps` (u8)

NAV (Telemetry) — fixed 256 bytes (big-endian):

- Fixed-length packet with header, timestamps, attitude, velocities, geodetic
    coordinates and quality metrics. See `include/ugv_net_comm/nav_message.hpp`
    and `nav_serializer.hpp` for exact offsets.

Frame conventions (NAV)
----------------------
- Incoming ROS Odometry assumed in ENU (X=East, Y=North, Z=Up).
- NAV packet uses NED velocities and down-positive heave:
    - N = +Y_enu, E = +X_enu, D = -Z_enu
    - heave = -Z_enu

Notes and troubleshooting
-------------------------
- Binding to a specific IP requires the address to be configured on the host
    (otherwise bind() fails). Use `0.0.0.0` to listen on all interfaces.
- UDP `connect()` only sets a default remote; delivery failures are not
    guaranteed to be reported immediately.
- Use `tcpdump -n -i <iface> udp port <port>` or `nc -ul <port>` on the GIS
    host to verify packets are received.

API overview (headers)
----------------------
- `udp_socket.hpp`: `UdpSocket` — try_bind, try_connect_remote, send,
    recv_from, recv_with_timeout, local_address(), remote_address().
- `rte_message.hpp` / `rte_deserializer.hpp`: Route/Waypoint structs and the
    deserializer that parses fragments and supports reassembly.
- `nav_message.hpp` / `nav_serializer.hpp`: NavMessage and serializer that
    produces a 256-byte NAV packet.

Extensibility
-------------

The headers and serializers are intentionally lightweight and can be split
into a separate library package if you want to reuse them without the
example nodes.

License
-------
Specify a license (e.g. BSD-3-Clause or Apache-2.0) in `package.xml` and
include a `LICENSE` file in this repository.
