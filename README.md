# sparus2_buoy_gnss

ROS Noetic package for the GNSS receiver on the **Sparus2 towed surface buoy**.

Provides:

* TCP NMEA diagnostic script
* Buoy GNSS ROS driver (`buoy_gnss`)
* GPS source selector (`gps_selector`) for **test / future** integration

**Warning:** buoy GNSS reports the **surface buoy** position. That may differ from the submerged AUV by the tether length/geometry. The selector republishes buoy fixes **as-is** (no tether transform, no averaging).

## GPS endpoint

| Item | Value |
|------|--------|
| IP | `192.168.1.90` (RP2350 modem bridge, ALICE LAN) |
| Port | `5002` |
| Protocol | TCP NMEA (u-blox M9N, 1 Hz, GN talker; GGA/RMC/GSA/GSV/GLL/VTG) |

The bridge serves **one client at a time** on 5002: a new connection replaces the previous one. Run only `buoy_gnss`; stop it before using `gps_nmea_tcp_diag.py` or u-center. GPS health: `GPS` on the bridge control port 5001. Old endpoint (pre-2026-12 buoy): 192.168.1.200:1000.

## Topics — buoy driver (`buoy_gnss`)

| Topic | Type | Notes |
|-------|------|-------|
| `/sparus2/buoy_gnss/nav_sat_fix` | `sensor_msgs/NavSatFix` | One coherent publish per **GGA** epoch |
| `/sparus2/buoy_gnss/data` | `nmea_gps/GPSData` | Rich data, same message type as onboard `/nmea_gps/data` |

Does **not** publish to `/sparus2/navigator/gps`.

### `nmea_gps/GPSData` field mapping

| Field | Source | Notes |
|-------|--------|-------|
| `header` | ROS | `frame_id` = `sparus2/buoy_gnss` |
| `time_utc` | GGA/RMC/GST | NMEA time string |
| `latitude` / `longitude` | GGA (prefer) | `0.0` when no fix (onboard convention) |
| `fix_quality` | GGA | NMEA quality 0–5 |
| `number_of_satellites` | GGA | Satellites **used** |
| `hdop` | GGA / GSA | Latest |
| `altitude` / `geoidal_separation` | GGA | Orthometric alt + separation |
| `heading` | HDT if present, else RMC COG | COG is not true heading |
| `latitude_stdev` / `longitude_stdev` / `altitude_stdev` | GST | Else `0.0` |
| `raw_gpgga` / `raw_gphdt` / `raw_gpgst` | raw sentences | Multi-talker (`$GN…`) stored as received |

**Not in `GPSData` (cannot publish):** PDOP, VDOP, satellites in view, speed, calendar date. Parsed internally for diagnostics/tests only.

`NavSatFix` uses NaN lat/lon when no fix (not `0,0`). Covariance: GST → diagonal known; else HDOP×1.5 m → approximated; else unknown.

## Topics — selector (`gps_selector`)

| Topic | Type | Phase 3 test default |
|-------|------|------------------|
| output | `sensor_msgs/NavSatFix` | `/sparus2/gps_selector/test_output` |
| selected source (latched) | `std_msgs/String` | `/sparus2/gps_selector/selected_source` |
| status (optional) | `std_msgs/String` | `/sparus2/gps_selector/status` |

### Selected source values

* `ONBOARD` — vehicle GPS preferred
* `BUOY_FALLBACK` — buoy used after onboard grace
* `NO_VALID_SOURCE` — neither valid (optional `STATUS_NO_FIX` output; no stale replay)

### Default timing / thresholds

| Param | Default |
|-------|---------|
| `message_timeout` | `3.0` s |
| `onboard_invalid_grace` | `2.0` s |
| `switch_back_stable_time` | `10.0` s |
| `max_horizontal_variance` | `10.0` m² |
| `publish_no_fix` | `true` |

Valid fix requires: `status >= STATUS_FIX`, finite legal lat/lon, live (not latched-only) fresh data, and if covariance is known, `max(cov[0], cov[4]) <= max_horizontal_variance`. Unknown covariance does **not** auto-reject.

### Test wiring vs future production

**Phase 3 test (current launch):**

```text
onboard input: /sparus2/navigator/gps          # live remapped onboard stream
buoy input:    /sparus2/buoy_gnss/nav_sat_fix
output:        /sparus2/gps_selector/test_output   # NOT navigator
```

**Future production (not activated):**

```text
onboard input: /sparus2/nmea_gps/nav_sat_fix
buoy input:    /sparus2/buoy_gnss/nav_sat_fix
output:        /sparus2/navigator/gps
```

## Launch

```bash
# Overlay nmea_gps messages from the operator/vehicle devel space, then this ws
source /opt/ros/noetic/setup.bash
source /home/user/catkin_ws/devel/setup.bash
source /home/user/proj/new_env/catkin_test_ws/devel/setup.bash
export ROS_MASTER_URI=http://192.168.1.71:11311
export ROS_IP=192.168.1.2

# Buoy driver only
roslaunch sparus2_buoy_gnss buoy_gnss.launch

# Selector test (does not start a second buoy driver by default)
roslaunch sparus2_buoy_gnss gps_selector_test.launch
# If buoy is not already running:
roslaunch sparus2_buoy_gnss gps_selector_test.launch launch_buoy:=true
```

## Build (isolated workspace)

Do **not** build in `/home/user/catkin_ws`.

```bash
mkdir -p /home/user/proj/new_env/catkin_test_ws/src
ln -sfn /home/user/proj/new_env/sparus2_buoy_gnss \
  /home/user/proj/new_env/catkin_test_ws/src/sparus2_buoy_gnss
cd /home/user/proj/new_env/catkin_test_ws
source /opt/ros/noetic/setup.bash
source /home/user/catkin_ws/devel/setup.bash   # provides nmea_gps/GPSData
catkin_make
```

## Tests

```bash
python3 -m py_compile scripts/*.py src/sparus2_buoy_gnss/*.py test/*.py
python3 -m unittest discover -s test -v
```

## Diagnostic script

```bash
rosrun sparus2_buoy_gnss gps_nmea_tcp_diag.py --duration 10
```

## Package layout

```text
sparus2_buoy_gnss/
├── CMakeLists.txt
├── package.xml
├── setup.py
├── README.md
├── scripts/
│   ├── buoy_gnss_node.py
│   ├── gps_selector_node.py
│   └── gps_nmea_tcp_diag.py
├── src/sparus2_buoy_gnss/
│   ├── nmea.py
│   └── gps_selector.py
├── launch/
│   ├── buoy_gnss.launch
│   └── gps_selector_test.launch
└── test/
    ├── test_nmea_parser.py
    └── test_gps_selector.py
```
