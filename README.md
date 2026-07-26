# sparus2_buoy_gnss

ROS Noetic package for the GNSS receiver on the **Sparus2 towed surface buoy**.

This package provides:

* A standalone TCP NMEA diagnostic script
* A ROS driver node that publishes an **isolated** `sensor_msgs/NavSatFix` topic

It does **not** publish to `/sparus2/navigator/gps` and does **not** include a GPS selector yet.

## GPS endpoint

| Item | Value |
|------|--------|
| IP address | `192.168.1.200` |
| TCP port | `1000` |
| Protocol | TCP stream of NMEA sentences |

## Package layout

```text
sparus2_buoy_gnss/
├── CMakeLists.txt
├── package.xml
├── setup.py
├── README.md
├── scripts/
│   ├── buoy_gnss_node.py
│   └── gps_nmea_tcp_diag.py
├── src/sparus2_buoy_gnss/
│   ├── __init__.py
│   └── nmea.py
├── launch/
│   └── buoy_gnss.launch
└── test/
    └── test_nmea_parser.py
```

## Verified TCP status

Earlier operator-console diagnostics confirmed:

* Ethernet / TCP port `1000` reachable
* Valid multi-GNSS NMEA sentences received (`GN`/`GP`/`GL`/`GA`/`GB`)
* NMEA checksums valid
* Indoor tests may report `STATUS_NO_FIX` until the receiver has sky view

## Diagnostic script

```bash
# From this package (or via rosrun after build)
python3 scripts/gps_nmea_tcp_diag.py --duration 10
python3 scripts/gps_nmea_tcp_diag.py --max-sentences 50
rosrun sparus2_buoy_gnss gps_nmea_tcp_diag.py --duration 10
```

Prints raw NMEA lines and concise `[POS]` / `[SAT]` summaries. Stdlib only.

## ROS driver

Node name: `buoy_gnss`  
Default topic: `/sparus2/buoy_gnss/nav_sat_fix` (`sensor_msgs/NavSatFix`)  
Advertised in code as `~nav_sat_fix` (required in rospy so the topic is private to the node).  
Default frame: `sparus2/buoy_gnss`

### Private parameters

| Param | Default | Meaning |
|-------|---------|---------|
| `~host` | `192.168.1.200` | TCP host |
| `~port` | `1000` | TCP port |
| `~frame_id` | `sparus2/buoy_gnss` | `NavSatFix` frame |
| `~connect_timeout` | `3.0` | TCP connect timeout (s) |
| `~socket_timeout` | `2.0` | Socket read timeout (s) |
| `~reconnect_delay` | `2.0` | Delay between reconnects (s) |
| `~publish_no_fix` | `true` | Publish `STATUS_NO_FIX` when no fix |

### Covariance policy

1. Prefer GST lat/lon/alt stdev → diagonal variances (`COVARIANCE_TYPE_DIAGONAL_KNOWN`)
2. Else HDOP approximation `sigma = HDOP * 1.5` m (same scale as onboard `nmea_gps`) → `COVARIANCE_TYPE_APPROXIMATED`
3. Else `COVARIANCE_TYPE_UNKNOWN`

Invalid / no-fix positions use NaN lat/lon/alt (not `0,0`) with `STATUS_NO_FIX`.

### Launch

```bash
source /home/user/proj/new_env/catkin_test_ws/devel/setup.bash
export ROS_MASTER_URI=http://192.168.1.71:11311
export ROS_IP=192.168.1.2

roslaunch sparus2_buoy_gnss buoy_gnss.launch
```

Optional args: `robot_name`, `host`, `port`, `frame_id`, timeouts, `publish_no_fix`.

There is **no** remap to `/navigator/gps`.

### Verify

```bash
rostopic info /sparus2/buoy_gnss/nav_sat_fix
rostopic echo -n 3 /sparus2/buoy_gnss/nav_sat_fix
rosnode info /sparus2/buoy_gnss
rostopic info /sparus2/navigator/gps   # must NOT list buoy_gnss as publisher
```

## Unit tests

```bash
python3 -m unittest discover -s test -v
# or after catkin_make with testing enabled:
# catkin_make run_tests_sparus2_buoy_gnss
```

## Isolated build workspace

Do **not** build in `/home/user/catkin_ws`. Use:

```bash
mkdir -p /home/user/proj/new_env/catkin_test_ws/src
ln -sfn /home/user/proj/new_env/sparus2_buoy_gnss \
  /home/user/proj/new_env/catkin_test_ws/src/sparus2_buoy_gnss
cd /home/user/proj/new_env/catkin_test_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## Planned work (not in this package yet)

* GPS source selector in front of `/sparus2/navigator/gps`
* Onboard GPS as primary, buoy GNSS as timeout/hysteresis fallback
* Reminder: buoy position is offset from the submerged vehicle by the tether

## Vehicle install (later)

```bash
# On the vehicle
cd ~/catkin_ws/src
# copy or clone sparus2_buoy_gnss here
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make --pkg sparus2_buoy_gnss
# or: catkin build sparus2_buoy_gnss
source devel/setup.bash
roslaunch sparus2_buoy_gnss buoy_gnss.launch
```
