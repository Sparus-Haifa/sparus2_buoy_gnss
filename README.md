# sparus2_buoy_gnss

GNSS support for the **Sparus2 towed surface buoy**.

This repository collects tools and (later) ROS integration for the GNSS receiver mounted on the buoy that is towed by the Sparus2 AUV.

## GPS endpoint

| Item | Value |
|------|--------|
| IP address | `192.168.10.200` |
| TCP port | `1000` |
| Protocol | TCP stream of NMEA sentences |

The buoy GNSS module exposes a continuous NMEA feed over Ethernet/TCP (not the vehicle’s onboard serial GPS).

## Verified status (operator console, indoor test)

From diagnostics against `192.168.10.200:1000`:

* Ethernet communication works (host on `192.168.10.0/24` can reach the module)
* TCP port `1000` is reachable
* Valid NMEA sentences are received (`GGA`, `RMC`, `GSA`, `GSV`, `VTG`, `GLL`, multi-constellation talkers such as `GN`/`GP`/`GL`/`GA`/`GB`)
* NMEA checksums were valid for the captured sample
* The indoor test had **no GNSS position fix** (RMC status `V`, GGA quality `0`, empty lat/lon/UTC)

A clear sky view is expected before a valid fix appears.

## Diagnostic script

Standalone Python 3 client (standard library only):

```text
gps_nmea_tcp_diag.py
```

It connects to the buoy TCP NMEA endpoint, handles reconnects and partial lines, and prints:

* Each raw NMEA sentence (`RAW: ...`)
* A concise parsed summary on position updates (`[POS] ...`) and satellite updates (`[SAT] ...`)
* Checksum warnings when a sentence fails validation
* Session totals on exit

### How to run

From this directory:

```bash
python3 gps_nmea_tcp_diag.py
```

Stop with `Ctrl+C`, or use a time / sentence limit:

```bash
# Run for 10 seconds
python3 gps_nmea_tcp_diag.py --duration 10

# Capture about 50 NMEA sentences then exit
python3 gps_nmea_tcp_diag.py --max-sentences 50

# Combine limits and tighten timeouts
python3 gps_nmea_tcp_diag.py --duration 15 --max-sentences 100 \
  --connect-timeout 3 --read-timeout 5
```

Optional arguments include `--host`, `--port`, `--connect-timeout`, `--read-timeout`, and `--reconnect-delay`.

## ROS status

This repository does **not** yet contain a ROS package or node.

There is no `package.xml`, `CMakeLists.txt`, launch file, or COLA2 integration here yet. The diagnostic script is intentionally standalone so the buoy link can be validated without touching the vehicle stack.

## Planned work

* ROS node that reads the buoy TCP NMEA stream and publishes COLA2-compatible GPS topics (e.g. `sensor_msgs/NavSatFix` and optionally a richer raw/NMEA message)
* Keep the buoy feed on its own observable topic(s), separate from the vehicle onboard GPS
* GPS **source selection** in front of the navigator input (`/<robot>/navigator/gps`):
  * Prefer onboard vehicle GPS when valid
  * Fall back to buoy GNSS when onboard GPS is stale/unavailable
  * Use timeout + hysteresis (no rapid switching, no position averaging by default)
  * Publish which source is currently selected
* Reminder: buoy position is offset from the submerged vehicle by the tether length/geometry; treat buoy GNSS as a surface fallback, not as a perfect vehicle-body position
