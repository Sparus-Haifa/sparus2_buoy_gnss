"""Stdlib NMEA helpers for the Sparus2 buoy GNSS driver.

Supports multi-GNSS talkers (GN/GP/GL/GA/GB/...). Parses GGA, RMC, GSA, GST.
No ROS dependency.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Dict, List, Optional, Tuple


# sensor_msgs/NavSatStatus values
STATUS_NO_FIX = -1
STATUS_FIX = 0
STATUS_SBAS_FIX = 1
STATUS_GBAS_FIX = 2

# sensor_msgs/NavSatFix covariance type values
COVARIANCE_TYPE_UNKNOWN = 0
COVARIANCE_TYPE_APPROXIMATED = 1
COVARIANCE_TYPE_DIAGONAL_KNOWN = 2
COVARIANCE_TYPE_KNOWN = 3

# Match common NMEA NavSat drivers: horizontal sigma ~= HDOP * 1.5 m
HDOP_TO_METERS = 1.5


def nmea_checksum_ok(sentence: str) -> Tuple[bool, Optional[str], Optional[str]]:
    """Return (ok, calculated_hex, given_hex)."""
    if not sentence.startswith("$") or "*" not in sentence:
        return False, None, None
    body, csum = sentence[1:].rsplit("*", 1)
    if len(csum) < 2:
        return False, None, None
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    calc_hex = f"{calc:02X}"
    given = csum[:2].upper()
    try:
        int(given, 16)
    except ValueError:
        return False, calc_hex, given
    return calc_hex == given, calc_hex, given


def dm_to_deg(dm: str, hemi: str) -> Optional[float]:
    """Convert NMEA ddmm.mmmm + hemisphere to signed decimal degrees."""
    if not dm or not hemi:
        return None
    try:
        val = float(dm)
    except ValueError:
        return None
    if not math.isfinite(val):
        return None
    deg = int(val // 100)
    minutes = val - deg * 100
    if minutes < 0.0 or minutes >= 60.0:
        return None
    out = deg + minutes / 60.0
    if hemi in ("S", "W"):
        out = -out
    elif hemi not in ("N", "E"):
        return None
    return out


def _sentence_type(tag: str) -> Optional[str]:
    """Return sentence type (GGA/RMC/...) ignoring talker prefix."""
    if len(tag) < 5:
        return None
    # $GPGGA / $GNGGA / $GLGGA ...
    return tag[2:]


def _safe_float(value: str) -> Optional[float]:
    if value is None or value == "":
        return None
    try:
        out = float(value)
    except ValueError:
        return None
    if not math.isfinite(out):
        return None
    return out


def _safe_int(value: str) -> Optional[int]:
    if value is None or value == "":
        return None
    try:
        return int(value)
    except ValueError:
        return None


def parse_nmea_time_of_day(hhmmss: str) -> Optional[Tuple[int, int, int, int]]:
    """Parse HHMMSS or HHMMSS.ss -> (hour, minute, second, microsecond)."""
    if not hhmmss or len(hhmmss) < 6:
        return None
    try:
        hour = int(hhmmss[0:2])
        minute = int(hhmmss[2:4])
        sec_f = float(hhmmss[4:])
    except ValueError:
        return None
    second = int(sec_f)
    micro = int(round((sec_f - second) * 1e6))
    if not (0 <= hour <= 23 and 0 <= minute <= 59 and 0 <= second <= 60):
        return None
    if micro >= 1000000:
        micro = 999999
    return hour, minute, second, micro


def parse_nmea_date(ddmmyy: str) -> Optional[Tuple[int, int, int]]:
    """Parse DDMMYY -> (year, month, day) with year 2000-2099."""
    if not ddmmyy or len(ddmmyy) != 6:
        return None
    try:
        day = int(ddmmyy[0:2])
        month = int(ddmmyy[2:4])
        year = 2000 + int(ddmmyy[4:6])
    except ValueError:
        return None
    if not (1 <= day <= 31 and 1 <= month <= 12):
        return None
    return year, month, day


class LineBuffer:
    """Accumulate TCP bytes and yield complete NMEA lines."""

    def __init__(self) -> None:
        self._buf = b""

    def feed(self, chunk: bytes) -> List[str]:
        if not chunk:
            return []
        self._buf += chunk
        lines: List[str] = []
        while True:
            line_b, self._buf = self._pop_line(self._buf)
            if line_b is None:
                break
            try:
                text = line_b.decode("ascii", errors="replace").strip()
            except Exception:
                continue
            if text:
                lines.append(text)
        return lines

    def clear(self) -> None:
        self._buf = b""

    @staticmethod
    def _pop_line(buf: bytes) -> Tuple[Optional[bytes], bytes]:
        best_idx = -1
        best_sep = b""
        for sep in (b"\r\n", b"\n", b"\r"):
            idx = buf.find(sep)
            if idx == -1:
                continue
            if best_idx == -1 or idx < best_idx or (
                idx == best_idx and len(sep) > len(best_sep)
            ):
                best_idx = idx
                best_sep = sep
        if best_idx == -1:
            return None, buf
        return buf[:best_idx], buf[best_idx + len(best_sep) :]


@dataclass
class NmeaFixState:
    """Latest useful fields assembled from NMEA sentences."""

    time_utc: Optional[str] = None
    date_utc: Optional[str] = None  # DDMMYY from RMC when available
    latitude: Optional[float] = None
    longitude: Optional[float] = None
    altitude: Optional[float] = None
    geoid_separation: Optional[float] = None
    fix_quality: Optional[int] = None
    sats_used: Optional[int] = None
    hdop: Optional[float] = None
    pdop: Optional[float] = None
    vdop: Optional[float] = None
    mode_fix: Optional[int] = None  # GSA mode 1/2/3
    rmc_valid: Optional[bool] = None
    speed_kn: Optional[float] = None
    course_deg: Optional[float] = None
    lat_stdev: Optional[float] = None
    lon_stdev: Optional[float] = None
    alt_stdev: Optional[float] = None
    last_sentence_type: Optional[str] = None
    last_talker: Optional[str] = None
    updated_position: bool = False
    updated_quality: bool = False

    def has_valid_fix(self) -> bool:
        if self.latitude is None or self.longitude is None:
            return False
        if self.rmc_valid is False:
            # RMC void overrides if recently seen; still allow GGA quality check
            pass
        if self.fix_quality is not None:
            return 1 <= self.fix_quality <= 5
        if self.rmc_valid is True and self.latitude is not None:
            return True
        return False

    def clear_position(self) -> None:
        self.latitude = None
        self.longitude = None
        self.altitude = None
        self.geoid_separation = None


def parse_nmea_sentence(sentence: str, state: NmeaFixState) -> bool:
    """Parse one NMEA sentence into state. Returns True if checksum OK and known type handled."""
    state.updated_position = False
    state.updated_quality = False

    ok, _, _ = nmea_checksum_ok(sentence)
    if not ok:
        return False

    body = sentence[1:].split("*", 1)[0]
    fields = body.split(",")
    if not fields or len(fields[0]) < 5:
        return False

    tag = fields[0]
    talker = tag[:2]
    typ = _sentence_type(tag)
    if typ is None:
        return False

    state.last_talker = talker
    state.last_sentence_type = typ

    if typ == "GGA":
        return _parse_gga(fields, state)
    if typ == "RMC":
        return _parse_rmc(fields, state)
    if typ == "GSA":
        return _parse_gsa(fields, state)
    if typ == "GST":
        return _parse_gst(fields, state)
    return False


def _parse_gga(fields: List[str], state: NmeaFixState) -> bool:
    # GGA: time,lat,NS,lon,EW,quality,numSV,HDOP,alt,M,sep,M,...
    if len(fields) < 10:
        return False
    if fields[1]:
        state.time_utc = fields[1]

    quality = _safe_int(fields[6]) if len(fields) > 6 else None
    state.fix_quality = quality
    state.updated_quality = True
    state.sats_used = _safe_int(fields[7]) if len(fields) > 7 else state.sats_used
    state.hdop = _safe_float(fields[8]) if len(fields) > 8 else state.hdop

    if quality is None or quality == 0 or quality > 5:
        # Invalid / unsupported quality: do not invent lat/lon = 0,0
        state.clear_position()
        state.updated_position = True
        return True

    lat = dm_to_deg(fields[2], fields[3]) if len(fields) > 3 else None
    lon = dm_to_deg(fields[4], fields[5]) if len(fields) > 5 else None
    if lat is None or lon is None:
        state.clear_position()
        state.updated_position = True
        return True

    state.latitude = lat
    state.longitude = lon
    state.altitude = _safe_float(fields[9]) if len(fields) > 9 else None
    if len(fields) > 11:
        state.geoid_separation = _safe_float(fields[11])
    state.updated_position = True
    return True


def _parse_rmc(fields: List[str], state: NmeaFixState) -> bool:
    # RMC: time,status,lat,NS,lon,EW,speed,cog,date,...
    if len(fields) < 10:
        return False
    if fields[1]:
        state.time_utc = fields[1]
    status = fields[2].upper() if fields[2] else ""
    state.rmc_valid = status == "A"
    state.updated_quality = True

    if fields[9]:
        state.date_utc = fields[9]

    state.speed_kn = _safe_float(fields[7]) if len(fields) > 7 else state.speed_kn
    state.course_deg = _safe_float(fields[8]) if len(fields) > 8 else state.course_deg

    if not state.rmc_valid:
        # Void: clear position from RMC (GGA may still fill later)
        # Do not force zeros.
        if state.fix_quality is None or state.fix_quality == 0:
            state.clear_position()
            state.updated_position = True
        return True

    lat = dm_to_deg(fields[3], fields[4]) if fields[3] else None
    lon = dm_to_deg(fields[5], fields[6]) if fields[5] else None
    if lat is not None and lon is not None:
        state.latitude = lat
        state.longitude = lon
        state.updated_position = True
        if state.fix_quality is None:
            state.fix_quality = 1
    return True


def _parse_gsa(fields: List[str], state: NmeaFixState) -> bool:
    # GSA: sel,mode,sat*12,PDOP,HDOP,VDOP[,system]
    if len(fields) < 18:
        return False
    mode = _safe_int(fields[2])
    if mode is not None:
        state.mode_fix = mode
        state.updated_quality = True
    state.pdop = _safe_float(fields[15]) or state.pdop
    hdop = _safe_float(fields[16])
    if hdop is not None:
        state.hdop = hdop
    state.vdop = _safe_float(fields[17]) or state.vdop
    return True


def _parse_gst(fields: List[str], state: NmeaFixState) -> bool:
    # GST: time,rms,maj,min,ori,lat_std,lon_std,alt_std
    if len(fields) < 9:
        return False
    if fields[1]:
        state.time_utc = fields[1]
    state.lat_stdev = _safe_float(fields[6])
    state.lon_stdev = _safe_float(fields[7])
    state.alt_stdev = _safe_float(fields[8])
    return True


def nmea_utc_to_unix(state: NmeaFixState) -> Optional[float]:
    """Build UTC unix time from RMC date + GGA/RMC time when both are present.

    Returns None if date or time is incomplete (caller should use receive time).
    Does not invent a date.
    """
    if not state.time_utc or not state.date_utc:
        return None
    tod = parse_nmea_time_of_day(state.time_utc)
    date = parse_nmea_date(state.date_utc)
    if tod is None or date is None:
        return None
    year, month, day = date
    hour, minute, second, micro = tod
    try:
        dt = datetime(year, month, day, hour, minute, min(second, 59), micro, tzinfo=timezone.utc)
    except ValueError:
        return None
    return dt.timestamp()


def fix_quality_to_status(fix_quality: Optional[int], has_fix: bool) -> int:
    """Map NMEA GGA quality to sensor_msgs/NavSatStatus.status."""
    if not has_fix or fix_quality is None or fix_quality == 0 or fix_quality > 5:
        return STATUS_NO_FIX
    # Align with existing nmea_gps driver: status ~= quality - 1 for 1..5
    # 1 GPS -> STATUS_FIX (0)
    # 2 DGPS -> STATUS_SBAS_FIX (1)
    # 3 PPS -> 2 (GBAS)
    # 4 RTK -> 3 (beyond enum; keep numeric)
    # 5 Float RTK -> 4
    return fix_quality - 1


def build_nav_sat_fix_dict(state: NmeaFixState, frame_id: str) -> Dict[str, object]:
    """Build a NavSatFix-like dict from current state (no ROS types)."""
    has_fix = state.has_valid_fix()
    status = fix_quality_to_status(state.fix_quality, has_fix)

    if has_fix and state.latitude is not None and state.longitude is not None:
        lat = state.latitude
        lon = state.longitude
        if state.altitude is not None:
            alt = state.altitude
            if state.geoid_separation is not None:
                # Match onboard nmea_gps: altitude + geoidal_separation (HAE)
                alt = state.altitude + state.geoid_separation
        else:
            alt = float("nan")
    else:
        lat = float("nan")
        lon = float("nan")
        alt = float("nan")
        status = STATUS_NO_FIX

    cov = [0.0] * 9
    cov_type = COVARIANCE_TYPE_UNKNOWN

    if (
        state.lat_stdev is not None
        and state.lon_stdev is not None
        and state.lat_stdev > 0.0
        and state.lon_stdev > 0.0
    ):
        cov[0] = state.lat_stdev ** 2
        cov[4] = state.lon_stdev ** 2
        if state.alt_stdev is not None and state.alt_stdev > 0.0:
            cov[8] = state.alt_stdev ** 2
        else:
            cov[8] = cov[0]
        cov_type = COVARIANCE_TYPE_DIAGONAL_KNOWN
    elif state.hdop is not None and state.hdop > 0.0 and has_fix:
        # Documented HDOP approximation (same scale factor as nmea_gps / nmea_navsat_driver)
        sigma = state.hdop * HDOP_TO_METERS
        var = sigma ** 2
        cov[0] = var
        cov[4] = var
        cov[8] = var
        cov_type = COVARIANCE_TYPE_APPROXIMATED

    stamp_unix = nmea_utc_to_unix(state)

    return {
        "frame_id": frame_id,
        "status": status,
        "service": 1,  # SERVICE_GPS
        "latitude": lat,
        "longitude": lon,
        "altitude": alt,
        "position_covariance": cov,
        "position_covariance_type": cov_type,
        "stamp_unix": stamp_unix,  # None => use ROS receive time
        "has_fix": has_fix,
        "fix_quality": state.fix_quality,
        "sats_used": state.sats_used,
        "hdop": state.hdop,
    }
