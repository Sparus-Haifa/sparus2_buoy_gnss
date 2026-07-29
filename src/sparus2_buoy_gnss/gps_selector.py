"""GPS source selector policy (stdlib, no rospy).

Prefer onboard GPS; fall back to buoy with grace / hysteresis.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple


class Source(str, Enum):
    ONBOARD = "ONBOARD"
    BUOY_FALLBACK = "BUOY_FALLBACK"
    NO_VALID_SOURCE = "NO_VALID_SOURCE"


STATUS_FIX = 0
COVARIANCE_TYPE_UNKNOWN = 0


@dataclass
class SelectorConfig:
    message_timeout: float = 3.0
    onboard_invalid_grace: float = 2.0
    switch_back_stable_time: float = 10.0
    max_horizontal_variance: float = 10.0
    publish_no_fix: bool = True
    min_live_messages: int = 2
    max_future_stamp_skew: float = 1.0
    max_stamp_age: Optional[float] = None  # default: message_timeout


@dataclass
class SourceObservation:
    """Latest observation for one NavSatFix source."""

    live_count: int = 0
    last_recv_time: Optional[float] = None
    last_header_stamp: Optional[float] = None
    last_msg: Optional[Dict[str, Any]] = None
    last_valid: bool = False
    last_reject_reason: str = "no_data"
    cov_unknown: bool = False


@dataclass
class SelectorDecision:
    selected: Source
    reason: str
    publish: bool
    output_msg: Optional[Dict[str, Any]] = None
    transitioned: bool = False
    previous: Optional[Source] = None
    status: Dict[str, Any] = field(default_factory=dict)


def _finite(x: Any) -> bool:
    try:
        return math.isfinite(float(x))
    except (TypeError, ValueError):
        return False


def is_lat_lon_legal(lat: Any, lon: Any) -> bool:
    if not (_finite(lat) and _finite(lon)):
        return False
    lat_f = float(lat)
    lon_f = float(lon)
    return -90.0 <= lat_f <= 90.0 and -180.0 <= lon_f <= 180.0


def evaluate_fix_content(
    msg: Dict[str, Any], max_horizontal_variance: float
) -> Tuple[bool, str, bool]:
    """Return (content_valid, reason, cov_unknown).

    Does not check freshness / live latching.
    """
    status = msg.get("status")
    try:
        status_i = int(status)
    except (TypeError, ValueError):
        return False, "bad_status", False

    if status_i < STATUS_FIX:
        return False, "no_fix_status", False

    if not is_lat_lon_legal(msg.get("latitude"), msg.get("longitude")):
        return False, "illegal_lat_lon", False

    cov_type = msg.get("position_covariance_type", COVARIANCE_TYPE_UNKNOWN)
    try:
        cov_type_i = int(cov_type)
    except (TypeError, ValueError):
        cov_type_i = COVARIANCE_TYPE_UNKNOWN

    cov = msg.get("position_covariance") or []
    cov_unknown = cov_type_i == COVARIANCE_TYPE_UNKNOWN

    if not cov_unknown:
        if len(cov) < 5:
            return False, "covariance_missing", False
        if not (_finite(cov[0]) and _finite(cov[4])):
            return False, "covariance_non_finite", False
        v0 = float(cov[0])
        v4 = float(cov[4])
        if v0 < 0.0 or v4 < 0.0:
            return False, "covariance_negative", False
        if max(v0, v4) > max_horizontal_variance:
            return False, "covariance_too_large", False

    return True, "ok", cov_unknown


class GpsSelectorPolicy:
    """Explicit state machine for onboard / buoy GPS selection."""

    def __init__(self, config: Optional[SelectorConfig] = None) -> None:
        self.cfg = config or SelectorConfig()
        self.selected = Source.NO_VALID_SOURCE
        self.onboard = SourceObservation()
        self.buoy = SourceObservation()
        self._onboard_invalid_since: Optional[float] = None
        self._onboard_valid_since: Optional[float] = None
        self._startup_time: Optional[float] = None
        self._last_no_fix_pub: Optional[float] = None
        self._no_fix_period = 1.0
        self._last_published_key: Optional[Tuple[str, Optional[float], Optional[float]]] = None

    def _obs(self, source: Source) -> SourceObservation:
        return self.onboard if source == Source.ONBOARD else self.buoy

    def ingest(
        self,
        source: Source,
        msg: Dict[str, Any],
        recv_time: float,
        header_stamp: Optional[float],
    ) -> None:
        """Ingest one NavSatFix-like dict for ONBOARD or BUOY_FALLBACK source key."""
        if source not in (Source.ONBOARD, Source.BUOY_FALLBACK):
            raise ValueError("ingest source must be ONBOARD or BUOY_FALLBACK")
        if self._startup_time is None:
            self._startup_time = recv_time

        obs = self._obs(source)
        # Latched-message protection: require increasing header stamp when usable,
        # and always count distinct receive events.
        stamp_ok_for_live = True
        if header_stamp is not None and _finite(header_stamp) and float(header_stamp) > 0.0:
            hs = float(header_stamp)
            # Reject clearly absurd future stamps
            if hs > recv_time + self.cfg.max_future_stamp_skew:
                obs.last_reject_reason = "future_header_stamp"
                stamp_ok_for_live = False
            elif obs.last_header_stamp is not None and hs <= obs.last_header_stamp:
                # Retained/latched duplicate stamp — not a new live sample
                stamp_ok_for_live = False
                obs.last_reject_reason = "non_increasing_header_stamp"
            else:
                obs.last_header_stamp = hs
        else:
            # Zero/invalid stamp: allow live counting by receive events only,
            # but still require min_live_messages.
            header_stamp = None

        if stamp_ok_for_live:
            obs.live_count += 1
            obs.last_recv_time = recv_time
            obs.last_msg = dict(msg)
            if header_stamp is not None and _finite(header_stamp):
                obs.last_header_stamp = float(header_stamp)

            content_ok, reason, cov_unknown = evaluate_fix_content(
                msg, self.cfg.max_horizontal_variance
            )
            obs.cov_unknown = cov_unknown
            if not content_ok:
                obs.last_valid = False
                obs.last_reject_reason = reason
            elif obs.live_count < self.cfg.min_live_messages:
                obs.last_valid = False
                obs.last_reject_reason = "awaiting_live_confirm"
            else:
                # Freshness vs header stamp / receive time
                age_recv = 0.0
                age_stamp = None
                if obs.last_recv_time is not None:
                    age_recv = recv_time - obs.last_recv_time
                if header_stamp is not None and _finite(header_stamp):
                    age_stamp = recv_time - float(header_stamp)
                    max_age = (
                        self.cfg.max_stamp_age
                        if self.cfg.max_stamp_age is not None
                        else self.cfg.message_timeout
                    )
                    if age_stamp > max_age:
                        obs.last_valid = False
                        obs.last_reject_reason = "stale_header_stamp"
                        return
                    if age_stamp < -self.cfg.max_future_stamp_skew:
                        obs.last_valid = False
                        obs.last_reject_reason = "future_header_stamp"
                        return

                if age_recv > self.cfg.message_timeout:
                    obs.last_valid = False
                    obs.last_reject_reason = "stale_receive"
                else:
                    obs.last_valid = True
                    obs.last_reject_reason = "ok"
        else:
            # Still keep last_msg for debug, but do not treat as live progress
            # unless this is the very first retained message — count as seen
            # but not live-confirmed.
            if obs.live_count == 0 and obs.last_msg is None:
                obs.last_msg = dict(msg)
                obs.last_recv_time = recv_time
                obs.last_valid = False
                if obs.last_reject_reason == "no_data":
                    obs.last_reject_reason = "latched_or_duplicate"

    def _refresh_validity(self, now: float) -> None:
        for obs in (self.onboard, self.buoy):
            if not obs.last_valid:
                continue
            if obs.last_recv_time is None:
                obs.last_valid = False
                obs.last_reject_reason = "no_recv_time"
                continue
            if now - obs.last_recv_time > self.cfg.message_timeout:
                obs.last_valid = False
                obs.last_reject_reason = "stale_receive"
                continue
            if obs.last_header_stamp is not None:
                age = now - obs.last_header_stamp
                max_age = (
                    self.cfg.max_stamp_age
                    if self.cfg.max_stamp_age is not None
                    else self.cfg.message_timeout
                )
                if age > max_age:
                    obs.last_valid = False
                    obs.last_reject_reason = "stale_header_stamp"

    def _is_live_valid(self, obs: SourceObservation) -> bool:
        return bool(
            obs.last_valid
            and obs.live_count >= self.cfg.min_live_messages
            and obs.last_msg is not None
        )

    def tick(self, now: float) -> SelectorDecision:
        if self._startup_time is None:
            self._startup_time = now
        self._refresh_validity(now)

        onboard_ok = self._is_live_valid(self.onboard)
        buoy_ok = self._is_live_valid(self.buoy)

        if onboard_ok:
            if self._onboard_valid_since is None:
                self._onboard_valid_since = now
            self._onboard_invalid_since = None
        else:
            self._onboard_valid_since = None
            if self._onboard_invalid_since is None:
                # Grace starts at selector startup if onboard never validated;
                # if it aged out, use the timeout instant (last_recv + message_timeout).
                if self.onboard.live_count == 0:
                    self._onboard_invalid_since = self._startup_time
                elif self.onboard.last_recv_time is not None:
                    self._onboard_invalid_since = (
                        self.onboard.last_recv_time + self.cfg.message_timeout
                    )
                else:
                    self._onboard_invalid_since = now

        prev = self.selected
        reason = "hold"
        new_sel = prev

        if prev == Source.ONBOARD:
            if onboard_ok:
                new_sel = Source.ONBOARD
                reason = "onboard_valid"
            else:
                invalid_for = now - (self._onboard_invalid_since or now)
                if invalid_for < self.cfg.onboard_invalid_grace:
                    new_sel = Source.ONBOARD
                    reason = "onboard_grace"
                elif buoy_ok:
                    new_sel = Source.BUOY_FALLBACK
                    reason = (
                        f"onboard no-fix/invalid for {invalid_for:.1f} s; buoy valid"
                    )
                else:
                    new_sel = Source.NO_VALID_SOURCE
                    reason = "onboard invalid and buoy invalid"

        elif prev == Source.BUOY_FALLBACK:
            if buoy_ok and onboard_ok:
                stable = now - (self._onboard_valid_since or now)
                if stable >= self.cfg.switch_back_stable_time:
                    new_sel = Source.ONBOARD
                    reason = (
                        f"onboard valid continuously for {stable:.1f} s"
                    )
                else:
                    new_sel = Source.BUOY_FALLBACK
                    reason = f"awaiting onboard stable ({stable:.1f}/{self.cfg.switch_back_stable_time:.1f} s)"
            elif (not buoy_ok) and onboard_ok:
                new_sel = Source.ONBOARD
                reason = "buoy invalid; onboard valid (immediate)"
            elif buoy_ok and (not onboard_ok):
                new_sel = Source.BUOY_FALLBACK
                reason = "buoy valid; onboard invalid"
            else:
                new_sel = Source.NO_VALID_SOURCE
                reason = "both sources invalid"

        else:  # NO_VALID_SOURCE or initial
            if onboard_ok:
                new_sel = Source.ONBOARD
                reason = "onboard became valid"
            elif buoy_ok:
                # Require onboard invalid grace from startup / last invalid mark
                invalid_for = now - (self._onboard_invalid_since or self._startup_time)
                if invalid_for >= self.cfg.onboard_invalid_grace:
                    new_sel = Source.BUOY_FALLBACK
                    reason = (
                        f"only buoy valid after onboard grace {invalid_for:.1f} s"
                    )
                else:
                    new_sel = Source.NO_VALID_SOURCE
                    reason = (
                        f"buoy valid; waiting onboard grace "
                        f"({invalid_for:.1f}/{self.cfg.onboard_invalid_grace:.1f} s)"
                    )
            else:
                new_sel = Source.NO_VALID_SOURCE
                reason = "no valid source"

        transitioned = new_sel != prev
        if transitioned:
            # Human-readable transition reasons for logs
            if prev == Source.ONBOARD and new_sel == Source.BUOY_FALLBACK:
                invalid_for = now - (self._onboard_invalid_since or now)
                reason = f"onboard no-fix for {invalid_for:.1f} s"
            elif prev == Source.BUOY_FALLBACK and new_sel == Source.ONBOARD:
                if "immediate" in reason:
                    pass
                else:
                    stable = now - (self._onboard_valid_since or now)
                    reason = f"onboard valid continuously for {stable:.1f} s"
            elif new_sel == Source.NO_VALID_SOURCE:
                reason = "both sources invalid" if "both" in reason or not onboard_ok else reason

        self.selected = new_sel

        publish = False
        output_msg = None
        if new_sel == Source.ONBOARD and onboard_ok and self.onboard.last_msg is not None:
            output_msg = dict(self.onboard.last_msg)
            key = (
                new_sel.value,
                self.onboard.last_recv_time,
                self.onboard.last_header_stamp,
            )
            if transitioned or key != self._last_published_key:
                publish = True
                self._last_published_key = key
        elif new_sel == Source.BUOY_FALLBACK and buoy_ok and self.buoy.last_msg is not None:
            output_msg = dict(self.buoy.last_msg)
            key = (
                new_sel.value,
                self.buoy.last_recv_time,
                self.buoy.last_header_stamp,
            )
            if transitioned or key != self._last_published_key:
                publish = True
                self._last_published_key = key
        elif new_sel == Source.NO_VALID_SOURCE:
            self._last_published_key = None
            if self.cfg.publish_no_fix:
                if (
                    self._last_no_fix_pub is None
                    or (now - self._last_no_fix_pub) >= self._no_fix_period
                    or transitioned
                ):
                    publish = True
                    self._last_no_fix_pub = now
                    output_msg = make_no_fix_msg()
            # Never replay last valid position

        status = {
            "selected": new_sel.value,
            "onboard_valid": onboard_ok,
            "buoy_valid": buoy_ok,
            "onboard_live_count": self.onboard.live_count,
            "buoy_live_count": self.buoy.live_count,
            "onboard_reject": self.onboard.last_reject_reason,
            "buoy_reject": self.buoy.last_reject_reason,
            "onboard_cov_unknown": self.onboard.cov_unknown,
            "buoy_cov_unknown": self.buoy.cov_unknown,
            "reason": reason,
        }

        return SelectorDecision(
            selected=new_sel,
            reason=reason,
            publish=publish,
            output_msg=output_msg,
            transitioned=transitioned,
            previous=prev,
            status=status,
        )


def make_no_fix_msg(frame_id: str = "gps_selector") -> Dict[str, Any]:
    return {
        "frame_id": frame_id,
        "status": -1,  # STATUS_NO_FIX
        "service": 1,
        "latitude": float("nan"),
        "longitude": float("nan"),
        "altitude": float("nan"),
        "position_covariance": [0.0] * 9,
        "position_covariance_type": COVARIANCE_TYPE_UNKNOWN,
        "stamp_unix": None,
    }


def navsat_msg_to_dict(msg: Any) -> Dict[str, Any]:
    """Convert sensor_msgs/NavSatFix (or duck-typed object) to policy dict."""
    cov = list(msg.position_covariance)
    return {
        "frame_id": msg.header.frame_id,
        "status": int(msg.status.status),
        "service": int(msg.status.service),
        "latitude": float(msg.latitude),
        "longitude": float(msg.longitude),
        "altitude": float(msg.altitude),
        "position_covariance": cov,
        "position_covariance_type": int(msg.position_covariance_type),
        "stamp_unix": float(msg.header.stamp.to_sec()) if msg.header.stamp else None,
    }
