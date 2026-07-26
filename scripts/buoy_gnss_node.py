#!/usr/bin/env python3
"""ROS Noetic driver for the Sparus2 towed-buoy GNSS (TCP NMEA).

Publishes sensor_msgs/NavSatFix on ~/nav_sat_fix (e.g. /sparus2/buoy_gnss/nav_sat_fix).
Does not publish to /navigator/gps.
"""

from __future__ import annotations

import socket
import time
from typing import Optional

import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus

from sparus2_buoy_gnss.nmea import (
    LineBuffer,
    NmeaFixState,
    build_nav_sat_fix_dict,
    nmea_checksum_ok,
    parse_nmea_sentence,
)


class BuoyGnssNode(object):
    def __init__(self):
        self.host = rospy.get_param("~host", "192.168.1.200")
        self.port = int(rospy.get_param("~port", 1000))
        self.frame_id = rospy.get_param("~frame_id", "sparus2/buoy_gnss")
        self.connect_timeout = float(rospy.get_param("~connect_timeout", 3.0))
        self.socket_timeout = float(rospy.get_param("~socket_timeout", 2.0))
        self.reconnect_delay = float(rospy.get_param("~reconnect_delay", 2.0))
        self.publish_no_fix = bool(rospy.get_param("~publish_no_fix", True))

        # Private topic (~) so name resolves to /<ns>/buoy_gnss/nav_sat_fix
        # (bare "nav_sat_fix" would resolve only to /<ns>/nav_sat_fix in rospy).
        self.pub = rospy.Publisher("~nav_sat_fix", NavSatFix, queue_size=10)
        self.state = NmeaFixState()
        self.line_buf = LineBuffer()
        self.sock = None  # type: Optional[socket.socket]

        self._was_connected = False
        self._had_fix = False
        self._last_publish_time = 0.0
        self._last_warn_time = 0.0

        rospy.loginfo(
            "buoy_gnss: starting (host=%s port=%s frame_id=%s publish_no_fix=%s)",
            self.host,
            self.port,
            self.frame_id,
            self.publish_no_fix,
        )

    def _close_socket(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        self.line_buf.clear()

    def _connect(self):
        self._close_socket()
        sock = socket.create_connection(
            (self.host, self.port), timeout=self.connect_timeout
        )
        sock.settimeout(self.socket_timeout)
        self.sock = sock
        if not self._was_connected:
            rospy.loginfo("buoy_gnss: connected to %s:%s", self.host, self.port)
        else:
            rospy.loginfo("buoy_gnss: reconnected to %s:%s", self.host, self.port)
        self._was_connected = True

    def _publish_from_state(self):
        fields = build_nav_sat_fix_dict(self.state, self.frame_id)
        has_fix = bool(fields["has_fix"])

        if has_fix and not self._had_fix:
            rospy.loginfo(
                "buoy_gnss: fix acquired (quality=%s sats=%s hdop=%s ll=%.7f,%.7f)",
                fields.get("fix_quality"),
                fields.get("sats_used"),
                fields.get("hdop"),
                fields["latitude"],
                fields["longitude"],
            )
            self._had_fix = True
        elif (not has_fix) and self._had_fix:
            rospy.logwarn("buoy_gnss: fix lost")
            self._had_fix = False

        if (not has_fix) and (not self.publish_no_fix):
            return

        msg = NavSatFix()
        stamp_unix = fields["stamp_unix"]
        if stamp_unix is not None:
            msg.header.stamp = rospy.Time.from_sec(float(stamp_unix))
        else:
            msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = str(fields["frame_id"])
        msg.status.status = int(fields["status"])
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = float(fields["latitude"])
        msg.longitude = float(fields["longitude"])
        msg.altitude = float(fields["altitude"])
        msg.position_covariance = list(fields["position_covariance"])
        msg.position_covariance_type = int(fields["position_covariance_type"])
        self.pub.publish(msg)
        self._last_publish_time = time.monotonic()

    def _handle_sentence(self, sentence):
        if not sentence.startswith("$"):
            return
        ok, calc, given = nmea_checksum_ok(sentence)
        if not ok:
            now = time.monotonic()
            if now - self._last_warn_time > 5.0:
                rospy.logwarn_throttle(
                    5.0,
                    "buoy_gnss: bad NMEA checksum (calc=%s given=%s) %s",
                    calc,
                    given,
                    sentence[:80],
                )
                self._last_warn_time = now
            return

        handled = parse_nmea_sentence(sentence, self.state)
        if not handled:
            return

        # Publish on GGA (primary) or RMC position/validity updates.
        typ = self.state.last_sentence_type
        if typ in ("GGA", "RMC") or self.state.updated_position or self.state.updated_quality:
            if typ in ("GGA", "RMC"):
                self._publish_from_state()

    def spin(self):
        rate_sleep = max(0.01, min(self.reconnect_delay, 0.05))
        while not rospy.is_shutdown():
            if self.sock is None:
                try:
                    self._connect()
                except (OSError, socket.timeout) as exc:
                    rospy.logwarn_throttle(
                        5.0,
                        "buoy_gnss: connect failed (%s); retry in %.1fs",
                        exc,
                        self.reconnect_delay,
                    )
                    rospy.sleep(self.reconnect_delay)
                    continue

            try:
                chunk = self.sock.recv(4096)
                if not chunk:
                    raise ConnectionError("peer closed connection")
            except socket.timeout:
                # Idle timeout: keep connection, optionally re-publish no-fix state.
                continue
            except (OSError, ConnectionError) as exc:
                rospy.logwarn("buoy_gnss: disconnected (%s); reconnecting", exc)
                self._close_socket()
                if self._had_fix:
                    self._had_fix = False
                    rospy.logwarn("buoy_gnss: fix lost (connection)")
                rospy.sleep(self.reconnect_delay)
                continue

            for line in self.line_buf.feed(chunk):
                try:
                    self._handle_sentence(line)
                except Exception as exc:  # noqa: BLE001 - keep driver alive
                    rospy.logwarn_throttle(5.0, "buoy_gnss: parse error: %s", exc)

            # tiny yield so rospy can process shutdown
            if rate_sleep:
                rospy.sleep(0.0)


def main():
    rospy.init_node("buoy_gnss")
    node = BuoyGnssNode()
    try:
        node.spin()
    finally:
        node._close_socket()
        rospy.loginfo("buoy_gnss: shutdown")


if __name__ == "__main__":
    main()
