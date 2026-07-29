#!/usr/bin/env python3
"""ROS Noetic driver for the Sparus2 towed-buoy GNSS (TCP NMEA).

Publishes:
  ~/nav_sat_fix  (sensor_msgs/NavSatFix)
  ~/data          (nmea_gps/GPSData)

Does not publish to /navigator/gps.
NavSatFix and GPSData are published once per GGA epoch (coherent state).
"""

from __future__ import annotations

import socket
import time
from typing import Optional

import rospy
from nmea_gps.msg import GPSData
from sensor_msgs.msg import NavSatFix, NavSatStatus

from sparus2_buoy_gnss.nmea import (
    LineBuffer,
    NmeaFixState,
    build_gps_data_dict,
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

        # Private topics -> /<ns>/buoy_gnss/...
        self.pub_fix = rospy.Publisher("~nav_sat_fix", NavSatFix, queue_size=10)
        self.pub_data = rospy.Publisher("~data", GPSData, queue_size=10)

        self.state = NmeaFixState()
        self.line_buf = LineBuffer()
        self.sock = None  # type: Optional[socket.socket]

        self._was_connected = False
        self._had_fix = False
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

    def _stamp(self, stamp_unix):
        if stamp_unix is not None:
            return rospy.Time.from_sec(float(stamp_unix))
        return rospy.Time.now()

    def _publish_epoch(self):
        """Publish coherent NavSatFix + GPSData after a GGA update."""
        fix_fields = build_nav_sat_fix_dict(self.state, self.frame_id)
        data_fields = build_gps_data_dict(self.state, self.frame_id)
        has_fix = bool(fix_fields["has_fix"])

        if has_fix and not self._had_fix:
            rospy.loginfo(
                "buoy_gnss: fix acquired (quality=%s sats=%s hdop=%s ll=%.7f,%.7f)",
                fix_fields.get("fix_quality"),
                fix_fields.get("sats_used"),
                fix_fields.get("hdop"),
                fix_fields["latitude"],
                fix_fields["longitude"],
            )
            self._had_fix = True
        elif (not has_fix) and self._had_fix:
            rospy.logwarn("buoy_gnss: fix lost")
            self._had_fix = False

        if (not has_fix) and (not self.publish_no_fix):
            return

        stamp = self._stamp(fix_fields["stamp_unix"])

        msg = NavSatFix()
        msg.header.stamp = stamp
        msg.header.frame_id = str(fix_fields["frame_id"])
        msg.status.status = int(fix_fields["status"])
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = float(fix_fields["latitude"])
        msg.longitude = float(fix_fields["longitude"])
        msg.altitude = float(fix_fields["altitude"])
        msg.position_covariance = list(fix_fields["position_covariance"])
        msg.position_covariance_type = int(fix_fields["position_covariance_type"])
        self.pub_fix.publish(msg)

        data = GPSData()
        data.header.stamp = stamp
        data.header.frame_id = str(data_fields["frame_id"])
        data.time_utc = str(data_fields["time_utc"])
        data.latitude = float(data_fields["latitude"])
        data.longitude = float(data_fields["longitude"])
        data.fix_quality = int(data_fields["fix_quality"])
        data.number_of_satellites = int(data_fields["number_of_satellites"])
        data.hdop = float(data_fields["hdop"])
        data.altitude = float(data_fields["altitude"])
        data.geoidal_separation = float(data_fields["geoidal_separation"])
        data.heading = float(data_fields["heading"])
        data.latitude_stdev = float(data_fields["latitude_stdev"])
        data.longitude_stdev = float(data_fields["longitude_stdev"])
        data.altitude_stdev = float(data_fields["altitude_stdev"])
        data.raw_gpgga = str(data_fields["raw_gpgga"])
        data.raw_gphdt = str(data_fields["raw_gphdt"])
        data.raw_gpgst = str(data_fields["raw_gpgst"])
        self.pub_data.publish(data)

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

        # One coherent publish per GGA epoch; RMC/GSA/GSV/GST only update state.
        if self.state.epoch_complete:
            self._publish_epoch()

    def spin(self):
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
                except Exception as exc:  # noqa: BLE001
                    rospy.logwarn_throttle(5.0, "buoy_gnss: parse error: %s", exc)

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
