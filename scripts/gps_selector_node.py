#!/usr/bin/env python3
"""GPS source selector (test-safe).

Prefers onboard NavSatFix; falls back to buoy with grace/hysteresis.
This phase publishes only to a test output topic — never to /navigator/gps
unless explicitly configured that way (do not do so in Phase 3).
"""

from __future__ import annotations

import math

import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

from sparus2_buoy_gnss.gps_selector import (
    GpsSelectorPolicy,
    SelectorConfig,
    Source,
    navsat_msg_to_dict,
)


class GpsSelectorNode(object):
    def __init__(self):
        self.onboard_topic = rospy.get_param(
            "~onboard_topic", "/sparus2/navigator/gps"
        )
        self.buoy_topic = rospy.get_param(
            "~buoy_topic", "/sparus2/buoy_gnss/nav_sat_fix"
        )
        self.output_topic = rospy.get_param(
            "~output_topic", "/sparus2/gps_selector/test_output"
        )
        self.selected_source_topic = rospy.get_param(
            "~selected_source_topic", "/sparus2/gps_selector/selected_source"
        )
        self.status_topic = rospy.get_param(
            "~status_topic", "/sparus2/gps_selector/status"
        )

        cfg = SelectorConfig(
            message_timeout=float(rospy.get_param("~message_timeout", 3.0)),
            onboard_invalid_grace=float(
                rospy.get_param("~onboard_invalid_grace", 2.0)
            ),
            switch_back_stable_time=float(
                rospy.get_param("~switch_back_stable_time", 10.0)
            ),
            max_horizontal_variance=float(
                rospy.get_param("~max_horizontal_variance", 10.0)
            ),
            publish_no_fix=bool(rospy.get_param("~publish_no_fix", True)),
        )
        self.policy = GpsSelectorPolicy(cfg)
        self._last_selected = None

        # Absolute topic names (leading /) so launch remaps are not required.
        self.pub_out = rospy.Publisher(self.output_topic, NavSatFix, queue_size=10)
        self.pub_src = rospy.Publisher(
            self.selected_source_topic, String, queue_size=1, latch=True
        )
        self.pub_status = rospy.Publisher(self.status_topic, String, queue_size=10)

        rospy.Subscriber(self.onboard_topic, NavSatFix, self._on_onboard, queue_size=10)
        rospy.Subscriber(self.buoy_topic, NavSatFix, self._on_buoy, queue_size=10)

        self._publish_selected(Source.NO_VALID_SOURCE, force=True)
        rospy.loginfo(
            "gps_selector: onboard=%s buoy=%s output=%s selected_source=%s",
            self.onboard_topic,
            self.buoy_topic,
            self.output_topic,
            self.selected_source_topic,
        )
        if self.output_topic.rstrip("/").endswith("/navigator/gps"):
            rospy.logwarn(
                "gps_selector: output_topic is navigator/gps — Phase 3 tests "
                "should use /sparus2/gps_selector/test_output"
            )

        self._timer = rospy.Timer(rospy.Duration(0.2), self._on_timer)

    def _header_stamp_sec(self, msg):
        try:
            sec = float(msg.header.stamp.to_sec())
        except Exception:
            return None
        if not math.isfinite(sec) or sec <= 0.0:
            return None
        return sec

    def _on_onboard(self, msg):
        self.policy.ingest(
            Source.ONBOARD,
            navsat_msg_to_dict(msg),
            rospy.get_time(),
            self._header_stamp_sec(msg),
        )
        self._apply(self.policy.tick(rospy.get_time()))

    def _on_buoy(self, msg):
        self.policy.ingest(
            Source.BUOY_FALLBACK,
            navsat_msg_to_dict(msg),
            rospy.get_time(),
            self._header_stamp_sec(msg),
        )
        self._apply(self.policy.tick(rospy.get_time()))

    def _on_timer(self, _evt):
        self._apply(self.policy.tick(rospy.get_time()))

    def _publish_selected(self, selected, force=False):
        if (not force) and self._last_selected == selected:
            return
        self._last_selected = selected
        msg = String(data=selected.value if isinstance(selected, Source) else str(selected))
        self.pub_src.publish(msg)

    def _dict_to_navsat(self, d):
        msg = NavSatFix()
        stamp_unix = d.get("stamp_unix")
        if stamp_unix is not None and math.isfinite(float(stamp_unix)):
            msg.header.stamp = rospy.Time.from_sec(float(stamp_unix))
        else:
            msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = str(d.get("frame_id") or "")
        msg.status.status = int(d.get("status", NavSatStatus.STATUS_NO_FIX))
        msg.status.service = int(d.get("service", NavSatStatus.SERVICE_GPS))
        msg.latitude = float(d["latitude"])
        msg.longitude = float(d["longitude"])
        msg.altitude = float(d["altitude"])
        cov = list(d.get("position_covariance") or [0.0] * 9)
        if len(cov) < 9:
            cov = (cov + [0.0] * 9)[:9]
        msg.position_covariance = cov
        msg.position_covariance_type = int(
            d.get("position_covariance_type", NavSatFix.COVARIANCE_TYPE_UNKNOWN)
        )
        return msg

    def _apply(self, decision):
        if decision.transitioned:
            prev = decision.previous.value if decision.previous else "?"
            rospy.loginfo(
                "gps_selector: %s -> %s: %s",
                prev,
                decision.selected.value,
                decision.reason,
            )
            self._publish_selected(decision.selected, force=True)
        else:
            self._publish_selected(decision.selected, force=False)

        # Concise status string (not used for selection)
        st = decision.status
        status_line = (
            "selected={selected} onboard_valid={onboard_valid} "
            "buoy_valid={buoy_valid} onboard_reject={onboard_reject} "
            "buoy_reject={buoy_reject} onboard_cov_unknown={onboard_cov_unknown} "
            "buoy_cov_unknown={buoy_cov_unknown} reason={reason}"
        ).format(**st)
        self.pub_status.publish(String(data=status_line))

        if decision.publish and decision.output_msg is not None:
            self.pub_out.publish(self._dict_to_navsat(decision.output_msg))


def main():
    rospy.init_node("gps_selector")
    GpsSelectorNode()
    rospy.spin()


if __name__ == "__main__":
    main()
