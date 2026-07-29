#!/usr/bin/env python3
"""Unit tests for GPS selector policy (no live ROS required)."""

from __future__ import annotations

import math
import os
import sys
import unittest

_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

from sparus2_buoy_gnss.gps_selector import (  # noqa: E402
    COVARIANCE_TYPE_UNKNOWN,
    GpsSelectorPolicy,
    SelectorConfig,
    Source,
)


def _fix(
    lat=32.8,
    lon=34.9,
    status=0,
    var=1.0,
    cov_type=1,
    frame="onboard",
):
    cov = [0.0] * 9
    cov[0] = var
    cov[4] = var
    cov[8] = var
    return {
        "frame_id": frame,
        "status": status,
        "service": 1,
        "latitude": lat,
        "longitude": lon,
        "altitude": 10.0,
        "position_covariance": cov,
        "position_covariance_type": cov_type,
    }


def _feed_live(policy, source, msg, t0, n=2, dt=0.5, stamp_lag=0.05):
    """Feed n live messages with increasing header stamps near recv_time."""
    for i in range(n):
        t = t0 + i * dt
        policy.ingest(source, msg, t, t - stamp_lag)


class TestGpsSelector(unittest.TestCase):
    def setUp(self):
        self.cfg = SelectorConfig(
            message_timeout=3.0,
            onboard_invalid_grace=2.0,
            switch_back_stable_time=10.0,
            max_horizontal_variance=10.0,
            publish_no_fix=True,
            min_live_messages=2,
        )
        self.pol = GpsSelectorPolicy(self.cfg)

    def test_01_startup_both_valid_selects_onboard(self):
        _feed_live(self.pol, Source.ONBOARD, _fix(frame="onboard"), 0.0)
        _feed_live(self.pol, Source.BUOY_FALLBACK, _fix(frame="buoy"), 0.1)
        d = self.pol.tick(1.0)
        self.assertEqual(d.selected, Source.ONBOARD)
        self.assertTrue(d.publish)
        self.assertEqual(d.output_msg["frame_id"], "onboard")

    def test_02_startup_only_buoy_after_grace(self):
        _feed_live(self.pol, Source.BUOY_FALLBACK, _fix(frame="buoy"), 0.0)
        d0 = self.pol.tick(0.5)
        self.assertEqual(d0.selected, Source.NO_VALID_SOURCE)
        d1 = self.pol.tick(2.0)
        self.assertEqual(d1.selected, Source.BUOY_FALLBACK)
        self.assertEqual(d1.output_msg["frame_id"], "buoy")

    def test_03_brief_onboard_loss_no_switch(self):
        _feed_live(self.pol, Source.ONBOARD, _fix(), 0.0)
        _feed_live(self.pol, Source.BUOY_FALLBACK, _fix(frame="buoy"), 0.1)
        self.assertEqual(self.pol.tick(1.0).selected, Source.ONBOARD)
        # Onboard last live at t=0.5; after message_timeout it becomes invalid.
        self.pol.ingest(Source.BUOY_FALLBACK, _fix(frame="buoy"), 3.6, 3.55)
        d_stale = self.pol.tick(3.6)
        self.assertEqual(d_stale.selected, Source.ONBOARD)
        self.pol.ingest(Source.BUOY_FALLBACK, _fix(frame="buoy"), 5.0, 4.95)
        d = self.pol.tick(5.0)  # ~1.4 s into grace
        self.assertEqual(d.selected, Source.ONBOARD)

    def test_04_onboard_invalid_longer_than_grace_switches_to_buoy(self):
        _feed_live(self.pol, Source.ONBOARD, _fix(), 0.0)
        _feed_live(self.pol, Source.BUOY_FALLBACK, _fix(frame="buoy"), 0.1)
        self.assertEqual(self.pol.tick(1.0).selected, Source.ONBOARD)
        t = 1.0
        d = None
        while t < 6.0:
            t += 0.5
            self.pol.ingest(Source.BUOY_FALLBACK, _fix(frame="buoy"), t, t - 0.05)
            d = self.pol.tick(t)
        self.assertEqual(d.selected, Source.BUOY_FALLBACK)

    def test_05_onboard_recovery_shorter_than_10s_no_switch_back(self):
        _feed_live(self.pol, Source.BUOY_FALLBACK, _fix(frame="buoy"), 0.0)
        self.pol.tick(2.0)
        self.assertEqual(self.pol.selected, Source.BUOY_FALLBACK)
        for t in [2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 6.5, 7.0]:
            self.pol.ingest(Source.ONBOARD, _fix(), t, t - 0.05)
            self.pol.ingest(Source.BUOY_FALLBACK, _fix(frame="buoy"), t + 0.01, t)
            d = self.pol.tick(t)
        self.assertEqual(d.selected, Source.BUOY_FALLBACK)

    def test_06_ten_seconds_continuous_recovery_switches_back(self):
        _feed_live(self.pol, Source.BUOY_FALLBACK, _fix(frame="buoy"), 0.0)
        self.pol.tick(2.0)
        self.assertEqual(self.pol.selected, Source.BUOY_FALLBACK)
        t = 2.0
        d = None
        while t < 13.0:
            t += 0.5
            self.pol.ingest(Source.ONBOARD, _fix(), t, t - 0.05)
            self.pol.ingest(Source.BUOY_FALLBACK, _fix(frame="buoy"), t + 0.01, t)
            d = self.pol.tick(t)
        self.assertEqual(d.selected, Source.ONBOARD)

    def test_07_recovery_timer_resets_after_onboard_failure(self):
        _feed_live(self.pol, Source.BUOY_FALLBACK, _fix(frame="buoy"), 0.0)
        self.pol.tick(2.0)
        t = 2.0
        while t < 10.0:
            t += 0.5
            self.pol.ingest(Source.ONBOARD, _fix(), t, t - 0.05)
            self.pol.ingest(Source.BUOY_FALLBACK, _fix(frame="buoy"), t + 0.01, t)
            self.pol.tick(t)
        # Gap in onboard (stale)
        t = 14.0
        self.pol.ingest(Source.BUOY_FALLBACK, _fix(frame="buoy"), t, t - 0.05)
        self.pol.tick(t)
        self.assertEqual(self.pol.selected, Source.BUOY_FALLBACK)
        d = None
        for _ in range(10):
            t += 0.5
            self.pol.ingest(Source.ONBOARD, _fix(), t, t - 0.05)
            self.pol.ingest(Source.BUOY_FALLBACK, _fix(frame="buoy"), t + 0.01, t)
            d = self.pol.tick(t)
        self.assertEqual(d.selected, Source.BUOY_FALLBACK)

    def test_08_buoy_failure_while_onboard_valid_immediate_onboard(self):
        _feed_live(self.pol, Source.BUOY_FALLBACK, _fix(frame="buoy"), 0.0)
        self.pol.tick(2.0)
        self.assertEqual(self.pol.selected, Source.BUOY_FALLBACK)
        last_buoy_t = 2.0
        t = 2.0
        d = None
        for _ in range(8):
            t += 0.5
            self.pol.ingest(Source.ONBOARD, _fix(), t, t - 0.05)
            d = self.pol.tick(t)
        self.assertGreaterEqual(t - last_buoy_t, self.cfg.message_timeout)
        self.assertEqual(d.selected, Source.ONBOARD)
        # Final tick may report hold reason; ensure we are not waiting on 10s recovery
        self.assertLess(t - 2.5, self.cfg.switch_back_stable_time)

    def test_09_both_invalid_no_valid_source(self):
        _feed_live(self.pol, Source.ONBOARD, _fix(), 0.0)
        self.pol.tick(0.5)
        # After timeout + grace with no buoy → NO_VALID_SOURCE
        d = self.pol.tick(6.0)
        self.assertEqual(d.selected, Source.NO_VALID_SOURCE)

    def test_10_covariance_above_10_rejected(self):
        msg = _fix(var=10.1)
        self.pol.ingest(Source.ONBOARD, msg, 0.0, -0.05)
        self.pol.ingest(Source.ONBOARD, msg, 0.5, 0.45)
        d = self.pol.tick(1.0)
        self.assertFalse(self.pol.onboard.last_valid)
        self.assertEqual(self.pol.onboard.last_reject_reason, "covariance_too_large")
        self.assertEqual(d.selected, Source.NO_VALID_SOURCE)

    def test_11_covariance_below_10_accepted(self):
        msg = _fix(var=9.9)
        _feed_live(self.pol, Source.ONBOARD, msg, 0.0)
        d = self.pol.tick(1.0)
        self.assertEqual(d.selected, Source.ONBOARD)

    def test_12_unknown_covariance_not_auto_rejected(self):
        msg = _fix(cov_type=COVARIANCE_TYPE_UNKNOWN, var=999.0)
        _feed_live(self.pol, Source.ONBOARD, msg, 0.0)
        d = self.pol.tick(1.0)
        self.assertEqual(d.selected, Source.ONBOARD)
        self.assertTrue(self.pol.onboard.cov_unknown)

    def test_13_latched_message_not_live(self):
        msg = _fix()
        self.pol.ingest(Source.ONBOARD, msg, 1.0, 1.0)
        self.pol.ingest(Source.ONBOARD, msg, 1.1, 1.0)  # same stamp = latched
        d = self.pol.tick(1.2)
        self.assertEqual(self.pol.onboard.live_count, 1)
        self.assertFalse(self.pol.onboard.last_valid)
        self.assertEqual(d.selected, Source.NO_VALID_SOURCE)

    def test_14_invalid_lat_lon_rejected(self):
        msg = _fix(lat=float("nan"), lon=34.9)
        self.pol.ingest(Source.ONBOARD, msg, 0.0, -0.05)
        self.pol.ingest(Source.ONBOARD, msg, 0.5, 0.45)
        self.pol.tick(1.0)
        self.assertEqual(self.pol.onboard.last_reject_reason, "illegal_lat_lon")

        msg2 = _fix(lat=120.0, lon=34.9)
        self.pol.ingest(Source.ONBOARD, msg2, 1.5, 1.45)
        self.pol.ingest(Source.ONBOARD, msg2, 2.0, 1.95)
        self.pol.tick(2.1)
        self.assertEqual(self.pol.onboard.last_reject_reason, "illegal_lat_lon")

    def test_15_no_stale_position_after_both_fail(self):
        _feed_live(self.pol, Source.ONBOARD, _fix(), 0.0)
        d_ok = self.pol.tick(0.5)
        self.assertTrue(d_ok.publish)
        self.assertFalse(math.isnan(d_ok.output_msg["latitude"]))
        d = self.pol.tick(6.0)
        self.assertEqual(d.selected, Source.NO_VALID_SOURCE)
        self.assertTrue(d.publish)
        self.assertTrue(math.isnan(d.output_msg["latitude"]))
        self.assertEqual(d.output_msg["status"], -1)


if __name__ == "__main__":
    unittest.main()
