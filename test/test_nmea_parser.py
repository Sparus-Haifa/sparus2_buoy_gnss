#!/usr/bin/env python3
"""Unit tests for buoy GNSS NMEA parsing (no live ROS / GNSS required)."""

from __future__ import annotations

import math
import os
import sys
import unittest

# Allow running without sourcing devel space.
_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

from sparus2_buoy_gnss.nmea import (  # noqa: E402
    COVARIANCE_TYPE_APPROXIMATED,
    COVARIANCE_TYPE_DIAGONAL_KNOWN,
    COVARIANCE_TYPE_UNKNOWN,
    STATUS_FIX,
    STATUS_NO_FIX,
    LineBuffer,
    NmeaFixState,
    build_gps_data_dict,
    build_nav_sat_fix_dict,
    dm_to_deg,
    nmea_checksum_ok,
    parse_nmea_sentence,
)


def _xor_csum(body: str) -> str:
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    return f"{calc:02X}"


def make_sentence(body: str) -> str:
    """body without leading $ and without *checksum."""
    return f"${body}*{_xor_csum(body)}"


class TestChecksum(unittest.TestCase):
    def test_valid_gpgga(self):
        # Known valid sentence
        s = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47"
        ok, calc, given = nmea_checksum_ok(s)
        self.assertTrue(ok)
        self.assertEqual(calc, given)

    def test_valid_gngga_generated(self):
        s = make_sentence("GNGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,")
        ok, _, _ = nmea_checksum_ok(s)
        self.assertTrue(ok)

    def test_invalid_checksum(self):
        s = "$GNGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,*00"
        ok, calc, given = nmea_checksum_ok(s)
        self.assertFalse(ok)
        self.assertNotEqual(calc, given)

    def test_malformed_no_star(self):
        ok, _, _ = nmea_checksum_ok("$GNGGA,1,2,3")
        self.assertFalse(ok)


class TestLatLon(unittest.TestCase):
    def test_north_east(self):
        lat = dm_to_deg("4717.11399", "N")
        lon = dm_to_deg("00833.91590", "E")
        self.assertAlmostEqual(lat, 47.0 + 17.11399 / 60.0, places=7)
        self.assertAlmostEqual(lon, 8.0 + 33.91590 / 60.0, places=7)

    def test_south_west(self):
        lat = dm_to_deg("4124.8963", "S")
        lon = dm_to_deg("08151.6838", "W")
        self.assertLess(lat, 0)
        self.assertLess(lon, 0)

    def test_empty(self):
        self.assertIsNone(dm_to_deg("", "N"))
        self.assertIsNone(dm_to_deg("4717.11", ""))


class TestParseGga(unittest.TestCase):
    def test_valid_gngga(self):
        state = NmeaFixState()
        s = make_sentence(
            "GNGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,"
        )
        self.assertTrue(parse_nmea_sentence(s, state))
        self.assertTrue(state.has_valid_fix())
        self.assertEqual(state.fix_quality, 1)
        self.assertEqual(state.sats_used, 8)
        self.assertAlmostEqual(state.hdop, 1.01)
        self.assertAlmostEqual(state.altitude, 499.6)
        fields = build_nav_sat_fix_dict(state, "sparus2/buoy_gnss")
        self.assertEqual(fields["status"], STATUS_FIX)
        self.assertFalse(math.isnan(fields["latitude"]))
        # HAE = alt + geoid separation
        self.assertAlmostEqual(fields["altitude"], 499.6 + 48.0, places=3)
        self.assertEqual(fields["position_covariance_type"], COVARIANCE_TYPE_APPROXIMATED)

    def test_valid_gpgga(self):
        state = NmeaFixState()
        s = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47"
        self.assertTrue(parse_nmea_sentence(s, state))
        self.assertEqual(state.last_talker, "GP")
        self.assertTrue(state.has_valid_fix())

    def test_no_fix_gga_does_not_use_zero_zero(self):
        state = NmeaFixState()
        s = make_sentence("GNGGA,,,,,,0,00,99.99,,,,,,")
        self.assertTrue(parse_nmea_sentence(s, state))
        self.assertFalse(state.has_valid_fix())
        self.assertIsNone(state.latitude)
        self.assertIsNone(state.longitude)
        fields = build_nav_sat_fix_dict(state, "sparus2/buoy_gnss")
        self.assertEqual(fields["status"], STATUS_NO_FIX)
        self.assertTrue(math.isnan(fields["latitude"]))
        self.assertTrue(math.isnan(fields["longitude"]))
        self.assertEqual(fields["position_covariance_type"], COVARIANCE_TYPE_UNKNOWN)

    def test_bad_checksum_rejected(self):
        state = NmeaFixState()
        s = "$GNGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,*00"
        self.assertFalse(parse_nmea_sentence(s, state))
        self.assertIsNone(state.latitude)


class TestRmcGsaGst(unittest.TestCase):
    def test_rmc_void(self):
        state = NmeaFixState()
        s = make_sentence("GNRMC,,V,,,,,,,,,,N,V")
        self.assertTrue(parse_nmea_sentence(s, state))
        self.assertFalse(state.rmc_valid)
        self.assertFalse(state.has_valid_fix())

    def test_rmc_active_with_date(self):
        state = NmeaFixState()
        s = make_sentence(
            "GNRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W"
        )
        self.assertTrue(parse_nmea_sentence(s, state))
        self.assertTrue(state.rmc_valid)
        self.assertEqual(state.date_utc, "230394")
        self.assertTrue(state.has_valid_fix())
        fields = build_nav_sat_fix_dict(state, "f")
        self.assertIsNotNone(fields["stamp_unix"])

    def test_gsa_hdop(self):
        state = NmeaFixState()
        s = make_sentence("GNGSA,A,3,04,05,,,,,,,,,,,1.5,1.2,0.8,1")
        self.assertTrue(parse_nmea_sentence(s, state))
        self.assertEqual(state.mode_fix, 3)
        self.assertAlmostEqual(state.hdop, 1.2)
        self.assertAlmostEqual(state.pdop, 1.5)

    def test_gst_covariance(self):
        state = NmeaFixState()
        # First a fix
        gga = make_sentence(
            "GNGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,"
        )
        parse_nmea_sentence(gga, state)
        gst = make_sentence("GPGST,092725.00,3.2,6.6,4.7,47.3,5.8,5.6,22.0")
        self.assertTrue(parse_nmea_sentence(gst, state))
        fields = build_nav_sat_fix_dict(state, "f")
        self.assertEqual(fields["position_covariance_type"], COVARIANCE_TYPE_DIAGONAL_KNOWN)
        self.assertAlmostEqual(fields["position_covariance"][0], 5.8 ** 2, places=3)
        self.assertAlmostEqual(fields["position_covariance"][4], 5.6 ** 2, places=3)

    def test_gsv_sats_in_view(self):
        state = NmeaFixState()
        s = make_sentence("GPGSV,2,1,06,14,,,08,25,,,08,26,,,10,27,,,15,1")
        self.assertTrue(parse_nmea_sentence(s, state))
        self.assertEqual(state.sats_in_view_by_talker["GP"], 6)
        self.assertEqual(state.total_sats_in_view(), 6)


class TestEpochAndGpsData(unittest.TestCase):
    def test_gga_sets_epoch_rmc_does_not(self):
        state = NmeaFixState()
        rmc = make_sentence(
            "GNRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W"
        )
        self.assertTrue(parse_nmea_sentence(rmc, state))
        self.assertFalse(state.epoch_complete)
        self.assertTrue(state.updated_aux)
        gga = make_sentence(
            "GNGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"
        )
        self.assertTrue(parse_nmea_sentence(gga, state))
        self.assertTrue(state.epoch_complete)

    def test_coherent_gps_data_from_mixed_sentences(self):
        state = NmeaFixState()
        parse_nmea_sentence(
            make_sentence(
                "GNRMC,092725.00,A,4717.11399,N,00833.91590,E,0.1,45.0,260726,,"
            ),
            state,
        )
        parse_nmea_sentence(
            make_sentence("GNGSA,A,3,04,05,,,,,,,,,,,1.5,1.2,0.8,1"), state
        )
        parse_nmea_sentence(
            make_sentence("GPGSV,1,1,07,11,,,08,12,,,09,13,,,17,1"), state
        )
        parse_nmea_sentence(
            make_sentence(
                "GNGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,"
            ),
            state,
        )
        data = build_gps_data_dict(state, "sparus2/buoy_gnss")
        self.assertTrue(data["has_fix"])
        self.assertEqual(data["fix_quality"], 1)
        self.assertEqual(data["number_of_satellites"], 8)
        self.assertAlmostEqual(data["hdop"], 1.01)  # GGA overwrote GSA hdop
        self.assertEqual(data["time_utc"], "092725.00")
        self.assertEqual(data["date_utc"], "260726")
        self.assertAlmostEqual(data["heading"], 45.0)  # RMC course -> heading
        self.assertEqual(data["sats_in_view"], 7)  # not in GPSData msg; extra field
        self.assertAlmostEqual(data["pdop"], 1.5)
        self.assertTrue(data["raw_gpgga"].startswith("$GNGGA"))
        # NavSatFix still uses NaN for no-fix; GPSData uses 0 convention when invalid
        state2 = NmeaFixState()
        parse_nmea_sentence(make_sentence("GNGGA,,,,,,0,00,99.99,,,,,,"), state2)
        data2 = build_gps_data_dict(state2, "f")
        self.assertEqual(data2["latitude"], 0.0)
        self.assertEqual(data2["fix_quality"], 0)


class TestLineBuffer(unittest.TestCase):
    def test_partial_and_multi(self):
        buf = LineBuffer()
        out = buf.feed(b"$GNGGA,1,2*")
        self.assertEqual(out, [])
        out = buf.feed(b"56\r\n$GNRMC,3,4*12\n$GLGSA,")
        self.assertEqual(out, ["$GNGGA,1,2*56", "$GNRMC,3,4*12"])
        out = buf.feed(b"x*00\r")
        self.assertEqual(out, ["$GLGSA,x*00"])

    def test_crlf(self):
        buf = LineBuffer()
        out = buf.feed(b"$A*00\r\n$B*01\r\n")
        self.assertEqual(out, ["$A*00", "$B*01"])


if __name__ == "__main__":
    unittest.main()
