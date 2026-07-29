"""Sparus2 buoy GNSS helpers (stdlib NMEA parsing + GPS selector policy)."""

from sparus2_buoy_gnss.nmea import (  # noqa: F401
    LineBuffer,
    NmeaFixState,
    nmea_checksum_ok,
    dm_to_deg,
    parse_nmea_sentence,
    build_nav_sat_fix_dict,
    build_gps_data_dict,
)

from sparus2_buoy_gnss.gps_selector import (  # noqa: F401
    GpsSelectorPolicy,
    SelectorConfig,
    Source,
)
