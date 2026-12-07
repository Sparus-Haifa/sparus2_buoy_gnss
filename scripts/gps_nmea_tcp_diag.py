#!/usr/bin/env python3
"""Standalone TCP NMEA diagnostic client for the buoy GPS module.

Connects to 192.168.1.90:5002 (RP2350 modem bridge GPS port; configurable), prints raw NMEA sentences,
and emits concise parsed summaries for position / satellite updates.

Uses only the Python standard library.
"""

from __future__ import annotations

import argparse
import socket
import sys
import time
from typing import Dict, List, Optional, Tuple


DEFAULT_HOST = "192.168.1.90"
DEFAULT_PORT = 5002

FIX_QUALITY = {
    "0": "invalid",
    "1": "GPS",
    "2": "DGPS",
    "3": "PPS",
    "4": "RTK fixed",
    "5": "RTK float",
    "6": "estimated",
    "7": "manual",
    "8": "simulation",
}

MODE_FIX = {"1": "no fix", "2": "2D", "3": "3D"}


def nmea_checksum_ok(sentence: str) -> Tuple[bool, Optional[str], Optional[str]]:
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
    if not dm or not hemi:
        return None
    try:
        val = float(dm)
    except ValueError:
        return None
    deg = int(val // 100)
    minutes = val - deg * 100
    out = deg + minutes / 60.0
    if hemi in ("S", "W"):
        out = -out
    return out


def fmt_latlon(lat: Optional[float], lon: Optional[float]) -> str:
    if lat is None or lon is None:
        return "n/a"
    return f"{lat:.7f},{lon:.7f}"


def parse_sentence(sentence: str, state: Dict[str, object]) -> Optional[str]:
    """Update state from one NMEA sentence. Return a summary label or None."""
    ok, calc, given = nmea_checksum_ok(sentence)
    state["last_checksum_ok"] = ok
    if not ok:
        return f"checksum FAIL calc={calc} given={given}"

    body = sentence[1:].split("*", 1)[0]
    fields = body.split(",")
    if not fields or len(fields[0]) < 5:
        return None

    talker = fields[0][:2]
    typ = fields[0][2:]
    summary_kind = None

    if typ == "GGA" and len(fields) >= 11:
        state["utc"] = fields[1] or state.get("utc")
        lat = dm_to_deg(fields[2], fields[3])
        lon = dm_to_deg(fields[4], fields[5])
        if lat is not None:
            state["lat"] = lat
        if lon is not None:
            state["lon"] = lon
        state["fix_quality"] = fields[6]
        state["sats_used"] = fields[7]
        state["hdop"] = fields[8]
        state["alt"] = fields[9] or None
        state["alt_unit"] = fields[10] or None
        summary_kind = "position"

    elif typ == "RMC" and len(fields) >= 10:
        state["utc"] = fields[1] or state.get("utc")
        state["status"] = fields[2]
        lat = dm_to_deg(fields[3], fields[4]) if fields[3] else None
        lon = dm_to_deg(fields[5], fields[6]) if fields[5] else None
        if lat is not None:
            state["lat"] = lat
        if lon is not None:
            state["lon"] = lon
        state["speed_kn"] = fields[7] or None
        state["cog"] = fields[8] or None
        state["date"] = fields[9] or None
        summary_kind = "position"

    elif typ == "VTG" and len(fields) >= 8:
        state["cog"] = fields[1] or state.get("cog")
        state["speed_kn"] = fields[5] or state.get("speed_kn")
        state["speed_kmh"] = fields[7] or None
        summary_kind = "position"

    elif typ == "GSA" and len(fields) >= 18:
        state["mode_fix"] = fields[2]
        state["pdop"] = fields[15] or state.get("pdop")
        state["hdop"] = fields[16] or state.get("hdop")
        state["vdop"] = fields[17] or state.get("vdop")
        if len(fields) > 18 and fields[18]:
            state["gnss_system"] = fields[18]
        summary_kind = "satellite"

    elif typ == "GSV" and len(fields) >= 4:
        try:
            siv = int(fields[3]) if fields[3] else None
        except ValueError:
            siv = None
        key = {
            "GP": "sats_in_view_gps",
            "GL": "sats_in_view_glonass",
            "GA": "sats_in_view_galileo",
            "GB": "sats_in_view_beidou",
            "GQ": "sats_in_view_qzss",
            "GN": "sats_in_view_gn",
        }.get(talker)
        if key is not None:
            state[key] = siv
        # Only summarize on first message of a multi-sentence GSV group.
        if fields[2] in ("1", "01"):
            summary_kind = "satellite"

    elif typ == "GLL" and len(fields) >= 7:
        lat = dm_to_deg(fields[1], fields[2])
        lon = dm_to_deg(fields[3], fields[4])
        if lat is not None:
            state["lat"] = lat
        if lon is not None:
            state["lon"] = lon
        state["utc"] = fields[5] or state.get("utc")
        state["status"] = fields[6] or state.get("status")
        summary_kind = "position"

    return summary_kind


def format_summary(kind: str, state: Dict[str, object]) -> str:
    fq = str(state.get("fix_quality") or "")
    mode = str(state.get("mode_fix") or "")
    status = state.get("status")
    utc = state.get("utc") or "n/a"
    date = state.get("date") or ""
    time_s = f"{date} {utc}".strip() if date else str(utc)

    if kind == "position":
        return (
            f"[POS] time={time_s} "
            f"ll={fmt_latlon(state.get('lat'), state.get('lon'))} "  # type: ignore[arg-type]
            f"status={status or 'n/a'} "
            f"fix={fq or 'n/a'}({FIX_QUALITY.get(fq, '?')}) "
            f"sats_used={state.get('sats_used') or 'n/a'} "
            f"hdop={state.get('hdop') or 'n/a'} "
            f"alt={state.get('alt') or 'n/a'}{state.get('alt_unit') or ''} "
            f"spd_kn={state.get('speed_kn') or 'n/a'} "
            f"cog={state.get('cog') or 'n/a'}"
        )

    # satellite
    return (
        f"[SAT] mode={mode or 'n/a'}({MODE_FIX.get(mode, '?')}) "
        f"sats_used={state.get('sats_used') or 'n/a'} "
        f"view GP={state.get('sats_in_view_gps')} "
        f"GL={state.get('sats_in_view_glonass')} "
        f"GA={state.get('sats_in_view_galileo')} "
        f"GB={state.get('sats_in_view_beidou')} "
        f"hdop={state.get('hdop') or 'n/a'} "
        f"pdop={state.get('pdop') or 'n/a'} "
        f"vdop={state.get('vdop') or 'n/a'}"
    )


def connect(host: str, port: int, connect_timeout_s: float, read_timeout_s: float) -> socket.socket:
    sock = socket.create_connection((host, port), timeout=connect_timeout_s)
    sock.settimeout(read_timeout_s)
    return sock


def pop_line(buf: bytes) -> Tuple[Optional[bytes], bytes]:
    """Split one line from buf at the earliest CR/LF boundary."""
    best_idx = -1
    best_sep = b""
    for sep in (b"\r\n", b"\n", b"\r"):
        idx = buf.find(sep)
        if idx == -1:
            continue
        # Prefer the earliest index; at the same index prefer the longer sep (CRLF).
        if best_idx == -1 or idx < best_idx or (idx == best_idx and len(sep) > len(best_sep)):
            best_idx = idx
            best_sep = sep
    if best_idx == -1:
        return None, buf
    return buf[:best_idx], buf[best_idx + len(best_sep) :]


def run(args: argparse.Namespace) -> int:
    state: Dict[str, object] = {}
    buf = b""
    sentences = 0
    reconnects = 0
    sock: Optional[socket.socket] = None
    deadline = time.monotonic() + args.duration if args.duration > 0 else None

    print(
        f"Connecting to {args.host}:{args.port} "
        f"(connect_timeout={args.connect_timeout}s, "
        f"read_timeout={args.read_timeout}s, "
        f"reconnect_delay={args.reconnect_delay}s)",
        flush=True,
    )

    try:
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                print(f"Duration reached ({args.duration}s). Exiting.", flush=True)
                break
            if args.max_sentences > 0 and sentences >= args.max_sentences:
                print(f"Max sentences reached ({args.max_sentences}). Exiting.", flush=True)
                break

            if sock is None:
                try:
                    sock = connect(
                        args.host,
                        args.port,
                        args.connect_timeout,
                        args.read_timeout,
                    )
                    print(f"TCP connected to {args.host}:{args.port}", flush=True)
                except (OSError, socket.timeout) as exc:
                    reconnects += 1
                    print(
                        f"Connect failed ({exc}); retry in {args.reconnect_delay}s "
                        f"(attempt {reconnects})",
                        flush=True,
                    )
                    time.sleep(args.reconnect_delay)
                    continue

            try:
                chunk = sock.recv(4096)
                if not chunk:
                    raise ConnectionError("peer closed connection")
                buf += chunk
            except socket.timeout:
                # Idle read timeout — keep waiting unless duration expired.
                continue
            except (OSError, ConnectionError) as exc:
                print(f"TCP error: {exc}; reconnecting...", flush=True)
                try:
                    sock.close()
                except OSError:
                    pass
                sock = None
                buf = b""
                reconnects += 1
                time.sleep(args.reconnect_delay)
                continue

            while True:
                line, buf = pop_line(buf)
                if line is None:
                    break
                sentence = line.decode("ascii", errors="replace").strip()
                if not sentence:
                    continue
                if not sentence.startswith("$"):
                    print(f"RAW(non-nmea): {sentence!r}", flush=True)
                    continue

                sentences += 1
                print(f"RAW: {sentence}", flush=True)
                kind = parse_sentence(sentence, state)
                if kind in ("position", "satellite"):
                    print(format_summary(kind, state), flush=True)
                elif kind and kind.startswith("checksum"):
                    print(f"[WARN] {kind} | {sentence}", flush=True)

                if args.max_sentences > 0 and sentences >= args.max_sentences:
                    break

    except KeyboardInterrupt:
        print("\nInterrupted.", flush=True)
    finally:
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    print(
        f"Done. sentences={sentences} reconnects={reconnects} "
        f"last_ll={fmt_latlon(state.get('lat'), state.get('lon'))}",  # type: ignore[arg-type]
        flush=True,
    )
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="TCP NMEA GPS diagnostic client")
    p.add_argument("--host", default=DEFAULT_HOST)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument(
        "--connect-timeout",
        type=float,
        default=3.0,
        help="TCP connect timeout seconds",
    )
    p.add_argument(
        "--read-timeout",
        type=float,
        default=5.0,
        help="Socket read timeout seconds (prevents indefinite hang)",
    )
    p.add_argument(
        "--reconnect-delay",
        type=float,
        default=2.0,
        help="Delay between reconnect attempts",
    )
    p.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Stop after N seconds (0 = run until interrupted / max-sentences)",
    )
    p.add_argument(
        "--max-sentences",
        type=int,
        default=0,
        help="Stop after N NMEA sentences (0 = unlimited)",
    )
    return p


def main(argv: Optional[List[str]] = None) -> int:
    return run(build_parser().parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
