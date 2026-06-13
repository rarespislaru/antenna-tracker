"""
gps_logger.py — MAX-M10Q GPS Library for Raspberry Pi 4
========================================================

Provides a clean, importable API for configuring and reading a u-blox MAX-M10Q
GPS module over UART, using UBX binary protocol for configuration and NMEA for
position data.

Quick start
-----------
    from gps import GpsLogger, GpsState

    def on_fix(state: GpsState):
        print(f"Fix: {state.latitude:+.7f}, {state.longitude:+.7f}")

    logger = GpsLogger(uart="/dev/ttyAMA0", on_fix=on_fix)
    logger.start()          # blocks; Ctrl-C to stop
    logger.close()

Advanced
--------
    logger = GpsLogger(
        uart="/dev/ttyAMA0",
        baud=9600,
        reset_pin=27,
        factory_reset=False,
        status_interval=15,
        on_fix=on_fix,
        on_sentence=lambda s: print(s),
        on_status=lambda state: ...,   # called every status_interval seconds
    )
    logger.start()

Requirements
------------
    pip install pyserial gpiozero
"""

from __future__ import annotations

import signal
import struct
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

import serial

try:
    from gpiozero import OutputDevice
    _GPIO_AVAILABLE = True
except ImportError:
    _GPIO_AVAILABLE = False


# ---------------------------------------------------------------------------
# Public data types
# ---------------------------------------------------------------------------

@dataclass
class GpsState:
    """Snapshot of the current GPS receiver state."""
    has_fix:       bool  = False
    latitude:      float = 0.0
    longitude:     float = 0.0
    altitude:      float = 0.0
    speed_kmh:     float = 0.0
    course:        float = 0.0
    sats_in_use:   int   = 0
    sats_in_view:  int   = 0
    hdop:          float = 99.9
    utc_time:      str   = ""
    date:          str   = ""
    fix_quality:   int   = 0
    # Counters
    gga_count:     int   = 0
    rmc_count:     int   = 0
    gsv_count:     int   = 0
    ck_ok:         int   = 0
    ck_fail:       int   = 0
    sentences:     int   = 0
    # Timing
    first_gga_ts:  Optional[float] = None
    fix_ts:        Optional[float] = None
    # Per-system satellite counts keyed by NMEA talker ("$GP", "$GL", …)
    gnss_sats:     dict  = field(default_factory=dict)


# ---------------------------------------------------------------------------
# ANSI colours (used by the default display helpers)
# ---------------------------------------------------------------------------

_RST = "\033[0m"
_GRN = "\033[32m"; _YEL = "\033[33m"; _CYN = "\033[36m"
_RED = "\033[31m"; _BLD = "\033[1m";  _DIM = "\033[2m"; _MAG = "\033[35m"


# ---------------------------------------------------------------------------
# UBX helpers
# ---------------------------------------------------------------------------

def _ubx_cksum(data: bytes) -> tuple[int, int]:
    a = b = 0
    for byte in data:
        a = (a + byte) & 0xFF
        b = (b + a) & 0xFF
    return a, b


def _ubx_frame(cls: int, mid: int, payload: bytes = b"") -> bytes:
    hdr = bytes([0xB5, 0x62, cls, mid]) + struct.pack("<H", len(payload))
    ck_input = bytes([cls, mid]) + struct.pack("<H", len(payload)) + payload
    ck_a, ck_b = _ubx_cksum(ck_input)
    return hdr + payload + bytes([ck_a, ck_b])


def _read_ubx_frame(ser: serial.Serial, timeout: float) -> Optional[bytes]:
    """Read one complete, checksum-verified UBX frame; skip all other bytes."""
    deadline = time.monotonic() + timeout
    buf = bytearray()

    while time.monotonic() < deadline:
        b = ser.read(1)
        if not b:
            continue
        byte = b[0]

        if len(buf) == 0:
            if byte == 0xB5:
                buf.append(byte)
            continue
        if len(buf) == 1:
            if byte == 0x62:
                buf.append(byte)
            else:
                buf.clear()
                if byte == 0xB5:
                    buf.append(byte)
            continue

        buf.append(byte)
        if len(buf) < 6:
            continue

        plen = struct.unpack_from("<H", buf, 4)[0]
        expected = 6 + plen + 2
        if len(buf) < expected:
            continue

        ck_a, ck_b = _ubx_cksum(bytes(buf[2 : 6 + plen]))
        if ck_a != buf[expected - 2] or ck_b != buf[expected - 1]:
            buf.clear()
            continue

        return bytes(buf[:expected])

    return None


def _wait_ack(ser: serial.Serial, exp_cls: int, exp_id: int, timeout: float = 2.5) -> int:
    """Return +1=ACK, 0=NAK, -1=timeout."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        frame = _read_ubx_frame(ser, deadline - time.monotonic())
        if frame is None:
            break
        if frame[2] != 0x05:
            continue
        plen = struct.unpack_from("<H", frame, 4)[0]
        if plen != 2:
            continue
        if frame[6] != exp_cls or frame[7] != exp_id:
            continue
        return 1 if frame[3] == 0x01 else 0
    return -1


def _wait_ready(ser: serial.Serial, timeout: float = 6.0) -> bool:
    """Return True once at least one complete NMEA sentence has arrived."""
    deadline = time.monotonic() + timeout
    in_s = False
    ser.reset_input_buffer()
    while time.monotonic() < deadline:
        b = ser.read(1)
        if not b:
            continue
        c = chr(b[0])
        if c == "$":
            in_s = True
        elif c == "\n" and in_s:
            return True
    return False


# ---------------------------------------------------------------------------
# UBX configuration helpers
# ---------------------------------------------------------------------------

# All known CFG-SIGNAL keys across M10 firmware versions.
_SIGNAL_KEYS: list[tuple[int, str, str, str]] = [
    (0x10310021, "GPS_ENA",       "GPS",     "enable"),
    (0x10310001, "GPS_L1CA_ENA",  "GPS",     "L1CA"),
    (0x10310020, "SBAS_ENA",      "SBAS",    "enable"),
    (0x10310005, "SBAS_L1CA_ENA", "SBAS",    "L1CA"),
    (0x10310025, "GAL_E1_ENA",    "Galileo", "E1"),
    (0x10310024, "GAL_E5B_ENA",   "Galileo", "E5b"),
    (0x10310022, "BDS_ENA",       "BeiDou",  "enable"),
    (0x1031000D, "BDS_B1I_ENA",   "BeiDou",  "B1I"),
    (0x1031000E, "BDS_B1C_ENA",   "BeiDou",  "B1C"),
    (0x10310018, "GLO_L1_ENA",    "GLONASS", "L1"),
    (0x10310026, "QZSS_ENA",      "QZSS",    "enable"),
    (0x10310012, "QZSS_L1CA_ENA", "QZSS",    "L1CA"),
    (0x10310027, "NAVIC_ENA",     "NavIC",   "enable"),
]

# Keys we attempt to enable during configure().
_KEYS_TO_ENABLE = [
    0x10310021,  # GPS_ENA
    0x10310001,  # GPS_L1CA_ENA
    0x10310025,  # GAL_E1_ENA
    0x10310022,  # BDS_ENA
    0x1031000D,  # BDS_B1I_ENA
    0x1031000E,  # BDS_B1C_ENA
    0x10310018,  # GLO_L1_ENA
    0x10310020,  # SBAS_ENA
    0x10310005,  # SBAS_L1CA_ENA
    0x10310026,  # QZSS_ENA
    0x10310012,  # QZSS_L1CA_ENA
]


def _valget(ser: serial.Serial, key_id: int, timeout: float = 0.6) -> Optional[int]:
    """Query one CFG key from RAM; return its first byte or None if absent."""
    payload = struct.pack("<BBH", 0x00, 0x00, 0x0000) + struct.pack("<I", key_id)
    ser.write(_ubx_frame(0x06, 0x8B, payload))
    ser.flush()

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        frame = _read_ubx_frame(ser, deadline - time.monotonic())
        if frame is None:
            break
        cls, mid = frame[2], frame[3]
        plen = struct.unpack_from("<H", frame, 4)[0]
        if cls == 0x05:
            return None  # NAK — key does not exist on this firmware
        if cls == 0x06 and mid == 0x8B and plen >= 9:
            return frame[14]
    return None


def _valset(ser: serial.Serial, kv: bytes, layers: int = 0x03) -> None:
    """Send a VALSET message. layers: 0x01=RAM, 0x02=BBR, 0x03=RAM+BBR."""
    payload = bytes([0x00, layers, 0x00, 0x00]) + kv
    ser.write(_ubx_frame(0x06, 0x8A, payload))
    ser.flush()


def _ubx_factory_reset(ser: serial.Serial) -> None:
    payload = struct.pack("<HBB", 0xFFFF, 0x01, 0x00)
    ser.write(_ubx_frame(0x06, 0x04, payload))
    ser.flush()
    time.sleep(2.5)
    ser.reset_input_buffer()


def _discover_signal_keys(ser: serial.Serial, log_fn: Callable) -> dict:
    """
    Query every known CFG-SIGNAL key via VALGET.
    Returns {key_id: {"name", "system", "band", "value"}}.
    """
    log_fn(_MAG, "VALGET: discovering CFG-SIGNAL keys on firmware...")
    found: dict = {}
    seen: set = set()

    for key_id, name, system, band in _SIGNAL_KEYS:
        if key_id in seen:
            continue
        seen.add(key_id)
        val = _valget(ser, key_id)
        if val is not None:
            found[key_id] = {"name": name, "system": system, "band": band, "value": val}
            state = f"{_GRN}active{_RST}   " if val else f"{_RED}disabled{_RST}"
            print(f"  0x{key_id:08X}  {name:<20s}  {state}")
        else:
            print(f"  {_DIM}0x{key_id:08X}  {name:<20s}  N/A{_RST}")

    sys.stdout.flush()
    return found


def _configure_gnss(ser: serial.Serial, known_keys: dict, log_fn: Callable,
                    timeout_ack: float, timeout_restart: float) -> bool:
    """
    Step 1: enable all constellations whose keys exist on this firmware.
    Step 2: set dynmodel, fix rate, and NMEA sentence filter.
    Returns True on success (or timeout-with-continue), False on NAK.
    """
    # --- Step 1: constellations ---
    log_fn(_MAG, "UBX Step 1: enabling constellations (keys verified via VALGET)...")
    kv = bytearray()
    activated, missing = [], []

    for key_id in _KEYS_TO_ENABLE:
        if key_id in known_keys:
            kv += struct.pack("<I", key_id) + bytes([0x01])
            activated.append(known_keys[key_id]["name"])
        else:
            missing.append(f"0x{key_id:08X}")

    if kv:
        log_fn(_GRN, f"  Enabling: {', '.join(activated)}")
        if missing:
            log_fn(_DIM, f"  Not on firmware: {', '.join(missing)}")
        _valset(ser, bytes(kv))
        ack = _wait_ack(ser, 0x06, 0x8A, timeout_ack)
        if ack == 1:
            log_fn(_GRN, "UBX Step 1: ACK OK — constellations enabled.")
        elif ack == 0:
            log_fn(_RED, "UBX Step 1: NAK — rejected. Continuing with defaults.")
        else:
            log_fn(_YEL, "UBX Step 1: ACK timeout — possibly accepted.")
    else:
        log_fn(_YEL, "  No constellation keys found — using defaults.")

    # Wait for internal GNSS restart
    log_fn(_MAG, "UBX: waiting for internal GNSS restart...")
    if _wait_ready(ser, timeout_restart):
        log_fn(_GRN, "Module reappeared after restart.")
    else:
        log_fn(_YEL, "Restart timeout — continuing.")

    # --- Step 2: dynmodel + rate + NMEA filter ---
    log_fn(_MAG, "UBX Step 2: dynmodel + 1 Hz + NMEA filter...")

    # DYNMODEL values:
    #   0=Portable  2=Stationary  3=Pedestrian  8=Airborne4g (disables ground fix!)
    DYNMODEL = 0  # Portable — recommended for testing

    kv2 = bytes([
        # CFG-NAVSPG-DYNMODEL (0x20110021)
        0x21, 0x00, 0x11, 0x20,  DYNMODEL,
        # CFG-NAVSPG-FIXMODE = 3 (Auto 2D/3D) — allows 2D fix with 3 sats
        0x11, 0x00, 0x11, 0x20,  0x03,
        # CFG-RATE-MEAS = 1000 ms (U2 LE)
        0x01, 0x00, 0x21, 0x30,  0xE8, 0x03,
        # CFG-RATE-NAV = 1
        0x02, 0x00, 0x21, 0x30,  0x01, 0x00,
        # GGA ON
        0xBB, 0x00, 0x91, 0x20,  0x01,
        # GLL OFF
        0xCA, 0x00, 0x91, 0x20,  0x00,
        # GSA ON  (shows satellites used for fix + DOP)
        0xC0, 0x00, 0x91, 0x20,  0x01,
        # GSV ON
        0xC5, 0x00, 0x91, 0x20,  0x01,
        # RMC ON
        0xAC, 0x00, 0x91, 0x20,  0x01,
        # VTG OFF
        0xB1, 0x00, 0x91, 0x20,  0x00,
        # ZDA OFF
        0xA9, 0x00, 0x91, 0x20,  0x00,
    ])
    _valset(ser, kv2)
    ack2 = _wait_ack(ser, 0x06, 0x8A, timeout_ack)

    if ack2 == 1:
        log_fn(_GRN, f"UBX Step 2: ACK OK (dynmodel={DYNMODEL}, 1 Hz, NMEA filtered).")
        return True
    elif ack2 == 0:
        log_fn(_RED, "UBX Step 2: NAK — check VALSET keys.")
        return False
    else:
        log_fn(_YEL, "UBX Step 2: ACK timeout — continuing.")
        return True


# ---------------------------------------------------------------------------
# GPIO reset
# ---------------------------------------------------------------------------

def _gpio_reset(pin: int, log_fn: Callable) -> None:
    if not _GPIO_AVAILABLE:
        log_fn(_YEL, "Hardware reset skipped (pip install gpiozero).")
        return
    log_fn(_MAG, f"GPIO{pin}: hardware reset (Q1 inverter)...")
    dev = OutputDevice(pin, active_high=True, initial_value=False)
    dev.on()       # HIGH → RESET_LOW → module off
    time.sleep(0.25)
    dev.off()      # LOW  → RESET_HIGH → module on
    time.sleep(1.5)
    dev.close()
    log_fn(_GRN, "Hardware reset complete.")


# ---------------------------------------------------------------------------
# NMEA parsing helpers
# ---------------------------------------------------------------------------

def _nmea_valid(sentence: str) -> bool:
    star = sentence.rfind("*")
    if star < 1 or len(sentence) < star + 3:
        return False
    try:
        provided = int(sentence[star + 1 : star + 3], 16)
    except ValueError:
        return False
    computed = 0
    for c in sentence[1:star]:
        computed ^= ord(c)
    return computed == provided


def _to_decimal(raw: str, hemi: str) -> float:
    if not raw:
        return 0.0
    try:
        v = float(raw)
    except ValueError:
        return 0.0
    deg = int(v / 100)
    result = deg + (v - deg * 100) / 60.0
    if hemi in ("S", "W"):
        result = -result
    return result


# ---------------------------------------------------------------------------
# NMEA sentence parsers
# ---------------------------------------------------------------------------

def _parse_gga(fields: list[str], state: GpsState) -> None:
    if len(fields) < 10:
        return
    state.gga_count += 1
    if state.first_gga_ts is None:
        state.first_gga_ts = time.monotonic()

    if fields[1] and len(fields[1]) >= 6:
        t = fields[1]
        state.utc_time = f"{t[0:2]}:{t[2:4]}:{t[4:6]}"

    fix = int(fields[6]) if fields[6] else 0
    state.fix_quality = fix

    try:
        state.sats_in_use = int(fields[7]) if fields[7] else 0
    except ValueError:
        pass
    try:
        state.hdop = float(fields[8]) if fields[8] else 99.9
    except ValueError:
        pass

    if fix > 0:
        if not state.has_fix:
            state.fix_ts = time.monotonic()
        state.has_fix = True
        if fields[2] and fields[3]:
            state.latitude = _to_decimal(fields[2], fields[3])
        if fields[4] and fields[5]:
            state.longitude = _to_decimal(fields[4], fields[5])
        try:
            state.altitude = float(fields[9]) if fields[9] else 0.0
        except ValueError:
            pass
    else:
        state.has_fix = False


def _parse_rmc(fields: list[str], state: GpsState) -> None:
    if len(fields) < 10:
        return
    state.rmc_count += 1
    try:
        state.speed_kmh = float(fields[7]) * 1.852 if fields[7] else 0.0
    except ValueError:
        pass
    try:
        state.course = float(fields[8]) if fields[8] else 0.0
    except ValueError:
        pass
    if fields[9] and len(fields[9]) >= 6:
        d = fields[9]
        state.date = f"{d[0:2]}/{d[2:4]}/20{d[4:6]}"


# GSV accumulates over complete constellation bursts (two-buffer pattern).
# u-blox M10 burst order: GP → GL → GA → GB → GQ (5 talkers, ~5 s cadence).
class _GsvAccumulator:
    CYCLE_TIMEOUT = 6.0

    def __init__(self) -> None:
        self._pending: dict[str, int] = {}
        self._cycle_first: str = ""
        self._cycle_ts: float = 0.0
        self._expected_talkers: int = 5

    def parse(self, talker: str, fields: list[str], state: GpsState) -> None:
        if len(fields) < 4:
            return
        state.gsv_count += 1
        try:
            msg_num  = int(fields[2])
            sats_vis = int(fields[3])
        except (ValueError, IndexError):
            return

        # Only page 1 carries the per-system satellite count.
        if msg_num != 1:
            return

        now = time.monotonic()

        if self._cycle_first == "":
            # First-ever GSV — open cycle.
            self._pending.clear()
            self._cycle_first = talker
            self._cycle_ts = now

        elif talker == self._cycle_first:
            # Seen first talker again → previous cycle is complete.
            self._commit(state)
            self._pending.clear()
            self._cycle_ts = now

        elif (now - self._cycle_ts) > self.CYCLE_TIMEOUT:
            # Cycle timed out — commit what we have, restart.
            self._commit(state)
            self._pending.clear()
            self._cycle_first = talker
            self._cycle_ts = now

        self._pending[talker] = sats_vis

        # Immediate commit once all expected talkers have reported.
        if len(self._pending) >= self._expected_talkers:
            self._commit(state)

    def _commit(self, state: GpsState) -> None:
        if self._pending:
            state.sats_in_view = sum(self._pending.values())
            state.gnss_sats = dict(self._pending)
            self._expected_talkers = len(self._pending)


# ---------------------------------------------------------------------------
# Display helpers
# ---------------------------------------------------------------------------

_TALKER_NAMES = {
    "$GP": "GPS     ", "$GL": "GLONASS ",
    "$GA": "Galileo ", "$GB": "BeiDou  ",
    "$GN": "Multi   ", "$GQ": "QZSS    ",
    "$GI": "NavIC   ",
}
_W = 54
_MAG = _MAG if "_MAG" in dir() else "\033[35m"  # forward-ref guard


def _cardinal(deg: float) -> str:
    return ["N", "NE", "E", "SE", "S", "SV", "V", "NV"][int((deg + 22.5) / 45) % 8]


def _hdop_label(h: float) -> str:
    if h < 1:  return f"{_GRN}excellent{_RST}"
    if h < 2:  return f"{_GRN}good{_RST}"
    if h < 5:  return f"{_YEL}acceptable{_RST}"
    if h < 10: return f"{_YEL}poor{_RST}"
    return f"{_RED}no fix{_RST}"


def print_status(state: GpsState) -> None:
    """Print a formatted status box to stdout."""
    def sep():
        return f"{_BLD}╠{'═' * _W}╣{_RST}"

    print()
    print(f"{_BLD}╔{'═' * _W}╗{_RST}")

    if state.has_fix:
        ttff = ""
        if state.fix_ts and state.first_gga_ts:
            ttff = f"  TTFF {state.fix_ts - state.first_gga_ts:.0f}s"
        print(f"{_BLD}{_GRN}║  FIX ACQUIRED  (quality {state.fix_quality}){ttff}{_RST}")
        print(sep())
        print(f"║  Latitude     : {_CYN}{state.latitude:+.7f}{_RST}")
        print(f"║  Longitude    : {_CYN}{state.longitude:+.7f}{_RST}")
        print(f"║  Altitude     : {_CYN}{state.altitude:.1f} m{_RST}")
        print(f"║  Speed        : {_CYN}{state.speed_kmh:.1f} km/h{_RST}")
        print(f"║  Course       : {_CYN}{state.course:.1f}° ({_cardinal(state.course)}){_RST}")
        print(f"║  HDOP         : {_CYN}{state.hdop:.1f}{_RST}  {_hdop_label(state.hdop)}")
        print(f"║  UTC time     : {_CYN}{state.utc_time}{_RST}")
        if state.date:
            print(f"║  Date         : {_CYN}{state.date}{_RST}")
    else:
        print(f"{_BLD}{_YEL}║  WAITING FOR FIX...{_RST}")
        print(sep())
        print(f"║  UTC time     : {_CYN}{state.utc_time or '---'}{_RST}")
        print(f"║  HDOP         : {_CYN}{state.hdop:.1f}{_RST}  {_hdop_label(state.hdop)}")

        if state.gga_count > 3:
            print(sep())
            print(f"║  {_YEL}DIAGNOSTICS:{_RST}")
            if state.sats_in_view == 0:
                print(f"║  {_RED}0 satellites visible!{_RST}")
                print(f"║    Check antenna and RF connector")
                print(f"║    Move outdoors with clear sky view")
            elif state.sats_in_use < 4:
                print(f"║  {_YEL}{state.sats_in_use} used / {state.sats_in_view} visible{_RST}")
                print(f"║    Need at least 4 for a 3D fix")
            if state.first_gga_ts:
                elapsed = time.monotonic() - state.first_gga_ts
                if elapsed > 90:
                    print(f"║  {_YEL}Waiting {elapsed:.0f}s without fix{_RST}")
                if elapsed > 300:
                    print(f"║    Signal too weak — test outdoors")

    print(sep())
    if state.gnss_sats:
        total = sum(state.gnss_sats.values())
        print(f"║  Satellites visible: {_CYN}{total}{_RST}  used: {_CYN}{state.sats_in_use}{_RST}")
        for talker, count in sorted(state.gnss_sats.items()):
            name = _TALKER_NAMES.get(talker, talker)
            bar = f"{_GRN}{'|' * min(count, 24)}{_RST}"
            print(f"║    {_CYN}{name}{_RST} {count:2d}  {bar}")
    else:
        print(f"║  Satellites used   : {_CYN}{state.sats_in_use}{_RST}")
        print(f"║  Satellites visible: {_CYN}{state.sats_in_view}{_RST}")

    print(sep())
    print(f"║  Total sentences    : {state.sentences}")
    print(f"║  GGA / RMC / GSV    : {state.gga_count} / {state.rmc_count} / {state.gsv_count}")
    ck_col = _GRN if state.ck_fail == 0 else _YEL
    print(f"║  Checksum OK/FAIL   : {_GRN}{state.ck_ok}{_RST} / {ck_col}{state.ck_fail}{_RST}")
    print(f"{_BLD}╚{'═' * _W}╝{_RST}")
    print()
    sys.stdout.flush()


# ---------------------------------------------------------------------------
# Main library class
# ---------------------------------------------------------------------------

class GpsLogger:
    """
    Orchestrates hardware reset, UBX configuration, NMEA reception, and
    optional display for a u-blox MAX-M10Q GPS module.

    Parameters
    ----------
    uart : str
        Serial device path, e.g. "/dev/ttyAMA0".
    baud : int
        Baud rate (default 9600).
    reset_pin : int
        BCM GPIO pin number connected to the module reset line via a Q1
        inverter (HIGH = RESET_LOW). Set to None to skip hardware reset.
    factory_reset : bool
        If True, send a UBX factory-reset command on startup (cold start,
        ~30-60 s to first fix). Set to False to keep almanac/ephemeris in
        BBR for hot/warm starts (1-3 s to fix).
    status_interval : float
        Seconds between automatic status prints (set to 0 to disable).
    on_fix : callable(GpsState) | None
        Called once each time fix status *changes* (acquired or lost).
    on_sentence : callable(str) | None
        Called for every valid NMEA sentence received.
    on_status : callable(GpsState) | None
        Called every status_interval seconds instead of (or in addition to)
        the built-in print_status display. If provided, the built-in display
        is suppressed unless you call print_status() yourself inside the callback.
    verbose : bool
        If True, raw NMEA sentences are printed to stdout as they arrive.
    """

    def __init__(
        self,
        uart: str = "/dev/ttyAMA0",
        baud: int = 9600,
        reset_pin: Optional[int] = 27,
        factory_reset: bool = False,
        status_interval: float = 15.0,
        on_fix: Optional[Callable[[GpsState], None]] = None,
        on_sentence: Optional[Callable[[str], None]] = None,
        on_status: Optional[Callable[[GpsState], None]] = None,
        verbose: bool = True,
    ) -> None:
        self.uart = uart
        self.baud = baud
        self.reset_pin = reset_pin
        self.factory_reset = factory_reset
        self.status_interval = status_interval
        self.on_fix = on_fix
        self.on_sentence = on_sentence
        self.on_status = on_status
        self.verbose = verbose

        self.state = GpsState()
        self._ser: Optional[serial.Serial] = None
        self._running = False
        self._gsv = _GsvAccumulator()

        # Timeouts (seconds) — adjustable before calling start()
        self.timeout_ready   = 6.0
        self.timeout_ack     = 2.5
        self.timeout_restart = 7.0

    # ------------------------------------------------------------------
    # Internal logging
    # ------------------------------------------------------------------

    def _log(self, colour: str, msg: str) -> None:
        ts = time.strftime(f"{_DIM}[%H:%M:%S]{_RST} ")
        print(f"{ts}{colour}{msg}{_RST}")
        sys.stdout.flush()

    # ------------------------------------------------------------------
    # Public interface
    # ------------------------------------------------------------------

    def open(self) -> None:
        """Open the serial port without starting the read loop."""
        self._log(_MAG, f"Opening {self.uart} @ {self.baud} baud...")
        try:
            self._ser = serial.Serial(
                port=self.uart,
                baudrate=self.baud,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.1,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
        except serial.SerialException as e:
            self._log(_RED, f"Serial open error: {e}")
            self._print_serial_help()
            raise
        self._log(_GRN, f"Serial open: {self._ser.name}")
        self._ser.reset_input_buffer()

    def configure(self) -> bool:
        """
        Run hardware reset (optional), factory reset (optional), wait for
        module ready, discover firmware keys via VALGET, then apply GNSS
        configuration via VALSET.

        Returns True on success.  Call open() first.
        """
        if self._ser is None:
            raise RuntimeError("Call open() before configure().")

        if self.reset_pin is not None:
            _gpio_reset(self.reset_pin, self._log)

        if self.factory_reset:
            self._log(_MAG, "UBX: factory reset (clearing BBR configuration)...")
            _ubx_factory_reset(self._ser)
            self._log(_GRN, "Factory reset sent.")
        else:
            self._log(_GRN, "Factory reset skipped (warm/hot start).")

        self._log(_MAG, "Waiting for module to become ready...")
        if not _wait_ready(self._ser, self.timeout_ready):
            self._log(_RED, "Timeout — module not responding. Check UART wiring.")
            return False
        self._log(_GRN, "Module detected (NMEA active).")

        known_keys = _discover_signal_keys(self._ser, self._log)
        print()

        ok = _configure_gnss(
            self._ser, known_keys, self._log,
            self.timeout_ack, self.timeout_restart,
        )
        if ok:
            self._log(_GRN, "UBX configuration applied successfully!")
        else:
            self._log(_YEL, "Partial configuration — continuing with defaults.")
        return ok

    def start(self) -> None:
        """
        Open port, configure module, then block in the NMEA read loop until
        Ctrl-C or stop() is called.
        """
        print(f"\n{_BLD}{_CYN}"
              f"======================================================\n"
              f"  GPS Logger — MAX-M10Q / Raspberry Pi 4\n"
              f"======================================================{_RST}\n")

        self.open()
        self.configure()

        time.sleep(0.2)
        self._ser.reset_input_buffer()
        self._log(_GRN, "NMEA reception active — waiting for fix...")
        print(f"{'─' * 56}\n")
        sys.stdout.flush()

        self._running = True
        signal.signal(signal.SIGINT, self._handle_sigint)

        self._run_loop()

    def stop(self) -> None:
        """Signal the read loop to exit cleanly."""
        self._running = False

    def close(self) -> None:
        """Close the serial port."""
        if self._ser and self._ser.is_open:
            self._ser.close()
        self._print_summary()

    # ------------------------------------------------------------------
    # Internal: read loop
    # ------------------------------------------------------------------

    def _handle_sigint(self, _sig, _frame) -> None:
        self._running = False

    def _run_loop(self) -> None:
        line_buf    = ""
        prev_fix    = None
        last_status = time.monotonic()
        last_hb     = time.monotonic()

        while self._running:
            try:
                raw = self._ser.read(256)
            except serial.SerialException as e:
                self._log(_RED, f"Serial read error: {e}")
                break

            if not raw:
                now = time.monotonic()
                if (now - last_hb) >= 5.0:
                    last_hb = now
                    if self.state.sentences == 0:
                        self._log(
                            _RED,
                            "(heartbeat) No NMEA sentences — check wiring and /boot/config.txt",
                        )
                continue

            for byte in raw:
                c = chr(byte)
                if c == "\r":
                    continue
                if c == "\n":
                    sentence = line_buf.strip()
                    line_buf = ""
                    if len(sentence) > 6 and sentence[0] == "$":
                        self._handle_sentence(sentence)
                        # Fire on_fix callback when fix status changes.
                        if self.state.has_fix != prev_fix:
                            prev_fix = self.state.has_fix
                            if self.on_fix:
                                self.on_fix(self.state)
                            elif self.on_status is None:
                                print_status(self.state)
                            last_status = time.monotonic()
                else:
                    if len(line_buf) < 512:
                        line_buf += c

            now = time.monotonic()
            if self.status_interval > 0 and (now - last_status) >= self.status_interval:
                last_status = now
                if self.on_status:
                    self.on_status(self.state)
                else:
                    print_status(self.state)

        self.close()

    def _handle_sentence(self, sentence: str) -> None:
        self.state.sentences += 1

        if self.verbose:
            ts = time.strftime(f"{_DIM}[%H:%M:%S]{_RST} ")
            print(f"{ts}{_DIM}#{self.state.sentences:04d}  {sentence}{_RST}")
            sys.stdout.flush()

        if self.on_sentence:
            self.on_sentence(sentence)

        if not _nmea_valid(sentence):
            self.state.ck_fail += 1
            return
        self.state.ck_ok += 1

        star = sentence.rfind("*")
        fields = (sentence[:star] if star > 0 else sentence).split(",")
        if not fields or len(fields[0]) < 4:
            return

        talker  = fields[0][:3]
        msgtype = fields[0][3:]

        if msgtype == "GGA":
            _parse_gga(fields, self.state)
        elif msgtype == "RMC":
            _parse_rmc(fields, self.state)
        elif msgtype == "GSV":
            self._gsv.parse(talker, fields, self.state)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _print_serial_help(self) -> None:
        print("  Solutions:")
        print("  1. sudo raspi-config → Interface Options → Serial Port")
        print("       Login shell: NO  |  Serial hardware: YES")
        print("  2. /boot/config.txt: enable_uart=1 + dtoverlay=disable-bt")
        print("  3. sudo systemctl disable hciuart")

    def _print_summary(self) -> None:
        ts = time.strftime(f"{_DIM}[%H:%M:%S]{_RST} ")
        print(f"\n{ts}{_YEL}Stopped.{_RST}")
        print(f"  Sentences : {self.state.sentences}")
        print(f"  Checksum  : {self.state.ck_ok} OK / {self.state.ck_fail} FAIL")
        if self.state.has_fix:
            s = self.state
            print(f"  {_GRN}Last position: {s.latitude:+.7f}, {s.longitude:+.7f}  "
                  f"Alt: {s.altitude:.1f} m  Sats: {s.sats_in_use}{_RST}")
        print(f"{_BLD}{_CYN}======================================================{_RST}\n")


# ---------------------------------------------------------------------------
# Public API surface
# ---------------------------------------------------------------------------

__all__ = [
    "GpsLogger",
    "GpsState",
    "print_status",
]


# ---------------------------------------------------------------------------
# CLI entry point (python gps_logger.py)
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    logger = GpsLogger(
        uart="/dev/ttyAMA0",
        baud=9600,
        reset_pin=27,
        factory_reset=False,
        status_interval=15,
        verbose=True,
    )
    logger.start()