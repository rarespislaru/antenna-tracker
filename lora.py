"""
lora.py — TARS Ground Station Receiver Library
===============================================
A single-file LoRa library for the SX1276 on Raspberry Pi.

Dependencies:
	pip install spidev RPi.GPIO --break-system-packages

SPI must be enabled:
	sudo raspi-config → Interface Options → SPI → Enable

Pin wiring (BCM):
	NSS/CS  → CE0  (GPIO 8,  SPI managed)
	SCK     → GPIO 11 (SPI managed)
	MISO    → GPIO 9  (SPI managed)
	MOSI    → GPIO 10 (SPI managed)
	DIO0    → GPIO 12
	RESET   → GPIO 6

Basic usage
-----------
	from lora import TARSReceiver, ReceiverConfig

	cfg = ReceiverConfig(freq_mhz=429.4)
	with TARSReceiver(cfg) as rx:
		for packet in rx.receive():
			print(packet.altitude_m, packet.latitude, packet.longitude)

Advanced usage
--------------
	from lora import TARSReceiver, ReceiverConfig, RadioConfig, PacketConfig

	cfg = ReceiverConfig(
		radio=RadioConfig(freq_mhz=433.0, sf=9, bw_khz=125),
		packet=PacketConfig(callsign=b"N0CALL"),
	)
	with TARSReceiver(cfg) as rx:
		for packet in rx.receive():
			print(packet)

	# Or use SX1276 directly for a custom packet protocol:
	from lora import SX1276, RadioConfig
	radio = SX1276(RadioConfig(freq_mhz=433.0))
	radio.start_rx()
	while True:
		buf = radio.read_payload()
		if buf:
			print(buf.hex())
	radio.cleanup()
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Callable, Generator, Iterator

import spidev
import RPi.GPIO as GPIO


# ── Public re-exports ────────────────────────────────────────────────────────
__all__ = [
	"ReceiverConfig",
	"RadioConfig",
	"PacketConfig",
	"PinConfig",
	"SpiConfig",
	"FlightState",
	"TelemetryPacket",
	"SX1276",
	"TARSReceiver",
	"crc16_ccitt",
	"decode_packet",
]


# ╔══════════════════════════════════════════════════════════════════════════╗
# ║  CONFIGURATION                                                           ║
# ╚══════════════════════════════════════════════════════════════════════════╝

_BW_REG: dict[float, int] = {
	7.8: 0x00, 10.4: 0x01, 15.6: 0x02, 20.8: 0x03,
	31.25: 0x04, 41.7: 0x05, 62.5: 0x06,
	125: 0x07, 250: 0x08, 500: 0x09,
}


@dataclass
class RadioConfig:
	"""SX1276 RF and modem parameters — must match the transmitter exactly."""

	freq_mhz: float = 429.4
	"""Centre frequency in MHz."""

	bw_khz: float = 250
	"""Bandwidth in kHz (7.8 / 10.4 / 15.6 / 20.8 / 31.25 / 41.7 /
	62.5 / 125 / 250 / 500)."""

	sf: int = 7
	"""Spreading factor (6–12)."""

	cr: int = 5
	"""Coding-rate denominator — 5 → 4/5, 6 → 4/6, etc."""

	sync_word: int = 0x12
	"""1-byte LoRa sync word."""

	preamble: int = 8
	"""Preamble length in symbols."""

	@property
	def bw_reg(self) -> int:
		"""SX1276 register nibble for the configured bandwidth."""
		val = _BW_REG.get(self.bw_khz)
		if val is None:
			raise ValueError(
				f"Unsupported bandwidth {self.bw_khz} kHz. "
				f"Choose from: {sorted(_BW_REG)}"
			)
		return val

	@property
	def frf(self) -> int:
		"""24-bit frequency register word (Fstep = 32 MHz / 2^19)."""
		return int(self.freq_mhz * 1e6 / (32e6 / (1 << 19)))


@dataclass
class PacketConfig:
	"""Application-layer packet constants."""

	size: int = 123
	"""Expected fixed packet length in bytes."""

	callsign: bytes = b"YO4YSK"
	"""6-byte station callsign at the head of every packet."""

	header_magic: bytes = field(default_factory=lambda: bytes([0xAA, 0x55, 0x01]))
	"""3-byte magic sequence immediately after the callsign."""

	def validate_header(self, buf: bytes) -> bool:
		"""Return True if *buf* begins with the correct callsign + magic."""
		cs_len = len(self.callsign)
		mg_len = len(self.header_magic)
		return (
			len(buf) >= cs_len + mg_len
			and buf[:cs_len] == self.callsign
			and buf[cs_len : cs_len + mg_len] == self.header_magic
		)


@dataclass
class PinConfig:
	"""BCM GPIO pin assignments."""

	dio0: int = 12
	"""DIO0 — RxDone interrupt line (input)."""

	reset: int = 6
	"""Active-low hardware reset (output)."""


@dataclass
class SpiConfig:
	"""SPI bus parameters."""

	bus: int = 0
	cs: int = 0             # CE0
	max_speed_hz: int = 5_000_000


@dataclass
class ReceiverConfig:
	"""Top-level configuration — the only object most callers need.

	Convenience shortcuts (*freq_mhz*, *sf*, *bw_khz*) override the
	corresponding field in the default :class:`RadioConfig`::

		cfg = ReceiverConfig(freq_mhz=433.0, sf=9)

	For full control, supply explicit sub-configs::

		cfg = ReceiverConfig(
			radio=RadioConfig(freq_mhz=433.0, sf=9, bw_khz=125),
			packet=PacketConfig(callsign=b"N0CALL"),
		)
	"""

	freq_mhz: float | None = None
	sf: int | None = None
	bw_khz: float | None = None

	radio: RadioConfig = field(default_factory=RadioConfig)
	packet: PacketConfig = field(default_factory=PacketConfig)
	pins: PinConfig = field(default_factory=PinConfig)
	spi: SpiConfig = field(default_factory=SpiConfig)

	# poll interval in seconds (5 ms is fast enough for SF7 packets)
	poll_interval: float = 0.005

	def __post_init__(self) -> None:
		if self.freq_mhz is not None:
			self.radio.freq_mhz = self.freq_mhz
		if self.sf is not None:
			self.radio.sf = self.sf
		if self.bw_khz is not None:
			self.radio.bw_khz = self.bw_khz


# ╔══════════════════════════════════════════════════════════════════════════╗
# ║  CRC                                                                     ║
# ╚══════════════════════════════════════════════════════════════════════════╝

def crc16_ccitt(data: bytes) -> int:
	"""CRC-16/CCITT checksum (poly 0x1021, init 0xFFFF).

	Pass everything **except** the trailing 2-byte CRC field when
	validating a received packet.
	"""
	crc = 0xFFFF
	for byte in data:
		crc ^= byte << 8
		for _ in range(8):
			crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
			crc &= 0xFFFF
	return crc


# ╔══════════════════════════════════════════════════════════════════════════╗
# ║  TELEMETRY PACKET                                                        ║
# ╚══════════════════════════════════════════════════════════════════════════╝

class FlightState(IntEnum):
	PAD        = 0
	ARMED      = 1
	BOOST      = 2
	COAST      = 3
	APOGEE     = 4
	DROGUE_DEP = 5
	DROGUE_DES = 6
	MAIN_DEP   = 7
	MAIN_DES   = 8
	LANDED     = 9

	@classmethod
	def label(cls, value: int) -> str:
		"""Return the name for *value*, or ``"UNKNOWN"`` if not recognised."""
		try:
			return cls(value).name
		except ValueError:
			return "UNKNOWN"


@dataclass
class TelemetryPacket:
	"""Decoded TARS telemetry frame."""

	# Navigation
	sequence: int
	time_utc: str
	latitude: float
	longitude: float
	satellites: int
	hdop: float

	# State
	altitude_m: float
	temperature: float
	voltage: float
	current: float
	error_code: int
	flight_state: int
	drogue_status: int
	main_status: int

	# Airbrake subsystem
	ab_velocity: int
	ab_altitude: int
	ab_apogee: int
	ab_deployment: int
	ab_fsm_state: int

	# Radio link quality
	rssi: int
	snr: float

	@property
	def flight_state_label(self) -> str:
		"""Human-readable flight state name."""
		return FlightState.label(self.flight_state)

	def __str__(self) -> str:
		return (
			f"[#{self.sequence}] {self.time_utc} | "
			f"Alt {self.altitude_m:.1f} m | "
			f"GPS ({self.latitude:.6f}, {self.longitude:.6f}) "
			f"Sats={self.satellites} HDOP={self.hdop:.1f} | "
			f"State={self.flight_state_label} | "
			f"{self.voltage:.2f} V {self.current:.2f} A | "
			f"RSSI={self.rssi} dBm SNR={self.snr:.1f} dB"
		)


def decode_packet(buf: bytes, rssi: int, snr: float) -> TelemetryPacket:
	"""Parse a raw 123-byte TARS frame into a :class:`TelemetryPacket`.

	Parameters
	----------
	buf:
		Full packet bytes including callsign, magic header, payload, and CRC.
	rssi:
		Packet RSSI in dBm (from the radio).
	snr:
		Packet SNR in dB (from the radio).

	Raises
	------
	ValueError
		If the buffer is shorter than expected.
	"""
	o = 9  # skip 6-byte callsign + 3-byte magic header

	sequence,    = struct.unpack_from("<I", buf, o); o += 4
	o += 4                                            # link timestamp (reserved)
	time_utc      = buf[o:o+11].decode("ascii", errors="replace"); o += 11
	latitude,    = struct.unpack_from("<d", buf, o); o += 8
	longitude,   = struct.unpack_from("<d", buf, o); o += 8
	satellites    = buf[o]; o += 1
	hdop,        = struct.unpack_from("<f", buf, o); o += 4
	o += 12                                           # FC IMU accel X/Y/Z (reserved)
	altitude_m,  = struct.unpack_from("<f", buf, o); o += 4
	temperature, = struct.unpack_from("<f", buf, o); o += 4
	voltage,     = struct.unpack_from("<f", buf, o); o += 4
	current,     = struct.unpack_from("<f", buf, o); o += 4
	error_code,  = struct.unpack_from("<H", buf, o); o += 2
	flight_state  = buf[o]; o += 1
	drogue_status = struct.unpack_from("<b", buf, o)[0]; o += 1
	main_status   = struct.unpack_from("<b", buf, o)[0]; o += 1
	o += 18                                           # AB accel/gyro/pressure (reserved)
	ab_velocity, = struct.unpack_from("<h", buf, o); o += 2
	ab_altitude, = struct.unpack_from("<h", buf, o); o += 2
	ab_apogee,   = struct.unpack_from("<h", buf, o); o += 2
	ab_deployment = buf[o]; o += 1
	ab_fsm_state  = buf[o]

	return TelemetryPacket(
		sequence=sequence, time_utc=time_utc,
		latitude=latitude, longitude=longitude,
		satellites=satellites, hdop=hdop,
		altitude_m=altitude_m, temperature=temperature,
		voltage=voltage, current=current,
		error_code=error_code, flight_state=flight_state,
		drogue_status=drogue_status, main_status=main_status,
		ab_velocity=ab_velocity, ab_altitude=ab_altitude,
		ab_apogee=ab_apogee, ab_deployment=ab_deployment,
		ab_fsm_state=ab_fsm_state, rssi=rssi, snr=snr,
	)


# ╔══════════════════════════════════════════════════════════════════════════╗
# ║  SX1276 DRIVER                                                           ║
# ╚══════════════════════════════════════════════════════════════════════════╝

# Register addresses
_REG_FIFO                 = 0x00
_REG_OP_MODE              = 0x01
_REG_FR_MSB               = 0x06
_REG_FR_MID               = 0x07
_REG_FR_LSB               = 0x08
_REG_LNA                  = 0x0C
_REG_FIFO_ADDR_PTR        = 0x0D
_REG_FIFO_RX_BASE_ADDR    = 0x0F
_REG_FIFO_RX_CURRENT_ADDR = 0x10
_REG_IRQ_FLAGS            = 0x12
_REG_RX_NB_BYTES          = 0x13
_REG_PKT_SNR_VALUE        = 0x19
_REG_PKT_RSSI_VALUE       = 0x1A
_REG_MODEM_CONFIG1        = 0x1D
_REG_MODEM_CONFIG2        = 0x1E
_REG_PREAMBLE_MSB         = 0x20
_REG_PREAMBLE_LSB         = 0x21
_REG_PAYLOAD_LENGTH       = 0x22
_REG_MODEM_CONFIG3        = 0x26
_REG_SYNC_WORD            = 0x39
_REG_DIO_MAPPING1         = 0x40
_REG_VERSION              = 0x42

# Operating modes
_MODE_LONG_RANGE = 0x80
_MODE_SLEEP      = 0x00
_MODE_STDBY      = 0x01
_MODE_RX_CONT    = 0x05

# IRQ flag masks
_IRQ_RX_DONE         = 0x40
_IRQ_PAYLOAD_CRC_ERR = 0x20


class SX1276:
	"""Low-level SX1276 LoRa radio driver.

	Manages SPI and GPIO directly via *spidev* and *RPi.GPIO*.
	For most use-cases prefer :class:`TARSReceiver`, which wraps this class
	and adds packet validation.

	Parameters
	----------
	radio:
		RF and modem configuration.
	pins:
		BCM GPIO pin assignments.
	spi_cfg:
		SPI bus configuration.

	Example
	-------
	::

		radio = SX1276(RadioConfig(freq_mhz=433.0))
		radio.start_rx()
		try:
			while True:
				buf = radio.read_payload()
				if buf:
					process(buf)
				time.sleep(0.005)
		finally:
			radio.cleanup()
	"""

	def __init__(
		self,
		radio: RadioConfig | None = None,
		pins: PinConfig | None = None,
		spi_cfg: SpiConfig | None = None,
	) -> None:
		self._radio = radio or RadioConfig()
		self._pins = pins or PinConfig()
		self._spi_cfg = spi_cfg or SpiConfig()

		GPIO.setmode(GPIO.BCM)
		GPIO.setwarnings(False)
		GPIO.setup(self._pins.reset, GPIO.OUT)
		GPIO.setup(self._pins.dio0,  GPIO.IN)

		self._spi = spidev.SpiDev()
		self._spi.open(self._spi_cfg.bus, self._spi_cfg.cs)
		self._spi.max_speed_hz = self._spi_cfg.max_speed_hz
		self._spi.mode = 0b00

		self._reset()

		ver = self._read(_REG_VERSION)
		if ver not in (0x12, 0x22):
			raise RuntimeError(
				f"SX1276 not detected — VERSION register = 0x{ver:02X}. "
				"Check wiring and SPI enable."
			)

		self._version = ver
		self._configure()

	# ── Properties ────────────────────────────────────────────────────────────

	@property
	def version(self) -> int:
		"""Raw VERSION register value read at startup (0x12 or 0x22)."""
		return self._version

	@property
	def config(self) -> RadioConfig:
		"""Active radio configuration."""
		return self._radio

	# ── SPI helpers ───────────────────────────────────────────────────────────

	def _write(self, reg: int, val: int) -> None:
		self._spi.xfer2([reg | 0x80, val])

	def _read(self, reg: int) -> int:
		return self._spi.xfer2([reg & 0x7F, 0x00])[1]

	def _read_burst(self, reg: int, length: int) -> bytes:
		return bytes(self._spi.xfer2([reg & 0x7F] + [0x00] * length)[1:])

	# ── Hardware reset ────────────────────────────────────────────────────────

	def _reset(self) -> None:
		GPIO.output(self._pins.reset, GPIO.LOW);  time.sleep(0.01)
		GPIO.output(self._pins.reset, GPIO.HIGH); time.sleep(0.01)

	# ── Mode helpers ──────────────────────────────────────────────────────────

	def _set_mode(self, mode: int) -> None:
		self._write(_REG_OP_MODE, _MODE_LONG_RANGE | mode)
		time.sleep(0.01)

	# ── Radio configuration ───────────────────────────────────────────────────

	def _configure(self) -> None:
		r = self._radio
		self._set_mode(_MODE_SLEEP)

		frf = r.frf
		self._write(_REG_FR_MSB, (frf >> 16) & 0xFF)
		self._write(_REG_FR_MID, (frf >>  8) & 0xFF)
		self._write(_REG_FR_LSB,  frf        & 0xFF)

		# BW | CR (4/5 = nibble 0x02) | explicit header mode
		self._write(_REG_MODEM_CONFIG1, (r.bw_reg << 4) | (0x02 << 1) | 0x00)

		# SF | TX CRC on
		self._write(_REG_MODEM_CONFIG2, (r.sf << 4) | 0x04)

		# LNA max gain + AGC on
		self._write(_REG_MODEM_CONFIG3, 0x04)
		self._write(_REG_LNA, 0x23)

		# Preamble
		self._write(_REG_PREAMBLE_MSB, (r.preamble >> 8) & 0xFF)
		self._write(_REG_PREAMBLE_LSB,  r.preamble       & 0xFF)

		# Sync word
		self._write(_REG_SYNC_WORD, r.sync_word)

		# FIFO RX base
		self._write(_REG_FIFO_RX_BASE_ADDR, 0x00)
		self._write(_REG_FIFO_ADDR_PTR,     0x00)

		# DIO0 = RxDone
		self._write(_REG_DIO_MAPPING1, 0x00)

		self._set_mode(_MODE_STDBY)

	# ── Public API ────────────────────────────────────────────────────────────

	def set_payload_length(self, length: int) -> None:
		"""Set the fixed payload length register (implicit header mode)."""
		self._write(_REG_PAYLOAD_LENGTH, length & 0xFF)

	def start_rx(self) -> None:
		"""Enter continuous receive mode."""
		self._write(_REG_FIFO_ADDR_PTR, 0x00)
		self._set_mode(_MODE_RX_CONT)

	def dio0_high(self) -> bool:
		"""Return True when DIO0 (RxDone) is asserted."""
		return bool(GPIO.input(self._pins.dio0))

	def get_rssi(self) -> int:
		"""Packet RSSI in dBm (valid after :meth:`read_payload`)."""
		return self._read(_REG_PKT_RSSI_VALUE) - 157

	def get_snr(self) -> float:
		"""Packet SNR in dB (valid after :meth:`read_payload`)."""
		raw = self._read(_REG_PKT_SNR_VALUE)
		return struct.unpack("b", bytes([raw]))[0] / 4.0

	def read_payload(self) -> bytes | None:
		"""Read and return a received payload, or None if none is ready.

		Clears all IRQ flags.  Returns None if CRC failed.
		"""
		irq = self._read(_REG_IRQ_FLAGS)
		self._write(_REG_IRQ_FLAGS, 0xFF)

		if not (irq & _IRQ_RX_DONE):
			return None
		if irq & _IRQ_PAYLOAD_CRC_ERR:
			return None

		nb  = self._read(_REG_RX_NB_BYTES)
		ptr = self._read(_REG_FIFO_RX_CURRENT_ADDR)
		self._write(_REG_FIFO_ADDR_PTR, ptr)
		return self._read_burst(_REG_FIFO, nb)

	def cleanup(self) -> None:
		"""Put the radio to sleep and release SPI / GPIO resources."""
		self._set_mode(_MODE_SLEEP)
		self._spi.close()
		GPIO.cleanup()

	# ── Context manager ───────────────────────────────────────────────────────

	def __enter__(self) -> "SX1276":
		return self

	def __exit__(self, *_) -> None:
		self.cleanup()

# ╔══════════════════════════════════════════════════════════════════════════╗
# ║  HIGH-LEVEL RECEIVER                                                     ║
# ╚══════════════════════════════════════════════════════════════════════════╝

def start(self) -> "TARSReceiver":
    """Start the radio and enter continuous receive mode.
    
    Returns self so you can chain: ``rx = TARSReceiver(cfg).start()``
    """
    self._radio.start_rx()
    return self

class TARSReceiver:
	"""High-level TARS telemetry receiver.

	Wraps :class:`SX1276` and adds TARS packet framing, CRC validation,
	and decoding.

	Parameters
	----------
	config:
		Receiver configuration.  Defaults are sane for the TARS T-Beam.

	Examples
	--------
	Iterator::

		with TARSReceiver() as rx:
			for packet in rx.receive():
				print(packet)

	Callback::

		def on_packet(pkt):
			print(pkt.altitude_m)

		with TARSReceiver() as rx:
			rx.run(on_packet)

	Raw hex (Electron app mode)::

		with TARSReceiver() as rx:
			for packet in rx.receive():
				print(rx.last_raw.hex().upper())
	"""

	def __init__(self, config: ReceiverConfig | None = None) -> None:
		self._cfg = config or ReceiverConfig()
		self._radio = SX1276(
			radio=self._cfg.radio,
			pins=self._cfg.pins,
			spi_cfg=self._cfg.spi,
		)
		self._radio.set_payload_length(self._cfg.packet.size)
		self.last_raw: bytes = b""
		"""Raw bytes of the most recently received valid packet."""

	# ── Context manager ───────────────────────────────────────────────────────

	def __enter__(self) -> "TARSReceiver":
		self._radio.start_rx()
		return self

	def __exit__(self, *_) -> None:
		self._radio.cleanup()

	# ── Internal validation ───────────────────────────────────────────────────

	def _validate(self, buf: bytes) -> bool:
		"""Return True if *buf* passes length, header, and CRC checks."""
		pkt = self._cfg.packet
		if len(buf) != pkt.size:
			return False
		if not pkt.validate_header(buf):
			return False
		calc   = crc16_ccitt(buf[:-2])
		rx_crc = struct.unpack_from("<H", buf, pkt.size - 2)[0]
		return calc == rx_crc

	# ── Public API ────────────────────────────────────────────────────────────

	def receive(self) -> Generator[TelemetryPacket, None, None]:
		"""Yield decoded :class:`TelemetryPacket` objects indefinitely.

		Blocks, polling the radio every :attr:`ReceiverConfig.poll_interval`
		seconds.  Stop iteration from outside with a ``break`` or by calling
		:meth:`cleanup`.

		Example::

			with TARSReceiver() as rx:
				for packet in rx.receive():
					if packet.flight_state == FlightState.LANDED:
						break
		"""
		interval = self._cfg.poll_interval
		while True:
			if self._radio.dio0_high():
				rssi = self._radio.get_rssi()
				snr  = self._radio.get_snr()
				buf  = self._radio.read_payload()
				if buf and self._validate(buf):
					self.last_raw = buf
					yield decode_packet(buf, rssi, snr)
			time.sleep(interval)

	def run(self, callback: Callable[[TelemetryPacket], None]) -> None:
		"""Blocking receive loop that calls *callback* for each valid packet.

		Exits cleanly on :exc:`KeyboardInterrupt`.

		Parameters
		----------
		callback:
			Callable that receives a :class:`TelemetryPacket`.

		Example::

			with TARSReceiver() as rx:
				rx.run(lambda pkt: print(pkt.altitude_m))
		"""
		try:
			for packet in self.receive():
				callback(packet)
		except KeyboardInterrupt:
			pass

	def cleanup(self) -> None:
		"""Release radio and GPIO resources."""
		self._radio.cleanup()


# ╔══════════════════════════════════════════════════════════════════════════╗
# ║  CLI — python lora.py                                                    ║
# ╚══════════════════════════════════════════════════════════════════════════╝

def _cli() -> None:
	import argparse

	parser = argparse.ArgumentParser(
		description="TARS LoRa ground-station receiver",
		formatter_class=argparse.ArgumentDefaultsHelpFormatter,
	)
	parser.add_argument("--freq",  type=float, default=429.4, help="Frequency (MHz)")
	parser.add_argument("--sf",    type=int,   default=7,     help="Spreading factor")
	parser.add_argument("--bw",    type=float, default=250,   help="Bandwidth (kHz)")
	parser.add_argument("--hex",   action="store_true",       help="Print raw hex instead of decoded telemetry")
	args = parser.parse_args()

	cfg = ReceiverConfig(freq_mhz=args.freq, sf=args.sf, bw_khz=args.bw)

	print(
		f"[TARS] Listening on {cfg.radio.freq_mhz} MHz  "
		f"SF{cfg.radio.sf}  BW{cfg.radio.bw_khz}  "
		f"SYNC 0x{cfg.radio.sync_word:02X}",
		flush=True,
	)

	with TARSReceiver(cfg) as rx:
		try:
			for packet in rx.receive():
				if args.hex:
					print(rx.last_raw.hex().upper(), flush=True)
				else:
					print(packet, flush=True)
		except KeyboardInterrupt:
			print("\n[TARS] Stopped.", flush=True)


if __name__ == "__main__":
	_cli()