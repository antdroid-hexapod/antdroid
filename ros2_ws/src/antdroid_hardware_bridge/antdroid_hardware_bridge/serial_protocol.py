"""Pure Python 3 CRC-8 serial protocol and loopback mock for AntDroid Mega 2560.

Zero external dependencies (`rclpy` / `pyserial` are NOT imported here) so the
protocol and `MockArduinoMega` can be unit-tested cleanly on any host.

Protocol specification (`docs/protocol_serial.md`):
  Frame format: ``<PAYLOAD>*<HH>\\n``
  CRC-8: polynomial ``0x07``, init ``0x00``, no reflection, final XOR ``0x00``.
  Verified vectors:
    - ``H``   -> ``H*FF\\n``
    - ``S``   -> ``S*BE\\n``
    - ``P,1`` -> ``P,1*E1\\n``
    - ``P,0`` -> ``P,0*E6\\n``
"""

from __future__ import annotations

from dataclasses import dataclass, field
import time
from typing import Callable, List, Optional, Sequence, Tuple, Union

NUM_LEGS = 6
JOINTS_PER_LEG = 3
NUM_SERVOS = NUM_LEGS * JOINTS_PER_LEG

SERVO_ANGLE_MIN_DEG = 10
SERVO_ANGLE_MAX_DEG = 170
MAX_MOVE_DURATION_MS = 10000
WATCHDOG_TIMEOUT_MS = 1500
TELEMETRY_PERIOD_MS = 500

# Default neutral calibration angles matching firmware/config.h:
# Coxa 90, Femur 130 (Left) / 50 (Right), Tibia 90
DEFAULT_CALIBRATION_OFFSETS: Tuple[int, ...] = (
    90, 130, 90,  # 0: LF
    90, 50, 90,   # 1: RF
    90, 130, 90,  # 2: LM
    90, 50, 90,   # 3: RM
    90, 130, 90,  # 4: LR
    90, 50, 90,   # 5: RR
)

# Error codes matching firmware/protocol.h
ERR_LINE_OVERFLOW = 1
ERR_MALFORMED_FRAME = 2
ERR_BAD_CRC = 3
ERR_UNKNOWN_CMD = 4
ERR_INVALID_ARGS = 5
ERR_OUT_OF_RANGE = 6
ERR_WATCHDOG_TIMEOUT = 10
ERR_SERVO_POWER_OFF = 11


class ProtocolError(ValueError):
    """Raised when a serial frame cannot be parsed or fails CRC validation."""


@dataclass(frozen=True)
class ServoAngleLimits:
    """Absolute hardware servo clamping limits (degrees)."""

    min_deg: int = SERVO_ANGLE_MIN_DEG
    max_deg: int = SERVO_ANGLE_MAX_DEG

    def clamp(self, angle_deg: int) -> int:
        if angle_deg < self.min_deg:
            return self.min_deg
        if angle_deg > self.max_deg:
            return self.max_deg
        return int(angle_deg)


# ---------------------------------------------------------------------------
# Typed message dataclasses (Mega -> RPi and RPi -> Mega)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class TrajectoryCommand:
    duration_ms: int
    angles_tenths_deg: Tuple[int, ...]


@dataclass(frozen=True)
class PowerCommand:
    enable: bool


@dataclass(frozen=True)
class CalibrateCommand:
    leg: int
    joint: int
    angle_deg: int
    move_to_angle: bool


@dataclass(frozen=True)
class SimpleCommand:
    cmd: str  # 'Q', 'V', 'S', 'H'


@dataclass(frozen=True)
class BatteryStatusMessage:
    millivolts: int
    servo_power_on: bool
    calibrated: bool
    watchdog_tripped: bool

    @property
    def volts(self) -> float:
        return self.millivolts / 1000.0


@dataclass(frozen=True)
class AckMessage:
    cmd: str
    detail: str = ''


@dataclass(frozen=True)
class ErrorMessage:
    code: int
    message: str


@dataclass(frozen=True)
class CalibrationDumpMessage:
    offsets_deg: Tuple[int, ...]


DecodedFrame = Union[
    TrajectoryCommand,
    PowerCommand,
    CalibrateCommand,
    SimpleCommand,
    BatteryStatusMessage,
    AckMessage,
    ErrorMessage,
    CalibrationDumpMessage,
]


# ---------------------------------------------------------------------------
# CRC-8 & framing helpers
# ---------------------------------------------------------------------------


def crc8(data: bytes) -> int:
    """Compute CRC-8 (poly 0x07, init 0x00, no reflect, xorout 0x00)."""
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def encode_frame(payload: str) -> bytes:
    """Wrap an ASCII payload string as ``<PAYLOAD>*<HH>\\n`` bytes."""
    if not payload or any(ch in payload for ch in ('*', '\r', '\n')):
        raise ProtocolError(f'Invalid payload characters: {payload!r}')
    try:
        raw = payload.encode('ascii')
    except UnicodeEncodeError as exc:
        raise ProtocolError(f'Non-ASCII payload: {payload!r}') from exc
    checksum = crc8(raw)
    return f'{payload}*{checksum:02X}\n'.encode('ascii')


def _parse_strict_int(token: str) -> int:
    if not token:
        raise ProtocolError('Empty integer token')
    start = 1 if token[0] in ('-', '+') else 0
    if start == len(token) or not token[start:].isdigit():
        raise ProtocolError(f'Invalid integer token: {token!r}')
    return int(token, 10)


def _parse_strict_bool_int(token: str) -> bool:
    val = _parse_strict_int(token)
    if val not in (0, 1):
        raise ProtocolError(f'Expected 0 or 1 flag, got {val}')
    return val == 1


def _strip_and_verify_crc(line: Union[str, bytes]) -> str:
    if isinstance(line, (bytes, bytearray)):
        try:
            text = line.decode('ascii')
        except UnicodeDecodeError as exc:
            raise ProtocolError('Non-ASCII frame bytes') from exc
    else:
        text = line

    text = text.rstrip('\r\n')
    if len(text) < 4:
        raise ProtocolError(f'Frame too short: {text!r}')

    star_idx = text.find('*')
    if star_idx <= 0 or star_idx != len(text) - 3:
        raise ProtocolError(f'Malformed CRC delimiter: {text!r}')

    payload = text[:star_idx]
    crc_hex = text[star_idx + 1:]
    if not all(ch in '0123456789ABCDEF' for ch in crc_hex):
        raise ProtocolError(f'CRC must be 2 uppercase hex digits: {crc_hex!r}')

    received = int(crc_hex, 16)
    expected = crc8(payload.encode('ascii'))
    if received != expected:
        raise ProtocolError(
            f'CRC mismatch for {payload!r}: expected {expected:02X}, got {received:02X}'
        )
    return payload


def decode_frame(line: Union[str, bytes]) -> DecodedFrame:
    """Validate CRC-8 and decode either a command or telemetry frame."""
    payload = _strip_and_verify_crc(line)
    parts = payload.split(',')
    cmd = parts[0]
    if len(cmd) != 1:
        raise ProtocolError(f'Invalid command identifier: {cmd!r}')

    # RPi -> Mega commands
    if cmd in ('H', 'S', 'Q', 'V'):
        if len(parts) != 1:
            raise ProtocolError(f'Command {cmd} takes no arguments, got {len(parts) - 1}')
        return SimpleCommand(cmd=cmd)

    if cmd == 'P':
        if len(parts) != 2:
            raise ProtocolError(f'Command P expects 1 argument, got {len(parts) - 1}')
        return PowerCommand(enable=_parse_strict_bool_int(parts[1]))

    if cmd == 'C':
        if len(parts) != 5:
            raise ProtocolError(f'Command C expects 4 arguments, got {len(parts) - 1}')
        leg = _parse_strict_int(parts[1])
        joint = _parse_strict_int(parts[2])
        angle = _parse_strict_int(parts[3])
        move_flag = _parse_strict_bool_int(parts[4])
        if not (0 <= leg < NUM_LEGS):
            raise ProtocolError(f'leg out of range: {leg}')
        if not (0 <= joint < JOINTS_PER_LEG):
            raise ProtocolError(f'joint out of range: {joint}')
        if not (SERVO_ANGLE_MIN_DEG <= angle <= SERVO_ANGLE_MAX_DEG):
            raise ProtocolError(f'angle_deg out of range: {angle}')
        return CalibrateCommand(leg=leg, joint=joint, angle_deg=angle, move_to_angle=move_flag)

    if cmd == 'T':
        if len(parts) != 2 + NUM_SERVOS:
            raise ProtocolError(
                f'Command T expects {1 + NUM_SERVOS} arguments, got {len(parts) - 1}'
            )
        dur = _parse_strict_int(parts[1])
        if not (0 <= dur <= MAX_MOVE_DURATION_MS):
            raise ProtocolError(f'duration_ms out of range: {dur}')
        angles = tuple(_parse_strict_int(tok) for tok in parts[2:])
        for angle in angles:
            if not (-1800 <= angle <= 1800):
                raise ProtocolError(f'angle tenths_deg out of range: {angle}')
        return TrajectoryCommand(duration_ms=dur, angles_tenths_deg=angles)

    # Mega -> RPi responses & telemetry
    if cmd == 'B':
        if len(parts) != 5:
            raise ProtocolError(f'Message B expects 4 arguments, got {len(parts) - 1}')
        mv = _parse_strict_int(parts[1])
        if not (0 <= mv <= 65535):
            raise ProtocolError(f'millivolts out of range: {mv}')
        return BatteryStatusMessage(
            millivolts=mv,
            servo_power_on=_parse_strict_bool_int(parts[2]),
            calibrated=_parse_strict_bool_int(parts[3]),
            watchdog_tripped=_parse_strict_bool_int(parts[4]),
        )

    if cmd == 'K':
        if len(parts) < 2 or len(parts[1]) != 1:
            raise ProtocolError(f'Malformed ACK payload: {payload!r}')
        detail = ','.join(parts[2:]) if len(parts) > 2 else ''
        return AckMessage(cmd=parts[1], detail=detail)

    if cmd == 'E':
        if len(parts) < 3:
            raise ProtocolError(f'Malformed error payload: {payload!r}')
        code = _parse_strict_int(parts[1])
        msg = ','.join(parts[2:])
        return ErrorMessage(code=code, message=msg)

    if cmd == 'D':
        if len(parts) != 1 + NUM_SERVOS:
            raise ProtocolError(
                f'Message D expects {NUM_SERVOS} offsets, got {len(parts) - 1}'
            )
        offsets = tuple(_parse_strict_int(tok) for tok in parts[1:])
        for off in offsets:
            if not (0 <= off <= 180):
                raise ProtocolError(f'calibration offset out of range: {off}')
        return CalibrationDumpMessage(offsets_deg=offsets)

    raise ProtocolError(f'Unknown command/message identifier: {cmd!r}')


# ---------------------------------------------------------------------------
# Command encoders (RPi -> Mega)
# ---------------------------------------------------------------------------


def encode_trajectory(duration_ms: int, angles_tenths_deg: Sequence[int]) -> bytes:
    """Encode ``T,<dur_ms>,<a0>,...,<a17>``."""
    dur = int(duration_ms)
    if not (0 <= dur <= MAX_MOVE_DURATION_MS):
        raise ProtocolError(f'duration_ms out of range: {dur}')
    if len(angles_tenths_deg) != NUM_SERVOS:
        raise ProtocolError(f'Expected {NUM_SERVOS} angles, got {len(angles_tenths_deg)}')
    clamped = []
    for a in angles_tenths_deg:
        val = int(round(a))
        if val < -1800:
            val = -1800
        elif val > 1800:
            val = 1800
        clamped.append(str(val))
    payload = f'T,{dur},' + ','.join(clamped)
    return encode_frame(payload)


def encode_power(enable: bool) -> bytes:
    """Encode ``P,<0|1>``."""
    return encode_frame(f'P,{1 if enable else 0}')


def encode_calibrate(leg: int, joint: int, angle_deg: int, move_to_angle: bool) -> bytes:
    """Encode ``C,<leg>,<joint>,<angle_deg>,<move_flag>``."""
    if not (0 <= leg < NUM_LEGS):
        raise ProtocolError(f'leg out of range: {leg}')
    if not (0 <= joint < JOINTS_PER_LEG):
        raise ProtocolError(f'joint out of range: {joint}')
    if not (SERVO_ANGLE_MIN_DEG <= angle_deg <= SERVO_ANGLE_MAX_DEG):
        raise ProtocolError(f'angle_deg out of range: {angle_deg}')
    return encode_frame(f'C,{leg},{joint},{int(angle_deg)},{1 if move_to_angle else 0}')


def encode_read_calibration() -> bytes:
    """Encode ``Q``."""
    return encode_frame('Q')


def encode_version() -> bytes:
    """Encode ``V``."""
    return encode_frame('V')


def encode_estop() -> bytes:
    """Encode ``S``."""
    return encode_frame('S')


def encode_heartbeat() -> bytes:
    """Encode ``H``."""
    return encode_frame('H')


# ---------------------------------------------------------------------------
# Response/telemetry encoders (Mega -> RPi)
# ---------------------------------------------------------------------------


def encode_battery_status(
    millivolts: int,
    servo_power_on: bool,
    calibrated: bool,
    watchdog_tripped: bool,
) -> bytes:
    """Encode ``B,<millivolts>,<servo_power_on>,<calibrated>,<watchdog_tripped>``."""
    mv = max(0, min(65535, int(millivolts)))
    return encode_frame(
        f'B,{mv},{1 if servo_power_on else 0},'
        f'{1 if calibrated else 0},{1 if watchdog_tripped else 0}'
    )


def encode_ack(cmd: str, detail: str = '') -> bytes:
    """Encode ``K,<cmd_char>`` or ``K,<cmd_char>,<detail>``."""
    if len(cmd) != 1:
        raise ProtocolError(f'ACK cmd must be single char, got {cmd!r}')
    payload = f'K,{cmd},{detail}' if detail else f'K,{cmd}'
    return encode_frame(payload)


def encode_error(code: int, message: str) -> bytes:
    """Encode ``E,<code>,<msg>``."""
    return encode_frame(f'E,{int(code)},{message}')


def encode_calibration_dump(offsets_deg: Sequence[int]) -> bytes:
    """Encode ``D,<c0>,...,<c17>``."""
    if len(offsets_deg) != NUM_SERVOS:
        raise ProtocolError(f'Expected {NUM_SERVOS} offsets, got {len(offsets_deg)}')
    return encode_frame('D,' + ','.join(str(int(v)) for v in offsets_deg))


# ---------------------------------------------------------------------------
# Realistic in-memory Arduino Mega 2560 loopback simulator
# ---------------------------------------------------------------------------


def _round_tenths_to_deg(tenths_deg: int) -> int:
    if tenths_deg >= 0:
        return (tenths_deg + 5) // 10
    return -((-tenths_deg + 5) // 10)


@dataclass
class MockArduinoMega:
    """Faithful software loopback of ``firmware/antdroid_mega_driver``.

    Supports injecting a deterministic ``clock`` callable (seconds) so tests can
    exercise the 1500 ms watchdog and 2 Hz telemetry without sleeping.
    """

    battery_millivolts: int = 12100
    firmware_version: str = '2.0.0'
    board_name: str = 'antdroid-board'
    watchdog_timeout_s: float = WATCHDOG_TIMEOUT_MS / 1000.0
    telemetry_period_s: float = TELEMETRY_PERIOD_MS / 1000.0
    limits: ServoAngleLimits = field(default_factory=ServoAngleLimits)
    clock: Callable[[], float] = time.monotonic

    servo_power_on: bool = False
    calibrated: bool = True
    watchdog_tripped: bool = False
    offsets_deg: List[int] = field(default_factory=lambda: list(DEFAULT_CALIBRATION_OFFSETS))
    current_servo_deg: List[int] = field(default_factory=lambda: list(DEFAULT_CALIBRATION_OFFSETS))
    last_duration_ms: int = 0

    _last_valid_cmd_s: float = field(default=0.0, init=False, repr=False)
    _last_telemetry_s: float = field(default=0.0, init=False, repr=False)

    def __post_init__(self) -> None:
        now = self.clock()
        self._last_valid_cmd_s = now
        self._last_telemetry_s = now

    def process_frame(self, raw_frame: Union[str, bytes]) -> List[bytes]:
        """Process one RPi->Mega frame and return response frames."""
        now = self.clock()
        responses = self.tick(now)

        try:
            msg = decode_frame(raw_frame)
        except ProtocolError as exc:
            text = str(exc)
            if 'CRC mismatch' in text:
                responses.append(encode_error(ERR_BAD_CRC, 'bad_crc'))
            elif 'Unknown command' in text:
                responses.append(encode_error(ERR_UNKNOWN_CMD, 'unknown_cmd'))
            elif 'out of range' in text:
                responses.append(encode_error(ERR_OUT_OF_RANGE, 'out_of_range'))
            else:
                responses.append(encode_error(ERR_MALFORMED_FRAME, 'malformed'))
            return responses

        if isinstance(msg, SimpleCommand):
            self._last_valid_cmd_s = now
            if msg.cmd == 'H':
                self.watchdog_tripped = False
                responses.append(encode_ack('H'))
            elif msg.cmd == 'S':
                self.servo_power_on = False
                self.last_duration_ms = 0
                responses.append(encode_ack('S'))
            elif msg.cmd == 'Q':
                responses.append(encode_calibration_dump(self.offsets_deg))
            elif msg.cmd == 'V':
                responses.append(encode_ack('V', f'{self.firmware_version},{self.board_name}'))
            return responses

        if isinstance(msg, PowerCommand):
            self._last_valid_cmd_s = now
            self.watchdog_tripped = False
            if msg.enable:
                if not self.servo_power_on:
                    self.current_servo_deg = [self.limits.clamp(o) for o in self.offsets_deg]
                self.servo_power_on = True
            else:
                self.servo_power_on = False
                self.last_duration_ms = 0
            responses.append(encode_ack('P'))
            return responses

        if isinstance(msg, TrajectoryCommand):
            self._last_valid_cmd_s = now
            self.watchdog_tripped = False
            if not self.servo_power_on:
                responses.append(encode_error(ERR_SERVO_POWER_OFF, 'power_off'))
                return responses
            self.last_duration_ms = msg.duration_ms
            for i in range(NUM_SERVOS):
                target = self.offsets_deg[i] + _round_tenths_to_deg(msg.angles_tenths_deg[i])
                self.current_servo_deg[i] = self.limits.clamp(target)
            responses.append(encode_ack('T'))
            return responses

        if isinstance(msg, CalibrateCommand):
            self._last_valid_cmd_s = now
            ch = msg.leg * JOINTS_PER_LEG + msg.joint
            clamped = self.limits.clamp(msg.angle_deg)
            self.offsets_deg[ch] = clamped
            self.calibrated = True
            if msg.move_to_angle and self.servo_power_on:
                self.current_servo_deg[ch] = clamped
            responses.append(encode_ack('C'))
            return responses

        responses.append(encode_error(ERR_UNKNOWN_CMD, 'unknown_cmd'))
        return responses

    def tick(self, now: Optional[float] = None) -> List[bytes]:
        """Advance watchdog and periodic 2 Hz battery telemetry."""
        current = self.clock() if now is None else now
        out: List[bytes] = []

        if not self.watchdog_tripped and (current - self._last_valid_cmd_s) > self.watchdog_timeout_s:
            self.watchdog_tripped = True
            self.servo_power_on = False
            self.last_duration_ms = 0
            out.append(encode_error(ERR_WATCHDOG_TIMEOUT, 'watchdog_timeout'))

        if (current - self._last_telemetry_s) >= self.telemetry_period_s:
            self._last_telemetry_s = current
            out.append(self.build_battery_frame())

        return out

    def build_battery_frame(self) -> bytes:
        return encode_battery_status(
            millivolts=self.battery_millivolts,
            servo_power_on=self.servo_power_on,
            calibrated=self.calibrated,
            watchdog_tripped=self.watchdog_tripped,
        )
