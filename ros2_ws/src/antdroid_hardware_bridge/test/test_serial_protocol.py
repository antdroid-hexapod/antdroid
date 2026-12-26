"""Comprehensive pytest suite for antdroid_hardware_bridge.serial_protocol."""

from __future__ import annotations

import pathlib
import sys

import pytest

# Allow running directly from repo root without colcon install.
_PKG_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from antdroid_hardware_bridge.serial_protocol import (  # noqa: E402
    AckMessage,
    BatteryStatusMessage,
    CalibrationDumpMessage,
    CalibrateCommand,
    DEFAULT_CALIBRATION_OFFSETS,
    ERR_BAD_CRC,
    ERR_SERVO_POWER_OFF,
    ERR_WATCHDOG_TIMEOUT,
    ErrorMessage,
    MockArduinoMega,
    PowerCommand,
    ProtocolError,
    SimpleCommand,
    TrajectoryCommand,
    crc8,
    decode_frame,
    encode_ack,
    encode_battery_status,
    encode_calibrate,
    encode_calibration_dump,
    encode_error,
    encode_estop,
    encode_frame,
    encode_heartbeat,
    encode_power,
    encode_read_calibration,
    encode_trajectory,
    encode_version,
)


class FakeClock:
    def __init__(self, start: float = 0.0) -> None:
        self.t = start

    def __call__(self) -> float:
        return self.t

    def advance(self, seconds: float) -> None:
        self.t += seconds


# ---------------------------------------------------------------------------
# Verified CRC-8 vectors from docs/protocol_serial.md
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ('payload', 'expected_crc', 'expected_frame'),
    [
        (b'H', 0xFF, b'H*FF\n'),
        (b'S', 0xBE, b'S*BE\n'),
        (b'P,1', 0xE1, b'P,1*E1\n'),
        (b'P,0', 0xE6, b'P,0*E6\n'),
    ],
)
def test_verified_crc8_vectors(payload: bytes, expected_crc: int, expected_frame: bytes) -> None:
    assert crc8(payload) == expected_crc
    assert encode_frame(payload.decode('ascii')) == expected_frame


def test_convenience_encoders_match_verified_vectors() -> None:
    assert encode_heartbeat() == b'H*FF\n'
    assert encode_estop() == b'S*BE\n'
    assert encode_power(True) == b'P,1*E1\n'
    assert encode_power(False) == b'P,0*E6\n'


# ---------------------------------------------------------------------------
# Encode/decode round-trips for every command and response type
# ---------------------------------------------------------------------------


def test_roundtrip_simple_commands() -> None:
    for fn, expected in [
        (encode_heartbeat, 'H'),
        (encode_estop, 'S'),
        (encode_read_calibration, 'Q'),
        (encode_version, 'V'),
    ]:
        decoded = decode_frame(fn())
        assert decoded == SimpleCommand(cmd=expected)


def test_roundtrip_power() -> None:
    assert decode_frame(encode_power(True)) == PowerCommand(enable=True)
    assert decode_frame(encode_power(False)) == PowerCommand(enable=False)


def test_roundtrip_trajectory() -> None:
    angles = tuple((i - 9) * 55 for i in range(18))
    frame = encode_trajectory(350, angles)
    decoded = decode_frame(frame)
    assert decoded == TrajectoryCommand(duration_ms=350, angles_tenths_deg=angles)


def test_roundtrip_calibrate() -> None:
    frame = encode_calibrate(leg=4, joint=1, angle_deg=128, move_to_angle=True)
    decoded = decode_frame(frame)
    assert decoded == CalibrateCommand(leg=4, joint=1, angle_deg=128, move_to_angle=True)


def test_roundtrip_battery_status() -> None:
    frame = encode_battery_status(11850, servo_power_on=True, calibrated=True, watchdog_tripped=False)
    decoded = decode_frame(frame)
    assert decoded == BatteryStatusMessage(
        millivolts=11850,
        servo_power_on=True,
        calibrated=True,
        watchdog_tripped=False,
    )
    assert decoded.volts == pytest.approx(11.85)


def test_roundtrip_ack_error_and_calibration_dump() -> None:
    assert decode_frame(encode_ack('T')) == AckMessage(cmd='T', detail='')
    assert decode_frame(encode_ack('V', '2.0.0,antdroid-board')) == AckMessage(
        cmd='V', detail='2.0.0,antdroid-board'
    )
    assert decode_frame(encode_error(ERR_BAD_CRC, 'bad_crc')) == ErrorMessage(
        code=ERR_BAD_CRC, message='bad_crc'
    )
    assert decode_frame(encode_calibration_dump(DEFAULT_CALIBRATION_OFFSETS)) == CalibrationDumpMessage(
        offsets_deg=DEFAULT_CALIBRATION_OFFSETS
    )


def test_crlf_trailing_accepted() -> None:
    assert decode_frame(b'H*FF\r\n') == SimpleCommand(cmd='H')
    assert decode_frame('P,1*E1\r\n') == PowerCommand(enable=True)


# ---------------------------------------------------------------------------
# Malformed frames & CRC error rejection
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    'bad_frame',
    [
        b'',
        b'\n',
        b'H\n',              # missing checksum
        b'H*F\n',            # 1 hex digit
        b'H*FFF\n',          # 3 hex digits
        b'H*ff\n',           # lowercase hex rejected
        b'H*00\n',           # wrong CRC
        b'P,1*E6\n',         # swapped CRC
        b'P,2*' + f"{crc8(b'P,2'):02X}\n".encode('ascii'),  # out of range
        b'X*' + f"{crc8(b'X'):02X}\n".encode('ascii'),       # unknown cmd
        b'T,100,0,1*' + f"{crc8(b'T,100,0,1'):02X}\n".encode('ascii'),  # wrong arg count
        b'C,6,0,90,1*' + f"{crc8(b'C,6,0,90,1'):02X}\n".encode('ascii'),  # invalid leg
        b'C,0,3,90,1*' + f"{crc8(b'C,0,3,90,1'):02X}\n".encode('ascii'),  # invalid joint
        b'C,0,0,5,1*' + f"{crc8(b'C,0,0,5,1'):02X}\n".encode('ascii'),    # angle below 10
        b'C,0,0,175,1*' + f"{crc8(b'C,0,0,175,1'):02X}\n".encode('ascii'),  # angle above 170
        b'\xff\xfe*00\n',    # non-ASCII bytes
    ],
)
def test_decode_rejects_malformed_or_corrupted_frames(bad_frame: bytes) -> None:
    with pytest.raises(ProtocolError):
        decode_frame(bad_frame)


# ---------------------------------------------------------------------------
# MockArduinoMega loopback tests
# ---------------------------------------------------------------------------


def test_mock_mega_safe_startup_power_and_trajectory() -> None:
    clock = FakeClock(10.0)
    mega = MockArduinoMega(battery_millivolts=12340, clock=clock)
    assert mega.servo_power_on is False

    # Trajectory while servo power is OFF must fail cleanly with ERR_SERVO_POWER_OFF
    resp = [decode_frame(f) for f in mega.process_frame(encode_trajectory(200, [0] * 18))]
    assert ErrorMessage(code=ERR_SERVO_POWER_OFF, message='power_off') in resp

    # Enable power
    resp = [decode_frame(f) for f in mega.process_frame(encode_power(True))]
    assert AckMessage(cmd='P', detail='') in resp
    assert mega.servo_power_on is True

    # Valid trajectory with clamping verification
    # Ch 0 (LF Coxa neutral 90): +1000 tenths (+100 deg) -> 190 -> clamped to 170
    # Ch 1 (LF Femur neutral 130): -1500 tenths (-150 deg) -> -20 -> clamped to 10
    # Ch 2 (LF Tibia neutral 90): +125 tenths (+12.5 deg) -> rounded +13 -> 103
    angles = [0] * 18
    angles[0] = 1000
    angles[1] = -1500
    angles[2] = 125
    resp = [decode_frame(f) for f in mega.process_frame(encode_trajectory(400, angles))]
    assert AckMessage(cmd='T', detail='') in resp
    assert mega.current_servo_deg[0] == 170
    assert mega.current_servo_deg[1] == 10
    assert mega.current_servo_deg[2] == 103
    assert mega.last_duration_ms == 400


def test_mock_mega_calibration_and_query() -> None:
    clock = FakeClock()
    mega = MockArduinoMega(clock=clock)
    mega.process_frame(encode_power(True))

    resp = [decode_frame(f) for f in mega.process_frame(encode_calibrate(1, 1, 55, True))]
    assert AckMessage(cmd='C', detail='') in resp
    assert mega.offsets_deg[4] == 55
    assert mega.current_servo_deg[4] == 55

    dump = [decode_frame(f) for f in mega.process_frame(encode_read_calibration())]
    assert len(dump) == 1
    assert isinstance(dump[0], CalibrationDumpMessage)
    assert dump[0].offsets_deg[4] == 55


def test_mock_mega_version_estop_and_bad_crc() -> None:
    clock = FakeClock()
    mega = MockArduinoMega(clock=clock)

    ver = [decode_frame(f) for f in mega.process_frame(encode_version())]
    assert ver == [AckMessage(cmd='V', detail='2.0.0,antdroid-board')]

    bad = [decode_frame(f) for f in mega.process_frame(b'H*00\n')]
    assert bad == [ErrorMessage(code=ERR_BAD_CRC, message='bad_crc')]

    mega.process_frame(encode_power(True))
    assert mega.servo_power_on is True
    stop = [decode_frame(f) for f in mega.process_frame(encode_estop())]
    assert stop == [AckMessage(cmd='S', detail='')]
    assert mega.servo_power_on is False


def test_mock_mega_watchdog_trip_telemetry_and_recovery() -> None:
    clock = FakeClock(0.0)
    mega = MockArduinoMega(battery_millivolts=11400, clock=clock)
    mega.process_frame(encode_power(True))

    # 2 Hz telemetry fires at 0.5 s without tripping watchdog
    clock.advance(0.6)
    msgs = [decode_frame(f) for f in mega.tick()]
    assert mega.watchdog_tripped is False
    assert mega.servo_power_on is True
    assert BatteryStatusMessage(11400, True, True, False) in msgs

    # Advance past 1.5 s without commands -> watchdog trips and cuts power
    clock.advance(1.0)
    msgs = [decode_frame(f) for f in mega.tick()]
    assert mega.watchdog_tripped is True
    assert mega.servo_power_on is False
    assert ErrorMessage(code=ERR_WATCHDOG_TIMEOUT, message='watchdog_timeout') in msgs
    assert BatteryStatusMessage(11400, False, True, True) in msgs

    # Heartbeat clears watchdog_tripped, but power remains OFF until explicit P,1
    hb = [decode_frame(f) for f in mega.process_frame(encode_heartbeat())]
    assert AckMessage(cmd='H', detail='') in hb
    assert mega.watchdog_tripped is False
    assert mega.servo_power_on is False

    # Re-enable power explicitly
    pwr = [decode_frame(f) for f in mega.process_frame(encode_power(True))]
    assert AckMessage(cmd='P', detail='') in pwr
    assert mega.servo_power_on is True
