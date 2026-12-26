"""ROS 2 Jazzy hardware bridge node for AntDroid Arduino Mega 2560."""

from __future__ import annotations

import threading
import time
from typing import Optional

from antdroid_msgs.msg import HexapodStatus, ServoTargets
from antdroid_msgs.srv import CalibrationControl, SetServoPower
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from .serial_protocol import (
    AckMessage,
    BatteryStatusMessage,
    CalibrationDumpMessage,
    DEFAULT_CALIBRATION_OFFSETS,
    ErrorMessage,
    MockArduinoMega,
    ProtocolError,
    decode_frame,
    encode_calibrate,
    encode_estop,
    encode_heartbeat,
    encode_power,
    encode_read_calibration,
    encode_trajectory,
    encode_version,
)

try:
    import serial  # type: ignore
except ImportError:
    serial = None


class HardwareBridgeNode(Node):
    """Bridges ROS 2 topics/services to the CRC-8 serial protocol on Mega 2560."""

    def __init__(self) -> None:
        super().__init__('antdroid_hardware_bridge_node')

        self.declare_parameter('serial_port', '/dev/antdroid_mega')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('board_profile', 'antdroid_shield')
        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('heartbeat_period_s', 0.4)
        self.declare_parameter('watchdog_timeout_ms', 1500)
        self.declare_parameter('reconnect_interval_s', 2.0)
        self.declare_parameter('auto_enable_power', False)
        self.declare_parameter('battery.divider_r1_ohms', 33000.0)
        self.declare_parameter('battery.divider_r2_ohms', 10000.0)
        self.declare_parameter('battery.cell_count', 3)
        self.declare_parameter('battery.low_voltage_v', 10.5)
        self.declare_parameter('battery.critical_voltage_v', 9.9)
        self.declare_parameter('battery.full_voltage_v', 12.6)
        self.declare_parameter('battery.nominal_voltage_v', 11.1)

        self._serial_port: str = str(self.get_parameter('serial_port').value)
        self._baud_rate: int = int(self.get_parameter('baud_rate').value)
        self._board_profile: str = str(self.get_parameter('board_profile').value)
        self._mock_hardware: bool = bool(self.get_parameter('mock_hardware').value)
        self._heartbeat_period_s: float = float(self.get_parameter('heartbeat_period_s').value)
        self._watchdog_timeout_ms: int = int(self.get_parameter('watchdog_timeout_ms').value)
        self._reconnect_period_s: float = float(self.get_parameter('reconnect_interval_s').value)
        self._auto_enable_power: bool = bool(self.get_parameter('auto_enable_power').value)
        self._battery_empty_v: float = float(self.get_parameter('battery.critical_voltage_v').value)
        self._battery_full_v: float = float(self.get_parameter('battery.full_voltage_v').value)

        self._lock = threading.Lock()
        self._serial_conn = None
        self._rx_buffer = bytearray()
        self._last_tx_s = 0.0
        self._last_reconnect_attempt_s = 0.0
        self._stop_event = threading.Event()

        # Latest device state
        self._battery_v: float = 0.0
        self._servo_power_on: bool = False
        self._calibrated: bool = False
        self._watchdog_tripped: bool = False
        self._offsets_deg = list(DEFAULT_CALIBRATION_OFFSETS)
        self._calibration_event = threading.Event()
        self._fw_info: str = ''

        self._mock: Optional[MockArduinoMega] = (
            MockArduinoMega(
                board_name='antdroid-board'
                if self._board_profile == 'antdroid_shield'
                else 'BOARD_PROTO_SHIELD',
                watchdog_timeout_s=self._watchdog_timeout_ms / 1000.0,
            )
            if self._mock_hardware
            else None
        )

        # Publishers
        self._battery_pub = self.create_publisher(BatteryState, '/antdroid/battery', 10)
        self._status_pub = self.create_publisher(HexapodStatus, '/antdroid/status', 10)

        # Subscriber
        self._servo_sub = self.create_subscription(
            ServoTargets,
            '/antdroid/servo_targets',
            self._on_servo_targets,
            10,
        )

        # Services
        self._power_srv = self.create_service(
            SetServoPower,
            '/antdroid/set_servo_power',
            self._on_set_servo_power,
        )
        self._calib_srv = self.create_service(
            CalibrationControl,
            '/antdroid/calibration_control',
            self._on_calibration_control,
        )

        if self._mock_hardware:
            self.get_logger().info('HardwareBridgeNode running with MOCK Arduino Mega backend.')
            self._calibrated = self._mock.calibrated if self._mock else False
            self._battery_v = (self._mock.battery_millivolts / 1000.0) if self._mock else 0.0
            if self._auto_enable_power:
                self._send_frame(encode_power(True))
            self._send_frame(encode_version())
        else:
            self._connect_serial()

        # Reader thread for real serial port (keeps callbacks non-blocking)
        self._reader_thread: Optional[threading.Thread] = None
        if not self._mock_hardware:
            self._reader_thread = threading.Thread(
                target=self._serial_reader_loop,
                daemon=True,
                name='antdroid_serial_rx',
            )
            self._reader_thread.start()

        # Heartbeat + mock tick timer
        self._hb_timer = self.create_timer(0.1, self._on_periodic_timer)
        # Status publication timer (2 Hz)
        self._status_timer = self.create_timer(0.5, self._publish_status)

    # ------------------------------------------------------------------
    # Serial transport helpers
    # ------------------------------------------------------------------

    def _connect_serial(self) -> bool:
        if self._mock_hardware:
            return True
        if serial is None:
            self.get_logger().error(
                'pyserial is not installed; set mock_hardware:=true or install python3-serial.'
            )
            return False

        now = time.monotonic()
        if now - self._last_reconnect_attempt_s < self._reconnect_period_s:
            return False
        self._last_reconnect_attempt_s = now

        try:
            conn = serial.Serial(
                port=self._serial_port,
                baudrate=self._baud_rate,
                timeout=0.1,
                write_timeout=0.2,
            )
        except Exception as exc:
            self.get_logger().warn(
                f'Unable to open serial port {self._serial_port} @ {self._baud_rate}: {exc}'
            )
            return False

        with self._lock:
            self._serial_conn = conn
            self._rx_buffer.clear()

        self.get_logger().info(f'Connected to Arduino Mega on {self._serial_port} @ {self._baud_rate}')
        self._send_frame(encode_version())
        self._send_frame(encode_read_calibration())
        if self._auto_enable_power:
            self._send_frame(encode_power(True))
        return True

    def _close_serial(self) -> None:
        with self._lock:
            if self._serial_conn is not None:
                try:
                    self._serial_conn.close()
                except Exception:
                    pass
                self._serial_conn = None

    def _send_frame(self, frame: bytes) -> bool:
        self._last_tx_s = time.monotonic()

        if self._mock is not None:
            with self._lock:
                responses = self._mock.process_frame(frame)
            for resp in responses:
                self._handle_rx_frame(resp)
            return True

        with self._lock:
            conn = self._serial_conn
        if conn is None:
            return False

        try:
            conn.write(frame)
            conn.flush()
            return True
        except Exception as exc:
            self.get_logger().warn(f'Serial write failed ({exc}); scheduling reconnect.')
            self._close_serial()
            return False

    def _serial_reader_loop(self) -> None:
        while not self._stop_event.is_set():
            with self._lock:
                conn = self._serial_conn

            if conn is None:
                self._connect_serial()
                time.sleep(0.2)
                continue

            try:
                chunk = conn.read(conn.in_waiting or 1)
            except Exception as exc:
                self.get_logger().warn(f'Serial read failed ({exc}); reconnecting.')
                self._close_serial()
                time.sleep(0.2)
                continue

            if not chunk:
                continue

            self._rx_buffer.extend(chunk)
            while b'\n' in self._rx_buffer:
                line, _, remainder = self._rx_buffer.partition(b'\n')
                self._rx_buffer = bytearray(remainder)
                if line:
                    self._handle_rx_frame(bytes(line) + b'\n')

    def _handle_rx_frame(self, raw_frame: bytes) -> None:
        try:
            msg = decode_frame(raw_frame)
        except ProtocolError as exc:
            self.get_logger().warn(f'Ignoring malformed/bad-CRC frame from Mega: {exc}')
            return

        if isinstance(msg, BatteryStatusMessage):
            self._battery_v = msg.volts
            self._servo_power_on = msg.servo_power_on
            self._calibrated = msg.calibrated
            self._watchdog_tripped = msg.watchdog_tripped
            self._publish_battery()
        elif isinstance(msg, CalibrationDumpMessage):
            with self._lock:
                self._offsets_deg = list(msg.offsets_deg)
                self._calibrated = True
            self._calibration_event.set()
        elif isinstance(msg, AckMessage):
            if msg.cmd == 'V' and msg.detail:
                self._fw_info = msg.detail
                self.get_logger().info(f'Mega firmware ready: {self._fw_info}')
        elif isinstance(msg, ErrorMessage):
            self.get_logger().warn(f'Mega error [{msg.code}]: {msg.message}')

    # ------------------------------------------------------------------
    # ROS 2 callbacks
    # ------------------------------------------------------------------

    def _on_servo_targets(self, msg: ServoTargets) -> None:
        try:
            frame = encode_trajectory(int(msg.duration_ms), [int(a) for a in msg.angles_tenths_deg])
        except ProtocolError as exc:
            self.get_logger().error(f'Invalid ServoTargets rejected: {exc}')
            return
        self._send_frame(frame)

    def _on_set_servo_power(
        self,
        request: SetServoPower.Request,
        response: SetServoPower.Response,
    ) -> SetServoPower.Response:
        enable = bool(request.enable)
        ok = self._send_frame(encode_power(enable) if enable else encode_estop())
        if ok:
            self._servo_power_on = enable
            response.success = True
            response.message = 'Servo power enabled' if enable else 'E-STOP / servo power disabled'
        else:
            response.success = False
            response.message = 'Serial link unavailable'
        return response

    def _on_calibration_control(
        self,
        request: CalibrationControl.Request,
        response: CalibrationControl.Response,
    ) -> CalibrationControl.Response:
        cmd = int(request.command)

        if cmd == CalibrationControl.Request.CMD_QUERY:
            self._calibration_event.clear()
            if not self._send_frame(encode_read_calibration()):
                response.success = False
                response.message = 'Serial link unavailable'
                response.offsets_deg = list(self._offsets_deg)
                return response
            self._calibration_event.wait(timeout=0.5)
            response.success = True
            response.message = 'Calibration queried'
            response.offsets_deg = list(self._offsets_deg)
            return response

        if cmd == CalibrationControl.Request.CMD_SET:
            try:
                frame = encode_calibrate(
                    int(request.leg),
                    int(request.joint),
                    int(request.angle_deg),
                    bool(request.move_to_angle),
                )
            except ProtocolError as exc:
                response.success = False
                response.message = str(exc)
                response.offsets_deg = list(self._offsets_deg)
                return response

            ok = self._send_frame(frame)
            if ok:
                idx = int(request.leg) * 3 + int(request.joint)
                self._offsets_deg[idx] = int(request.angle_deg)
                self._calibrated = True
                response.success = True
                response.message = 'Calibration offset updated'
            else:
                response.success = False
                response.message = 'Serial link unavailable'
            response.offsets_deg = list(self._offsets_deg)
            return response

        if cmd == CalibrationControl.Request.CMD_VALIDATE:
            # Re-query offsets and ensure calibrated flag is reflected.
            self._calibration_event.clear()
            ok = self._send_frame(encode_read_calibration())
            if ok:
                self._calibration_event.wait(timeout=0.5)
                self._calibrated = True
                response.success = True
                response.message = 'Calibration verified'
            else:
                response.success = False
                response.message = 'Serial link unavailable'
            response.offsets_deg = list(self._offsets_deg)
            return response

        if cmd == CalibrationControl.Request.CMD_GO_ZERO:
            zeros = [0] * 18
            ok = self._send_frame(encode_trajectory(500, zeros))
            response.success = ok
            response.message = 'Moving to calibrated neutral zero' if ok else 'Serial link unavailable'
            response.offsets_deg = list(self._offsets_deg)
            return response

        response.success = False
        response.message = f'Unknown calibration command: {cmd}'
        response.offsets_deg = list(self._offsets_deg)
        return response

    def _on_periodic_timer(self) -> None:
        now = time.monotonic()
        if self._mock is not None:
            with self._lock:
                events = self._mock.tick(now)
            for evt in events:
                self._handle_rx_frame(evt)

        if (now - self._last_tx_s) >= self._heartbeat_period_s:
            self._send_frame(encode_heartbeat())

    def _publish_battery(self) -> None:
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.voltage = float(self._battery_v)
        msg.present = self._battery_v > 0.1
        span = max(0.1, self._battery_full_v - self._battery_empty_v)
        pct = (self._battery_v - self._battery_empty_v) / span
        msg.percentage = float(max(0.0, min(1.0, pct)))
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        msg.power_supply_health = (
            BatteryState.POWER_SUPPLY_HEALTH_DEAD
            if (0.1 < self._battery_v < self._battery_empty_v)
            else BatteryState.POWER_SUPPLY_HEALTH_GOOD
        )
        self._battery_pub.publish(msg)

    def _publish_status(self) -> None:
        status = HexapodStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = 'base_link'
        status.battery_voltage = float(self._battery_v)
        status.servo_power_on = bool(self._servo_power_on)
        status.calibrated = bool(self._calibrated)
        status.watchdog_tripped = bool(self._watchdog_tripped)
        status.active_gait = 0
        status.active_pose = 0
        self._status_pub.publish(status)

    def destroy_node(self) -> bool:
        self._stop_event.set()
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=1.0)
        # Fail safe: send E-STOP before closing serial link
        try:
            self._send_frame(encode_estop())
        except Exception:
            pass
        self._close_serial()
        return super().destroy_node()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = HardwareBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
