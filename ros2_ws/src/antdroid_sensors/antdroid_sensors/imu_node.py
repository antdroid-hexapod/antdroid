"""Lightweight I2C IMU driver node for MPU6050 / BNO055 with safe mock fallback."""

from __future__ import annotations

import math
import struct
import time
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

try:
    from smbus2 import SMBus  # type: ignore
except ImportError:
    SMBus = None

_GRAVITY_MS2 = 9.80665
_DEG_TO_RAD = math.pi / 180.0

# MPU6050 registers
_MPU6050_ADDR_DEFAULT = 0x68
_MPU6050_REG_PWR_MGMT_1 = 0x6B
_MPU6050_REG_ACCEL_XOUT_H = 0x3B
_MPU6050_REG_GYRO_XOUT_H = 0x43
_MPU6050_ACCEL_LSB_PER_G = 16384.0       # +/- 2g
_MPU6050_GYRO_LSB_PER_DPS = 131.0        # +/- 250 deg/s

# BNO055 registers
_BNO055_ADDR_DEFAULT = 0x28
_BNO055_REG_OPR_MODE = 0x3D
_BNO055_REG_ACC_DATA_X_LSB = 0x08
_BNO055_REG_GYR_DATA_X_LSB = 0x14
_BNO055_REG_QUA_DATA_W_LSB = 0x20
_BNO055_MODE_NDOF = 0x0C
_BNO055_ACC_LSB_PER_MS2 = 100.0
_BNO055_GYR_LSB_PER_DPS = 16.0
_BNO055_QUA_SCALE = 1.0 / (1 << 14)


class _Mpu6050Driver:
    def __init__(self, bus: 'SMBus', address: int) -> None:
        self._bus = bus
        self._addr = address
        # Wake device from sleep mode
        self._bus.write_byte_data(self._addr, _MPU6050_REG_PWR_MGMT_1, 0x00)
        time.sleep(0.05)

    def read(
        self,
    ) -> Tuple[Tuple[float, float, float, float], Tuple[float, float, float], Tuple[float, float, float]]:
        accel_raw = bytes(self._bus.read_i2c_block_data(self._addr, _MPU6050_REG_ACCEL_XOUT_H, 6))
        gyro_raw = bytes(self._bus.read_i2c_block_data(self._addr, _MPU6050_REG_GYRO_XOUT_H, 6))
        ax, ay, az = struct.unpack('>hhh', accel_raw)
        gx, gy, gz = struct.unpack('>hhh', gyro_raw)

        accel = (
            (ax / _MPU6050_ACCEL_LSB_PER_G) * _GRAVITY_MS2,
            (ay / _MPU6050_ACCEL_LSB_PER_G) * _GRAVITY_MS2,
            (az / _MPU6050_ACCEL_LSB_PER_G) * _GRAVITY_MS2,
        )
        gyro = (
            (gx / _MPU6050_GYRO_LSB_PER_DPS) * _DEG_TO_RAD,
            (gy / _MPU6050_GYRO_LSB_PER_DPS) * _DEG_TO_RAD,
            (gz / _MPU6050_GYRO_LSB_PER_DPS) * _DEG_TO_RAD,
        )
        # MPU6050 has no onboard quaternion fusion; orientation marked unknown (-1 cov).
        return (0.0, 0.0, 0.0, 1.0), gyro, accel


class _Bno055Driver:
    def __init__(self, bus: 'SMBus', address: int) -> None:
        self._bus = bus
        self._addr = address
        self._bus.write_byte_data(self._addr, _BNO055_REG_OPR_MODE, _BNO055_MODE_NDOF)
        time.sleep(0.05)

    def read(
        self,
    ) -> Tuple[Tuple[float, float, float, float], Tuple[float, float, float], Tuple[float, float, float]]:
        qua_raw = bytes(self._bus.read_i2c_block_data(self._addr, _BNO055_REG_QUA_DATA_W_LSB, 8))
        gyr_raw = bytes(self._bus.read_i2c_block_data(self._addr, _BNO055_REG_GYR_DATA_X_LSB, 6))
        acc_raw = bytes(self._bus.read_i2c_block_data(self._addr, _BNO055_REG_ACC_DATA_X_LSB, 6))

        qw, qx, qy, qz = struct.unpack('<hhhh', qua_raw)
        gx, gy, gz = struct.unpack('<hhh', gyr_raw)
        ax, ay, az = struct.unpack('<hhh', acc_raw)

        quat = (
            qx * _BNO055_QUA_SCALE,
            qy * _BNO055_QUA_SCALE,
            qz * _BNO055_QUA_SCALE,
            qw * _BNO055_QUA_SCALE,
        )
        gyro = (
            (gx / _BNO055_GYR_LSB_PER_DPS) * _DEG_TO_RAD,
            (gy / _BNO055_GYR_LSB_PER_DPS) * _DEG_TO_RAD,
            (gz / _BNO055_GYR_LSB_PER_DPS) * _DEG_TO_RAD,
        )
        accel = (
            ax / _BNO055_ACC_LSB_PER_MS2,
            ay / _BNO055_ACC_LSB_PER_MS2,
            az / _BNO055_ACC_LSB_PER_MS2,
        )
        return quat, gyro, accel


class ImuNode(Node):
    """Publishes sensor_msgs/Imu on /imu/data from MPU6050, BNO055, or safe mock."""

    def __init__(self) -> None:
        super().__init__('antdroid_imu_node')

        self.declare_parameter('imu_type', 'mpu6050')       # mpu6050 | bno055 | mock | none
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0)            # 0 -> auto default for sensor
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('mock_on_missing', True)

        self._imu_type = str(self.get_parameter('imu_type').value).lower().strip()
        self._i2c_bus_num = int(self.get_parameter('i2c_bus').value)
        self._i2c_addr = int(self.get_parameter('i2c_address').value)
        self._rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._mock_on_missing = bool(self.get_parameter('mock_on_missing').value)

        self._bus = None
        self._driver = None
        self._using_mock = False
        self._has_orientation = False
        self._pub = self.create_publisher(Imu, '/imu/data', 10)

        if self._imu_type == 'none':
            self.get_logger().info('IMU node disabled (imu_type=none).')
            return

        if self._imu_type == 'mock':
            self._using_mock = True
            self._has_orientation = True
            self.get_logger().info('IMU node running in MOCK mode.')
        else:
            self._init_hardware()

        if self._driver is not None or self._using_mock:
            self._timer = self.create_timer(1.0 / self._rate_hz, self._on_timer)

    def _init_hardware(self) -> None:
        if SMBus is None:
            self._fallback_or_disable('smbus2 is not installed.')
            return

        try:
            bus = SMBus(self._i2c_bus_num)
            if self._imu_type == 'mpu6050':
                addr = self._i2c_addr if self._i2c_addr > 0 else _MPU6050_ADDR_DEFAULT
                self._driver = _Mpu6050Driver(bus, addr)
                self._has_orientation = False
            elif self._imu_type == 'bno055':
                addr = self._i2c_addr if self._i2c_addr > 0 else _BNO055_ADDR_DEFAULT
                self._driver = _Bno055Driver(bus, addr)
                self._has_orientation = True
            else:
                bus.close()
                self._fallback_or_disable(f'Unsupported imu_type: {self._imu_type!r}')
                return
            self._bus = bus
            self.get_logger().info(
                f'Initialized {self._imu_type.upper()} on /dev/i2c-{self._i2c_bus_num} addr=0x{addr:02X}'
            )
        except Exception as exc:
            self._fallback_or_disable(
                f'Failed to initialize {self._imu_type} on I2C bus {self._i2c_bus_num}: {exc}'
            )

    def _fallback_or_disable(self, reason: str) -> None:
        if self._mock_on_missing:
            self._using_mock = True
            self._has_orientation = True
            self.get_logger().warn(f'{reason} Falling back to level MOCK IMU output.')
        else:
            self.get_logger().warn(f'{reason} IMU publishing disabled.')

    def _on_timer(self) -> None:
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id

        if self._using_mock or self._driver is None:
            msg.orientation.x = 0.0
            msg.orientation.y = 0.0
            msg.orientation.z = 0.0
            msg.orientation.w = 1.0
            msg.angular_velocity.x = 0.0
            msg.angular_velocity.y = 0.0
            msg.angular_velocity.z = 0.0
            msg.linear_acceleration.x = 0.0
            msg.linear_acceleration.y = 0.0
            msg.linear_acceleration.z = _GRAVITY_MS2
            msg.orientation_covariance[0] = 0.001
            msg.angular_velocity_covariance[0] = 0.001
            msg.linear_acceleration_covariance[0] = 0.01
            self._pub.publish(msg)
            return

        try:
            (qx, qy, qz, qw), (gx, gy, gz), (ax, ay, az) = self._driver.read()
        except Exception as exc:
            self.get_logger().warn(f'I2C read error ({exc}); skipping sample.')
            return

        msg.orientation.x = float(qx)
        msg.orientation.y = float(qy)
        msg.orientation.z = float(qz)
        msg.orientation.w = float(qw)
        msg.angular_velocity.x = float(gx)
        msg.angular_velocity.y = float(gy)
        msg.angular_velocity.z = float(gz)
        msg.linear_acceleration.x = float(ax)
        msg.linear_acceleration.y = float(ay)
        msg.linear_acceleration.z = float(az)

        if not self._has_orientation:
            msg.orientation_covariance[0] = -1.0
        else:
            msg.orientation_covariance[0] = 0.002
            msg.orientation_covariance[4] = 0.002
            msg.orientation_covariance[8] = 0.002

        msg.angular_velocity_covariance[0] = 0.002
        msg.angular_velocity_covariance[4] = 0.002
        msg.angular_velocity_covariance[8] = 0.002
        msg.linear_acceleration_covariance[0] = 0.02
        msg.linear_acceleration_covariance[4] = 0.02
        msg.linear_acceleration_covariance[8] = 0.02
        self._pub.publish(msg)

    def destroy_node(self) -> bool:
        if self._bus is not None:
            try:
                self._bus.close()
            except Exception:
                pass
            self._bus = None
        return super().destroy_node()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = ImuNode()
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
