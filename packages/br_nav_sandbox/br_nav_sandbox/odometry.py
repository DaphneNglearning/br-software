#!/usr/bin/env python3
"""
MPU-6050 IMU & Wheel Encoder Odometry Node for ABU Robocon 2027 Builder Robot (BR).

Supports two sensor-acquisition modes so the same module works both on the
physical robot (Raspberry Pi 5 / Jetson + STM32 / I2C MPU-6050) and in ROS 2
simulation:
  1. IMU Acquisition (InvenSense MPU-6050):
     * `imu_source = 'topic'`: Subscribes to `/imu/data` (`sensor_msgs/Imu`).
     * `imu_source = 'i2c'`:   Reads raw 14-byte burst registers (`0x3B..0x48`)
       directly from an MPU-6050 over Linux I2C (`0x68` / `0x69`) via `smbus2`
       and publishes calibrated `/imu/data` (`sensor_msgs/Imu`).
  2. Wheel Encoder Acquisition (4-Wheel X-Mecanum `[FL, FR, RL, RR]`):
     * `/joint_states` (`sensor_msgs/JointState`, velocities or positions)
     * `/br/wheel_speeds` (`std_msgs/Float32MultiArray`, rad/s)
     * `/br/wheel_ticks` (`std_msgs/Int64MultiArray`, cumulative encoder ticks)
  3. Sensor Fusion & Publishing:
     * Linear body velocity `(vx, vy)` from mecanum forward kinematics on encoder
       wheel speeds.
     * Yaw rate `wz` from stationary-bias-calibrated MPU-6050 gyroscope `gz`
       (resistant to mecanum roller slip on ramps and painted plywood), with
       automatic fallback to encoder `wz` if IMU data times out.
     * Roll & pitch estimation via complementary filter fusing gyro `(gx, gy)`
       with accelerometer gravity vector `(ax, ay, az)`.
     * Publishes `/odom` (`nav_msgs/Odometry`), optional TF `odom -> base_link`,
       and JSON diagnostics on `/br/odometry_status`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import struct
import time
from typing import Dict, List, Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import Float32MultiArray, Int64MultiArray, String
    import tf2_ros

    ROS2_AVAILABLE = True
except ImportError:
    rclpy = None
    Node = object  # type: ignore[assignment,misc]
    TransformStamped = None
    Odometry = None
    Imu = None
    JointState = None
    Float32MultiArray = None
    Int64MultiArray = None
    String = None
    tf2_ros = None
    ROS2_AVAILABLE = False

try:
    from smbus2 import SMBus  # type: ignore[import-not-found]
except ImportError:
    try:
        from smbus import SMBus  # type: ignore[import-not-found]
    except ImportError:
        SMBus = None


# ---------------------------------------------------------------------------
# InvenSense MPU-6050 Register Map & Datasheet Constants
# ---------------------------------------------------------------------------

MPU6050_I2C_ADDR_LOW = 0x68   # AD0 pin pulled LOW (GND)
MPU6050_I2C_ADDR_HIGH = 0x69  # AD0 pin pulled HIGH (VCC)
MPU6050_WHO_AM_I_DEFAULT = 0x68

MPU6050_REG_SMPLRT_DIV = 0x19
MPU6050_REG_CONFIG = 0x1A
MPU6050_REG_GYRO_CONFIG = 0x1B
MPU6050_REG_ACCEL_CONFIG = 0x1C
MPU6050_REG_ACCEL_XOUT_H = 0x3B  # 14 bytes: ACCEL(6) + TEMP(2) + GYRO(6)
MPU6050_REG_TEMP_OUT_H = 0x41
MPU6050_REG_GYRO_XOUT_H = 0x43
MPU6050_REG_USER_CTRL = 0x6A
MPU6050_REG_PWR_MGMT_1 = 0x6B
MPU6050_REG_PWR_MGMT_2 = 0x6C
MPU6050_REG_WHO_AM_I = 0x75

STANDARD_GRAVITY = 9.80665
DEG_TO_RAD = math.pi / 180.0
MPU6050_TEMP_LSB_PER_C = 340.0
MPU6050_TEMP_OFFSET_C = 36.53

# Gyroscope FS_SEL -> Sensitivity Scale Factor [LSB / (deg/s)]
MPU6050_GYRO_SENSITIVITY_LSB_PER_DPS: Dict[int, float] = {
    0: 131.0,  # +-250 deg/s
    1: 65.5,   # +-500 deg/s
    2: 32.8,   # +-1000 deg/s
    3: 16.4,   # +-2000 deg/s
}

# Accelerometer AFS_SEL -> Sensitivity Scale Factor [LSB / g]
MPU6050_ACCEL_SENSITIVITY_LSB_PER_G: Dict[int, float] = {
    0: 16384.0,  # +-2 g
    1: 8192.0,   # +-4 g
    2: 4096.0,   # +-8 g
    3: 2048.0,   # +-16 g
}

# Digital Low-Pass Filter (CONFIG[2:0]) -> (gyro_bw_hz, accel_bw_hz, base_rate_hz)
MPU6050_DLPF_TABLE: Dict[int, Tuple[int, int, int]] = {
    0: (256, 260, 8000),
    1: (188, 184, 1000),
    2: (98, 94, 1000),
    3: (42, 44, 1000),
    4: (20, 21, 1000),
    5: (10, 10, 1000),
    6: (5, 5, 1000),
}


def wrap_angle(angle_rad: float) -> float:
    """Wrap an angle in radians to [-pi, pi)."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Convert Euler angles (roll, pitch, yaw) in radians to quaternion (x, y, z, w)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return (qx, qy, qz, qw)


@dataclass(frozen=True)
class MPU6050Config:
    """Configuration parameters for the InvenSense MPU-6050 6-axis IMU."""

    i2c_bus: int = 1
    i2c_address: int = MPU6050_I2C_ADDR_LOW
    gyro_fs_sel: int = 1      # +-500 deg/s (~8.73 rad/s)
    accel_afs_sel: int = 0    # +-2 g (16384 LSB/g)
    dlpf_cfg: int = 3         # 42 Hz gyro / 44 Hz accel bandwidth (1 kHz base rate)
    sample_rate_hz: float = 100.0
    axis_signs: Tuple[float, float, float] = (1.0, 1.0, 1.0)

    def __post_init__(self) -> None:
        if self.gyro_fs_sel not in MPU6050_GYRO_SENSITIVITY_LSB_PER_DPS:
            raise ValueError(f'gyro_fs_sel must be in 0..3; got {self.gyro_fs_sel}')
        if self.accel_afs_sel not in MPU6050_ACCEL_SENSITIVITY_LSB_PER_G:
            raise ValueError(f'accel_afs_sel must be in 0..3; got {self.accel_afs_sel}')
        if self.dlpf_cfg not in MPU6050_DLPF_TABLE:
            raise ValueError(f'dlpf_cfg must be in 0..6; got {self.dlpf_cfg}')
        if self.sample_rate_hz <= 0.0:
            raise ValueError('sample_rate_hz must be positive')
        if len(self.axis_signs) != 3:
            raise ValueError('axis_signs must have length 3')

    @property
    def gyro_lsb_per_dps(self) -> float:
        return MPU6050_GYRO_SENSITIVITY_LSB_PER_DPS[self.gyro_fs_sel]

    @property
    def accel_lsb_per_g(self) -> float:
        return MPU6050_ACCEL_SENSITIVITY_LSB_PER_G[self.accel_afs_sel]

    @property
    def smplrt_div(self) -> int:
        base_rate_hz = MPU6050_DLPF_TABLE[self.dlpf_cfg][2]
        div = int(round(base_rate_hz / self.sample_rate_hz)) - 1
        return max(0, min(255, div))


@dataclass(frozen=True)
class MPU6050Sample:
    """Converted SI measurement from an MPU-6050 IMU."""

    timestamp_s: float
    ax: float  # m/s^2
    ay: float  # m/s^2
    az: float  # m/s^2
    gx: float  # rad/s
    gy: float  # rad/s
    gz: float  # rad/s
    temperature_c: float = 25.0


@dataclass(frozen=True)
class MPU6050Bias:
    """Stationary bias offsets for MPU-6050 gyroscope (rad/s) and accelerometer (m/s^2)."""

    gx_bias: float = 0.0
    gy_bias: float = 0.0
    gz_bias: float = 0.0
    ax_bias: float = 0.0
    ay_bias: float = 0.0
    az_bias: float = 0.0


def parse_mpu6050_raw_block(
    raw_bytes: bytes | Sequence[int],
    config: MPU6050Config,
    timestamp_s: float = 0.0,
) -> MPU6050Sample:
    """
    Decode the 14-byte burst register block (`0x3B`..`0x48`) from an MPU-6050 into SI units.

    Byte layout (big-endian signed 16-bit integers):
      [0:2]   ACCEL_XOUT_H/L
      [2:4]   ACCEL_YOUT_H/L
      [4:6]   ACCEL_ZOUT_H/L
      [6:8]   TEMP_OUT_H/L
      [8:10]  GYRO_XOUT_H/L
      [10:12] GYRO_YOUT_H/L
      [12:14] GYRO_ZOUT_H/L
    """
    buf = bytes(raw_bytes)
    if len(buf) != 14:
        raise ValueError(f'Expected 14 raw MPU-6050 bytes, got {len(buf)}')

    raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz = struct.unpack('>hhhhhhh', buf)

    accel_scale = STANDARD_GRAVITY / config.accel_lsb_per_g
    gyro_scale = DEG_TO_RAD / config.gyro_lsb_per_dps
    sx, sy, sz = config.axis_signs

    return MPU6050Sample(
        timestamp_s=float(timestamp_s),
        ax=raw_ax * accel_scale * sx,
        ay=raw_ay * accel_scale * sy,
        az=raw_az * accel_scale * sz,
        gx=raw_gx * gyro_scale * sx,
        gy=raw_gy * gyro_scale * sy,
        gz=raw_gz * gyro_scale * sz,
        temperature_c=(raw_temp / MPU6050_TEMP_LSB_PER_C) + MPU6050_TEMP_OFFSET_C,
    )


def calibrate_mpu6050_bias(
    samples: Sequence[MPU6050Sample],
    gravity: float = STANDARD_GRAVITY,
) -> MPU6050Bias:
    """
    Estimate stationary gyro zero-rate bias and accelerometer offset from `samples`.

    Assumes the robot is stationary on a level surface (+Z pointing up, so ideal az = +g).
    """
    if not samples:
        raise ValueError('Cannot calibrate MPU-6050 bias from an empty sample list')

    n = float(len(samples))
    return MPU6050Bias(
        gx_bias=sum(s.gx for s in samples) / n,
        gy_bias=sum(s.gy for s in samples) / n,
        gz_bias=sum(s.gz for s in samples) / n,
        ax_bias=sum(s.ax for s in samples) / n,
        ay_bias=sum(s.ay for s in samples) / n,
        az_bias=(sum(s.az for s in samples) / n) - gravity,
    )


class MPU6050I2CReader:
    """Linux I2C driver for fetching IMU data directly from an MPU-6050 sensor."""

    def __init__(self, config: Optional[MPU6050Config] = None, bus_instance=None) -> None:
        self.config = config or MPU6050Config()
        if bus_instance is not None:
            self._bus = bus_instance
            self._owns_bus = False
        else:
            if SMBus is None:
                raise RuntimeError(
                    'Neither smbus2 nor smbus is installed; install smbus2 or use imu_source:=topic.'
                )
            self._bus = SMBus(self.config.i2c_bus)
            self._owns_bus = True
        self._initialized = False

    def initialize(self) -> int:
        """Wake the MPU-6050, configure DLPF/ranges/sample rate, and return WHO_AM_I."""
        addr = self.config.i2c_address
        who_am_i = int(self._bus.read_byte_data(addr, MPU6050_REG_WHO_AM_I))
        # Wake from sleep and select PLL with X-axis gyro clock reference (0x01)
        self._bus.write_byte_data(addr, MPU6050_REG_PWR_MGMT_1, 0x01)
        self._bus.write_byte_data(addr, MPU6050_REG_SMPLRT_DIV, self.config.smplrt_div)
        self._bus.write_byte_data(addr, MPU6050_REG_CONFIG, self.config.dlpf_cfg & 0x07)
        self._bus.write_byte_data(addr, MPU6050_REG_GYRO_CONFIG, (self.config.gyro_fs_sel & 0x03) << 3)
        self._bus.write_byte_data(addr, MPU6050_REG_ACCEL_CONFIG, (self.config.accel_afs_sel & 0x03) << 3)
        self._initialized = True
        return who_am_i

    def read_sample(self, timestamp_s: Optional[float] = None) -> MPU6050Sample:
        """Burst-read 14 bytes starting at ACCEL_XOUT_H (0x3B) and return an SI sample."""
        if not self._initialized:
            self.initialize()
        ts = time.monotonic() if timestamp_s is None else float(timestamp_s)
        raw = self._bus.read_i2c_block_data(self.config.i2c_address, MPU6050_REG_ACCEL_XOUT_H, 14)
        return parse_mpu6050_raw_block(raw, self.config, timestamp_s=ts)

    def close(self) -> None:
        if self._owns_bus and self._bus is not None and hasattr(self._bus, 'close'):
            self._bus.close()
            self._bus = None


# ---------------------------------------------------------------------------
# Wheel Encoder Conversion & 4-Wheel Mecanum Kinematics
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class EncoderConfig:
    """Geometry and encoder parameters for a 4-wheel X-mecanum chassis [FL, FR, RL, RR]."""

    wheel_radius: float = 0.075
    half_length: float = 0.25
    half_width: float = 0.25
    wheel_signs: Tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    ticks_per_rev: float = 4096.0
    odom_linear_scale: float = 1.0

    def __post_init__(self) -> None:
        if self.wheel_radius <= 0.0:
            raise ValueError('wheel_radius must be positive')
        if self.half_length <= 0.0 or self.half_width <= 0.0:
            raise ValueError('half_length and half_width must be positive')
        if self.ticks_per_rev <= 0.0:
            raise ValueError('ticks_per_rev must be positive')
        if len(self.wheel_signs) != 4:
            raise ValueError('wheel_signs must have length 4 [FL, FR, RL, RR]')


def mecanum_forward_kinematics(
    w_fl: float,
    w_fr: float,
    w_rl: float,
    w_rr: float,
    wheel_radius: float = 0.075,
    half_length: float = 0.25,
    half_width: float = 0.25,
    wheel_signs: Tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0),
) -> Tuple[float, float, float]:
    """Compute body-frame twist (vx, vy, wz) from wheel angular velocities [FL, FR, RL, RR] in rad/s."""
    k = half_length + half_width
    fl = w_fl * wheel_signs[0]
    fr = w_fr * wheel_signs[1]
    rl = w_rl * wheel_signs[2]
    rr = w_rr * wheel_signs[3]

    vx = wheel_radius * (fl + fr + rl + rr) / 4.0
    vy = wheel_radius * (-fl + fr + rl - rr) / 4.0
    wz = wheel_radius * (-fl + fr - rl + rr) / (4.0 * k)
    return (vx, vy, wz)


def ticks_delta_to_wheel_speeds(
    delta_ticks: Sequence[float],
    dt: float,
    ticks_per_rev: float,
) -> Tuple[float, float, float, float]:
    """Convert 4-wheel encoder tick deltas over `dt` seconds into angular speeds (rad/s)."""
    if len(delta_ticks) != 4:
        raise ValueError(f'Expected 4 wheel tick deltas, got {len(delta_ticks)}')
    if dt <= 0.0:
        raise ValueError('dt must be positive')
    rad_per_tick = (2.0 * math.pi) / ticks_per_rev
    return (
        float(delta_ticks[0]) * rad_per_tick / dt,
        float(delta_ticks[1]) * rad_per_tick / dt,
        float(delta_ticks[2]) * rad_per_tick / dt,
        float(delta_ticks[3]) * rad_per_tick / dt,
    )


# ---------------------------------------------------------------------------
# IMU + Wheel Encoder Sensor Fusion Odometry Estimator
# ---------------------------------------------------------------------------

@dataclass
class OdometryState:
    """Current fused pose, attitude, and body-frame twist."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    wz_encoder: float = 0.0
    wz_imu: float = 0.0
    wheel_speeds_rad_s: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    imu_active: bool = False
    encoder_active: bool = False
    temperature_c: float = 25.0
    fusion_source: str = 'idle'


class ImuEncoderOdometryEstimator:
    """
    Pure-Python odometry estimator fusing MPU-6050 IMU and 4-wheel mecanum encoders.

    - Linear velocity `(vx, vy)` comes from wheel encoders via mecanum forward kinematics.
    - Angular velocity `wz` comes from bias-calibrated MPU-6050 gyro `gz` when fresh,
      falling back to encoder `wz` when IMU data is absent or stale.
    - Roll & pitch combine gyro integration with accelerometer gravity alignment via a
      complementary filter.
    - Pose `(x, y, yaw)` is integrated using midpoint (trapezoidal) heading propagation.
    """

    def __init__(
        self,
        encoder_config: Optional[EncoderConfig] = None,
        initial_pose: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0),
        imu_timeout_s: float = 0.25,
        encoder_timeout_s: float = 0.25,
        complementary_alpha: float = 0.98,
        max_dt_s: float = 0.25,
        calibration_samples: int = 0,
    ) -> None:
        self.encoder_config = encoder_config or EncoderConfig()
        self.imu_timeout_s = float(imu_timeout_s)
        self.encoder_timeout_s = float(encoder_timeout_s)
        self.complementary_alpha = max(0.0, min(1.0, float(complementary_alpha)))
        self.max_dt_s = float(max_dt_s)

        self.bias = MPU6050Bias()
        self._target_cal_samples = max(0, int(calibration_samples))
        self._cal_buffer: List[MPU6050Sample] = []
        self._calibrated = (self._target_cal_samples == 0)

        ix, iy, iz, iyaw = initial_pose
        self.state = OdometryState(
            x=float(ix),
            y=float(iy),
            z=float(iz),
            yaw=wrap_angle(float(iyaw)),
        )

        self._last_imu_t: Optional[float] = None
        self._last_enc_t: Optional[float] = None
        self._last_step_t: Optional[float] = None
        self._prev_ticks: Optional[Tuple[int, int, int, int]] = None
        self._prev_positions_rad: Optional[Tuple[float, float, float, float]] = None

        self._latest_imu: Optional[MPU6050Sample] = None
        self._latest_wheel_speeds: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
        self._latest_enc_twist: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    @property
    def is_calibrated(self) -> bool:
        return self._calibrated

    def reset(self, initial_pose: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)) -> None:
        ix, iy, iz, iyaw = initial_pose
        self.state = OdometryState(
            x=float(ix),
            y=float(iy),
            z=float(iz),
            yaw=wrap_angle(float(iyaw)),
        )
        self._last_imu_t = None
        self._last_enc_t = None
        self._last_step_t = None
        self._prev_ticks = None
        self._prev_positions_rad = None
        self._latest_imu = None
        self._latest_wheel_speeds = (0.0, 0.0, 0.0, 0.0)
        self._latest_enc_twist = (0.0, 0.0, 0.0)

    def set_bias(self, bias: MPU6050Bias) -> None:
        self.bias = bias
        self._calibrated = True
        self._cal_buffer.clear()

    def update_imu(self, sample: MPU6050Sample) -> None:
        """Ingest an MPU-6050 IMU measurement, calibrate if requested, and update roll/pitch."""
        if not self._calibrated:
            self._cal_buffer.append(sample)
            self._last_imu_t = sample.timestamp_s
            self.state.temperature_c = sample.temperature_c
            if len(self._cal_buffer) >= self._target_cal_samples:
                self.bias = calibrate_mpu6050_bias(self._cal_buffer)
                self._calibrated = True
                self._cal_buffer.clear()
            return

        ax = sample.ax - self.bias.ax_bias
        ay = sample.ay - self.bias.ay_bias
        az = sample.az - self.bias.az_bias
        gx = sample.gx - self.bias.gx_bias
        gy = sample.gy - self.bias.gy_bias
        gz = sample.gz - self.bias.gz_bias

        corrected = MPU6050Sample(
            timestamp_s=sample.timestamp_s,
            ax=ax,
            ay=ay,
            az=az,
            gx=gx,
            gy=gy,
            gz=gz,
            temperature_c=sample.temperature_c,
        )

        if self._last_imu_t is not None:
            dt = sample.timestamp_s - self._last_imu_t
            if 0.0 < dt <= self.max_dt_s:
                roll_gyro = self.state.roll + gx * dt
                pitch_gyro = self.state.pitch + gy * dt

                accel_mag = math.sqrt(ax * ax + ay * ay + az * az)
                if 0.75 * STANDARD_GRAVITY <= accel_mag <= 1.25 * STANDARD_GRAVITY:
                    roll_acc = math.atan2(ay, az)
                    pitch_acc = math.atan2(-ax, math.sqrt(ay * ay + az * az))
                    a = self.complementary_alpha
                    self.state.roll = wrap_angle(a * roll_gyro + (1.0 - a) * roll_acc)
                    self.state.pitch = wrap_angle(a * pitch_gyro + (1.0 - a) * pitch_acc)
                else:
                    self.state.roll = wrap_angle(roll_gyro)
                    self.state.pitch = wrap_angle(pitch_gyro)

        self._latest_imu = corrected
        self._last_imu_t = sample.timestamp_s
        self.state.wz_imu = gz
        self.state.temperature_c = sample.temperature_c

    def update_encoders_from_speeds(
        self,
        wheel_speeds_rad_s: Sequence[float],
        timestamp_s: float,
    ) -> None:
        """Ingest measured 4-wheel angular speeds [FL, FR, RL, RR] in rad/s."""
        if len(wheel_speeds_rad_s) != 4:
            raise ValueError(f'Expected 4 wheel speeds, got {len(wheel_speeds_rad_s)}')

        speeds = (
            float(wheel_speeds_rad_s[0]),
            float(wheel_speeds_rad_s[1]),
            float(wheel_speeds_rad_s[2]),
            float(wheel_speeds_rad_s[3]),
        )
        cfg = self.encoder_config
        vx, vy, wz = mecanum_forward_kinematics(
            *speeds,
            wheel_radius=cfg.wheel_radius,
            half_length=cfg.half_length,
            half_width=cfg.half_width,
            wheel_signs=cfg.wheel_signs,
        )
        scale = cfg.odom_linear_scale
        self._latest_wheel_speeds = speeds
        self._latest_enc_twist = (vx * scale, vy * scale, wz * scale)
        self._last_enc_t = float(timestamp_s)
        self.state.wheel_speeds_rad_s = speeds
        self.state.vx, self.state.vy, self.state.wz_encoder = self._latest_enc_twist

    def update_encoders_from_ticks(
        self,
        ticks: Sequence[int],
        timestamp_s: float,
    ) -> None:
        """Ingest cumulative 4-wheel encoder tick counts [FL, FR, RL, RR]."""
        if len(ticks) != 4:
            raise ValueError(f'Expected 4 tick counts, got {len(ticks)}')
        cur = (int(ticks[0]), int(ticks[1]), int(ticks[2]), int(ticks[3]))
        ts = float(timestamp_s)

        if self._prev_ticks is not None and self._last_enc_t is not None:
            dt = ts - self._last_enc_t
            if 0.0 < dt <= self.max_dt_s:
                deltas = [cur[i] - self._prev_ticks[i] for i in range(4)]
                speeds = ticks_delta_to_wheel_speeds(
                    deltas, dt, self.encoder_config.ticks_per_rev
                )
                self.update_encoders_from_speeds(speeds, ts)
                self._prev_ticks = cur
                return

        self._prev_ticks = cur
        self._last_enc_t = ts

    def update_encoders_from_positions(
        self,
        positions_rad: Sequence[float],
        timestamp_s: float,
    ) -> None:
        """Ingest cumulative 4-wheel joint angles [FL, FR, RL, RR] in radians."""
        if len(positions_rad) != 4:
            raise ValueError(f'Expected 4 wheel positions, got {len(positions_rad)}')
        cur = (
            float(positions_rad[0]),
            float(positions_rad[1]),
            float(positions_rad[2]),
            float(positions_rad[3]),
        )
        ts = float(timestamp_s)

        if self._prev_positions_rad is not None and self._last_enc_t is not None:
            dt = ts - self._last_enc_t
            if 0.0 < dt <= self.max_dt_s:
                speeds = tuple((cur[i] - self._prev_positions_rad[i]) / dt for i in range(4))
                self.update_encoders_from_speeds(speeds, ts)
                self._prev_positions_rad = cur
                return

        self._prev_positions_rad = cur
        self._last_enc_t = ts

    def step(self, timestamp_s: float) -> OdometryState:
        """Propagate 2D odometry pose `(x, y, yaw)` up to `timestamp_s` using fused IMU + encoder twist."""
        ts = float(timestamp_s)
        imu_fresh = (
            self._calibrated
            and self._latest_imu is not None
            and self._last_imu_t is not None
            and (ts - self._last_imu_t) <= self.imu_timeout_s
        )
        enc_fresh = (
            self._last_enc_t is not None
            and (ts - self._last_enc_t) <= self.encoder_timeout_s
        )

        vx, vy, wz_enc = self._latest_enc_twist if enc_fresh else (0.0, 0.0, 0.0)
        wz_imu = self._latest_imu.gz if (imu_fresh and self._latest_imu is not None) else 0.0
        wz = wz_imu if imu_fresh else wz_enc

        if self._last_step_t is not None:
            dt = ts - self._last_step_t
            if 0.0 < dt <= self.max_dt_s:
                yaw_mid = self.state.yaw + 0.5 * wz * dt
                cos_y = math.cos(yaw_mid)
                sin_y = math.sin(yaw_mid)
                self.state.x += (vx * cos_y - vy * sin_y) * dt
                self.state.y += (vx * sin_y + vy * cos_y) * dt
                self.state.yaw = wrap_angle(self.state.yaw + wz * dt)

        self._last_step_t = ts
        self.state.vx = vx
        self.state.vy = vy
        self.state.wz = wz
        self.state.wz_encoder = wz_enc
        self.state.wz_imu = wz_imu
        self.state.imu_active = imu_fresh
        self.state.encoder_active = enc_fresh
        if imu_fresh and enc_fresh:
            self.state.fusion_source = 'imu+encoder'
        elif enc_fresh:
            self.state.fusion_source = 'encoder_only'
        elif imu_fresh:
            self.state.fusion_source = 'imu_only'
        else:
            self.state.fusion_source = 'idle'
        return self.state


# ---------------------------------------------------------------------------
# ROS 2 Odometry Node
# ---------------------------------------------------------------------------

class OdometryNode(Node):
    """ROS 2 node fetching MPU-6050 IMU and wheel encoder data to publish `/odom` and TF."""

    def __init__(self) -> None:
        if not ROS2_AVAILABLE:
            raise RuntimeError('rclpy is required to instantiate OdometryNode')
        super().__init__('odometry')

        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_imu', True)

        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_z', 0.0)
        self.declare_parameter('initial_yaw', 0.0)

        # Sensor sources
        self.declare_parameter('imu_source', 'topic')       # 'topic' | 'i2c'
        self.declare_parameter('encoder_source', 'auto')    # 'auto' | 'joint_states' | 'wheel_speeds' | 'wheel_ticks'
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('wheel_speeds_topic', '/br/wheel_speeds')
        self.declare_parameter('wheel_ticks_topic', '/br/wheel_ticks')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter(
            'joint_names',
            ['wheel_fl_joint', 'wheel_fr_joint', 'wheel_rl_joint', 'wheel_rr_joint'],
        )

        # MPU-6050 I2C & calibration parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', MPU6050_I2C_ADDR_LOW)
        self.declare_parameter('gyro_fs_sel', 1)            # 1 -> +-500 deg/s (65.5 LSB/(deg/s))
        self.declare_parameter('accel_afs_sel', 0)          # 0 -> +-2 g (16384 LSB/g)
        self.declare_parameter('dlpf_cfg', 3)               # 3 -> 42 Hz gyro / 44 Hz accel
        self.declare_parameter('imu_sample_rate_hz', 100.0)
        self.declare_parameter('imu_axis_signs', [1.0, 1.0, 1.0])
        self.declare_parameter('calibrate_on_startup', False)
        self.declare_parameter('calibration_samples', 100)

        # Encoder & mecanum chassis geometry parameters
        self.declare_parameter('wheel_radius', 0.075)
        self.declare_parameter('half_length', 0.25)
        self.declare_parameter('half_width', 0.25)
        self.declare_parameter('wheel_signs', [1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('ticks_per_rev', 4096.0)
        self.declare_parameter('odom_linear_scale', 1.0)

        # Sensor fusion parameters
        self.declare_parameter('imu_timeout_s', 0.25)
        self.declare_parameter('encoder_timeout_s', 0.25)
        self.declare_parameter('complementary_alpha', 0.98)

        wheel_signs_raw = [float(v) for v in self.get_parameter('wheel_signs').value]
        enc_cfg = EncoderConfig(
            wheel_radius=float(self.get_parameter('wheel_radius').value),
            half_length=float(self.get_parameter('half_length').value),
            half_width=float(self.get_parameter('half_width').value),
            wheel_signs=(wheel_signs_raw[0], wheel_signs_raw[1], wheel_signs_raw[2], wheel_signs_raw[3]),
            ticks_per_rev=float(self.get_parameter('ticks_per_rev').value),
            odom_linear_scale=float(self.get_parameter('odom_linear_scale').value),
        )

        cal_count = (
            int(self.get_parameter('calibration_samples').value)
            if bool(self.get_parameter('calibrate_on_startup').value)
            else 0
        )
        initial_pose = (
            float(self.get_parameter('initial_x').value),
            float(self.get_parameter('initial_y').value),
            float(self.get_parameter('initial_z').value),
            float(self.get_parameter('initial_yaw').value),
        )
        self.estimator = ImuEncoderOdometryEstimator(
            encoder_config=enc_cfg,
            initial_pose=initial_pose,
            imu_timeout_s=float(self.get_parameter('imu_timeout_s').value),
            encoder_timeout_s=float(self.get_parameter('encoder_timeout_s').value),
            complementary_alpha=float(self.get_parameter('complementary_alpha').value),
            calibration_samples=cal_count,
        )

        self._imu_source = str(self.get_parameter('imu_source').value).strip().lower()
        self._encoder_source = str(self.get_parameter('encoder_source').value).strip().lower()
        self._joint_names = [str(n) for n in self.get_parameter('joint_names').value]

        self._i2c_reader: Optional[MPU6050I2CReader] = None
        self.imu_pub = None

        if self._imu_source == 'i2c':
            signs = [float(v) for v in self.get_parameter('imu_axis_signs').value]
            mpu_cfg = MPU6050Config(
                i2c_bus=int(self.get_parameter('i2c_bus').value),
                i2c_address=int(self.get_parameter('i2c_address').value),
                gyro_fs_sel=int(self.get_parameter('gyro_fs_sel').value),
                accel_afs_sel=int(self.get_parameter('accel_afs_sel').value),
                dlpf_cfg=int(self.get_parameter('dlpf_cfg').value),
                sample_rate_hz=float(self.get_parameter('imu_sample_rate_hz').value),
                axis_signs=(signs[0], signs[1], signs[2]),
            )
            self._i2c_reader = MPU6050I2CReader(mpu_cfg)
            who = self._i2c_reader.initialize()
            self.get_logger().info(
                f'Initialized MPU-6050 on I2C bus {mpu_cfg.i2c_bus} addr 0x{mpu_cfg.i2c_address:02X} '
                f'(WHO_AM_I=0x{who:02X})'
            )
            if bool(self.get_parameter('publish_imu').value):
                self.imu_pub = self.create_publisher(Imu, str(self.get_parameter('imu_topic').value), 50)
            imu_period = 1.0 / max(1.0, mpu_cfg.sample_rate_hz)
            self.create_timer(imu_period, self._poll_mpu6050_i2c)
        else:
            self.create_subscription(
                Imu,
                str(self.get_parameter('imu_topic').value),
                self._imu_cb,
                50,
            )

        if self._encoder_source in ('auto', 'joint_states'):
            self.create_subscription(
                JointState,
                str(self.get_parameter('joint_states_topic').value),
                self._joint_states_cb,
                20,
            )
        if self._encoder_source in ('auto', 'wheel_speeds'):
            self.create_subscription(
                Float32MultiArray,
                str(self.get_parameter('wheel_speeds_topic').value),
                self._wheel_speeds_cb,
                20,
            )
        if self._encoder_source in ('auto', 'wheel_ticks'):
            self.create_subscription(
                Int64MultiArray,
                str(self.get_parameter('wheel_ticks_topic').value),
                self._wheel_ticks_cb,
                20,
            )

        self.odom_pub = self.create_publisher(
            Odometry, str(self.get_parameter('odom_topic').value), 20
        )
        self.status_pub = self.create_publisher(String, '/br/odometry_status', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self.create_timer(1.0 / rate_hz, self._publish_odometry)
        self.get_logger().info(
            f'OdometryNode ready (imu_source={self._imu_source}, encoder_source={self._encoder_source}, '
            f'rate={rate_hz:.1f} Hz)'
        )

    def _now_sec(self, stamp=None) -> float:
        if stamp is not None and (stamp.sec != 0 or stamp.nanosec != 0):
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9
        return self.get_clock().now().nanoseconds * 1e-9

    def _poll_mpu6050_i2c(self) -> None:
        if self._i2c_reader is None:
            return
        try:
            now_msg = self.get_clock().now().to_msg()
            now_s = float(now_msg.sec) + float(now_msg.nanosec) * 1e-9
            sample = self._i2c_reader.read_sample(timestamp_s=now_s)
            self.estimator.update_imu(sample)

            if self.imu_pub is not None:
                imu_msg = Imu()
                imu_msg.header.stamp = now_msg
                imu_msg.header.frame_id = str(self.get_parameter('imu_frame').value)
                qx, qy, qz, qw = euler_to_quaternion(
                    self.estimator.state.roll,
                    self.estimator.state.pitch,
                    self.estimator.state.yaw,
                )
                imu_msg.orientation.x = qx
                imu_msg.orientation.y = qy
                imu_msg.orientation.z = qz
                imu_msg.orientation.w = qw
                imu_msg.angular_velocity.x = sample.gx - self.estimator.bias.gx_bias
                imu_msg.angular_velocity.y = sample.gy - self.estimator.bias.gy_bias
                imu_msg.angular_velocity.z = sample.gz - self.estimator.bias.gz_bias
                imu_msg.linear_acceleration.x = sample.ax - self.estimator.bias.ax_bias
                imu_msg.linear_acceleration.y = sample.ay - self.estimator.bias.ay_bias
                imu_msg.linear_acceleration.z = sample.az - self.estimator.bias.az_bias
                self.imu_pub.publish(imu_msg)
        except OSError as exc:
            self.get_logger().warning(f'MPU-6050 I2C read failed: {exc}')

    def _imu_cb(self, msg: Imu) -> None:
        sample = MPU6050Sample(
            timestamp_s=self._now_sec(msg.header.stamp),
            ax=float(msg.linear_acceleration.x),
            ay=float(msg.linear_acceleration.y),
            az=float(msg.linear_acceleration.z),
            gx=float(msg.angular_velocity.x),
            gy=float(msg.angular_velocity.y),
            gz=float(msg.angular_velocity.z),
        )
        self.estimator.update_imu(sample)

    def _joint_states_cb(self, msg: JointState) -> None:
        name_to_idx = {name: i for i, name in enumerate(msg.name)}
        if not all(name in name_to_idx for name in self._joint_names):
            return
        ts = self._now_sec(msg.header.stamp)
        indices = [name_to_idx[name] for name in self._joint_names]

        if len(msg.velocity) > max(indices):
            speeds = [float(msg.velocity[i]) for i in indices]
            self.estimator.update_encoders_from_speeds(speeds, ts)
        elif len(msg.position) > max(indices):
            positions = [float(msg.position[i]) for i in indices]
            self.estimator.update_encoders_from_positions(positions, ts)

    def _wheel_speeds_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 4:
            return
        self.estimator.update_encoders_from_speeds(msg.data[:4], self._now_sec())

    def _wheel_ticks_cb(self, msg: Int64MultiArray) -> None:
        if len(msg.data) < 4:
            return
        self.estimator.update_encoders_from_ticks(msg.data[:4], self._now_sec())

    def _publish_odometry(self) -> None:
        now = self.get_clock().now()
        stamp = now.to_msg()
        now_s = now.nanoseconds * 1e-9
        st = self.estimator.step(now_s)

        odom_frame = str(self.get_parameter('odom_frame').value)
        base_frame = str(self.get_parameter('base_frame').value)
        qx, qy, qz, qw = euler_to_quaternion(st.roll, st.pitch, st.yaw)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = odom_frame
        odom_msg.child_frame_id = base_frame
        odom_msg.pose.pose.position.x = st.x
        odom_msg.pose.pose.position.y = st.y
        odom_msg.pose.pose.position.z = st.z
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.pose.covariance[0] = 0.01
        odom_msg.pose.covariance[7] = 0.01
        odom_msg.pose.covariance[14] = 0.02
        odom_msg.pose.covariance[21] = 0.01
        odom_msg.pose.covariance[28] = 0.01
        odom_msg.pose.covariance[35] = 0.005 if st.imu_active else 0.03

        odom_msg.twist.twist.linear.x = st.vx
        odom_msg.twist.twist.linear.y = st.vy
        odom_msg.twist.twist.angular.z = st.wz
        odom_msg.twist.covariance[0] = 0.01
        odom_msg.twist.covariance[7] = 0.01
        odom_msg.twist.covariance[35] = 0.002 if st.imu_active else 0.02
        self.odom_pub.publish(odom_msg)

        if bool(self.get_parameter('publish_tf').value):
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = odom_frame
            tf_msg.child_frame_id = base_frame
            tf_msg.transform.translation.x = st.x
            tf_msg.transform.translation.y = st.y
            tf_msg.transform.translation.z = st.z
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        status_payload = {
            'fusion_source': st.fusion_source,
            'imu_active': st.imu_active,
            'encoder_active': st.encoder_active,
            'calibrated': self.estimator.is_calibrated,
            'temperature_c': round(st.temperature_c, 2),
            'pose': {
                'x': round(st.x, 4),
                'y': round(st.y, 4),
                'z': round(st.z, 4),
                'roll': round(st.roll, 4),
                'pitch': round(st.pitch, 4),
                'yaw': round(st.yaw, 4),
            },
            'twist': {
                'vx': round(st.vx, 4),
                'vy': round(st.vy, 4),
                'wz': round(st.wz, 4),
                'wz_imu': round(st.wz_imu, 4),
                'wz_encoder': round(st.wz_encoder, 4),
            },
        }
        self.status_pub.publish(String(data=json.dumps(status_payload)))

    def destroy_node(self) -> bool:
        if self._i2c_reader is not None:
            self._i2c_reader.close()
        return super().destroy_node()


def main(args=None) -> None:
    if not ROS2_AVAILABLE:
        raise RuntimeError('rclpy is not available in this Python environment.')
    rclpy.init(args=args)
    node = OdometryNode()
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
