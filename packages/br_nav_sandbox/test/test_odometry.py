"""Unit tests for MPU-6050 IMU parsing, wheel encoder kinematics, and IMU+encoder odometry fusion."""

import math
import struct
import sys
import unittest
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from br_nav_sandbox.odometry import (
    DEG_TO_RAD,
    MPU6050Config,
    MPU6050I2CReader,
    MPU6050Sample,
    MPU6050_REG_ACCEL_CONFIG,
    MPU6050_REG_ACCEL_XOUT_H,
    MPU6050_REG_CONFIG,
    MPU6050_REG_GYRO_CONFIG,
    MPU6050_REG_PWR_MGMT_1,
    MPU6050_REG_SMPLRT_DIV,
    MPU6050_REG_WHO_AM_I,
    STANDARD_GRAVITY,
    EncoderConfig,
    ImuEncoderOdometryEstimator,
    calibrate_mpu6050_bias,
    mecanum_forward_kinematics,
    parse_mpu6050_raw_block,
    ticks_delta_to_wheel_speeds,
)


class _MockSMBus:
    def __init__(self, who_am_i: int = 0x68, block: bytes = b'\x00' * 14) -> None:
        self.who_am_i = who_am_i
        self.block = block
        self.writes = []

    def read_byte_data(self, addr: int, reg: int) -> int:
        if reg == MPU6050_REG_WHO_AM_I:
            return self.who_am_i
        return 0

    def write_byte_data(self, addr: int, reg: int, val: int) -> None:
        self.writes.append((addr, reg, val))

    def read_i2c_block_data(self, addr: int, reg: int, length: int):
        assert reg == MPU6050_REG_ACCEL_XOUT_H
        assert length == 14
        return list(self.block)


class TestMPU6050AndOdometry(unittest.TestCase):
    def test_parse_mpu6050_raw_block_scales_and_temperature(self) -> None:
        cfg = MPU6050Config(gyro_fs_sel=1, accel_afs_sel=0, dlpf_cfg=3, sample_rate_hz=100.0)
        # ax = +1g (16384), ay = 0, az = -0.5g (-8192), temp = 25.0 C -> raw = round((25 - 36.53)*340) = -3920
        # gx = +65.5 -> +1 deg/s, gy = -131 -> -2 deg/s, gz = +655 -> +10 deg/s
        raw_temp = -3920
        raw_bytes = struct.pack('>hhhhhhh', 16384, 0, -8192, raw_temp, 655, -131, 6550)
        sample = parse_mpu6050_raw_block(raw_bytes, cfg, timestamp_s=1.25)

        self.assertAlmostEqual(sample.timestamp_s, 1.25, places=9)
        self.assertAlmostEqual(sample.ax, STANDARD_GRAVITY, places=5)
        self.assertAlmostEqual(sample.ay, 0.0, places=9)
        self.assertAlmostEqual(sample.az, -0.5 * STANDARD_GRAVITY, places=5)
        self.assertAlmostEqual(sample.gx, 10.0 * DEG_TO_RAD, places=5)
        self.assertAlmostEqual(sample.gy, -2.0 * DEG_TO_RAD, places=5)
        self.assertAlmostEqual(sample.gz, 100.0 * DEG_TO_RAD, places=4)
        expected_temp = (raw_temp / 340.0) + 36.53
        self.assertAlmostEqual(sample.temperature_c, expected_temp, places=5)

    def test_i2c_reader_initializes_registers_and_reads_sample(self) -> None:
        cfg = MPU6050Config(i2c_address=0x68, gyro_fs_sel=2, accel_afs_sel=1, dlpf_cfg=2, sample_rate_hz=200.0)
        raw_block = struct.pack('>hhhhhhh', 0, 0, 8192, 0, 0, 0, 328)
        bus = _MockSMBus(who_am_i=0x68, block=raw_block)
        reader = MPU6050I2CReader(cfg, bus_instance=bus)

        who = reader.initialize()
        self.assertEqual(who, 0x68)
        self.assertIn((0x68, MPU6050_REG_PWR_MGMT_1, 0x01), bus.writes)
        self.assertIn((0x68, MPU6050_REG_SMPLRT_DIV, 4), bus.writes)
        self.assertIn((0x68, MPU6050_REG_CONFIG, 2), bus.writes)
        self.assertIn((0x68, MPU6050_REG_GYRO_CONFIG, 2 << 3), bus.writes)
        self.assertIn((0x68, MPU6050_REG_ACCEL_CONFIG, 1 << 3), bus.writes)

        sample = reader.read_sample(timestamp_s=2.0)
        self.assertAlmostEqual(sample.az, STANDARD_GRAVITY, places=5)
        self.assertAlmostEqual(sample.gz, 10.0 * DEG_TO_RAD, places=4)

    def test_bias_calibration_and_encoder_ticks(self) -> None:
        samples = [
            MPU6050Sample(t * 0.01, 0.05, -0.04, STANDARD_GRAVITY + 0.1, 0.01, -0.02, 0.03)
            for t in range(10)
        ]
        bias = calibrate_mpu6050_bias(samples)
        self.assertAlmostEqual(bias.gx_bias, 0.01, places=9)
        self.assertAlmostEqual(bias.gy_bias, -0.02, places=9)
        self.assertAlmostEqual(bias.gz_bias, 0.03, places=9)
        self.assertAlmostEqual(bias.ax_bias, 0.05, places=9)
        self.assertAlmostEqual(bias.ay_bias, -0.04, places=9)
        self.assertAlmostEqual(bias.az_bias, 0.1, places=9)

        speeds = ticks_delta_to_wheel_speeds([1024, 1024, 1024, 1024], dt=0.5, ticks_per_rev=4096.0)
        for w in speeds:
            self.assertAlmostEqual(w, math.pi, places=6)

        vx, vy, wz = mecanum_forward_kinematics(*speeds, wheel_radius=0.075, half_length=0.25, half_width=0.25)
        self.assertAlmostEqual(vx, 0.075 * math.pi, places=6)
        self.assertAlmostEqual(vy, 0.0, places=9)
        self.assertAlmostEqual(wz, 0.0, places=9)

    def test_imu_encoder_fusion_and_fallback(self) -> None:
        enc_cfg = EncoderConfig(wheel_radius=0.075, half_length=0.25, half_width=0.25, ticks_per_rev=4096.0)
        est = ImuEncoderOdometryEstimator(
            encoder_config=enc_cfg,
            initial_pose=(0.0, 0.0, 0.0, 0.0),
            imu_timeout_s=0.2,
            encoder_timeout_s=0.2,
            calibration_samples=5,
        )

        # Feed 5 stationary samples with a +0.05 rad/s gyro Z bias
        for i in range(5):
            est.update_imu(MPU6050Sample(i * 0.02, 0.0, 0.0, STANDARD_GRAVITY, 0.0, 0.0, 0.05))
        self.assertTrue(est.is_calibrated)

        # Drive forward at 10 rad/s on all wheels (vx = 0.75 m/s) while rotating at true wz = +0.5 rad/s
        # reported by IMU (0.5 + 0.05 bias = 0.55 rad/s). Encoders also slip asymmetrically.
        ticks = [0, 0, 0, 0]
        est.update_encoders_from_ticks(ticks, timestamp_s=0.10)
        est.step(0.10)

        # 10 steps of 0.02s -> total dt = 0.20s; true yaw should advance ~ +0.10 rad
        w_true_fwd = 10.0
        ticks_per_step = int(round((w_true_fwd * 0.02 / (2.0 * math.pi)) * 4096.0))
        for k in range(1, 11):
            t = 0.10 + k * 0.02
            ticks = [ticks[i] + ticks_per_step for i in range(4)]
            est.update_encoders_from_ticks(ticks, timestamp_s=t)
            est.update_imu(MPU6050Sample(t, 0.0, 0.0, STANDARD_GRAVITY, 0.0, 0.0, 0.50 + 0.05))
            st = est.step(t)

        self.assertEqual(st.fusion_source, 'imu+encoder')
        self.assertAlmostEqual(st.yaw, 0.10, places=3)
        self.assertAlmostEqual(st.wz, 0.50, places=5)
        self.assertGreater(st.x, 0.14)
        self.assertGreater(st.y, 0.005)

        # After IMU goes stale (> 0.2s), estimator should fall back to encoder-only
        est.update_encoders_from_speeds((8.0, 8.0, 8.0, 8.0), timestamp_s=0.60)
        st_fallback = est.step(0.60)
        self.assertEqual(st_fallback.fusion_source, 'encoder_only')
        self.assertFalse(st_fallback.imu_active)
        self.assertAlmostEqual(st_fallback.vx, 0.60, places=6)

    def test_complementary_filter_tracks_ramp_pitch(self) -> None:
        est = ImuEncoderOdometryEstimator(complementary_alpha=0.90)
        ramp_pitch_rad = math.radians(10.0)
        # Nose-up pitch by +theta tilts gravity into -ax and +az in robot body frame
        ax = -STANDARD_GRAVITY * math.sin(ramp_pitch_rad)
        az = STANDARD_GRAVITY * math.cos(ramp_pitch_rad)
        for i in range(40):
            est.update_imu(MPU6050Sample(i * 0.02, ax, 0.0, az, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(est.state.pitch, ramp_pitch_rad, places=2)


if __name__ == '__main__':
    unittest.main()
