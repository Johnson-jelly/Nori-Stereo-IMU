#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Real-time stereo + raw IMU + diagnostic attitude monitor for the DECXIN/Nori
stereo+IMU camera.

NO DATA IS WRITTEN TO DISK.

This program builds on the already validated SDK wrapper / embedded-IMU decoder
in ``nori_stereo_imu_test_v2.py`` and displays:
  * cam0 and cam1 live images side-by-side
  * raw acceleration and gyroscope values
  * rolling Acc XYZ and Gyro XYZ plots
  * a diagnostic IMU attitude estimate (Roll / Pitch / relative Yaw)
  * a live 3-D body-axis visualization
  * frame-index continuity and measured Camera / IMU rates

IMPORTANT LIMITATIONS
---------------------
1. The displayed attitude is an IMU attitude sanity-check tool, NOT a full VIO
   pose estimator.
2. Roll/Pitch are gravity-referenced using accelerometer correction.
3. Yaw is gyro-integrated only. With no trusted magnetometer/vision yaw update,
   yaw is relative and WILL drift over time.
4. The displayed orientation is the IMU orientation. It is not rigorously the
   camera orientation until the Camera<->IMU rotational extrinsic is calibrated.
5. Position is intentionally NOT estimated here. IMU-only double integration is
   not a reliable camera-position estimator.

Recommended settings for the currently verified camera:
  mode 1             : MJPG 2720x960 @ 30 fps
  metadata width     : 160 px
  one-view width     : 1280 px
  embedded IMU       : LSM6DSV, ~304 Hz on the tested unit

The attitude estimator is deliberately simple and transparent:
  * estimate gyro bias during an initial stationary interval
  * integrate gyro using a unit quaternion
  * correct Roll/Pitch slowly toward the gravity direction from acceleration
  * leave Yaw unconstrained (relative / drifting)

This is appropriate for hardware/axis/sign/scale validation. It should NOT
replace the final Stereo+IMU MSCKF/VIO estimator.

Usage
-----
  python nori_live_preview_pose_v5.py

  # Explicit current-camera settings
  python nori_live_preview_pose_v5.py --mode-index 1 --sensor-width 1280

  # Run for 60 s
  python nori_live_preview_pose_v5.py --duration 60

Controls
--------
  q / ESC : quit
  r       : clear rolling plots/rate windows (attitude is preserved)
  b       : restart stationary gyro-bias calibration
  z       : zero the displayed yaw at the current heading
  p       : pause/unpause GUI refresh; acquisition/IMU processing continues

At startup, keep the camera stationary for the requested bias-calibration time
(default 2 s). The GUI shows calibration progress.
"""
from __future__ import annotations

import argparse
import math
import statistics
import sys
import time
from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional, Sequence, Tuple

import cv2
import numpy as np

try:
    import nori_stereo_imu_test as core
except ImportError as exc:
    raise SystemExit(
        "Cannot import nori_stereo_imu_test_v2.py.\n"
        "Put nori_live_preview_pose_v5.py in the same directory as "
        "nori_stereo_imu_test_v2.py."
    ) from exc


# -----------------------------------------------------------------------------
# Constants / display helpers
# -----------------------------------------------------------------------------

FONT = cv2.FONT_HERSHEY_SIMPLEX
G0 = 9.80665


def fmt_rate(x: Optional[float]) -> str:
    return "n/a" if x is None else f"{x:.2f} Hz"


def median_rate_us(times_us: Sequence[int]) -> Optional[float]:
    if len(times_us) < 2:
        return None
    dts = [b - a for a, b in zip(times_us[:-1], times_us[1:]) if b > a]
    if not dts:
        return None
    med = statistics.median(dts)
    return 1e6 / med if med > 0 else None


def median_rate_ns(times_ns: Sequence[int]) -> Optional[float]:
    if len(times_ns) < 2:
        return None
    dts = [b - a for a, b in zip(times_ns[:-1], times_ns[1:]) if b > a]
    if not dts:
        return None
    med = statistics.median(dts)
    return 1e9 / med if med > 0 else None


def resize_to_height(img: np.ndarray, height: int) -> np.ndarray:
    h, w = img.shape[:2]
    if h == height:
        return img
    scale = height / float(h)
    return cv2.resize(
        img,
        (max(1, int(round(w * scale))), height),
        interpolation=cv2.INTER_AREA,
    )


def put_text(
    img: np.ndarray,
    text: str,
    xy: Tuple[int, int],
    scale: float = 0.55,
    thickness: int = 1,
    color=(230, 230, 230),
) -> None:
    cv2.putText(img, text, xy, FONT, scale, color, thickness, cv2.LINE_AA)


def draw_series(
    panel: np.ndarray,
    rect: Tuple[int, int, int, int],
    history: Sequence[Tuple[float, float, float]],
    y_limit: float,
    title: str,
    units: str,
) -> None:
    x0, y0, w, h = rect
    cv2.rectangle(panel, (x0, y0), (x0 + w, y0 + h), (70, 70, 70), 1)
    put_text(panel, f"{title} [{units}]  +/-{y_limit:g}", (x0 + 8, y0 + 19), 0.44)
    mid = y0 + h // 2
    cv2.line(panel, (x0, mid), (x0 + w, mid), (55, 55, 55), 1)

    if len(history) < 2 or y_limit <= 0:
        return

    arr = np.asarray(history, dtype=np.float32)
    n = len(arr)
    xs = np.linspace(x0 + 2, x0 + w - 2, n).astype(np.int32)

    # BGR display colors only; they never modify acquired data.
    colors = [(80, 100, 255), (90, 230, 90), (255, 180, 60)]
    labels = ["X", "Y", "Z"]
    for axis in range(3):
        vals = np.clip(arr[:, axis], -y_limit, y_limit)
        ys = (mid - vals * ((h - 30) / (2.0 * y_limit))).astype(np.int32)
        pts = np.column_stack((xs, ys)).reshape(-1, 1, 2)
        cv2.polylines(panel, [pts], False, colors[axis], 1, cv2.LINE_AA)
        put_text(panel, labels[axis], (x0 + w - 72 + axis * 24, y0 + 19), 0.42, 1, colors[axis])


# -----------------------------------------------------------------------------
# Quaternion / attitude helpers
# Quaternion convention: q = [w, x, y, z], rotation body(IMU) -> world.
# -----------------------------------------------------------------------------


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def angle_error(target: float, current: float) -> float:
    return wrap_pi(target - current)


def quat_normalize(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    if n <= 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return q / n


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = [float(v) for v in a]
    bw, bx, by, bz = [float(v) for v in b]
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        dtype=np.float64,
    )


def quat_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return quat_normalize(
        np.array(
            [
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ],
            dtype=np.float64,
        )
    )


def quat_to_euler(q: np.ndarray) -> Tuple[float, float, float]:
    w, x, y, z = [float(v) for v in quat_normalize(q)]

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(clamp(sinp, -1.0, 1.0))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = [float(v) for v in quat_normalize(q)]
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def accel_to_roll_pitch(ax: float, ay: float, az: float) -> Tuple[float, float]:
    # Convention assumes a stationary accelerometer reports approximately +g
    # along the upward body axis. This matches the common diagnostic formula.
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
    return roll, pitch


def integrate_gyro(q: np.ndarray, wx: float, wy: float, wz: float, dt: float) -> np.ndarray:
    # q_dot = 0.5 * q (*) [0, omega_body]
    omega_q = np.array([0.0, wx, wy, wz], dtype=np.float64)
    q_dot = 0.5 * quat_mul(q, omega_q)
    return quat_normalize(q + q_dot * dt)


@dataclass
class BiasState:
    ready: bool = False
    progress: float = 0.0
    bias: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    accepted: int = 0


class GyroBiasCalibrator:
    """Require one continuous stationary interval and estimate robust gyro bias."""

    def __init__(
        self,
        duration_s: float,
        accel_tol_mps2: float,
        gyro_max_rads: float,
    ) -> None:
        self.duration_s = max(0.0, float(duration_s))
        self.accel_tol = max(0.0, float(accel_tol_mps2))
        self.gyro_max = max(0.0, float(gyro_max_rads))
        self.reset()

    def reset(self) -> None:
        self.start_us: Optional[int] = None
        self.samples: List[Tuple[float, float, float]] = []
        self.ready = self.duration_s <= 0.0
        self.bias = np.zeros(3, dtype=np.float64)
        self.progress = 1.0 if self.ready else 0.0

    def feed(
        self,
        t_us: int,
        ax: float,
        ay: float,
        az: float,
        gx: float,
        gy: float,
        gz: float,
    ) -> BiasState:
        if self.ready:
            return BiasState(True, 1.0, tuple(float(v) for v in self.bias), len(self.samples))

        anorm = math.sqrt(ax * ax + ay * ay + az * az)
        wnorm = math.sqrt(gx * gx + gy * gy + gz * gz)
        stationary = abs(anorm - G0) <= self.accel_tol and wnorm <= self.gyro_max

        if not stationary:
            # Require a continuous still interval; movement restarts calibration.
            self.start_us = None
            self.samples.clear()
            self.progress = 0.0
            return BiasState(False, 0.0, (0.0, 0.0, 0.0), 0)

        if self.start_us is None:
            self.start_us = int(t_us)
        self.samples.append((gx, gy, gz))
        elapsed = max(0.0, (int(t_us) - int(self.start_us)) / 1e6)
        self.progress = clamp(elapsed / max(self.duration_s, 1e-9), 0.0, 1.0)

        if elapsed >= self.duration_s and len(self.samples) >= 20:
            arr = np.asarray(self.samples, dtype=np.float64)
            self.bias = np.median(arr, axis=0)
            self.ready = True
            self.progress = 1.0

        return BiasState(
            self.ready,
            self.progress,
            tuple(float(v) for v in self.bias),
            len(self.samples),
        )


class DiagnosticAttitudeEstimator:
    """
    Gyro quaternion integration + slow accelerometer Roll/Pitch correction.

    This is intentionally a transparent diagnostic filter. Yaw has no absolute
    reference and is expected to drift.
    """

    def __init__(self, tilt_tau_s: float = 0.7, accel_trust_band_mps2: float = 1.5) -> None:
        self.tilt_tau_s = max(0.02, float(tilt_tau_s))
        self.accel_trust_band = max(0.05, float(accel_trust_band_mps2))
        self.bias = np.zeros(3, dtype=np.float64)
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.initialized = False
        self.last_t_us: Optional[int] = None
        self.dt_gap_count = 0
        self.yaw_zero = 0.0

    def reset(self) -> None:
        self.q[:] = (1.0, 0.0, 0.0, 0.0)
        self.initialized = False
        self.last_t_us = None
        self.dt_gap_count = 0
        self.yaw_zero = 0.0

    def set_bias(self, bias: Sequence[float]) -> None:
        self.bias = np.asarray(bias, dtype=np.float64).reshape(3)

    def initialize_from_accel(self, ax: float, ay: float, az: float, t_us: int) -> None:
        roll, pitch = accel_to_roll_pitch(ax, ay, az)
        self.q = quat_from_euler(roll, pitch, 0.0)
        self.initialized = True
        self.last_t_us = int(t_us)
        self.yaw_zero = 0.0

    def zero_yaw(self) -> None:
        if self.initialized:
            _, _, yaw = quat_to_euler(self.q)
            self.yaw_zero = yaw

    def update(
        self,
        t_us: int,
        ax: float,
        ay: float,
        az: float,
        gx_raw: float,
        gy_raw: float,
        gz_raw: float,
    ) -> None:
        if not self.initialized:
            self.initialize_from_accel(ax, ay, az, t_us)
            return

        assert self.last_t_us is not None
        dt = (int(t_us) - int(self.last_t_us)) / 1e6
        self.last_t_us = int(t_us)
        if dt <= 0.0:
            return

        # If a large timestamp hole occurs, do not integrate an unknown motion
        # interval. Keep yaw and re-lock Roll/Pitch from gravity instead.
        if dt > 0.05:
            self.dt_gap_count += 1
            roll_acc, pitch_acc = accel_to_roll_pitch(ax, ay, az)
            _, _, yaw = quat_to_euler(self.q)
            self.q = quat_from_euler(roll_acc, pitch_acc, yaw)
            return

        wx = gx_raw - float(self.bias[0])
        wy = gy_raw - float(self.bias[1])
        wz = gz_raw - float(self.bias[2])
        self.q = integrate_gyro(self.q, wx, wy, wz, dt)

        # Complementary gravity correction. If acceleration magnitude deviates
        # from g, down-weight the accelerometer because linear acceleration is
        # likely present.
        anorm = math.sqrt(ax * ax + ay * ay + az * az)
        if anorm > 1e-6:
            trust = clamp(1.0 - abs(anorm - G0) / self.accel_trust_band, 0.0, 1.0)
            if trust > 0.0:
                roll_g, pitch_g, yaw_g = quat_to_euler(self.q)
                roll_a, pitch_a = accel_to_roll_pitch(ax, ay, az)
                alpha = math.exp(-dt / self.tilt_tau_s)
                corr = (1.0 - alpha) * trust
                roll = roll_g + corr * angle_error(roll_a, roll_g)
                pitch = pitch_g + corr * angle_error(pitch_a, pitch_g)
                self.q = quat_from_euler(roll, pitch, yaw_g)

    def display_quaternion(self) -> np.ndarray:
        # Remove only the chosen world-frame yaw offset. This preserves the
        # gravity-referenced Roll/Pitch while making displayed yaw relative.
        qz = quat_from_euler(0.0, 0.0, -self.yaw_zero)
        return quat_normalize(quat_mul(qz, self.q))

    def rpy_deg(self) -> Tuple[float, float, float]:
        r, p, y = quat_to_euler(self.display_quaternion())
        return math.degrees(r), math.degrees(p), math.degrees(y)


# -----------------------------------------------------------------------------
# 3-D attitude rendering
# -----------------------------------------------------------------------------


def _project_iso(v: np.ndarray, cx: float, cy: float, scale: float) -> Tuple[int, int]:
    # Fixed isometric view basis. v is expressed in world coordinates.
    right = np.array([0.70710678, -0.70710678, 0.0], dtype=np.float64)
    up = np.array([-0.40824829, -0.40824829, 0.81649658], dtype=np.float64)
    x = float(np.dot(right, v))
    y = float(np.dot(up, v))
    return int(round(cx + scale * x)), int(round(cy - scale * y))


def draw_attitude_axes(
    panel: np.ndarray,
    rect: Tuple[int, int, int, int],
    q_display: Optional[np.ndarray],
    rpy_deg: Optional[Tuple[float, float, float]],
    status: str,
) -> None:
    x0, y0, w, h = rect
    cv2.rectangle(panel, (x0, y0), (x0 + w, y0 + h), (70, 70, 70), 1)
    put_text(panel, "IMU attitude (3-D axes)", (x0 + 8, y0 + 19), 0.44)

    cx = x0 + w * 0.50
    cy = y0 + h * 0.57
    scale = max(25.0, min(w, h) * 0.30)
    origin = (int(cx), int(cy))

    # Fixed world reference axes, short and gray.
    world_axes = np.eye(3, dtype=np.float64)
    world_labels = ["Xw", "Yw", "Zw"]
    for i in range(3):
        end = _project_iso(world_axes[:, i] * 0.75, cx, cy, scale)
        cv2.line(panel, origin, end, (95, 95, 95), 1, cv2.LINE_AA)
        put_text(panel, world_labels[i], (end[0] + 2, end[1] - 2), 0.34, 1, (120, 120, 120))

    if q_display is None:
        put_text(panel, status, (x0 + 10, y0 + h - 18), 0.47, 1, (180, 210, 255))
        return

    R = quat_to_rotmat(q_display)
    colors = [(80, 80, 255), (80, 230, 80), (255, 150, 70)]  # X, Y, Z
    labels = ["X", "Y", "Z"]
    for i in range(3):
        # Columns of R are body(IMU) axes expressed in world coordinates.
        end = _project_iso(R[:, i], cx, cy, scale)
        cv2.arrowedLine(panel, origin, end, colors[i], 3, cv2.LINE_AA, tipLength=0.12)
        put_text(panel, labels[i], (end[0] + 4, end[1] - 4), 0.48, 2, colors[i])

    if rpy_deg is not None:
        rr, pp, yy = rpy_deg
        put_text(panel, f"R {rr:+6.1f}  P {pp:+6.1f}  Y* {yy:+6.1f} deg", (x0 + 8, y0 + h - 37), 0.41)
    put_text(panel, "Y*: relative, gyro-only -> drift", (x0 + 8, y0 + h - 17), 0.38, 1, (190, 190, 190))


# -----------------------------------------------------------------------------
# Dashboard
# -----------------------------------------------------------------------------


def build_dashboard(
    width: int,
    height: int,
    frame_index: int,
    frame_gaps: int,
    cam_rate: Optional[float],
    host_rate: Optional[float],
    imu_rate: Optional[float],
    header,
    latest_imu,
    imu_type: str,
    new_imus: int,
    duplicates: int,
    accel_hist: Sequence[Tuple[float, float, float]],
    gyro_hist: Sequence[Tuple[float, float, float]],
    accel_range: float,
    gyro_range: float,
    meta_width: int,
    paused: bool,
    bias_state: BiasState,
    estimator: DiagnosticAttitudeEstimator,
) -> np.ndarray:
    panel = np.zeros((height, width, 3), dtype=np.uint8)

    exposure_us = (
        int(header.exposure_end_raw_us) - int(header.exposure_start_raw_us)
    ) & 0xFFFFFFFF

    anorm = math.sqrt(
        latest_imu.ax_mps2 ** 2 + latest_imu.ay_mps2 ** 2 + latest_imu.az_mps2 ** 2
    )
    wnorm = math.sqrt(
        latest_imu.gx_rads ** 2 + latest_imu.gy_rads ** 2 + latest_imu.gz_rads ** 2
    )

    left_x = 12
    y = 24
    line = 21
    state = "PAUSED VIEW" if paused else "LIVE"
    put_text(panel, f"Nori Stereo + Raw IMU + Attitude Monitor   [{state}]", (left_x, y), 0.62, 2)
    y += line + 3
    put_text(panel, f"Frame idx: {frame_index}    source gaps: {frame_gaps}    meta width: {meta_width}px", (left_x, y))
    y += line
    put_text(panel, f"Camera embedded: {fmt_rate(cam_rate)}    host receive: {fmt_rate(host_rate)}    IMU: {fmt_rate(imu_rate)}", (left_x, y))
    y += line
    put_text(panel, f"ES: {int(header.exposure_start_raw_us)} us    EE: {int(header.exposure_end_raw_us)} us    exposure: {exposure_us/1000.0:.3f} ms", (left_x, y))
    y += line
    put_text(panel, f"IMU: {imu_type}    groups/frame: {sum(header.device_sizes)}    new IMU: {new_imus}    boundary duplicates: {duplicates}", (left_x, y))
    y += line
    put_text(panel, f"RAW ACC   x={latest_imu.ax_mps2:+.4f}  y={latest_imu.ay_mps2:+.4f}  z={latest_imu.az_mps2:+.4f}  |a|={anorm:.4f} m/s^2", (left_x, y))
    y += line
    put_text(panel, f"RAW GYRO  x={latest_imu.gx_rads:+.5f}  y={latest_imu.gy_rads:+.5f}  z={latest_imu.gz_rads:+.5f}  |w|={wnorm:.5f} rad/s", (left_x, y))
    y += line

    if not bias_state.ready:
        put_text(
            panel,
            f"ATTITUDE: CALIBRATING gyro bias - KEEP STILL   progress={100.0*bias_state.progress:5.1f}%   samples={bias_state.accepted}",
            (left_x, y),
            0.52,
            1,
            (180, 210, 255),
        )
        y += line
        put_text(panel, "Press 'b' to restart bias calibration.  Roll/Pitch/Yaw become active after calibration.", (left_x, y), 0.47)
        q_display = None
        rpy = None
        attitude_status = "CALIBRATING - keep camera still"
    else:
        bx, by, bz = bias_state.bias
        put_text(panel, f"GYRO BIAS  x={bx:+.6f}  y={by:+.6f}  z={bz:+.6f} rad/s    dt gaps={estimator.dt_gap_count}", (left_x, y), 0.49)
        y += line
        rpy = estimator.rpy_deg() if estimator.initialized else None
        if rpy is not None:
            rr, pp, yy = rpy
            put_text(panel, f"ATTITUDE   Roll={rr:+7.2f} deg   Pitch={pp:+7.2f} deg   Yaw*={yy:+7.2f} deg", (left_x, y), 0.54, 1, (210, 230, 210))
            y += line
            put_text(panel, "Yaw* is relative and unobservable from accel+gyro alone; it will drift.  'z' = zero displayed yaw.", (left_x, y), 0.44)
        q_display = estimator.display_quaternion() if estimator.initialized else None
        attitude_status = "WAITING FOR FIRST ATTITUDE SAMPLE" if not estimator.initialized else "READY"

    # Bottom row: Acc plot | Gyro plot | 3-D attitude.
    plot_y = max(215, y + 8)
    plot_h = max(120, height - plot_y - 8)
    gap = 10
    plot_w = max(180, (width - 4 * gap) // 3)
    x1 = gap
    x2 = x1 + plot_w + gap
    x3 = x2 + plot_w + gap
    w3 = max(160, width - x3 - gap)

    draw_series(panel, (x1, plot_y, plot_w, plot_h), accel_hist, accel_range, "Acceleration", "m/s^2")
    draw_series(panel, (x2, plot_y, plot_w, plot_h), gyro_hist, gyro_range, "Gyroscope", "rad/s")
    draw_attitude_axes(panel, (x3, plot_y, w3, plot_h), q_display, rpy, attitude_status)
    return panel


# -----------------------------------------------------------------------------
# CLI / main live loop
# -----------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Real-time Nori stereo + raw IMU + diagnostic Roll/Pitch/Yaw + 3-D attitude; no data is saved"
    )
    p.add_argument("--sdk", default=core.find_default_sdk(), help="path to libNori_Xvision_Std.so")
    p.add_argument("--device", type=int, default=0)
    p.add_argument("--mode-index", type=int, default=1, help="verified current camera: 1 = MJPG 2720x960@30")
    p.add_argument("--sensor-width", type=int, default=1280, help="one camera view width")
    p.add_argument("--meta-width", default="auto", help="coding-area width or auto")
    p.add_argument("--timeout-ms", type=int, default=2000)
    p.add_argument("--duration", type=float, default=0.0, help="seconds; <=0 means until q/ESC/Ctrl+C")
    p.add_argument("--view-height", type=int, default=430, help="display height of each stereo view")
    p.add_argument("--panel-height", type=int, default=465, help="IMU/attitude dashboard height")
    p.add_argument("--history", type=int, default=300, help="IMU samples kept in rolling plots")
    p.add_argument("--accel-range", type=float, default=12.0, help="rolling accel plot +/- range m/s^2")
    p.add_argument("--gyro-range", type=float, default=1.5, help="rolling gyro plot +/- range rad/s")
    p.add_argument("--bias-seconds", type=float, default=2.0, help="continuous stationary time used to estimate gyro bias")
    p.add_argument("--static-accel-tol", type=float, default=0.35, help="bias-calibration | |a|-g | tolerance, m/s^2")
    p.add_argument("--static-gyro-max", type=float, default=0.08, help="bias-calibration maximum raw gyro norm, rad/s")
    p.add_argument("--tilt-tau", type=float, default=0.7, help="Roll/Pitch gravity-correction time constant, s")
    p.add_argument("--accel-trust-band", type=float, default=1.5, help="accelerometer trust goes to zero at this | |a|-g |, m/s^2")
    p.add_argument("--window", default="Nori Stereo + IMU + Attitude Live")
    return p


def main() -> int:
    args = build_parser().parse_args()
    if not args.sdk:
        print("[FATAL] libNori_Xvision_Std.so not found. Put this script next to the corrected bundle or pass --sdk.")
        return 2

    sdk = core.NoriSDK(args.sdk)
    started = False

    calibrator = GyroBiasCalibrator(
        duration_s=args.bias_seconds,
        accel_tol_mps2=args.static_accel_tol,
        gyro_max_rads=args.static_gyro_max,
    )
    estimator = DiagnosticAttitudeEstimator(
        tilt_tau_s=args.tilt_tau,
        accel_trust_band_mps2=args.accel_trust_band,
    )
    bias_state = BiasState(
        ready=calibrator.ready,
        progress=calibrator.progress,
        bias=tuple(float(v) for v in calibrator.bias),
        accepted=0,
    )

    try:
        ndev = sdk.init()
        print(f"[SDK] {args.sdk}")
        print(f"[SDK] devices={ndev}")
        if ndev <= 0:
            raise RuntimeError("No Nori camera found")
        if not (0 <= args.device < ndev):
            raise ValueError(f"--device {args.device} outside 0..{ndev-1}")

        di = sdk.get_device_info(args.device)
        print(
            f"[DEV {args.device}] VID:PID={di.idVendor:04x}:{di.idProduct:04x} "
            f"product='{core.c_string_from_ubytes(di.iProduct)}' "
            f"serial='{core.c_string_from_ubytes(di.iSerialNumber)}'"
        )
        try:
            vi = sdk.get_version(args.device)
            if vi:
                print(
                    f"         SDK={core.c_string_from_ubytes(vi.SDKVersion)} "
                    f"DeviceType={core.c_string_from_ubytes(vi.DeviceType)} "
                    f"FPGA={core.c_string_from_ubytes(vi.FPGAVersion)}"
                )
        except Exception as exc:
            print(f"[WARN] GetVersion: {exc}")

        modes = sdk.get_modes(args.device)
        print("[MODES]")
        for i, m in enumerate(modes):
            print(
                f"  [{i:02d}] {core.fourcc_to_str(int(m.u_Format))} "
                f"{int(m.u_Width)}x{int(m.u_Height)} @ {float(m.f_Fps):.3f} fps"
            )
        if not (0 <= args.mode_index < len(modes)):
            raise ValueError(f"--mode-index {args.mode_index} outside 0..{len(modes)-1}")
        mode = modes[args.mode_index]
        print(
            f"[MODE] {args.mode_index}: {core.fourcc_to_str(int(mode.u_Format))} "
            f"{int(mode.u_Width)}x{int(mode.u_Height)} @ {float(mode.f_Fps):.3f} fps"
        )
        print("[MODE] Preview/diagnostic only: nothing will be written to disk")
        print(f"[ATT] Keep camera STILL for ~{args.bias_seconds:.1f}s after startup to estimate gyro bias")
        print("[ATT] Roll/Pitch gravity-referenced; Yaw is relative and will drift without vision/magnetometer")

        sdk.start(args.device, mode)
        started = True

        es_unwrap = core.TimestampUnwrapper32()
        epoch_bias_us = 0
        first_clock_frame = True
        last_imu_us: Optional[int] = None
        last_frame_index: Optional[int] = None
        frame_gaps = 0
        imu_duplicates = 0
        imu_old = 0
        meta_width: Optional[int] = None

        camera_times_us: Deque[int] = deque(maxlen=120)
        host_times_ns: Deque[int] = deque(maxlen=120)
        imu_times_us: Deque[int] = deque(maxlen=800)
        accel_hist: Deque[Tuple[float, float, float]] = deque(maxlen=max(30, args.history))
        gyro_hist: Deque[Tuple[float, float, float]] = deque(maxlen=max(30, args.history))

        cv2.namedWindow(args.window, cv2.WINDOW_NORMAL)
        t_start = time.monotonic()
        last_print = 0.0
        paused = False
        last_canvas: Optional[np.ndarray] = None

        while True:
            if args.duration > 0 and (time.monotonic() - t_start) >= args.duration:
                break

            ptr = None
            try:
                ptr, fr, raw, host_rx_ns = sdk.get_frame(args.device, timeout_ms=args.timeout_ms)
                bgr = core.frame_bytes_to_bgr(raw, fr.PixFormat)
            finally:
                if ptr is not None:
                    sdk.free_frame(args.device, ptr)

            frame_index = int(fr.index)
            if last_frame_index is not None:
                if frame_index > last_frame_index + 1:
                    miss = frame_index - last_frame_index - 1
                    frame_gaps += miss
                    print(f"[GAP] frame {last_frame_index} -> {frame_index}, missing={miss}")
                elif frame_index <= last_frame_index:
                    print(f"[WARN] non-increasing frame index {frame_index} after {last_frame_index}")
            last_frame_index = frame_index

            frame_bytes, header = core.decode_embedded_frame_bytes(bgr)
            imus = core.decode_imu_samples(frame_bytes, header)
            valid_imus = [s for s in imus if s.valid]
            if not valid_imus:
                print(f"[WARN] frame {frame_index}: no valid IMU")
                continue

            # Keep Camera and IMU on one unwrapped 32-bit-us hardware epoch.
            es_core = es_unwrap.update(header.exposure_start_raw_us)
            exposure_us = (header.exposure_end_raw_us - header.exposure_start_raw_us) & 0xFFFFFFFF
            es_u = es_core + epoch_bias_us
            ee_u = es_u + exposure_us
            frame_ref_u = (es_u + ee_u) // 2

            if first_clock_frame:
                prelim = [core.lift_u32_near(s.timestamp_raw_us, frame_ref_u) for s in valid_imus]
                if prelim and min([es_u, ee_u] + prelim) < 0:
                    epoch_bias_us += core.U32_MOD
                    es_u += core.U32_MOD
                    ee_u += core.U32_MOD
                    frame_ref_u += core.U32_MOD
                first_clock_frame = False

            new_imus = 0
            latest = valid_imus[-1]
            for s in valid_imus:
                t_u = core.lift_u32_near(s.timestamp_raw_us, frame_ref_u)
                if last_imu_us is not None and t_u == last_imu_us:
                    imu_duplicates += 1
                    continue
                if last_imu_us is not None and t_u < last_imu_us:
                    imu_old += 1
                    continue
                last_imu_us = t_u

                imu_times_us.append(t_u)
                accel_hist.append((s.ax_mps2, s.ay_mps2, s.az_mps2))
                gyro_hist.append((s.gx_rads, s.gy_rads, s.gz_rads))
                latest = s
                new_imus += 1

                # Bias calibration must see RAW gyro. Require a continuous still interval.
                if not calibrator.ready:
                    bias_state = calibrator.feed(
                        t_u,
                        s.ax_mps2,
                        s.ay_mps2,
                        s.az_mps2,
                        s.gx_rads,
                        s.gy_rads,
                        s.gz_rads,
                    )
                    if bias_state.ready:
                        estimator.set_bias(bias_state.bias)
                        estimator.initialize_from_accel(
                            s.ax_mps2, s.ay_mps2, s.az_mps2, t_u
                        )
                        print(
                            "[ATT] gyro bias calibrated: "
                            f"({bias_state.bias[0]:+.6f}, {bias_state.bias[1]:+.6f}, {bias_state.bias[2]:+.6f}) rad/s"
                        )
                else:
                    # Keep BiasState synchronized for the dashboard.
                    bias_state = BiasState(
                        True,
                        1.0,
                        tuple(float(v) for v in calibrator.bias),
                        len(calibrator.samples),
                    )
                    if not estimator.initialized:
                        estimator.set_bias(bias_state.bias)
                        estimator.initialize_from_accel(
                            s.ax_mps2, s.ay_mps2, s.az_mps2, t_u
                        )
                    else:
                        estimator.update(
                            t_u,
                            s.ax_mps2,
                            s.ay_mps2,
                            s.az_mps2,
                            s.gx_rads,
                            s.gy_rads,
                            s.gz_rads,
                        )

            camera_times_us.append(es_u)
            host_times_ns.append(host_rx_ns)

            if meta_width is None:
                meta_width = core.resolve_meta_width(bgr, args.meta_width, args.sensor_width)
                if meta_width is None:
                    raise RuntimeError(
                        "Could not infer coding-area width; pass --sensor-width or --meta-width"
                    )
                print(f"[META] width={meta_width}px code={header.code_size}x{header.code_size}")

            cam0, cam1 = core.split_stereo(bgr, meta_width)

            cam_rate = median_rate_us(list(camera_times_us))
            host_rate = median_rate_ns(list(host_times_ns))
            imu_rate = median_rate_us(list(imu_times_us))
            imu_name = core.DEVICE_NAMES.get(latest.device_type, str(latest.device_type))

            if not paused:
                left = resize_to_height(cam0, args.view_height)
                right = resize_to_height(cam1, args.view_height)
                put_text(left, "CAM0 candidate", (12, 28), 0.7, 2, (255, 255, 255))
                put_text(right, "CAM1 candidate", (12, 28), 0.7, 2, (255, 255, 255))
                stereo_view = np.hstack((left, right))
                dash = build_dashboard(
                    stereo_view.shape[1],
                    args.panel_height,
                    frame_index,
                    frame_gaps,
                    cam_rate,
                    host_rate,
                    imu_rate,
                    header,
                    latest,
                    imu_name,
                    new_imus,
                    imu_duplicates,
                    list(accel_hist),
                    list(gyro_hist),
                    args.accel_range,
                    args.gyro_range,
                    meta_width,
                    paused=False,
                    bias_state=bias_state,
                    estimator=estimator,
                )
                last_canvas = np.vstack((stereo_view, dash))

            if last_canvas is not None:
                cv2.imshow(args.window, last_canvas)

            now = time.monotonic()
            if now - last_print >= 1.0:
                an = math.sqrt(
                    latest.ax_mps2 ** 2 + latest.ay_mps2 ** 2 + latest.az_mps2 ** 2
                )
                wn = math.sqrt(
                    latest.gx_rads ** 2 + latest.gy_rads ** 2 + latest.gz_rads ** 2
                )
                if bias_state.ready and estimator.initialized:
                    rr, pp, yy = estimator.rpy_deg()
                    att = f"RPY=({rr:+.1f},{pp:+.1f},{yy:+.1f}*)deg"
                else:
                    att = f"CAL={100.0*bias_state.progress:.0f}%"
                print(
                    f"[LIVE] idx={frame_index} gaps={frame_gaps} "
                    f"cam={fmt_rate(cam_rate)} host={fmt_rate(host_rate)} imu={fmt_rate(imu_rate)} "
                    f"IMU={imu_name} new={new_imus} |a|={an:.4f} |w|={wn:.5f} {att}"
                )
                last_print = now

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key == ord("r"):
                accel_hist.clear()
                gyro_hist.clear()
                imu_times_us.clear()
                camera_times_us.clear()
                host_times_ns.clear()
                print("[RESET] rolling plots/rate windows cleared; attitude preserved")
            elif key == ord("p"):
                paused = not paused
                print(f"[VIEW] paused={paused}; camera acquisition and attitude processing continue")
            elif key == ord("z"):
                estimator.zero_yaw()
                print("[ATT] displayed yaw zeroed at current heading")
            elif key == ord("b"):
                calibrator.reset()
                estimator.reset()
                bias_state = BiasState(False, 0.0, (0.0, 0.0, 0.0), 0)
                print(f"[ATT] gyro-bias calibration restarted; KEEP STILL for ~{args.bias_seconds:.1f}s")

        print("\n========== LIVE ATTITUDE SUMMARY ==========")
        print(f"last frame index        : {last_frame_index}")
        print(f"source frame gaps       : {frame_gaps}")
        print(f"camera median rate      : {fmt_rate(median_rate_us(list(camera_times_us)))}")
        print(f"host receive rate       : {fmt_rate(median_rate_ns(list(host_times_ns)))}")
        print(f"IMU median rate         : {fmt_rate(median_rate_us(list(imu_times_us)))}")
        print(f"IMU boundary duplicates : {imu_duplicates}")
        print(f"IMU old/reordered       : {imu_old}")
        print(f"attitude dt gaps        : {estimator.dt_gap_count}")
        if bias_state.ready:
            print(
                "gyro bias [rad/s]      : "
                f"{bias_state.bias[0]:+.6f}, {bias_state.bias[1]:+.6f}, {bias_state.bias[2]:+.6f}"
            )
        else:
            print("gyro bias               : NOT CALIBRATED")
        if estimator.initialized:
            rr, pp, yy = estimator.rpy_deg()
            print(f"final Roll/Pitch/Yaw*   : {rr:+.2f}, {pp:+.2f}, {yy:+.2f} deg")
            print("Yaw*                     : relative / gyro-only / drifting")
        else:
            print("attitude                 : NOT INITIALIZED")
        print("position estimated       : NO")
        print("data saved               : NO")
        print("===========================================")
        return 0

    except KeyboardInterrupt:
        print("\n[RUN] Ctrl+C")
        return 0
    except Exception as exc:
        print(f"[FATAL] {exc}")
        return 2
    finally:
        cv2.destroyAllWindows()
        try:
            sdk.close()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
