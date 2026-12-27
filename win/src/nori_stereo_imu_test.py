#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Nori stereo + embedded-IMU test/recorder for Linux.

Validated against the vendor files supplied with the camera:
  * Linux/Includes/Nori_Xvision_API/Nori_Xvision_API.h
  * Linux/Includes/Nori_Xvision_API/Nori_Public.h
  * Linux/Libraries/*/libNori_Xvision_Std.so
  * Linux/Samples/grab_image/grab_image.cpp
  * TimeStamp_Data_Decode_DemoCode_V010007/icm_decode.cpp
  * icm42688_decode.h / lsm6dsv_decode.h / ak09940_decode.h

The camera solution embeds exposure timestamps and sensor data into a coding
area inside each video frame. This program obtains the complete frame from the
Nori SDK, ports the vendor coding-area decoder to Python, extracts all IMU
samples, and optionally splits/saves the two horizontally concatenated views.

Important design choices:
  1. The vendor sample explicitly puts the camera in NON_TRIGGER mode before
     VideoStart. This wrapper does the same.
  2. The vendor's 4x4/8x8 coding-size detection is ported before fallback.
  3. Camera ES/EE and IMU timestamps share one 32-bit-us clock. Only ES is
     independently unwrapped; EE and IMU timestamps are lifted onto the same
     epoch. This avoids cross-stream 2^32-us epoch mismatches near rollover.
  4. ES and EE are both preserved. The raw recorder defaults to ES as the
     canonical frame timestamp because it is a source timestamp. Midpoint or
     EE can be selected explicitly for experiments.
  5. All IMU samples in a frame are preserved. They are never downsampled to
     camera rate.
  6. YUYV is preferred for first validation because it avoids JPEG losses in
     the coding area. The vendor OpenCV sample also converts YUYV with
     cv::COLOR_YUV2BGR_YUY2, which is mirrored here.

Examples:
  # Offline vendor BMP validation
  python nori_stereo_imu_test_v2.py --bmp /path/to/sample.bmp

  # Offline vendor imu.txt validation
  python nori_stereo_imu_test_v2.py --imu-txt /path/to/imu.txt

  # List devices and modes. In the corrected bundle --sdk is auto-discovered.
  python nori_stereo_imu_test_v2.py --list

  # 10-second live test
  python nori_stereo_imu_test_v2.py --mode-index 3 --duration 10 --preview

  # Save a short dataset
  python nori_stereo_imu_test_v2.py --mode-index 3 --duration 20 \
      --preview --save-all --meta-width auto --output ./datasets
"""

from __future__ import annotations

import argparse
import ctypes as C
import csv
import json
import math
import os
import platform
import re
import statistics
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np


# -----------------------------------------------------------------------------
# Vendor constants / ABI
# -----------------------------------------------------------------------------

NORI_OK = 0
NORI_USB_DEVICE = 0x0001
NON_TRIIGER_MODE = 0  # spelling follows vendor enum

VIDEO_MEDIA_TYPE_MJPG = 0x47504A4D
VIDEO_MEDIA_TYPE_YUYV = 0x56595559
MAX_PATH = 0x100

DEV_ICM42688 = 1
DEV_AK09940 = 2
DEV_LSM6DSV = 4
KNOWN_DEVICE_TYPES = {DEV_ICM42688, DEV_AK09940, DEV_LSM6DSV}
DEVICE_NAMES = {
    DEV_ICM42688: "ICM42688",
    DEV_AK09940: "AK09940",
    DEV_LSM6DSV: "LSM6DSV",
}

U32_MOD = 1 << 32
U32_HALF = 1 << 31


class VideoInfo(C.Structure):
    _fields_ = [
        ("u_Format", C.c_uint32),
        ("u_Width", C.c_uint32),
        ("u_Height", C.c_uint32),
        ("f_Fps", C.c_float),
    ]


class Timeval32(C.Structure):
    _fields_ = [
        ("tv_sec", C.c_int32),
        ("tv_usec", C.c_int32),
    ]


class DeviceInfo(C.Structure):
    _fields_ = [
        ("idVendor", C.c_uint16),
        ("idProduct", C.c_uint16),
        ("bcdDevice", C.c_uint16),
        ("iManufacturer", C.c_ubyte * MAX_PATH),
        ("iProduct", C.c_ubyte * MAX_PATH),
        ("iSerialNumber", C.c_ubyte * MAX_PATH),
        ("bcdUSB", C.c_uint16),
        ("deviceID", C.c_char * MAX_PATH),
        ("device", C.c_char * MAX_PATH),
        ("busnum", C.c_uint32),
        ("devnum", C.c_uint32),
        ("location", C.c_char * MAX_PATH),
        ("Reserved", C.c_uint32),
    ]


class VersionInfo(C.Structure):
    _fields_ = [
        ("SDKVersion", C.c_ubyte * MAX_PATH),
        ("DeviceType", C.c_ubyte * MAX_PATH),
        ("ISPVersion", C.c_ubyte * MAX_PATH),
        ("FPGAVersion", C.c_ubyte * MAX_PATH),
    ]


class FrameBufferPrefix(C.Structure):
    """Prefix of vendor FRAME_BUFFER_DATA.

    C declaration:
      FRAME_BUFFER_DATA __attribute__((packed, aligned(4)))

    We only need fields through `index`; trailing struct v4l2_buffer is kept
    opaque. `_pack_=1` reproduces packed member offsets. Overall aligned(4)
    does not change the prefix member offsets.
    """

    _pack_ = 1
    _fields_ = [
        ("PixFormat", VideoInfo),
        ("Frame_Time", Timeval32),
        ("pBufAddr", C.c_void_p),
        ("buff_Length", C.c_uint32),
        ("buff_Offset", C.c_uint32),
        ("index", C.c_uint32),
    ]


def validate_ctypes_abi() -> None:
    """Fail early if Python structure offsets do not match the packed prefix."""
    ptr_size = C.sizeof(C.c_void_p)
    expected = {
        "PixFormat": 0,
        "Frame_Time": 16,
        "pBufAddr": 24,
        "buff_Length": 24 + ptr_size,
        "buff_Offset": 28 + ptr_size,
        "index": 32 + ptr_size,
    }
    for name, off in expected.items():
        actual = getattr(FrameBufferPrefix, name).offset
        if actual != off:
            raise RuntimeError(
                f"ctypes ABI mismatch: {name}.offset={actual}, expected={off}; "
                f"pointer_size={ptr_size}"
            )

    # These two structures are not packed in the vendor header.
    if C.sizeof(VideoInfo) != 16 or C.sizeof(Timeval32) != 8:
        raise RuntimeError(
            f"unexpected ABI sizes: VIDEO_INFO={C.sizeof(VideoInfo)}, "
            f"timeval32={C.sizeof(Timeval32)}"
        )


validate_ctypes_abi()


@dataclass
class HeaderInfo:
    protocol_type: int
    device_types: List[int]
    device_sizes: List[int]
    exposure_start_raw_us: int
    exposure_end_raw_us: int
    required_bytes: int
    code_size: int
    decoded_bytes: int


@dataclass
class ImuSample:
    device_type: int
    timestamp_raw_us: int
    ax_mps2: float
    ay_mps2: float
    az_mps2: float
    gx_rads: float
    gy_rads: float
    gz_rads: float
    valid: bool = True


# -----------------------------------------------------------------------------
# General helpers
# -----------------------------------------------------------------------------


def c_string_from_ubytes(arr: Sequence[int]) -> str:
    raw = bytes(arr).split(b"\x00", 1)[0]
    return raw.decode("utf-8", errors="replace")


def c_string_from_chars(arr) -> str:
    raw = bytes(arr).split(b"\x00", 1)[0]
    return raw.decode("utf-8", errors="replace")


def fourcc_to_str(v: int) -> str:
    return "".join(chr((v >> (8 * i)) & 0xFF) for i in range(4))


def sdk_frame_time_ns(tv: Timeval32) -> int:
    return int(tv.tv_sec) * 1_000_000_000 + int(tv.tv_usec) * 1_000


def median_rate_hz_ns(times_ns: Sequence[int]) -> Optional[float]:
    if len(times_ns) < 2:
        return None
    dts = [b - a for a, b in zip(times_ns[:-1], times_ns[1:]) if b > a]
    if not dts:
        return None
    med = statistics.median(dts)
    return 1e9 / med if med > 0 else None


def percentile(values: Sequence[float], q: float) -> Optional[float]:
    if not values:
        return None
    arr = np.asarray(values, dtype=np.float64)
    return float(np.percentile(arr, q))


class TimestampUnwrapper32:
    """Unwrap one monotonically increasing 32-bit microsecond stream."""

    MOD = U32_MOD
    HALF = U32_HALF

    def __init__(self):
        self.last_raw: Optional[int] = None
        self.wraps = 0

    def update(self, raw: int) -> int:
        raw &= 0xFFFFFFFF
        if self.last_raw is not None:
            if raw < self.last_raw and (self.last_raw - raw) > self.HALF:
                self.wraps += 1
        out = raw + self.wraps * self.MOD
        self.last_raw = raw
        return out


def lift_u32_near(raw: int, reference_unwrapped: int) -> int:
    """Place a 32-bit timestamp on the epoch nearest a known unwrapped time."""
    raw &= 0xFFFFFFFF
    epoch = reference_unwrapped // U32_MOD
    base = epoch * U32_MOD + raw
    candidates = (base - U32_MOD, base, base + U32_MOD)
    return min(candidates, key=lambda x: abs(x - reference_unwrapped))


# -----------------------------------------------------------------------------
# Vendor embedded coding-area decoder
# -----------------------------------------------------------------------------


def detect_code_unit_size_vendor(bgr: np.ndarray) -> int:
    """Port the vendor's 4x4-vs-8x8 detector.

    The vendor decoder reads BMP bottom-up row (height-3), which corresponds to
    visual row y=2 in a normal top-down OpenCV image. It counts bright values
    in the first 48 bytes; >25 selects 8x8, otherwise 4x4.
    """
    h, w = bgr.shape[:2]
    if h < 5 or w < 20:
        raise ValueError(f"image too small for coding-size detection: {w}x{h}")
    row_bytes = np.ascontiguousarray(bgr[2]).reshape(-1)
    if row_bytes.size < 49:
        raise ValueError("row too short for vendor coding-size detector")
    count = sum(int(row_bytes[i + 1]) > 200 for i in range(48))
    return 8 if count > 25 else 4


def _decode_line_vendor(bgr: np.ndarray, visual_center_y: int, unit_size: int) -> bytes:
    """Port vendor F_LineDecode to a top-down OpenCV BGR image."""
    h, w = bgr.shape[:2]
    y0 = visual_center_y
    y1 = visual_center_y - 1
    if y1 < 0 or y0 >= h:
        return b""

    first4 = [int(bgr[y0, x, 0]) for x in range(min(4, w))]
    if len(first4) != 4 or not all(v > 200 for v in first4):
        return b""

    uval_max = (sum(first4) // 4) - 20
    uval_min = max(50, uval_max // 3)
    x = (unit_size >> 1) - 1

    # Find end of leading white alignment area.
    while x + 1 < w:
        vals = (
            int(bgr[y0, x, 1]),
            int(bgr[y1, x, 1]),
            int(bgr[y0, x + 1, 1]),
            int(bgr[y1, x + 1, 1]),
        )
        if sum(vals) < (220 * 4) - 20:
            break
        x += unit_size

    bits: List[int] = []
    while x + 1 < w:
        v0 = int(bgr[y0, x, 1])
        v1 = int(bgr[y1, x, 1])
        v2 = int(bgr[y0, x + 1, 1])
        v3 = int(bgr[y1, x + 1, 1])
        total = v0 + v1 + v2 + v3
        vmax = max(v0, v1, v2, v3)
        vmax = max(vmax, uval_max / 2.0)
        total = max(0.0, total - vmax)

        if total < uval_min * 3:
            bits.append(0)
        elif total < uval_max * 3:
            bits.append(1)
        else:
            break
        x += unit_size

    nbytes = len(bits) // 8
    out = bytearray(nbytes)
    for i in range(nbytes):
        value = 0
        for bit in range(8):
            value |= bits[i * 8 + bit] << bit
        out[i] = value
    return bytes(out)


def _parse_header16(header: bytes, code_size: int, decoded_bytes: int) -> HeaderInfo:
    if len(header) < 16:
        raise ValueError("header shorter than 16 bytes")

    # Vendor legacy protocol: bytes[0:8] == bytes[8:16].
    if header[0:8] == header[8:16]:
        protocol = 0
        dev_types = [DEV_ICM42688, 0, 0, 0, 0]
        dev_sizes = [11, 0, 0, 0, 0]
        es = int.from_bytes(header[0:4], "big", signed=False)
        ee = int.from_bytes(header[4:8], "big", signed=False)
    else:
        protocol = header[0] >> 4
        dev_types = [
            ((header[0] & 0x0F) << 4) | ((header[1] & 0xF0) >> 4),
            header[2],
            ((header[3] & 0x0F) << 4) | ((header[4] & 0xF0) >> 4),
            header[5],
            ((header[6] & 0x0F) << 4) | ((header[7] & 0xF0) >> 4),
        ]
        dev_sizes = [
            header[1] & 0x0F,
            header[3] >> 4,
            header[4] & 0x0F,
            header[6] >> 4,
            header[7] & 0x0F,
        ]
        es = int.from_bytes(header[8:12], "big", signed=False)
        ee = int.from_bytes(header[12:16], "big", signed=False)

    active_groups = 0
    for dev, count in zip(dev_types, dev_sizes):
        if count == 0:
            continue
        if dev not in KNOWN_DEVICE_TYPES:
            raise ValueError(f"unsupported device type {dev} with count {count}")
        active_groups += count

    total_groups = 1 + active_groups
    if not (1 <= total_groups <= 17):
        raise ValueError(f"invalid total group count {total_groups}")

    exposure_us = (ee - es) & 0xFFFFFFFF
    # Guide gives 30/60 FPS and max exposures around 8.33/16.67 ms. Keep a
    # generous 1-second structural sanity bound to reject false headers.
    if exposure_us > 1_000_000:
        raise ValueError(f"implausible exposure duration {exposure_us} us")

    return HeaderInfo(
        protocol_type=protocol,
        device_types=dev_types,
        device_sizes=dev_sizes,
        exposure_start_raw_us=es,
        exposure_end_raw_us=ee,
        required_bytes=total_groups * 16,
        code_size=code_size,
        decoded_bytes=decoded_bytes,
    )


def _decode_with_unit_size(bgr: np.ndarray, unit_size: int) -> Tuple[bytes, HeaderInfo]:
    h = bgr.shape[0]
    buffer = bytearray()
    line_index = 0
    base_center_y = unit_size // 2

    while len(buffer) < 16:
        center_y = base_center_y + line_index * unit_size
        if center_y >= h:
            break
        buffer.extend(_decode_line_vendor(bgr, center_y, unit_size))
        line_index += 1
    if len(buffer) < 16:
        raise ValueError("not enough decoded bytes for header")

    header = _parse_header16(bytes(buffer[:16]), unit_size, len(buffer))

    while len(buffer) < header.required_bytes:
        center_y = base_center_y + line_index * unit_size
        if center_y >= h:
            break
        buffer.extend(_decode_line_vendor(bgr, center_y, unit_size))
        line_index += 1

    if len(buffer) < header.required_bytes:
        raise ValueError(
            f"decoded {len(buffer)} bytes, header requires {header.required_bytes}"
        )

    header.decoded_bytes = len(buffer)
    return bytes(buffer[: header.required_bytes]), header


def decode_embedded_frame_bytes(bgr: np.ndarray) -> Tuple[bytes, HeaderInfo]:
    """Decode embedded frame bytes, preferring the vendor's 4x4/8x8 detector."""
    preferred = detect_code_unit_size_vendor(bgr)
    order = [preferred, 8 if preferred == 4 else 4]
    errors: List[str] = []
    for unit_size in order:
        try:
            return _decode_with_unit_size(bgr, unit_size)
        except Exception as exc:
            errors.append(f"{unit_size}x{unit_size}: {exc}")
    raise ValueError("metadata decode failed; " + "; ".join(errors))


def _s16_be(b: bytes) -> int:
    return int.from_bytes(b, "big", signed=True)


def _s16_le(b: bytes) -> int:
    return int.from_bytes(b, "little", signed=True)


def decode_icm42688(block: bytes) -> ImuSample:
    if len(block) != 16:
        raise ValueError("ICM42688 block must be 16 bytes")
    t = int.from_bytes(block[0:4], "big", signed=False)
    ax_r = _s16_be(block[4:6])
    ay_r = _s16_be(block[6:8])
    az_r = _s16_be(block[8:10])
    gx_r = _s16_be(block[10:12])
    gy_r = _s16_be(block[12:14])
    gz_r = _s16_be(block[14:16])

    # Vendor demo explicitly calls AFS_4G, GFS_1000DPS.
    acc_mg_per_lsb = 4000.0 / 32768.0
    gyro_dps_per_lsb = 1000.0 / 32768.0

    valid = not ((ax_r == -1 and ay_r == -1 and az_r == -1) or gx_r == -32768)
    mg_to_mps2 = 9.80665 / 1000.0
    dps_to_rads = math.pi / 180.0

    return ImuSample(
        device_type=DEV_ICM42688,
        timestamp_raw_us=t,
        ax_mps2=ax_r * acc_mg_per_lsb * mg_to_mps2,
        ay_mps2=ay_r * acc_mg_per_lsb * mg_to_mps2,
        az_mps2=az_r * acc_mg_per_lsb * mg_to_mps2,
        gx_rads=gx_r * gyro_dps_per_lsb * dps_to_rads,
        gy_rads=gy_r * gyro_dps_per_lsb * dps_to_rads,
        gz_rads=gz_r * gyro_dps_per_lsb * dps_to_rads,
        valid=valid,
    )


def decode_lsm6dsv(block: bytes) -> ImuSample:
    if len(block) != 16:
        raise ValueError("LSM6DSV block must be 16 bytes")
    t = int.from_bytes(block[0:4], "big", signed=False)

    # Vendor V10005 correction: bytes 4..9 are gyro and 10..15 are accel;
    # each int16 is little-endian.
    gx_r = _s16_le(block[4:6])
    gy_r = _s16_le(block[6:8])
    gz_r = _s16_le(block[8:10])
    ax_r = _s16_le(block[10:12])
    ay_r = _s16_le(block[12:14])
    az_r = _s16_le(block[14:16])

    acc_mg_per_lsb = 4000.0 / 32768.0
    gyro_dps_per_lsb = 1000.0 / 32768.0
    mg_to_mps2 = 9.80665 / 1000.0
    dps_to_rads = math.pi / 180.0

    return ImuSample(
        device_type=DEV_LSM6DSV,
        timestamp_raw_us=t,
        ax_mps2=ax_r * acc_mg_per_lsb * mg_to_mps2,
        ay_mps2=ay_r * acc_mg_per_lsb * mg_to_mps2,
        az_mps2=az_r * acc_mg_per_lsb * mg_to_mps2,
        gx_rads=gx_r * gyro_dps_per_lsb * dps_to_rads,
        gy_rads=gy_r * gyro_dps_per_lsb * dps_to_rads,
        gz_rads=gz_r * gyro_dps_per_lsb * dps_to_rads,
        valid=True,
    )


def decode_imu_samples(frame_bytes: bytes, header: HeaderInfo) -> List[ImuSample]:
    samples: List[ImuSample] = []
    group_index = 1

    for dev, count in zip(header.device_types, header.device_sizes):
        if count == 0:
            continue
        for _ in range(count):
            block = frame_bytes[group_index * 16 : (group_index + 1) * 16]
            if len(block) != 16:
                raise ValueError("truncated device block")
            if dev == DEV_ICM42688:
                samples.append(decode_icm42688(block))
            elif dev == DEV_LSM6DSV:
                samples.append(decode_lsm6dsv(block))
            elif dev == DEV_AK09940:
                # Group consumed, but magnetometer is not MSCKF IMU input.
                pass
            group_index += 1
    return samples


def parse_vendor_hex_txt(path: Path) -> bytes:
    text = path.read_text(encoding="utf-8", errors="ignore")
    vals = [int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{1,2})", text)]
    if not vals:
        raise ValueError("no 0xNN bytes found")
    return bytes(vals)


def decode_raw_group_bytes(data: bytes) -> Tuple[bytes, HeaderInfo, List[ImuSample]]:
    if len(data) < 16:
        raise ValueError("raw data shorter than 16-byte header")
    header = _parse_header16(data[:16], code_size=0, decoded_bytes=len(data))
    if len(data) < header.required_bytes:
        raise ValueError(
            f"raw data has {len(data)} bytes, header requires {header.required_bytes}"
        )
    frame_bytes = data[: header.required_bytes]
    return frame_bytes, header, decode_imu_samples(frame_bytes, header)


# -----------------------------------------------------------------------------
# Stereo image layout helpers
# -----------------------------------------------------------------------------


def infer_meta_width(bgr: np.ndarray, max_width: int = 512) -> Optional[int]:
    """Heuristically infer the left coding-area width.

    The guide states that output resolution = effective image + coding area and
    that two sensors are horizontally concatenated. Prefer common equal sensor
    widths, then use an image-statistics boundary detector. Always verify the
    saved full_first/cam0_first/cam1_first images. Explicit --meta-width or
    --sensor-width is preferable for formal data collection.
    """
    _, w = bgr.shape[:2]
    common_sensor_widths = [
        3840, 2560, 2048, 1920, 1600, 1440, 1280, 1024,
        960, 800, 720, 640, 480, 320,
    ]
    candidates: List[Tuple[int, int]] = []
    for sensor_w in common_sensor_widths:
        meta = w - 2 * sensor_w
        if 0 < meta <= min(max_width, w // 3) and meta % 4 == 0:
            candidates.append((meta, sensor_w))
    if candidates:
        return min(candidates, key=lambda x: x[0])[0]

    search_w = min(max_width, w // 3)
    gray = cv2.cvtColor(bgr[:, :search_w], cv2.COLOR_BGR2GRAY)
    extreme = ((gray < 30) | (gray > 225)).mean(axis=0)
    for x in range(24, search_w - 16):
        prev = float(np.median(extreme[max(0, x - 12):x]))
        nxt = float(np.median(extreme[x:min(search_w, x + 16)]))
        if prev > 0.45 and nxt < 0.30 and ((w - x) % 2 == 0):
            return int(math.ceil(x / 8.0) * 8)
    return None


def resolve_meta_width(
    bgr: np.ndarray,
    meta_width_arg: str,
    sensor_width: Optional[int],
) -> Optional[int]:
    w = bgr.shape[1]
    if sensor_width is not None:
        meta = w - 2 * int(sensor_width)
        if meta <= 0:
            raise ValueError(
                f"--sensor-width {sensor_width} incompatible with full width {w}"
            )
        return meta
    if meta_width_arg != "auto":
        meta = int(meta_width_arg)
        if not (0 < meta < w):
            raise ValueError(f"invalid --meta-width {meta} for full width {w}")
        return meta
    return infer_meta_width(bgr)


def split_stereo(bgr: np.ndarray, meta_width: int) -> Tuple[np.ndarray, np.ndarray]:
    _, w = bgr.shape[:2]
    if meta_width < 0 or meta_width >= w:
        raise ValueError(f"invalid meta_width={meta_width} for width={w}")
    effective = bgr[:, meta_width:]
    if effective.shape[1] % 2 != 0:
        raise ValueError(
            f"effective width {effective.shape[1]} is not divisible by 2; "
            "set --meta-width/--sensor-width correctly"
        )
    half = effective.shape[1] // 2
    if half <= 0:
        raise ValueError("empty stereo images after split")
    return effective[:, :half].copy(), effective[:, half:].copy()


# -----------------------------------------------------------------------------
# Nori SDK wrapper
# -----------------------------------------------------------------------------


class NoriSDK:
    def __init__(self, so_path: str):
        self.so_path = str(Path(so_path).expanduser().resolve())
        try:
            self.lib = C.CDLL(self.so_path)
        except OSError as exc:
            raise RuntimeError(f"cannot load SDK shared library {self.so_path}: {exc}") from exc
        self._bind()
        self.initialized = False
        self.video_initialized: Dict[int, bool] = {}
        self.streaming: Dict[int, bool] = {}

    def _bind(self) -> None:
        L = self.lib
        L.Nori_Xvision_Init.argtypes = [C.c_uint32, C.POINTER(C.c_uint32)]
        L.Nori_Xvision_Init.restype = C.c_uint32
        L.Nori_Xvision_UnInit.argtypes = []
        L.Nori_Xvision_UnInit.restype = C.c_uint32

        L.Nori_Xvision_GetDeviceInfo.argtypes = [C.c_uint32, C.POINTER(DeviceInfo)]
        L.Nori_Xvision_GetDeviceInfo.restype = C.c_uint32
        if hasattr(L, "Nori_Xvision_GetVersion"):
            L.Nori_Xvision_GetVersion.argtypes = [C.c_uint32, C.POINTER(VersionInfo)]
            L.Nori_Xvision_GetVersion.restype = C.c_uint32

        L.Nori_Xvision_GetDeviceVideoInfoSize.argtypes = [C.c_uint32, C.POINTER(C.c_uint32)]
        L.Nori_Xvision_GetDeviceVideoInfoSize.restype = C.c_uint32
        L.Nori_Xvision_GetDeviceVideoInfo.argtypes = [C.c_uint32, C.c_uint32, C.POINTER(VideoInfo)]
        L.Nori_Xvision_GetDeviceVideoInfo.restype = C.c_uint32

        L.Nori_Xvision_DeviceVideoInit.argtypes = [C.c_uint32, VideoInfo]
        L.Nori_Xvision_DeviceVideoInit.restype = C.c_uint32
        L.Nori_Xvision_DeviceVideoUnInit.argtypes = [C.c_uint32]
        L.Nori_Xvision_DeviceVideoUnInit.restype = C.c_uint32

        # Vendor grab_image.cpp sets trigger mode to NON_TRIIGER_MODE after
        # DeviceVideoInit and before VideoStart.
        if hasattr(L, "Nori_Xvision_SetTriggerMode"):
            L.Nori_Xvision_SetTriggerMode.argtypes = [C.c_uint32, C.c_uint32]
            L.Nori_Xvision_SetTriggerMode.restype = C.c_uint32

        L.Nori_Xvision_VideoStart.argtypes = [C.c_uint32]
        L.Nori_Xvision_VideoStart.restype = C.c_uint32
        L.Nori_Xvision_VideoStop.argtypes = [C.c_uint32]
        L.Nori_Xvision_VideoStop.restype = C.c_uint32
        L.Nori_Xvision_GetFrameBuff.argtypes = [C.c_uint32, C.c_bool, C.c_uint32]
        L.Nori_Xvision_GetFrameBuff.restype = C.c_void_p
        L.Nori_Xvision_FreeFrameBuff.argtypes = [C.c_uint32, C.c_void_p]
        L.Nori_Xvision_FreeFrameBuff.restype = C.c_uint32

    @staticmethod
    def _check(ret: int, what: str) -> None:
        if ret != NORI_OK:
            raise RuntimeError(f"{what} failed: ret=0x{int(ret):08X}")

    def init(self) -> int:
        n = C.c_uint32(0)
        self._check(
            self.lib.Nori_Xvision_Init(NORI_USB_DEVICE, C.byref(n)),
            "Nori_Xvision_Init",
        )
        self.initialized = True
        return int(n.value)

    def get_device_info(self, device_id: int) -> DeviceInfo:
        x = DeviceInfo()
        self._check(self.lib.Nori_Xvision_GetDeviceInfo(device_id, C.byref(x)), "GetDeviceInfo")
        return x

    def get_version(self, device_id: int) -> Optional[VersionInfo]:
        if not hasattr(self.lib, "Nori_Xvision_GetVersion"):
            return None
        x = VersionInfo()
        self._check(self.lib.Nori_Xvision_GetVersion(device_id, C.byref(x)), "GetVersion")
        return x

    def get_modes(self, device_id: int) -> List[VideoInfo]:
        n = C.c_uint32(0)
        self._check(
            self.lib.Nori_Xvision_GetDeviceVideoInfoSize(device_id, C.byref(n)),
            "GetDeviceVideoInfoSize",
        )
        out: List[VideoInfo] = []
        for i in range(int(n.value)):
            x = VideoInfo()
            self._check(
                self.lib.Nori_Xvision_GetDeviceVideoInfo(device_id, i, C.byref(x)),
                f"GetDeviceVideoInfo({i})",
            )
            out.append(x)
        return out

    def start(self, device_id: int, mode: VideoInfo) -> None:
        self._check(self.lib.Nori_Xvision_DeviceVideoInit(device_id, mode), "DeviceVideoInit")
        self.video_initialized[device_id] = True

        if hasattr(self.lib, "Nori_Xvision_SetTriggerMode"):
            self._check(
                self.lib.Nori_Xvision_SetTriggerMode(device_id, NON_TRIIGER_MODE),
                "SetTriggerMode(NON_TRIIGER_MODE)",
            )

        self._check(self.lib.Nori_Xvision_VideoStart(device_id), "VideoStart")
        self.streaming[device_id] = True

    def get_frame(
        self, device_id: int, timeout_ms: int = 2000
    ) -> Tuple[int, FrameBufferPrefix, bytes, int]:
        ptr = self.lib.Nori_Xvision_GetFrameBuff(device_id, True, timeout_ms)
        host_receive_monotonic_ns = time.monotonic_ns()
        if not ptr:
            raise TimeoutError(f"GetFrameBuff timeout/failure after {timeout_ms} ms")
        prefix = C.cast(ptr, C.POINTER(FrameBufferPrefix)).contents
        try:
            if not prefix.pBufAddr or int(prefix.buff_Length) <= 0:
                raise RuntimeError("SDK returned empty frame buffer")
            raw = C.string_at(prefix.pBufAddr, int(prefix.buff_Length))
            snap = FrameBufferPrefix()
            C.memmove(C.byref(snap), C.byref(prefix), C.sizeof(FrameBufferPrefix))
            return int(ptr), snap, raw, host_receive_monotonic_ns
        except Exception:
            self.lib.Nori_Xvision_FreeFrameBuff(device_id, ptr)
            raise

    def free_frame(self, device_id: int, ptr: int) -> None:
        self._check(
            self.lib.Nori_Xvision_FreeFrameBuff(device_id, C.c_void_p(ptr)),
            "FreeFrameBuff",
        )

    def close(self) -> None:
        for device_id, started in list(self.streaming.items()):
            if started:
                try:
                    self.lib.Nori_Xvision_VideoStop(device_id)
                except Exception:
                    pass
                self.streaming[device_id] = False
        for device_id, inited in list(self.video_initialized.items()):
            if inited:
                try:
                    self.lib.Nori_Xvision_DeviceVideoUnInit(device_id)
                except Exception:
                    pass
                self.video_initialized[device_id] = False
        if self.initialized:
            try:
                self.lib.Nori_Xvision_UnInit()
            except Exception:
                pass
            self.initialized = False


# -----------------------------------------------------------------------------
# Frame conversion
# -----------------------------------------------------------------------------


def frame_bytes_to_bgr(raw: bytes, info: VideoInfo) -> np.ndarray:
    w = int(info.u_Width)
    h = int(info.u_Height)
    fmt = int(info.u_Format)

    if fmt == VIDEO_MEDIA_TYPE_YUYV:
        expected = w * h * 2
        if len(raw) < expected:
            raise ValueError(f"YUYV frame length {len(raw)} < expected {expected}")
        # Matches vendor grab_callback_opencv_display.cpp exactly.
        yuyv = np.frombuffer(raw[:expected], dtype=np.uint8).reshape(h, w, 2)
        return cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUY2)

    if fmt == VIDEO_MEDIA_TYPE_MJPG:
        enc = np.frombuffer(raw, dtype=np.uint8)
        bgr = cv2.imdecode(enc, cv2.IMREAD_COLOR)
        if bgr is None:
            raise ValueError("cv2.imdecode failed for MJPG frame")
        return bgr

    raise ValueError(f"unsupported video format 0x{fmt:08X} ({fourcc_to_str(fmt)})")


# -----------------------------------------------------------------------------
# Offline validation
# -----------------------------------------------------------------------------


def print_header_and_imus(header: HeaderInfo, imus: Sequence[ImuSample], label: str) -> None:
    print(
        f"[{label}] protocol={header.protocol_type}, types={header.device_types}, "
        f"counts={header.device_sizes}, ES={header.exposure_start_raw_us} us, "
        f"EE={header.exposure_end_raw_us} us, "
        f"exposure={(header.exposure_end_raw_us-header.exposure_start_raw_us)&0xffffffff} us"
    )
    print(f"[{label}] decoded IMU samples={len(imus)}")
    for i, s in enumerate(imus[:20]):
        anorm = math.sqrt(s.ax_mps2**2 + s.ay_mps2**2 + s.az_mps2**2)
        print(
            f"  IMU[{i:02d}] {DEVICE_NAMES.get(s.device_type,s.device_type)} "
            f"t={s.timestamp_raw_us} us "
            f"a=({s.ax_mps2:+.4f},{s.ay_mps2:+.4f},{s.az_mps2:+.4f}) m/s^2 "
            f"|a|={anorm:.4f} "
            f"w=({s.gx_rads:+.6f},{s.gy_rads:+.6f},{s.gz_rads:+.6f}) rad/s "
            f"valid={s.valid}"
        )
    if len(imus) >= 2:
        dts = [
            (imus[i + 1].timestamp_raw_us - imus[i].timestamp_raw_us) & 0xFFFFFFFF
            for i in range(len(imus) - 1)
        ]
        med = statistics.median(dts)
        if med > 0:
            print(f"[{label}] IMU median dt={med:.1f} us -> {1e6/med:.2f} Hz")


def print_decoded_frame(bgr: np.ndarray, label: str = "OFFLINE") -> None:
    frame_bytes, header = decode_embedded_frame_bytes(bgr)
    imus = decode_imu_samples(frame_bytes, header)
    print(f"[{label}] image={bgr.shape[1]}x{bgr.shape[0]} code={header.code_size}x{header.code_size}")
    print_header_and_imus(header, imus, label)


def print_decoded_raw_txt(path: Path) -> None:
    data = parse_vendor_hex_txt(path)
    frame_bytes, header, imus = decode_raw_group_bytes(data)
    print(f"[IMU-TXT] bytes={len(data)}, used={len(frame_bytes)}")
    print_header_and_imus(header, imus, "IMU-TXT")


# -----------------------------------------------------------------------------
# Live test / recorder
# -----------------------------------------------------------------------------


def choose_auto_mode(modes: List[VideoInfo]) -> int:
    """Conservative first-test mode: first YUYV mode in vendor list, else 0."""
    for i, m in enumerate(modes):
        if int(m.u_Format) == VIDEO_MEDIA_TYPE_YUYV:
            return i
    return 0


def select_camera_timestamp_us(es_us: int, ee_us: int, policy: str) -> int:
    if policy == "start":
        return es_us
    if policy == "end":
        return ee_us
    return (es_us + ee_us) // 2


def run_live(args) -> int:
    sdk = NoriSDK(args.sdk)
    out_root = Path(args.output).expanduser().resolve() / datetime.now().strftime(
        "nori_test_%Y%m%d_%H%M%S"
    )

    frame_csv = imu_csv = stereo_csv = meta_csv = None
    frame_writer = imu_writer = stereo_writer = meta_writer = None

    stats = {
        "format_version": 2,
        "sdk_path": str(Path(args.sdk).expanduser().resolve()),
        "frames_received": 0,
        "metadata_ok": 0,
        "metadata_fail": 0,
        "imu_written": 0,
        "imu_invalid": 0,
        "imu_duplicates": 0,
        "imu_old_or_reordered": 0,
        "frame_index_gaps": 0,
        "frame_index_duplicate_or_backward": 0,
        "camera_timestamp_nonmonotonic": 0,
        "selected_meta_width": None,
        "mode": None,
        "camera_timestamp_policy": args.camera_timestamp,
        "timestamp_clock": "embedded_device_32bit_us_unwrapped_on_ES; EE/IMU lifted_to_same_epoch",
    }

    try:
        ndev = sdk.init()
        print(f"[SDK] {args.sdk}")
        print(f"[ABI] pointer={C.sizeof(C.c_void_p)*8}-bit, frame_prefix={C.sizeof(FrameBufferPrefix)} B")
        print(f"[SDK] devices={ndev}")
        if ndev == 0:
            print("[FATAL] No Nori USB camera found")
            return 2
        if args.device < 0 or args.device >= ndev:
            raise ValueError(f"--device {args.device} outside 0..{ndev-1}")

        for did in range(ndev):
            di = sdk.get_device_info(did)
            print(
                f"[DEV {did}] VID:PID={di.idVendor:04x}:{di.idProduct:04x} "
                f"product='{c_string_from_ubytes(di.iProduct)}' "
                f"serial='{c_string_from_ubytes(di.iSerialNumber)}' "
                f"node='{c_string_from_chars(di.device)}'"
            )
            try:
                vi = sdk.get_version(did)
                if vi:
                    print(
                        f"         SDK={c_string_from_ubytes(vi.SDKVersion)} "
                        f"DeviceType={c_string_from_ubytes(vi.DeviceType)} "
                        f"ISP={c_string_from_ubytes(vi.ISPVersion)} "
                        f"FPGA={c_string_from_ubytes(vi.FPGAVersion)}"
                    )
            except Exception as exc:
                print(f"         [WARN] GetVersion: {exc}")

        modes = sdk.get_modes(args.device)
        print("[MODES]")
        for i, m in enumerate(modes):
            print(
                f"  [{i:02d}] {fourcc_to_str(int(m.u_Format))} "
                f"{int(m.u_Width)}x{int(m.u_Height)} @ {float(m.f_Fps):.3f} fps"
            )

        if args.list:
            return 0
        if not modes:
            raise RuntimeError("camera reports no video modes")

        if args.mode_index is None:
            mode_index = choose_auto_mode(modes)
            print(f"[MODE] no --mode-index supplied; conservative auto selected {mode_index}")
        else:
            mode_index = args.mode_index
        if mode_index < 0 or mode_index >= len(modes):
            raise ValueError(f"--mode-index {mode_index} outside 0..{len(modes)-1}")

        mode = modes[mode_index]
        stats["mode"] = {
            "index": mode_index,
            "format": fourcc_to_str(int(mode.u_Format)),
            "width": int(mode.u_Width),
            "height": int(mode.u_Height),
            "fps": float(mode.f_Fps),
        }
        print(
            f"[MODE] {mode_index}: {fourcc_to_str(int(mode.u_Format))} "
            f"{int(mode.u_Width)}x{int(mode.u_Height)} @ {float(mode.f_Fps):.3f} fps"
        )
        if int(mode.u_Format) == VIDEO_MEDIA_TYPE_MJPG:
            print("[WARN] MJPG selected. Prefer YUYV for first coding-area/IMU validation.")

        # Only create output after SDK/device/mode checks have passed.
        out_root.mkdir(parents=True, exist_ok=True)
        (out_root / "snapshots").mkdir(exist_ok=True)
        if args.save_all:
            (out_root / "cam0").mkdir(exist_ok=True)
            (out_root / "cam1").mkdir(exist_ok=True)

        frame_csv = open(out_root / "frames.csv", "w", newline="", buffering=1)
        frame_writer = csv.writer(frame_csv)
        frame_writer.writerow([
            "frame_index",
            "sdk_frame_time_ns",
            "host_receive_monotonic_ns",
            "exposure_start_raw_us",
            "exposure_end_raw_us",
            "exposure_start_unwrapped_us",
            "exposure_end_unwrapped_us",
            "camera_timestamp_ns",
            "camera_timestamp_monotonic",
            "metadata_code_size",
            "imu_samples_in_frame",
            "new_imu_samples_written",
            "nearest_imu_to_es_us",
            "nearest_imu_to_ee_us",
            "meta_width",
        ])

        imu_csv = open(out_root / "imu.csv", "w", newline="", buffering=1)
        imu_writer = csv.writer(imu_csv)
        imu_writer.writerow([
            "timestamp_ns",
            "gx_rads", "gy_rads", "gz_rads",
            "ax_mps2", "ay_mps2", "az_mps2",
            "device_type",
            "source_frame_index",
            "raw_timestamp_us",
        ])

        stereo_csv = open(out_root / "stereo.csv", "w", newline="", buffering=1)
        stereo_writer = csv.writer(stereo_csv)
        stereo_writer.writerow(["timestamp_ns", "cam0_path", "cam1_path", "frame_index"])

        if args.save_meta_hex:
            meta_csv = open(out_root / "metadata_raw.csv", "w", newline="", buffering=1)
            meta_writer = csv.writer(meta_csv)
            meta_writer.writerow(["frame_index", "decoded_bytes_hex"])

        sdk.start(args.device, mode)
        print("[RUN] video started; NON_TRIGGER mode set like vendor grab_image.cpp")

        es_unwrap = TimestampUnwrapper32()
        epoch_bias_us = 0
        first_clock_frame = True
        last_imu_us: Optional[int] = None
        last_camera_us: Optional[int] = None
        last_frame_index: Optional[int] = None

        camera_times_ns: List[int] = []
        sdk_times_ns: List[int] = []
        host_times_ns: List[int] = []
        imu_times_ns: List[int] = []
        nearest_es_us_values: List[float] = []
        nearest_ee_us_values: List[float] = []
        accel_norm_values: List[float] = []
        gyro_norm_values: List[float] = []

        inferred_meta_width: Optional[int] = None
        t0 = time.monotonic()
        last_print = 0.0

        while True:
            if args.duration > 0 and (time.monotonic() - t0) >= args.duration:
                break

            ptr = None
            try:
                ptr, fr, raw, host_rx_ns = sdk.get_frame(
                    args.device, timeout_ms=args.timeout_ms
                )
                bgr = frame_bytes_to_bgr(raw, fr.PixFormat)
            finally:
                if ptr is not None:
                    sdk.free_frame(args.device, ptr)

            stats["frames_received"] += 1
            frame_index = int(fr.index)
            if last_frame_index is not None:
                if frame_index > last_frame_index + 1:
                    stats["frame_index_gaps"] += frame_index - last_frame_index - 1
                elif frame_index <= last_frame_index:
                    stats["frame_index_duplicate_or_backward"] += 1
            last_frame_index = frame_index

            if stats["frames_received"] == 1:
                if not cv2.imwrite(str(out_root / "snapshots" / "full_first.png"), bgr):
                    print("[WARN] failed to save snapshots/full_first.png")

            try:
                frame_bytes, header = decode_embedded_frame_bytes(bgr)
                imus = decode_imu_samples(frame_bytes, header)
                stats["metadata_ok"] += 1
            except Exception as exc:
                stats["metadata_fail"] += 1
                if stats["metadata_fail"] <= 10:
                    print(f"[META FAIL] frame={frame_index}: {exc}")
                    cv2.imwrite(
                        str(out_root / "snapshots" / f"metadata_fail_{frame_index}.png"),
                        bgr,
                    )
                if args.preview:
                    cv2.imshow("Nori full frame (metadata fail)", bgr)
                    if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                        break
                if args.strict:
                    raise RuntimeError(f"metadata decode failed at frame {frame_index}: {exc}")
                continue

            if meta_writer is not None:
                meta_writer.writerow([frame_index, frame_bytes.hex()])

            # One shared 32-bit-us clock: independently unwrap ES only.
            es_core = es_unwrap.update(header.exposure_start_raw_us)
            exposure_us = (
                header.exposure_end_raw_us - header.exposure_start_raw_us
            ) & 0xFFFFFFFF
            es_u = es_core + epoch_bias_us
            ee_u = es_u + exposure_us
            frame_ref_u = (es_u + ee_u) // 2

            # Rare edge case: recording starts immediately after a hardware
            # rollover while the same frame still contains one sample just before
            # rollover. Inspect only the first frame and, if needed, shift the
            # entire device epoch by one MOD. Relative timing is unchanged.
            if first_clock_frame:
                prelim_imu_us = [
                    lift_u32_near(s.timestamp_raw_us, frame_ref_u)
                    for s in imus
                    if s.valid
                ]
                if prelim_imu_us and min([es_u, ee_u] + prelim_imu_us) < 0:
                    epoch_bias_us += U32_MOD
                    es_u += U32_MOD
                    ee_u += U32_MOD
                    frame_ref_u += U32_MOD
                first_clock_frame = False

            camera_us = select_camera_timestamp_us(es_u, ee_u, args.camera_timestamp)
            camera_ts_ns = camera_us * 1000
            camera_monotonic = last_camera_us is None or camera_us > last_camera_us
            if not camera_monotonic:
                stats["camera_timestamp_nonmonotonic"] += 1
                print(
                    f"[TIME WARN] camera timestamp non-increasing at frame={frame_index}: "
                    f"{camera_us} <= {last_camera_us} us"
                )
                if args.strict:
                    raise RuntimeError("camera timestamp is not strictly increasing")
            else:
                last_camera_us = camera_us
                camera_times_ns.append(camera_ts_ns)

            sdk_ns = sdk_frame_time_ns(fr.Frame_Time)
            if sdk_ns > 0:
                sdk_times_ns.append(sdk_ns)
            host_times_ns.append(host_rx_ns)

            # Resolve layout once, after a valid metadata frame.
            if inferred_meta_width is None:
                inferred_meta_width = resolve_meta_width(
                    bgr, args.meta_width, args.sensor_width
                )
                stats["selected_meta_width"] = inferred_meta_width
                if inferred_meta_width is None:
                    print(
                        "[WARN] could not infer coding-area width; stereo split disabled. "
                        "Use --meta-width or --sensor-width after inspecting full_first.png."
                    )
                else:
                    print(f"[META] coding-area width = {inferred_meta_width} px")
                    try:
                        c0, c1 = split_stereo(bgr, inferred_meta_width)
                        print(
                            f"[STEREO] candidate split cam0={c0.shape[1]}x{c0.shape[0]}, "
                            f"cam1={c1.shape[1]}x{c1.shape[0]}"
                        )
                        cv2.imwrite(str(out_root / "snapshots" / "cam0_first.png"), c0)
                        cv2.imwrite(str(out_root / "snapshots" / "cam1_first.png"), c1)
                    except Exception as exc:
                        print(f"[SPLIT WARN] initial split failed: {exc}")
                        inferred_meta_width = None
                        stats["selected_meta_width"] = None

            # Align every IMU timestamp to the current camera epoch. Recompute
            # from raw now that any first-frame epoch bias is finalized.
            frame_ref_u = (es_u + ee_u) // 2
            valid_samples: List[Tuple[ImuSample, int]] = []
            for sample in imus:
                if not sample.valid:
                    stats["imu_invalid"] += 1
                    continue
                t_us = lift_u32_near(sample.timestamp_raw_us, frame_ref_u)
                valid_samples.append((sample, t_us))

            if valid_samples:
                nearest_es = min(abs(t - es_u) for _, t in valid_samples)
                nearest_ee = min(abs(t - ee_u) for _, t in valid_samples)
                nearest_es_us_values.append(float(nearest_es))
                nearest_ee_us_values.append(float(nearest_ee))
            else:
                nearest_es = nearest_ee = None

            new_imu_count = 0
            for sample, t_us in valid_samples:
                if last_imu_us is not None:
                    if t_us == last_imu_us:
                        stats["imu_duplicates"] += 1
                        continue
                    if t_us < last_imu_us:
                        stats["imu_old_or_reordered"] += 1
                        continue
                last_imu_us = t_us
                t_ns = t_us * 1000
                imu_times_ns.append(t_ns)
                anorm = math.sqrt(
                    sample.ax_mps2**2 + sample.ay_mps2**2 + sample.az_mps2**2
                )
                wnorm = math.sqrt(
                    sample.gx_rads**2 + sample.gy_rads**2 + sample.gz_rads**2
                )
                accel_norm_values.append(anorm)
                gyro_norm_values.append(wnorm)
                imu_writer.writerow([
                    t_ns,
                    f"{sample.gx_rads:.12g}",
                    f"{sample.gy_rads:.12g}",
                    f"{sample.gz_rads:.12g}",
                    f"{sample.ax_mps2:.12g}",
                    f"{sample.ay_mps2:.12g}",
                    f"{sample.az_mps2:.12g}",
                    DEVICE_NAMES.get(sample.device_type, str(sample.device_type)),
                    frame_index,
                    sample.timestamp_raw_us,
                ])
                stats["imu_written"] += 1
                new_imu_count += 1

            frame_writer.writerow([
                frame_index,
                sdk_ns,
                host_rx_ns,
                header.exposure_start_raw_us,
                header.exposure_end_raw_us,
                es_u,
                ee_u,
                camera_ts_ns,
                int(camera_monotonic),
                header.code_size,
                len(imus),
                new_imu_count,
                "" if nearest_es is None else nearest_es,
                "" if nearest_ee is None else nearest_ee,
                "" if inferred_meta_width is None else inferred_meta_width,
            ])

            cam0 = cam1 = None
            if inferred_meta_width is not None:
                try:
                    cam0, cam1 = split_stereo(bgr, inferred_meta_width)
                    if args.save_all and camera_monotonic:
                        name = f"{camera_ts_ns}.png"
                        p0 = out_root / "cam0" / name
                        p1 = out_root / "cam1" / name
                        ok0 = cv2.imwrite(
                            str(p0), cam0, [cv2.IMWRITE_PNG_COMPRESSION, 1]
                        )
                        ok1 = cv2.imwrite(
                            str(p1), cam1, [cv2.IMWRITE_PNG_COMPRESSION, 1]
                        )
                        if not (ok0 and ok1):
                            raise IOError(f"cv2.imwrite failed: cam0={ok0}, cam1={ok1}")
                        stereo_writer.writerow([
                            camera_ts_ns,
                            str(Path("cam0") / name),
                            str(Path("cam1") / name),
                            frame_index,
                        ])
                except Exception as exc:
                    print(f"[SPLIT/SAVE WARN] frame={frame_index}: {exc}")
                    if args.strict:
                        raise

            now = time.monotonic()
            if now - last_print >= 1.0:
                last_print = now
                anorm = None
                wnorm = None
                if valid_samples:
                    s = valid_samples[-1][0]
                    anorm = math.sqrt(s.ax_mps2**2 + s.ay_mps2**2 + s.az_mps2**2)
                    wnorm = math.sqrt(s.gx_rads**2 + s.gy_rads**2 + s.gz_rads**2)
                dev_desc = ",".join(
                    f"{DEVICE_NAMES.get(d,d)}x{n}"
                    for d, n in zip(header.device_types, header.device_sizes)
                    if n
                ) or "none"
                sync_txt = ""
                if nearest_es is not None and nearest_ee is not None:
                    sync_txt = f" dES={nearest_es}us dEE={nearest_ee}us"
                print(
                    f"[LIVE] idx={frame_index} frame={bgr.shape[1]}x{bgr.shape[0]} "
                    f"code={header.code_size}x{header.code_size} devices={dev_desc} "
                    f"ES={header.exposure_start_raw_us} EE={header.exposure_end_raw_us} "
                    f"IMU/frame={len(imus)} new={new_imu_count}{sync_txt}" +
                    (f" |a|={anorm:.3f}m/s^2 |w|={wnorm:.4f}rad/s" if anorm is not None else "")
                )

            if args.preview:
                if cam0 is not None and cam1 is not None:
                    view = np.hstack([cam0, cam1])
                    if view.shape[1] > 1600:
                        scale = 1600 / view.shape[1]
                        view = cv2.resize(view, None, fx=scale, fy=scale)
                    cv2.imshow("Nori stereo candidate (cam0 | cam1)", view)
                else:
                    view = bgr
                    if view.shape[1] > 1600:
                        scale = 1600 / view.shape[1]
                        view = cv2.resize(view, None, fx=scale, fy=scale)
                    cv2.imshow("Nori full frame", view)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break

        elapsed = max(1e-9, time.monotonic() - t0)
        host_loop_hz = stats["frames_received"] / elapsed
        embedded_camera_hz = median_rate_hz_ns(camera_times_ns)
        sdk_camera_hz = median_rate_hz_ns(sdk_times_ns)
        imu_hz = median_rate_hz_ns(imu_times_ns)

        stats["elapsed_s"] = elapsed
        stats["host_loop_rate_hz"] = host_loop_hz
        stats["embedded_camera_median_rate_hz"] = embedded_camera_hz
        stats["sdk_frame_time_median_rate_hz"] = sdk_camera_hz
        stats["imu_median_rate_hz"] = imu_hz
        stats["nearest_imu_to_es_us"] = {
            "median": percentile(nearest_es_us_values, 50),
            "p95": percentile(nearest_es_us_values, 95),
            "max": max(nearest_es_us_values) if nearest_es_us_values else None,
        }
        stats["nearest_imu_to_ee_us"] = {
            "median": percentile(nearest_ee_us_values, 50),
            "p95": percentile(nearest_ee_us_values, 95),
            "max": max(nearest_ee_us_values) if nearest_ee_us_values else None,
        }
        stats["imu_accel_norm_mps2"] = {
            "median": percentile(accel_norm_values, 50),
            "p05": percentile(accel_norm_values, 5),
            "p95": percentile(accel_norm_values, 95),
        }
        stats["imu_gyro_norm_rads"] = {
            "median": percentile(gyro_norm_values, 50),
            "p95": percentile(gyro_norm_values, 95),
        }

        print("\n========== TEST SUMMARY ==========")
        print(f"output                         : {out_root}")
        print(f"frames received                : {stats['frames_received']}")
        print(f"metadata decode OK             : {stats['metadata_ok']}")
        print(f"metadata decode FAIL           : {stats['metadata_fail']}")
        print(f"frame index gaps               : {stats['frame_index_gaps']}")
        print(f"frame index dup/backward       : {stats['frame_index_duplicate_or_backward']}")
        print(f"camera timestamp nonmonotonic  : {stats['camera_timestamp_nonmonotonic']}")
        print(f"IMU samples written            : {stats['imu_written']}")
        print(f"IMU invalid                    : {stats['imu_invalid']}")
        print(f"IMU duplicates                 : {stats['imu_duplicates']}")
        print(f"IMU old/reordered              : {stats['imu_old_or_reordered']}")
        print(f"host capture loop rate         : {host_loop_hz:.3f} Hz")
        print(
            "embedded camera median rate     : " +
            (f"{embedded_camera_hz:.3f} Hz" if embedded_camera_hz else "n/a")
        )
        print(
            "SDK Frame_Time median rate      : " +
            (f"{sdk_camera_hz:.3f} Hz" if sdk_camera_hz else "n/a")
        )
        print(
            "IMU median rate                 : " +
            (f"{imu_hz:.3f} Hz" if imu_hz else "n/a")
        )
        print(f"coding-area width              : {stats['selected_meta_width']}")
        if nearest_es_us_values:
            print(
                f"nearest IMU to ES median/p95   : "
                f"{percentile(nearest_es_us_values,50):.1f}/"
                f"{percentile(nearest_es_us_values,95):.1f} us"
            )
        if nearest_ee_us_values:
            print(
                f"nearest IMU to EE median/p95   : "
                f"{percentile(nearest_ee_us_values,50):.1f}/"
                f"{percentile(nearest_ee_us_values,95):.1f} us"
            )
        if accel_norm_values:
            print(f"IMU |a| median                : {percentile(accel_norm_values,50):.4f} m/s^2")
        if gyro_norm_values:
            print(f"IMU |w| median                : {percentile(gyro_norm_values,50):.6f} rad/s")
        print("==================================")

        with open(out_root / "summary.json", "w", encoding="utf-8") as f:
            json.dump(stats, f, indent=2, ensure_ascii=False)

        return 0

    except KeyboardInterrupt:
        print("\n[RUN] Ctrl+C")
        return 130
    finally:
        for fp in (frame_csv, imu_csv, stereo_csv, meta_csv):
            if fp is not None:
                fp.close()
        if args.preview:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        sdk.close()


# -----------------------------------------------------------------------------
# CLI / SDK discovery
# -----------------------------------------------------------------------------


def sdk_arch_dir() -> str:
    machine = platform.machine().lower()
    if machine in {"x86_64", "amd64"}:
        return "x64"
    if machine in {"i386", "i486", "i586", "i686", "x86"}:
        return "x86"
    if machine in {"aarch64", "arm64"}:
        return "arm64"
    if machine.startswith("arm"):
        return "arm32"
    return "x64"


def find_default_sdk() -> Optional[str]:
    here = Path(__file__).resolve().parent
    arch = sdk_arch_dir()
    candidates = []
    env = os.environ.get("NORI_SDK_SO")
    if env:
        candidates.append(Path(env).expanduser())
    candidates.extend([
        # Corrected uploaded bundle layout.
        here / "Linux" / "Libraries" / arch / "libNori_Xvision_Std.so",
        here / "Linux" / "Samples" / "build" / arch / "libNori_Xvision_Std.so",
        # Other common unpack layouts.
        here / "Libraries" / arch / "libNori_Xvision_Std.so",
        here / "_Linux ..10" / "Libraries" / arch / "libNori_Xvision_Std.so",
        here / "nori_sdk" / "_Linux ..10" / "Libraries" / arch / "libNori_Xvision_Std.so",
    ])
    for p in candidates:
        if p.exists():
            return str(p.resolve())
    return None


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Read/test Nori horizontal stereo + embedded IMU"
    )
    p.add_argument("--sdk", default=find_default_sdk(), help="path to libNori_Xvision_Std.so")
    p.add_argument("--device", type=int, default=0, help="Nori device index")
    p.add_argument("--list", action="store_true", help="list devices/video modes and exit")
    p.add_argument("--mode-index", type=int, default=None, help="video mode index shown by --list")
    p.add_argument("--duration", type=float, default=10.0, help="seconds; <=0 means until q/Ctrl+C")
    p.add_argument("--timeout-ms", type=int, default=2000, help="GetFrameBuff timeout")
    p.add_argument("--preview", action="store_true", help="show live preview")
    p.add_argument("--save-all", action="store_true", help="save all split stereo images as PNG")
    p.add_argument("--save-meta-hex", action="store_true", help="save decoded metadata bytes per frame")
    p.add_argument("--output", default="./datasets", help="output root")
    p.add_argument(
        "--meta-width",
        default="auto",
        help="coding-area width in pixels or 'auto'",
    )
    p.add_argument(
        "--sensor-width",
        type=int,
        default=None,
        help="known width of ONE camera view; meta width becomes full_width-2*sensor_width",
    )
    p.add_argument(
        "--camera-timestamp",
        choices=["start", "mid", "end"],
        default="start",
        help="canonical stereo timestamp. Raw ES/EE are always preserved; default=start",
    )
    p.add_argument("--strict", action="store_true", help="fail on metadata/timestamp/split errors")
    p.add_argument("--bmp", default=None, help="offline decode vendor/sample BMP/PNG and exit")
    p.add_argument("--imu-txt", default=None, help="offline decode vendor 0xNN imu.txt and exit")
    return p


def main() -> int:
    args = build_parser().parse_args()

    if args.bmp:
        bgr = cv2.imread(str(Path(args.bmp).expanduser()), cv2.IMREAD_COLOR)
        if bgr is None:
            print(f"[FATAL] cannot read image: {args.bmp}")
            return 2
        print_decoded_frame(bgr, "OFFLINE")
        mw = resolve_meta_width(bgr, args.meta_width, args.sensor_width)
        print(f"[OFFLINE] inferred/selected coding-area width={mw}")
        if mw is not None:
            try:
                c0, c1 = split_stereo(bgr, mw)
                print(
                    f"[OFFLINE] cam0={c0.shape[1]}x{c0.shape[0]} "
                    f"cam1={c1.shape[1]}x{c1.shape[0]}"
                )
            except Exception as exc:
                print(f"[OFFLINE] split warning: {exc}")
        return 0

    if args.imu_txt:
        try:
            print_decoded_raw_txt(Path(args.imu_txt).expanduser())
            return 0
        except Exception as exc:
            print(f"[FATAL] imu.txt decode failed: {exc}")
            return 2

    if not args.sdk:
        print(
            "[FATAL] SDK .so not found automatically. Expected e.g. "
            "./Linux/Libraries/x64/libNori_Xvision_Std.so or pass --sdk PATH"
        )
        return 2
    if not Path(args.sdk).exists():
        print(f"[FATAL] SDK .so does not exist: {args.sdk}")
        return 2

    try:
        return run_live(args)
    except Exception as exc:
        print(f"[FATAL] {type(exc).__name__}: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
