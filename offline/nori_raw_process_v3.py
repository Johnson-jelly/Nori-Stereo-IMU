#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offline decoder/exporter for sessions recorded by nori_raw_capture_v3.py.

This stage is deliberately offline. It may spend as much CPU/time as needed on:
  * MJPEG -> BGR decode
  * embedded timestamp/IMU decode
  * 32-bit-us rollover handling
  * stereo split
  * PNG encoding
  * IMU continuity diagnostics

Input session:
    raw_frames.bin
    raw_index.csv
    capture_summary.json

Output (default <session>/processed):
    cam0/<timestamp_ns>.png
    cam1/<timestamp_ns>.png
    frames.csv
    stereo.csv
    imu.csv
    processed_summary.json

The output IMU columns use EuRoC/VINS physical units:
    timestamp_ns, gx, gy, gz [rad/s], ax, ay, az [m/s^2]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from nori_stereo_imu_test import (
    DEVICE_NAMES,
    TimestampUnwrapper32,
    VideoInfo,
    decode_embedded_frame_bytes,
    decode_imu_samples,
    frame_bytes_to_bgr,
    lift_u32_near,
    resolve_meta_width,
    select_camera_timestamp_us,
    split_stereo,
)


def percentile(values: Sequence[float], q: float) -> Optional[float]:
    if not values:
        return None
    return float(np.percentile(np.asarray(values, dtype=np.float64), q))


def rate_from_median_us(times_us: Sequence[int]) -> Optional[float]:
    if len(times_us) < 2:
        return None
    dts = [b - a for a, b in zip(times_us[:-1], times_us[1:]) if b > a]
    if not dts:
        return None
    med = statistics.median(dts)
    return 1e6 / med if med > 0 else None


def load_index(path: Path) -> List[dict]:
    rows: List[dict] = []
    with open(path, "r", newline="") as f:
        r = csv.DictReader(f)
        for row in r:
            rows.append(row)
    if not rows:
        raise RuntimeError(f"no frame rows in {path}")
    return rows


def parse_u_format(text: str) -> int:
    text = str(text).strip()
    return int(text, 16) if text.lower().startswith("0x") else int(text)


def make_video_info(row: dict) -> VideoInfo:
    v = VideoInfo()
    v.u_Format = parse_u_format(row["u_format"])
    v.u_Width = int(row["width"])
    v.u_Height = int(row["height"])
    v.f_Fps = float(row["nominal_fps"])
    return v


def imu_gap_diagnostics(imu_us: Sequence[int]) -> dict:
    dts = [b - a for a, b in zip(imu_us[:-1], imu_us[1:]) if b > a]
    if not dts:
        return {
            "median_dt_us": None,
            "median_rate_hz": None,
            "p95_dt_us": None,
            "p99_dt_us": None,
            "max_dt_us": None,
            "gap_gt_1p5x_count": 0,
            "gap_gt_2x_count": 0,
            "gap_gt_5x_count": 0,
            "estimated_missing_samples": 0,
        }

    med = float(statistics.median(dts))
    estimated_missing = 0
    for dt in dts:
        if med > 0 and dt > 1.5 * med:
            estimated_missing += max(0, int(round(dt / med)) - 1)
    return {
        "median_dt_us": med,
        "median_rate_hz": 1e6 / med if med > 0 else None,
        "p95_dt_us": percentile(dts, 95),
        "p99_dt_us": percentile(dts, 99),
        "max_dt_us": max(dts),
        "gap_gt_1p5x_count": sum(dt > 1.5 * med for dt in dts),
        "gap_gt_2x_count": sum(dt > 2.0 * med for dt in dts),
        "gap_gt_5x_count": sum(dt > 5.0 * med for dt in dts),
        "estimated_missing_samples": estimated_missing,
    }


def run(args) -> int:
    session = Path(args.session).expanduser().resolve()
    raw_path = session / "raw_frames.bin"
    index_path = session / "raw_index.csv"
    capture_summary_path = session / "capture_summary.json"
    if not raw_path.exists() or not index_path.exists():
        raise RuntimeError("session must contain raw_frames.bin and raw_index.csv")

    rows = load_index(index_path)
    output = Path(args.output).expanduser().resolve() if args.output else session / "processed"
    output.mkdir(parents=True, exist_ok=True)
    cam0_dir = output / "cam0"
    cam1_dir = output / "cam1"
    cam0_dir.mkdir(exist_ok=True)
    cam1_dir.mkdir(exist_ok=True)

    capture_summary = None
    if capture_summary_path.exists():
        capture_summary = json.loads(capture_summary_path.read_text(encoding="utf-8"))
        if not capture_summary.get("capture_pass", False):
            print("[WARN] capture_summary.json says CAPTURE CONTRACT = FAIL")
            if args.require_capture_pass:
                raise RuntimeError("refusing to process failed raw capture (--require-capture-pass)")

    frames_fp = open(output / "frames.csv", "w", newline="", buffering=1024 * 1024)
    stereo_fp = open(output / "stereo.csv", "w", newline="", buffering=1024 * 1024)
    imu_fp = open(output / "imu.csv", "w", newline="", buffering=1024 * 1024)
    meta_fp = (
        open(output / "metadata_raw.csv", "w", newline="", buffering=1024 * 1024)
        if args.save_meta_hex
        else None
    )

    frames_w = csv.writer(frames_fp)
    stereo_w = csv.writer(stereo_fp)
    imu_w = csv.writer(imu_fp)
    meta_w = csv.writer(meta_fp) if meta_fp else None

    frames_w.writerow([
        "frame_index",
        "sdk_frame_time_ns",
        "host_receive_monotonic_ns",
        "exposure_start_raw_us",
        "exposure_end_raw_us",
        "exposure_start_unwrapped_us",
        "exposure_end_unwrapped_us",
        "camera_timestamp_ns",
        "metadata_code_size",
        "imu_samples_in_frame",
        "new_imu_samples_written",
        "nearest_imu_to_es_us",
        "nearest_imu_to_ee_us",
        "meta_width",
    ])
    stereo_w.writerow(["timestamp_ns", "cam0_path", "cam1_path", "frame_index"])
    imu_w.writerow([
        "timestamp_ns",
        "gx_rads", "gy_rads", "gz_rads",
        "ax_mps2", "ay_mps2", "az_mps2",
        "device_type",
        "source_frame_index",
        "raw_timestamp_us",
    ])
    if meta_w:
        meta_w.writerow(["frame_index", "decoded_bytes_hex"])

    es_unwrap = TimestampUnwrapper32()
    epoch_bias_us = 0
    first_clock_frame = True
    last_imu_us: Optional[int] = None
    last_camera_us: Optional[int] = None
    last_frame_index: Optional[int] = None

    processed = 0
    decode_fail = 0
    split_fail = 0
    image_write_fail = 0
    frame_index_gaps = 0
    frame_index_dup_back = 0
    camera_nonmonotonic = 0
    imu_invalid = 0
    imu_duplicates = 0
    imu_old = 0
    imu_written = 0

    camera_times_us: List[int] = []
    imu_times_us: List[int] = []
    nearest_es_vals: List[float] = []
    nearest_ee_vals: List[float] = []
    accel_norm_vals: List[float] = []
    gyro_norm_vals: List[float] = []
    exposure_vals: List[int] = []

    inferred_meta_width: Optional[int] = None
    expected_offset = 0

    with open(raw_path, "rb", buffering=8 * 1024 * 1024) as raw_fp:
        for i, row in enumerate(rows):
            ordinal = int(row["ordinal"])
            frame_index = int(row["frame_index"])
            offset = int(row["byte_offset"])
            length = int(row["byte_length"])
            if ordinal != i:
                raise RuntimeError(f"ordinal discontinuity at row {i}: {ordinal}")
            if offset != expected_offset:
                raise RuntimeError(
                    f"raw byte offset discontinuity at row {i}: got {offset}, expected {expected_offset}"
                )
            raw = raw_fp.read(length)
            if len(raw) != length:
                raise RuntimeError(f"truncated raw file at row {i}: got {len(raw)}/{length}")
            expected_offset += length

            if last_frame_index is not None:
                if frame_index > last_frame_index + 1:
                    frame_index_gaps += frame_index - last_frame_index - 1
                elif frame_index <= last_frame_index:
                    frame_index_dup_back += 1
            last_frame_index = frame_index

            info = make_video_info(row)
            try:
                bgr = frame_bytes_to_bgr(raw, info)
                frame_bytes, header = decode_embedded_frame_bytes(bgr)
                imus = decode_imu_samples(frame_bytes, header)
            except Exception as exc:
                decode_fail += 1
                if decode_fail <= 10:
                    print(f"[DECODE FAIL] row={i} frame={frame_index}: {exc}")
                if args.strict:
                    raise
                continue

            if meta_w:
                meta_w.writerow([frame_index, frame_bytes.hex()])

            es_core = es_unwrap.update(header.exposure_start_raw_us)
            exposure_us = (
                header.exposure_end_raw_us - header.exposure_start_raw_us
            ) & 0xFFFFFFFF
            es_u = es_core + epoch_bias_us
            ee_u = es_u + exposure_us
            frame_ref_u = (es_u + ee_u) // 2

            if first_clock_frame:
                prelim = [
                    lift_u32_near(s.timestamp_raw_us, frame_ref_u)
                    for s in imus if s.valid
                ]
                if prelim and min([es_u, ee_u] + prelim) < 0:
                    epoch_bias_us += 1 << 32
                    es_u += 1 << 32
                    ee_u += 1 << 32
                    frame_ref_u += 1 << 32
                first_clock_frame = False

            camera_us = select_camera_timestamp_us(es_u, ee_u, args.camera_timestamp)
            camera_ts_ns = camera_us * 1000
            if last_camera_us is not None and camera_us <= last_camera_us:
                camera_nonmonotonic += 1
                if args.strict:
                    raise RuntimeError(f"camera timestamp nonmonotonic at frame {frame_index}")
            else:
                last_camera_us = camera_us
                camera_times_us.append(camera_us)

            if inferred_meta_width is None:
                inferred_meta_width = resolve_meta_width(
                    bgr, args.meta_width, args.sensor_width
                )
                if inferred_meta_width is None:
                    raise RuntimeError(
                        "could not infer metadata width; pass --sensor-width 1280 or --meta-width 160"
                    )
                print(
                    f"[LAYOUT] full={bgr.shape[1]}x{bgr.shape[0]} "
                    f"meta={inferred_meta_width}px"
                )

            frame_ref_u = (es_u + ee_u) // 2
            valid_samples: List[Tuple[object, int]] = []
            for s in imus:
                if not s.valid:
                    imu_invalid += 1
                    continue
                t_us = lift_u32_near(s.timestamp_raw_us, frame_ref_u)
                valid_samples.append((s, t_us))

            nearest_es = min((abs(t - es_u) for _, t in valid_samples), default=None)
            nearest_ee = min((abs(t - ee_u) for _, t in valid_samples), default=None)
            if nearest_es is not None:
                nearest_es_vals.append(float(nearest_es))
            if nearest_ee is not None:
                nearest_ee_vals.append(float(nearest_ee))

            new_imu = 0
            for s, t_us in valid_samples:
                if last_imu_us is not None:
                    if t_us == last_imu_us:
                        imu_duplicates += 1
                        continue
                    if t_us < last_imu_us:
                        imu_old += 1
                        continue
                last_imu_us = t_us
                imu_times_us.append(t_us)
                anorm = math.sqrt(s.ax_mps2**2 + s.ay_mps2**2 + s.az_mps2**2)
                wnorm = math.sqrt(s.gx_rads**2 + s.gy_rads**2 + s.gz_rads**2)
                accel_norm_vals.append(anorm)
                gyro_norm_vals.append(wnorm)
                imu_w.writerow([
                    t_us * 1000,
                    f"{s.gx_rads:.12g}", f"{s.gy_rads:.12g}", f"{s.gz_rads:.12g}",
                    f"{s.ax_mps2:.12g}", f"{s.ay_mps2:.12g}", f"{s.az_mps2:.12g}",
                    DEVICE_NAMES.get(s.device_type, str(s.device_type)),
                    frame_index,
                    s.timestamp_raw_us,
                ])
                imu_written += 1
                new_imu += 1

            try:
                c0, c1 = split_stereo(bgr, inferred_meta_width)
                if args.gray:
                    c0 = cv2.cvtColor(c0, cv2.COLOR_BGR2GRAY)
                    c1 = cv2.cvtColor(c1, cv2.COLOR_BGR2GRAY)
                name = f"{camera_ts_ns}.{args.image_format}"
                p0 = cam0_dir / name
                p1 = cam1_dir / name
                if args.image_format == "png":
                    params = [cv2.IMWRITE_PNG_COMPRESSION, args.png_compression]
                else:
                    params = [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality]
                # Python handles Unicode paths on Windows, including Chinese folder names.
                ok0, data0 = cv2.imencode(p0.suffix, c0, params)
                ok1, data1 = cv2.imencode(p1.suffix, c1, params)
                if not (ok0 and ok1):
                    image_write_fail += 1
                    raise IOError(f"image write failed cam0={ok0} cam1={ok1}")
                p0.write_bytes(data0.tobytes())
                p1.write_bytes(data1.tobytes())
                stereo_w.writerow([
                    camera_ts_ns,
                    str(Path("cam0") / name),
                    str(Path("cam1") / name),
                    frame_index,
                ])
            except Exception as exc:
                split_fail += 1
                if split_fail <= 10:
                    print(f"[SPLIT/SAVE FAIL] frame={frame_index}: {exc}")
                if args.strict:
                    raise

            frames_w.writerow([
                frame_index,
                int(row["sdk_frame_time_ns"]),
                int(row["host_receive_monotonic_ns"]),
                header.exposure_start_raw_us,
                header.exposure_end_raw_us,
                es_u,
                ee_u,
                camera_ts_ns,
                header.code_size,
                len(imus),
                new_imu,
                "" if nearest_es is None else nearest_es,
                "" if nearest_ee is None else nearest_ee,
                inferred_meta_width,
            ])
            exposure_vals.append(exposure_us)
            processed += 1

            if processed % 100 == 0 or processed == len(rows):
                print(
                    f"[PROCESS] {processed}/{len(rows)} frame={frame_index} "
                    f"IMU={imu_written} decode_fail={decode_fail} split_fail={split_fail}"
                )

    for fp in (frames_fp, stereo_fp, imu_fp, meta_fp):
        if fp:
            fp.close()

    cam_rate = rate_from_median_us(camera_times_us)
    imu_diag = imu_gap_diagnostics(imu_times_us)
    summary = {
        "format_version": 3,
        "processor": "nori_raw_process_v3.py",
        "input_session": str(session),
        "output": str(output),
        "capture_summary": capture_summary,
        "raw_index_rows": len(rows),
        "frames_processed": processed,
        "decode_fail": decode_fail,
        "split_or_save_fail": split_fail,
        "image_write_fail": image_write_fail,
        "frame_index_gaps": frame_index_gaps,
        "frame_index_duplicate_or_backward": frame_index_dup_back,
        "camera_timestamp_nonmonotonic": camera_nonmonotonic,
        "embedded_camera_median_rate_hz": cam_rate,
        "meta_width": inferred_meta_width,
        "imu_samples_written": imu_written,
        "imu_invalid": imu_invalid,
        "imu_duplicates": imu_duplicates,
        "imu_old_or_reordered": imu_old,
        "imu_timing": imu_diag,
        "nearest_imu_to_es_us": {
            "median": percentile(nearest_es_vals, 50),
            "p95": percentile(nearest_es_vals, 95),
            "max": max(nearest_es_vals) if nearest_es_vals else None,
        },
        "nearest_imu_to_ee_us": {
            "median": percentile(nearest_ee_vals, 50),
            "p95": percentile(nearest_ee_vals, 95),
            "max": max(nearest_ee_vals) if nearest_ee_vals else None,
        },
        "exposure_us": {
            "median": percentile(exposure_vals, 50),
            "p95": percentile(exposure_vals, 95),
            "max": max(exposure_vals) if exposure_vals else None,
        },
        "imu_accel_norm_mps2": {
            "median": percentile(accel_norm_vals, 50),
            "p05": percentile(accel_norm_vals, 5),
            "p95": percentile(accel_norm_vals, 95),
        },
        "imu_gyro_norm_rads": {
            "median": percentile(gyro_norm_vals, 50),
            "p95": percentile(gyro_norm_vals, 95),
        },
    }

    process_pass = (
        decode_fail == 0
        and split_fail == 0
        and frame_index_gaps == 0
        and frame_index_dup_back == 0
        and camera_nonmonotonic == 0
        and imu_invalid == 0
        and imu_old == 0
        and imu_diag["estimated_missing_samples"] == 0
        and (capture_summary is None or capture_summary.get("capture_pass", False))
    )
    summary["process_pass"] = bool(process_pass)

    with open(output / "processed_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    print("\n========== OFFLINE PROCESS SUMMARY ==========")
    print(f"input raw frames              : {len(rows)}")
    print(f"frames processed              : {processed}")
    print(f"decode fail                   : {decode_fail}")
    print(f"split/save fail               : {split_fail}")
    print(f"frame index gaps              : {frame_index_gaps}")
    print(f"camera median rate            : {cam_rate:.3f} Hz" if cam_rate else "camera median rate            : n/a")
    print(f"IMU samples written           : {imu_written}")
    print(f"IMU duplicates (boundary)     : {imu_duplicates}")
    print(f"IMU old/reordered             : {imu_old}")
    print(f"IMU median rate               : {imu_diag['median_rate_hz']:.3f} Hz" if imu_diag['median_rate_hz'] else "IMU median rate               : n/a")
    print(f"IMU dt p95/p99/max            : {imu_diag['p95_dt_us']}/{imu_diag['p99_dt_us']}/{imu_diag['max_dt_us']} us")
    print(f"IMU estimated missing         : {imu_diag['estimated_missing_samples']}")
    if nearest_es_vals:
        print(f"nearest IMU to ES med/p95     : {percentile(nearest_es_vals,50):.1f}/{percentile(nearest_es_vals,95):.1f} us")
    if nearest_ee_vals:
        print(f"nearest IMU to EE med/p95     : {percentile(nearest_ee_vals,50):.1f}/{percentile(nearest_ee_vals,95):.1f} us")
    print(f"PROCESS CONTRACT              : {'PASS' if process_pass else 'FAIL'}")
    print("=============================================\n")

    return 0 if process_pass else 3


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Offline decode/export of Nori raw capture")
    p.add_argument("session", help="nori_raw_YYYYmmdd_HHMMSS directory")
    p.add_argument("--output", default=None, help="default: <session>/processed")
    p.add_argument("--sensor-width", type=int, default=1280, help="current camera: 1280")
    p.add_argument("--meta-width", default="auto")
    p.add_argument("--camera-timestamp", choices=["start", "mid", "end"], default="start")
    p.add_argument("--image-format", choices=["png", "jpg"], default="png")
    p.add_argument("--png-compression", type=int, default=1)
    p.add_argument("--jpeg-quality", type=int, default=95)
    p.add_argument("--gray", action="store_true", help="save grayscale cam0/cam1")
    p.add_argument("--save-meta-hex", action="store_true")
    p.add_argument("--strict", action="store_true")
    p.add_argument("--require-capture-pass", action="store_true")
    return p


def main() -> int:
    args = build_parser().parse_args()
    try:
        return run(args)
    except Exception as exc:
        print(f"[FATAL] {type(exc).__name__}: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
