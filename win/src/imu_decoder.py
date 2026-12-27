"""Network bytes -> unchanged decoder, shared hardware epoch and V5 attitude."""
import copy
import dataclasses
import math
import statistics
from collections import deque
import numpy as np
import nori_stereo_imu_test as core
import nori_live_preview_pose_v5 as v5


class Adapter:
    def __init__(self):
        self.unwrap = core.TimestampUnwrapper32()
        self.epoch = 0
        self.first = True
        self.last_imu = None
        self.last_sample = None
        self.last_es = None
        self.last_index = None
        self.camera_times = deque(maxlen=120)
        self.camera_periods = deque(maxlen=120)
        self.imu_times = deque(maxlen=800)
        self.accel = deque(maxlen=900)
        self.gyro = deque(maxlen=900)
        self.calibrator = v5.GyroBiasCalibrator(2, .35, .08)
        self.estimator = v5.DiagnosticAttitudeEstimator()
        self.bias = v5.BiasState()
        self.counts = dict(decoded=0, metadata_errors=0, imu_samples=0,
                           boundary_duplicates=0, invalid_imu=0, imu_old=0,
                           diagnostic_frame_gaps=0, diagnostic_missing_imu=0)
        self.latest = None

    def command(self, key):
        if key == 'r':
            self.accel.clear(); self.gyro.clear()
            self.camera_times.clear(); self.imu_times.clear()
            self.camera_periods.clear()
        elif key == 'b':
            self.calibrator.reset(); self.estimator.reset(); self.bias = v5.BiasState()
        elif key == 'z':
            self.estimator.zero_yaw()

    def decode(self, meta, raw):
        # All fields come from V1 meta_from_row/receive_message, never SDK guesses.
        if (meta['u_format'], meta['width'], meta['height']) != (0x47504A4D, 2720, 960):
            raise ValueError('wire frame is not MJPG 2720x960')
        vi = core.VideoInfo()
        vi.u_Format = meta['u_format']; vi.u_Width = meta['width']
        vi.u_Height = meta['height']; vi.f_Fps = meta['nominal_fps']
        bgr = core.frame_bytes_to_bgr(raw, vi)
        if bgr.shape != (960, 2720, 3):
            raise ValueError(f'actual JPEG dimensions {bgr.shape}')
        data, header = core.decode_embedded_frame_bytes(bgr)
        samples = core.decode_imu_samples(data, header)
        mw = core.resolve_meta_width(bgr, '160', 1280)
        if mw != 160:
            raise ValueError(f'metadata width {mw}')
        # The two views own a reference to this frame. The renderer resizes
        # before drawing, so neither view needs a full-resolution copy.
        left, right = np.hsplit(bgr[:, mw:], 2)
        if left.shape != (960, 1280, 3) or right.shape != left.shape:
            raise ValueError('stereo dimensions invalid')
        if not samples or any(not s.valid for s in samples):
            self.counts['invalid_imu'] += sum(not s.valid for s in samples)
            raise ValueError('absent/invalid IMU')
        if any(s.device_type not in core.KNOWN_DEVICE_TYPES for s in samples):
            raise ValueError('unsupported IMU device')
        if any(not all(math.isfinite(v) for v in (s.ax_mps2,s.ay_mps2,s.az_mps2,
                 s.gx_rads,s.gy_rads,s.gz_rads)) for s in samples):
            raise ValueError('nonfinite IMU')
        es = self.unwrap.update(header.exposure_start_raw_us) + self.epoch
        ee = es + ((header.exposure_end_raw_us-header.exposure_start_raw_us) & 0xffffffff)
        ref = (es+ee)//2
        if self.first:
            prelim = [core.lift_u32_near(s.timestamp_raw_us, ref) for s in samples]
            if min([es, ee]+prelim) < 0:
                self.epoch += core.U32_MOD
                es += core.U32_MOD; ee += core.U32_MOD; ref += core.U32_MOD
            self.first = False
        if self.last_es is not None and es <= self.last_es:
            raise ValueError('nonmonotonic ES')
        idx = meta['frame_index']
        if self.last_index is not None:
            if idx <= self.last_index: raise ValueError('nonmonotonic diagnostic frame')
            self.counts['diagnostic_frame_gaps'] += max(0,idx-self.last_index-1)
            # Only adjacent original frames measure hardware period. Sparse GUI
            # samples must never lower the reported camera hardware FPS.
            if idx==self.last_index+1:self.camera_periods.append(es-self.last_es)
        self.last_es = es
        self.last_index = idx
        new = 0
        for pos, s in enumerate(samples):
            t = core.lift_u32_near(s.timestamp_raw_us, ref)
            if self.last_imu is not None:
                if t == self.last_imu:
                    if pos != 0 or dataclasses.asdict(s) != self.last_sample:
                        raise ValueError('invalid duplicate IMU boundary')
                    self.counts['boundary_duplicates'] += 1
                    continue
                if t < self.last_imu:
                    self.counts['imu_old'] += 1
                    raise ValueError('old/reordered IMU')
                self.counts['diagnostic_missing_imu'] += max(0, round((t-self.last_imu)/3285)-1)
            self.last_imu = t; self.last_sample = dataclasses.asdict(s)
            self.imu_times.append(t)
            a = (s.ax_mps2,s.ay_mps2,s.az_mps2)
            g = (s.gx_rads,s.gy_rads,s.gz_rads)
            self.accel.append(a); self.gyro.append(g)
            if not self.calibrator.ready:
                self.bias = self.calibrator.feed(t,*a,*g)
                if self.bias.ready:
                    self.estimator.set_bias(self.bias.bias)
                    self.estimator.initialize_from_accel(*a,t)
            else:
                self.estimator.update(t,*a,*g)
            self.counts['imu_samples'] += 1; new += 1
        self.camera_times.append(es)
        self.counts['decoded'] += 1
        self.latest = dict(meta=dict(meta), header=header, imu=samples[-1],
                           left=left, right=right, es=es, ee=ee, new_imus=new,
                           metadata_hex=data.hex(), imu_timestamp_us=self.last_imu,
                           imu_first_us=core.lift_u32_near(samples[0].timestamp_raw_us, ref))
        return self.latest

    def summary(self):
        return dict(**self.counts,
                    camera_hardware_fps=self.camera_rate(),
                    imu_hz=v5.median_rate_us(list(self.imu_times)),
                    bias_ready=self.bias.ready,
                    rpy_deg=list(self.estimator.rpy_deg()) if self.estimator.initialized else None)

    def camera_rate(self):
        return 1e6/statistics.median(self.camera_periods) if self.camera_periods else None

    def preview_state(self, diagnostics, curves=True):
        s = self.latest
        # Queue serialization happens later, on a separate feeder thread.
        return dict(frame_index=s['meta']['frame_index'], frame_gaps=self.counts['diagnostic_frame_gaps'],
                    cam_rate=diagnostics['camera_hardware_fps'], host_rate=None, imu_rate=diagnostics['imu_hz'],
                    header=s['header'], latest_imu=s['imu'], imu_type=core.DEVICE_NAMES[s['imu'].device_type],
                    new_imus=s['new_imus'], duplicates=self.counts['boundary_duplicates'],
                    accel_hist=np.asarray(self.accel, dtype=np.float32) if curves else None,
                    gyro_hist=np.asarray(self.gyro, dtype=np.float32) if curves else None,
                    accel_range=12, gyro_range=1.5, meta_width=160, paused=False,
                    bias_state=copy.copy(self.bias), estimator=copy.deepcopy(self.estimator))

    def canvas(self):
        if self.latest is None:
            return None
        return draw_preview(self.latest['left'], self.latest['right'], self.preview_state(self.summary()))


def draw_preview(left, right, dashboard):
    left = v5.resize_to_height(left, 450)
    right = v5.resize_to_height(right, 450)
    v5.put_text(left, 'CAM0', (12, 28), .7, 2)
    v5.put_text(right, 'CAM1', (12, 28), .7, 2)
    stereo = np.hstack((left, right))
    panel = v5.build_dashboard(stereo.shape[1], 440, **dashboard)
    return np.vstack((stereo, panel))


def render_jpeg_preview(raw, dashboard):
    import cv2
    bgr = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
    if bgr is None or bgr.shape != (480, 1360, 3):
        raise ValueError('invalid preview JPEG dimensions')
    left, right = np.hsplit(bgr[:, dashboard['meta_width'] // 2:], 2)
    return draw_preview(left, right, dashboard)
