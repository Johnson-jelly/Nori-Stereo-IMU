"""Preview-only buffers and drawing. No change to the recorded MJPEG or IMU data."""
import queue
import time

DEFAULTS = dict(fps=30, image_width=640, image_height=480, show_overlay=True,
                show_imu=True, show_attitude=True, show_curves=True, imu_refresh_fps=10)
LIMITS = dict(fps=(1, 30), image_width=(320, 1280), image_height=(180, 960),
              imu_refresh_fps=(1, 30))


def preview_settings(ini):
    values = DEFAULTS.copy()
    if not ini.has_section('preview'):
        return values
    section = ini['preview']
    for key in section:
        if key not in values:
            raise ValueError(f'config.ini [preview] 无法识别的参数 {key}')
        if key in LIMITS:
            low, high = LIMITS[key]
            try:
                value = section.getint(key)
                if not low <= value <= high:
                    raise ValueError
            except ValueError:
                raise ValueError(f'[preview] {key} 请填写 {low} 到 {high} 的整数') from None
        else:
            try:
                value = section.getboolean(key)
            except ValueError:
                raise ValueError(f'[preview] {key} 请填写 true 或 false') from None
        values[key] = value
    if values['image_width'] % 2:
        raise ValueError('[preview] image_width 必须为偶数')
    return values


def panel_height(opts):
    # Render text in a fixed coordinate system, scale only when presenting it.
    text = 134 if opts['show_imu'] else 0
    charts = 186 if opts['show_curves'] or opts['show_attitude'] else 0
    return text + charts


class SharedPreview:
    """One producer, one consumer. Queue only lightweight metadata, never image bytes.

    The extra slot protects the frame just dequeued while the GUI copies it.
    The writer advances only after a successful put. No waiting on the GUI.
    """
    CAPACITY = 5

    def __init__(self, ctx, opts):
        self.opts = opts
        self.w, self.h = opts['image_width'], opts['image_height']
        self.size = 2*self.w*self.h*3
        self.pixels = ctx.RawArray('B', (self.CAPACITY+1)*self.size)
        self.messages = ctx.Queue(self.CAPACITY)
        self.messages.cancel_join_thread()
        self.slot = 0
        self.next_frame_us = self.next_panel_us = 0
        self.has_panel = bool(panel_height(opts))
        scale = min(self.w/1280, self.h/960)
        self.roi = (round(1280*scale), round(960*scale))

    def view(self, slot):
        import numpy as np
        return np.frombuffer(self.pixels, dtype=np.uint8, count=self.size,
                             offset=slot*self.size).reshape(self.h, self.w*2, 3)

    def publish(self, adapter, info, state, recorder):
        import cv2
        stamp = info['es']
        fps = self.opts['fps']
        if self.messages.full() or (fps < 30 and stamp < self.next_frame_us):
            return
        # Reuse the two BGR views from the one full-resolution decoder. Only
        # shared display buffers are resized. Letterbox non-4:3 viewports.
        target = self.view(self.slot)
        w, h = self.roi
        x, y = (self.w-w)//2, (self.h-h)//2
        for eye in ('left', 'right'):
            cv2.resize(info[eye], (w,h), dst=target[y:y+h,x:x+w], interpolation=cv2.INTER_LINEAR)
            x += self.w
        received = state['network_received_frames']
        elapsed = state['last_arrival_s']-state['first_arrival_s']
        rate = (received-1)/elapsed if elapsed>0 else 0.
        diag = state['diagnostics']
        panel = None
        if self.has_panel and stamp >= self.next_panel_us:
            panel = adapter.preview_state(diag, curves=self.opts['show_curves'])
            panel['host_rate'] = rate
        data = dict(frame=info['meta']['frame_index'], received=received, crc=state['crc_errors'],
                    recorded=recorder['recorded_frames'], state=recorder['state'],
                    camera_fps=diag['camera_hardware_fps'] or 0., receiver_fps=rate,
                    imu_hz=diag['imu_hz'] or 0., published=time.perf_counter())
        try:
            self.messages.put_nowait((self.slot, data, panel))
        except queue.Full:
            return
        self.slot = (self.slot+1) % (self.CAPACITY+1)
        if fps < 30:
            self.next_frame_us = advance(self.next_frame_us, stamp, fps)
        if panel is not None:
            self.next_panel_us = advance(self.next_panel_us, stamp, self.opts['imu_refresh_fps'])

    def read(self):
        # Under transient stalls, keep at most two pending frames. Releasing an
        # older slot is safe only once we no longer need its pixels.
        slot, info, panel = self.messages.get_nowait()
        while self.messages.qsize() > 2 or time.perf_counter()-info['published'] > .12:
            try:
                slot, info, fresh = self.messages.get_nowait()
            except queue.Empty:
                break
            if fresh is not None:
                panel = fresh
        return self.view(slot).copy(), info, panel


def advance(deadline, stamp, rate):
    period = 1e6/rate
    if not deadline or stamp-deadline >= period:
        return stamp+period
    return deadline+period


def overlay(image, info):
    import cv2
    width = image.shape[1]//2
    scale = min(.6, width/1000)
    for i in range(2):
        x = i*width + 10
        label = f'CAM{i}'
        cv2.putText(image,label,(x,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,0,0),3,cv2.LINE_AA)
        cv2.putText(image,label,(x,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(250,250,250),1,cv2.LINE_AA)
    line = f"Camera {info['camera_fps']:.2f}   Receiver {info['receiver_fps']:.2f}   IMU {info['imu_hz']:.2f}   CRC {info['crc']}"
    for color,thickness in [((0,0,0),3),((0,243,255),1)]:
        cv2.putText(image,line,(10,51),cv2.FONT_HERSHEY_SIMPLEX,scale,color,thickness,cv2.LINE_AA)


def render_panel(opts, data):
    import numpy as np
    import nori_live_preview_pose_v5 as v5
    panel = np.full((panel_height(opts),1280,3), (32,24,18), np.uint8)
    y = 0
    if opts['show_imu']:
        s, hdr = data['latest_imu'], data['header']
        exposure = ((hdr.exposure_end_raw_us-hdr.exposure_start_raw_us) & 0xffffffff)/1000
        lines = [
            f"IMU  /  {data['imu_type']}     {data['imu_rate'] or 0:.2f} Hz     Frame {data['frame_index']}     Source gaps {data['frame_gaps']}     Exposure {exposure:.2f} ms",
            f"ES {hdr.exposure_start_raw_us} us     EE {hdr.exposure_end_raw_us} us     New samples {data['new_imus']}     Boundary duplicates {data['duplicates']}",
            f"ACC     X {s.ax_mps2:+9.4f}      Y {s.ay_mps2:+9.4f}      Z {s.az_mps2:+9.4f}      m/s^2",
            f"GYRO   X {s.gx_rads:+9.5f}      Y {s.gy_rads:+9.5f}      Z {s.gz_rads:+9.5f}      rad/s",
        ]
        bias = data['bias_state']
        if bias.ready:
            x,yb,z = bias.bias
            lines.append(f"BIAS    X {x:+9.6f}      Y {yb:+9.6f}      Z {z:+9.6f}      rad/s     dt gaps {data['estimator'].dt_gap_count}")
        else:
            lines.append(f"Gyro bias calibration {100*bias.progress:.0f}%    Keep camera still")
        for i, line in enumerate(lines):
            v5.put_text(panel, line, (12,23+25*i), .55, 1, (204,223,255) if i==0 else (232,232,232))
        y=134
    n = 2*int(opts['show_curves'])+int(opts['show_attitude'])
    if n:
        width=(1280-(n+1)*10)//n
        x=10
        if opts['show_curves']:
            for field, bound, label, unit in [('accel_hist','accel_range','Acceleration','m/s^2'),
                                              ('gyro_hist','gyro_range','Gyroscope','rad/s')]:
                v5.draw_series(panel, (x,y+3,width,174), data[field], data[bound], label, unit)
                x += width+10
        if opts['show_attitude']:
            est=data['estimator']
            ready=data['bias_state'].ready and est.initialized
            v5.draw_attitude_axes(panel, (x,y+3,width,174), est.display_quaternion() if ready else None,
                                  est.rpy_deg() if ready else None, 'Calibrating - keep still')
    return panel
