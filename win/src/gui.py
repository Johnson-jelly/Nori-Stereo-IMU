"""Independent preview UI. Only explicit user commands can stop capture."""
from collections import deque
import ctypes
import json
from pathlib import Path
import queue
import sys
import time

from configuration import atomic_json
from control_api import request
from display import Surface
from preview import overlay, panel_height, render_panel
from paths import VERSION, RESOURCES


class Rate:
    def __init__(self):
        self.count = 0
        self.first = self.last = None
        self.recent = deque(maxlen=60)
        self.longest_gap = 0.

    def mark(self):
        now = time.perf_counter()
        if self.first is None:
            self.first = now
        else:
            self.longest_gap = max(self.longest_gap, now-self.last)
        self.last = now
        self.count += 1
        self.recent.append(now)

    @property
    def avg(self):
        return (self.count-1)/(self.last-self.first) if self.count > 1 else 0.

    @property
    def fps(self):
        times = self.recent
        return (len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0.


def run(previews, endpoint, output, stream_done, close_gui, user_close, fps=30,
        close_after_end=None, exercise=None, show_gui=None, opened=None):
    import tkinter as tk
    import cv2
    import numpy as np
    cv2.setNumThreads(1)
    opts = previews.opts
    output = Path(output)
    stats = dict(window_opened=False, errors=[], events=[], exit_reason='unexpected',
                 control_errors=[], render_errors=0, preview_config=opts)
    video_rate, panel_rate = Rate(), Rate()
    start = time.perf_counter()
    root = timer = None
    paused = False
    last = done_at = None
    status_at = 0.
    try:
        root = tk.Tk()
        root.title(f'Nori {VERSION}  |  Stereo + IMU')
        if (RESOURCES/'camera.ico').exists():
            root.iconbitmap(str(RESOURCES/'camera.ico'))
        root.configure(bg='#121820')
        root.resizable(False,False)
        if sys.platform == 'win32':
            mm = ctypes.WinDLL('winmm')
            if mm.timeBeginPeriod(1) == 0:
                timer = mm
        w,h = opts['image_width']*2, opts['image_height']
        ph = panel_height(opts)
        scale = min(1., (root.winfo_screenwidth()-64)/w,
                    (root.winfo_screenheight()-155)/(h+ph))
        sw,sh = max(1,round(w*scale)),max(1,round(h*scale))
        stats['window_video_size'] = [sw,sh]
        controls = tk.Frame(root,bg='#121820',width=sw,height=42)
        controls.pack(fill='x')
        controls.pack_propagate(False)
        status = tk.StringVar(value='等待相机连接 …')
        tk.Label(root,textvariable=status,fg='#d7e3f1',bg='#1c2836',
                 anchor='w',padx=10,pady=5).pack(fill='x')
        video = Surface(root,sw,sh)
        panel = Surface(root,sw,max(1,round(ph*scale))) if ph else None

        def close_window():
            stats['exit_reason']='window_closed'
            if not stream_done.is_set():
                user_close.set()
            root.quit()

        def command(name):
            try:
                result=request(endpoint,name)
                stats['events'].append(dict(t=time.perf_counter()-start,command=name,result=result))
                status.set(json.dumps(result,ensure_ascii=False))
            except Exception as exc:
                stats['control_errors'].append(str(exc))
                status.set('CONTROL ERROR: '+str(exc))
                if name=='stop_stream':
                    user_close.set()

        for text,name,color in [('F9  开始保存','record_start','#176854'),
                                ('F10  停止保存','record_stop','#354354'),
                                ('F12  停止采集','stop_stream','#813c43')]:
            tk.Button(controls,text=text,command=lambda n=name:command(n),relief='flat',
                      bg=color,fg='white',padx=10,cursor='hand2').pack(side='left',padx=5,pady=5)
        speed = tk.StringVar(value=f'目标 {fps} FPS')
        tk.Label(controls,textvariable=speed,fg='#8ce7cc',bg='#121820',
                 font=('Consolas',11,'bold')).pack(side='right',padx=10)

        def key(event):
            nonlocal paused
            k = event.keysym.lower()
            if k in ('f9','f10','f12'):
                command({'f9':'record_start','f10':'record_stop','f12':'stop_stream'}[k])
            elif k in ('q','escape'):
                close_window()
            elif k=='p':
                paused=not paused
            elif k in ('r','b','z'):
                command(k)
            elif k=='s' and video.frame is not None:
                dest=output/'screenshots'
                dest.mkdir(exist_ok=True)
                image=video.frame
                if panel and panel.frame is not None:
                    image=np.vstack((image,cv2.resize(panel.frame,(w,ph))))
                ok,data=cv2.imencode('.png',image)
                if not ok:
                    raise IOError('screenshot failed')
                (dest/(str(time.monotonic_ns())+'.png')).write_bytes(data.tobytes())

        root.bind('<KeyPress>',key)
        root.protocol('WM_DELETE_WINDOW',close_window)
        root.update_idletasks()
        root.focus_force()
        stats['window_opened']=True
        if opened is not None:
            opened.set()
        for seconds,k in exercise or []:
            root.after(int(seconds*1000),lambda k=k:root.event_generate('<KeyPress-'+k+'>'))

        def tick():
            nonlocal last,done_at,status_at
            now=time.perf_counter()
            if show_gui is not None and show_gui.is_set():
                show_gui.clear()
                root.deiconify()
                root.lift()
                root.focus_force()
            if close_gui.is_set():
                stats['exit_reason']='receiver_closed'
                root.quit()
                return
            # The processor may have just published the final frame. Let the
            # queue feeder finish before replacing live status with the summary.
            if stream_done.is_set() and not previews.messages.qsize():
                if done_at is None:
                    done_at=now
                    try:
                        summary=request(endpoint)
                        result=summary['STREAM_TRANSPORT_INTEGRITY']
                        status.set(f"传输 {result}   |   接收 {summary['network_received_frames']} 帧   |   保存 {summary['recorder']['recorded_frames']} 帧")
                        root.title(f'Nori {VERSION}  |  Stream ended: {result}')
                    except Exception as exc:
                        stats['control_errors'].append(str(exc))
                        status.set('采集结束，详情见 stream_summary.json')
                if close_after_end is not None and now-done_at>=close_after_end:
                    stats['exit_reason']='stream_ended'
                    root.quit()
                    return
                root.after(100,tick)
                return
            try:
                image,info,dashboard=previews.read()
                state=info['state']
                if not paused and info['frame']!=last:
                    if opts['show_overlay']:
                        overlay(image, info)
                    video.show(image)
                    video_rate.mark()
                    last=info['frame']
                    stats['display_backend']=video.backend
                    if panel and dashboard is not None:
                        panel.show(render_panel(opts,dashboard))
                        panel_rate.mark()
                if now>=status_at:
                    status_at=now+.25
                    mode='仅预览 / 未录制' if state=='IDLE' else state
                    status.set(f"{mode}    |    Frame {info['frame']}    |    Received {info['received']}    |    Recorded {info['recorded']}    |    CRC {info['crc']}")
                    speed.set('PAUSED' if paused else f'GUI {video_rate.fps:.2f} FPS')
                    root.title(f'Nori {VERSION}  |  {state}  |  {output.name}')
            except queue.Empty:
                root.after(2,tick)
                return
            except Exception as exc:
                stats['render_errors']+=1
                stats['last_render_error']=str(exc)
                status.set('预览更新失败，采集继续。正在重试 …')
                root.after(100,tick)
                return
            # The producer is paced by camera exposure times. Never add a full
            # frame interval after drawing. Quickly drain short delivery bursts.
            elapsed_ms=(time.perf_counter()-now)*1000
            root.after(max(1,int(10-elapsed_ms)),tick)

        root.after(1,tick)
        root.mainloop()
    except Exception as exc:
        stats['errors'].append(repr(exc))
    finally:
        if timer:
            timer.timeEndPeriod(1)
        stats.update(elapsed_s=time.perf_counter()-start,gui_displayed_frames=video_rate.count,
                     gui_fps=video_rate.avg,panel_updates=panel_rate.count,panel_fps=panel_rate.avg,
                     longest_display_gap_ms=1000*video_rate.longest_gap)
        atomic_json(output/'gui_stats.json',stats)
        if root:
            root.destroy()
