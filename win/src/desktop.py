"""Main-thread Tk controller. Camera and disk work never run in the event loop."""
import ctypes
import os
import queue
import threading
import traceback
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from paths import VERSION, ROOT, LOGS, RECORDINGS, RESOURCES
from launch import settings, capture
from tools_ui import process

BG, CARD, TEXT, MUTED, MINT = '#101924', '#1b2a3b', '#edf4fa', '#aac0d4', '#72e2c3'
GREEN, RED = '#126950', '#943e4a'
FONT = 'Microsoft YaHei UI'


class Controller:
    def __init__(self, wake, log):
        self.wake, self.log = wake, log
        self.events = queue.Queue()
        self.cancel = threading.Event()
        self.rx = self.tray = None
        self.mode = 'idle'
        self.wait_password = self.first_frame = self.reported = False
        self.exit_after = False
        self.exit_code = 0
        self.root = root = tk.Tk()
        root.title(f'Nori Camera {VERSION}  |  采集控制')
        root.configure(bg=BG)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.report_callback_exception = self.callback_failed
        if (RESOURCES/'camera.ico').exists():
            root.iconbitmap(str(RESOURCES/'camera.ico'))
        root.option_add('*Font', (FONT, 10))
        root.resizable(False, False)
        body = tk.Frame(root, bg=BG, padx=24, pady=20)
        body.pack()
        header = tk.Frame(body, bg=BG)
        header.pack(fill='x')
        tk.Label(header, text='NORI   /   双目相机与 IMU', fg=TEXT, bg=BG,
                 font=(FONT, 16, 'bold')).pack(side='left')
        tk.Label(header, text='v'+VERSION, bg=BG, fg=MINT, font=('Consolas', 11)).pack(side='right')
        self.address = tk.StringVar(value='正在读取 config.ini')
        tk.Label(body, textvariable=self.address, fg=MUTED, bg=BG, anchor='w').pack(fill='x', pady=(4,14))
        panel = tk.Frame(body, bg=CARD, padx=16, pady=14)
        panel.pack(fill='x')
        self.heading = tk.Label(panel, text='准备连接', bg=CARD, fg=MINT,
                                font=(FONT, 12, 'bold'), anchor='w')
        self.heading.pack(fill='x')
        self.detail = tk.Label(panel, text='', bg=CARD, fg=TEXT, anchor='w', justify='left',
                               wraplength=478, width=50)
        self.detail.pack(fill='x', pady=(5,0))
        self.progress = ttk.Progressbar(panel, mode='indeterminate', length=480)
        self.login = tk.Frame(body, bg=BG)
        tk.Label(self.login, text='SSH 密码', fg=TEXT, bg=BG).pack(side='left')
        self.secret = tk.Entry(self.login, show='●', relief='flat', width=30,
                               font=(FONT, 11), bg='#eff5fa')
        self.secret.pack(side='left', expand=True, fill='x', padx=(12,0), ipady=5)
        self.secret.bind('<Return>', lambda e: self.start())
        self.actions = tk.Frame(body, bg=BG)
        self.actions.pack(fill='x', pady=(15,12))
        self.connect = self.button(self.actions, '连接相机', self.start, GREEN)
        self.preview = self.button(self.actions, '显示预览', lambda: self.command('show_gui'))
        self.stop = self.button(self.actions, '停止采集', self.stop_stream, RED)
        self.hide = self.button(self.actions, '隐藏面板', self.hide_panel)
        self.quit = self.button(self.actions, '退出', self.close)
        tk.Frame(body, bg='#314258', height=1).pack(fill='x')
        tools = tk.Frame(body, bg=BG)
        tools.pack(fill='x', pady=(10,0))
        self.button(tools,'录制目录',lambda: os.startfile(RECORDINGS), BG)
        self.button(tools,'运行日志',lambda: os.startfile(self.log), BG)
        self.verify = self.button(tools,'校验片段',lambda: self.offline(False), BG)
        self.export = self.button(tools,'导出 JPG + IMU',lambda: self.offline(True), BG)
        self.layout('idle')
        root.update_idletasks()
        root.geometry(f'+{max(0,(root.winfo_screenwidth()-root.winfo_width())//2)}'
                      f'+{max(0,(root.winfo_screenheight()-root.winfo_height())//2-70)}')

    @staticmethod
    def button(parent, title, fn, color='#304358'):
        b = tk.Button(parent, text=title, command=fn, bg=color, fg=TEXT, activebackground='#3d5670',
                      activeforeground='white', disabledforeground='#8195a7', cursor='hand2',
                      relief='flat', bd=0, padx=12, pady=7)
        b.pack(side='left', padx=(0,6))
        return b

    def layout(self, mode):
        self.mode = mode
        idle = mode == 'idle'
        for widget in self.actions.winfo_children():
            widget.pack_forget()
        for b in ([self.connect,self.quit] if idle else
                  [self.preview,self.stop,self.hide] if mode=='live' else
                  [self.stop] if mode=='connecting' else []):
            b.pack(side='left', padx=(0,8))
        self.stop.config(text='取消连接' if mode=='connecting' else '停止采集并退出')
        self.verify.config(state='normal' if idle else 'disabled')
        self.secret.config(state='normal' if idle else 'disabled')
        self.export.config(state='normal' if idle else 'disabled')
        self.progress.stop()
        self.progress.pack_forget()
        if mode in ('connecting','working','stopping'):
            self.progress.pack(fill='x', pady=(14,0))
            self.progress.start(14)

    def status(self, title, message, error=False):
        self.heading.config(text=title, fg='#ffadad' if error else MINT)
        self.detail.config(text=message)

    def callback_failed(self, kind, exc, tb):
        traceback.print_exception(kind, exc, tb)
        messagebox.showerror('操作失败', str(exc), parent=self.root)

    def show(self):
        self.root.deiconify()
        self.root.lift()
        self.root.focus_force()
        if self.wait_password:
            self.secret.focus_set()

    def hide_panel(self):
        if self.tray and self.tray.visible:
            self.root.withdraw()
        else:
            self.root.iconify()

    def tray_loop(self):
        try:
            import pystray
            from PIL import Image
            def item(text, action, default=False):
                return pystray.MenuItem(text, lambda: self.post(self.tray_action, action), default=default)
            menu = pystray.Menu(item('采集控制', 'panel', True), item('显示预览', 'show_gui'),
                    pystray.Menu.SEPARATOR, item('开始录制', 'record_start'), item('停止录制', 'record_stop'),
                    item('打开录制目录', 'files'), item('查看日志', 'log'),
                    pystray.Menu.SEPARATOR, item('停止采集并退出', 'exit'))
            with Image.open(RESOURCES/'camera.ico') as im:
                icon = pystray.Icon('NoriCamera', im.copy(), 'Nori Camera '+VERSION, menu)
            self.tray = icon
            def setup(icon):
                if self.closing.is_set():
                    icon.stop()
                else:
                    icon.visible = True
                    print('系统托盘已就绪。')
            icon.run(setup)
        except Exception:
            traceback.print_exc()  # Duplicate launch and taskbar remain usable.

    def tray_action(self, action):
        if action == 'panel':
            self.show()
        elif action == 'files':
            os.startfile(RECORDINGS)
        elif action == 'log':
            os.startfile(self.log)
        elif action == 'exit':
            self.close()
        elif self.mode == 'live':
            self.command(action)
        else:
            self.show()

    def post(self, fn, *args):
        self.events.put((fn,args))

    def report_stage(self, text):
        if self.cancel.is_set():
            raise InterruptedError('已取消连接。')
        print(text)
        self.post(self.stage, text)

    def stage(self, text):
        if self.mode == 'connecting':
            self.status('正在连接', text)

    def confirm(self, host, algorithm, fingerprint):
        result = queue.Queue(1)
        self.post(self.prompt_host, result, host, algorithm, fingerprint)
        return result.get()

    def prompt_host(self, result, host, algorithm, fingerprint):
        accepted = False
        try:
            if not self.cancel.is_set():
                accepted = messagebox.askyesno('首次连接 · 确认板卡身份',
                    f'{host}  /  {algorithm}\n\nSHA256:{fingerprint}\n\n'
                    '请与板卡上的 SSH 公钥指纹核对。指纹一致并信任这台设备吗？',
                    default='no', parent=self.root)
        finally:
            result.put(accepted)

    def start(self):
        if self.mode != 'idle':
            return
        try:
            board, stream = settings(ROOT/'config.ini')
        except Exception as exc:
            self.status('配置有误', str(exc), True)
            print(str(exc))
            return
        target = (board['ip'],board['ssh_port'],board['user'])
        self.address.set(f"{board['user']}@{board['ip']}  /  SSH {board['ssh_port']}     ·     上限 {stream['max_seconds']} 秒")
        if not board['password']:
            if not self.wait_password or self.target != target or not self.secret.get():
                self.target = target
                self.wait_password = True
                self.secret.delete(0,'end')
                self.login.pack(before=self.actions, fill='x', pady=(14,0))
                self.secret.focus_set()
                self.status('登录板卡', '请输入 SSH 密码，按回车连接。本次输入不会保存。')
                return
            board['password'] = self.secret.get()
        self.prompt_again = self.wait_password
        self.secret.delete(0,'end')
        self.login.pack_forget()
        self.cancel.clear()
        self.wait_password = self.first_frame = self.reported = False
        self.preview.config(state='normal')
        self.exit_after = False
        self.rx = None
        self.layout('connecting')
        self.status('正在连接', '正在建立 SSH 连接')
        threading.Thread(target=self.acquire, args=(board,stream), name='NoriCapture').start()

    def ready(self, receiver):
        if self.cancel.is_set():
            raise InterruptedError('已取消连接。')
        self.post(self.linked, receiver)

    def linked(self, receiver):
        self.rx = receiver
        if self.cancel.is_set():
            self.command('stop_stream')
            return
        self.layout('live')
        self.status('相机已就绪', '正在等待首帧')

    def acquire(self, board, stream):
        error, result = None, None
        try:
            code, result = capture(board,stream,confirm=self.confirm,progress=self.report_stage,ready=self.ready)
            if code:
                error = '\n'.join(result['errors']) or '采集未完成，请查看会话日志。'
        except Exception as exc:
            traceback.print_exc()
            error = str(exc) or type(exc).__name__
        finally:
            board['password'] = ''
            self.post(self.finished, error, result)

    def finished(self, error, result):
        self.rx = None
        if self.cancel.is_set() and not (result and result['network_received_frames']):
            if self.exit_after:
                self.root.quit()
                return
            self.layout('idle')
            self.status('已取消连接', '可以重新连接相机或使用下方离线工具。')
            self.show()
        elif error:
            self.exit_code = 3
            self.layout('idle')
            if self.prompt_again:
                self.wait_password = True
                self.login.pack(before=self.actions, fill='x', pady=(14,0))
            self.status('采集结束，请检查日志' if result else '连接或启动失败，可重试', error[:600], True)
            self.show()
        else:
            self.exit_code = 0
            self.root.quit()

    def command(self, name):
        receiver = self.rx
        if not receiver or receiver.done.is_set():
            return
        def invoke():
            try:
                response = receiver.command(name)
                if not response.get('accepted'):
                    raise RuntimeError(response.get('error') or response.get('reason') or '命令未执行')
            except Exception as exc:
                self.post(self.failed_command, receiver, name, str(exc))
        threading.Thread(target=invoke, daemon=True).start()

    def failed_command(self, receiver, name, reason):
        if receiver is not self.rx or receiver.done.is_set():
            return
        if name == 'stop_stream' and not receiver.stop.is_set():
            self.layout('live')
        self.show()
        messagebox.showwarning('操作未完成', reason, parent=self.root)

    def stop_stream(self):
        if self.mode not in ('connecting','live'):
            return
        self.show()
        self.layout('stopping')
        if self.rx is None:
            self.cancel.set()
            self.status('正在取消连接', '正在等待当前网络操作或板卡自检结束。')
        else:
            self.status('正在安全停止', '等待板卡确认并完成片段写入，请勿强制关闭。')
            self.command('stop_stream')

    def close(self):
        if self.mode == 'idle':
            self.root.quit()
        elif self.mode == 'working':
            self.show()
        else:
            self.exit_after = True
            self.stop_stream()

    def offline(self, export):
        if self.mode != 'idle':
            return
        path = filedialog.askdirectory(parent=self.root, title='选择 segment_XXXX 录制片段',
                                       initialdir=RECORDINGS, mustexist=True)
        if not path:
            return
        self.layout('working')
        self.status('正在校验并导出' if export else '正在校验片段', path)
        def work():
            try:
                self.post(self.offline_done, process(path,export), False)
            except Exception as exc:
                traceback.print_exc()
                self.post(self.offline_done, str(exc), True)
        threading.Thread(target=work, name='NoriOffline').start()

    def offline_done(self, text, failed):
        self.layout('idle')
        self.status('操作失败' if failed else '处理完成', text, failed)

    def tick(self):
        self.root.after(150, self.tick)
        while not self.events.empty():
            fn,args = self.events.get_nowait()
            fn(*args)
        if self.wake():
            print('再次启动，显示已有采集控制面板。')
            self.show()
        rx = self.rx
        if rx is None or self.mode != 'live':
            return
        if rx.done.is_set() or rx.stop.is_set():
            self.layout('stopping')
            self.status('正在结束采集', '正在核对传输和录制结果。')
            return
        n = rx.state['network_received_frames']
        rec = rx.rec.snapshot()
        lost = rx.state['gui_unexpected_exit']
        if lost and not self.reported:
            self.reported = True
            self.preview.config(state='disabled')
            self.show()
        elif n and not self.first_frame and not lost:
            self.first_frame = True
            self.hide_panel()
        state = {'IDLE':'仅预览', 'ARMING':'准备录制', 'RECORDING':'正在录制',
                 'FINALIZING':'正在写入', 'FAIL':'录制失败'}.get(rec['state'],rec['state'])
        self.status('预览已退出，后台仍在采集' if lost else '相机采集中' if n else '等待相机数据',
                    f"接收 {n} 帧    ·    保存 {rec['recorded_frames']} 帧    ·    {state}", lost)

    def run(self):
        self.closing = threading.Event()
        threading.Thread(target=self.tray_loop, name='NoriTray', daemon=True).start()
        self.root.after(120, self.tick)
        # Hold Shift on launch for offline tools even if the INI has a password.
        if ctypes.windll.user32.GetAsyncKeyState(0x10) & 0x8000:
            self.address.set('离线工具')
            self.status('未连接相机', '选择下方的校验或导出，或点击连接相机。')
        else:
            self.root.after(50,self.start)
        try:
            self.root.mainloop()
        finally:
            self.closing.set()
            if self.tray:
                self.tray.stop()
            self.root.destroy()
        return self.exit_code
