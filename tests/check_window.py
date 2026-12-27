"""Smoke test only our own, blank-password EXE. No board or global keystrokes."""
import configparser
import ctypes
from ctypes import wintypes
import os
from pathlib import Path
import subprocess
import sys
import time

ui = ctypes.WinDLL('user32')
callback = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
ui.PostMessageW.argtypes = [wintypes.HWND, wintypes.UINT, wintypes.WPARAM, wintypes.LPARAM]


def window(pid, title='Nori Camera'):
    hits = []
    @callback
    def inspect(hwnd, _):
        owner = wintypes.DWORD()
        ui.GetWindowThreadProcessId(hwnd, ctypes.byref(owner))
        if owner.value == pid and ui.IsWindowVisible(hwnd):
            text = ctypes.create_unicode_buffer(512)
            ui.GetWindowTextW(hwnd,text,len(text))
            if text.value.startswith(title):
                hits.append(hwnd)
        return True
    ui.EnumWindows(inspect,0)
    return hits[0] if hits else None


def wait(fn, timeout=12):
    end = time.monotonic()+timeout
    while time.monotonic()<end:
        result = fn()
        if result:
            return result
        time.sleep(.1)
    raise TimeoutError('waiting for '+repr(fn))


def env():
    result = os.environ.copy()
    for key in ('TCL_LIBRARY','TK_LIBRARY','PYTHONHOME','PYTHONPATH','PYTHONUTF8','VIRTUAL_ENV'):
        result.pop(key,None)
    result['PATH'] = os.environ['SystemRoot'] + r'\System32'
    return result


def smoke(home):
    ini = configparser.ConfigParser(interpolation=None)
    ini.read(home/'config.ini',encoding='utf-8-sig')
    assert not ini['board']['password']
    exe = home/'NoriCamera.exe'
    app = subprocess.Popen([exe],env=env())
    try:
        hwnd = wait(lambda: window(app.pid))
        print('Controller ready',app.pid,flush=True)
        time.sleep(1)
        assert subprocess.run([exe],env=env(),timeout=10).returncode==0
        time.sleep(.7)
        assert app.poll() is None and window(app.pid)==hwnd
        log = max((home/'logs').glob('desktop*.log'),key=lambda p:p.stat().st_mtime)
        trace = log.read_text(encoding='utf-8')
        print(trace,flush=True)
        assert '系统托盘已就绪' in trace and '再次启动' in trace and 'Traceback' not in trace
        ui.PostMessageW(hwnd,0x10,0,0)
        assert app.wait(6)==0
        print('PASS blank login, tray, duplicate launch, clean close')
    finally:
        if app.poll() is None:
            app.terminate()


if __name__=='__main__':
    smoke(Path(sys.argv[1]).resolve())
