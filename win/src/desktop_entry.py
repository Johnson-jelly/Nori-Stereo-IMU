"""The PyInstaller child must enter multiprocessing before creating any desktop UI."""
import multiprocessing as mp


def main():
    import ctypes
    import hashlib
    import sys
    import traceback
    from ctypes import wintypes
    from datetime import datetime
    from paths import ROOT, LOGS, RECORDINGS

    win = ctypes.WinDLL('kernel32', use_last_error=True)
    win.CreateEventW.argtypes = (ctypes.c_void_p, wintypes.BOOL, wintypes.BOOL, wintypes.LPCWSTR)
    win.CreateEventW.restype = wintypes.HANDLE
    win.SetEvent.argtypes = win.CloseHandle.argtypes = (wintypes.HANDLE,)
    win.WaitForSingleObject.argtypes = (wintypes.HANDLE, wintypes.DWORD)
    # One auto-reset event per installation and Windows session. A second launch
    # wakes the original controller even before the receiver pipe is online.
    name = 'Local\\NoriCamera_' + hashlib.sha256(str(ROOT).casefold().encode()).hexdigest()
    wake = win.CreateEventW(None, False, False, name)
    error = ctypes.get_last_error()
    if not wake:
        raise ctypes.WinError(error)
    try:
        if error == 183:  # ERROR_ALREADY_EXISTS
            if not win.SetEvent(wake):
                raise ctypes.WinError(ctypes.get_last_error())
            return 0
        LOGS.mkdir(exist_ok=True)
        RECORDINGS.mkdir(exist_ok=True)
        log = LOGS / datetime.now().strftime('desktop_%Y%m%d_%H%M%S_%f.log')
        with log.open('x', encoding='utf-8', buffering=1) as stream:
            old = sys.stdout, sys.stderr
            sys.stdout = sys.stderr = stream
            try:
                print('NoriCamera', datetime.now().isoformat(timespec='seconds'), flush=True)
                from desktop import Controller
                return Controller(lambda: win.WaitForSingleObject(wake, 0) == 0, log).run()
            except Exception:
                traceback.print_exc()
                raise
            finally:
                sys.stdout, sys.stderr = old
    finally:
        win.CloseHandle(wake)


if __name__ == '__main__':
    mp.freeze_support()
    try:
        raise SystemExit(main())
    except Exception as exc:
        import ctypes
        ctypes.windll.user32.MessageBoxW(None,
            f'无法启动相机应用。\n{exc}\n请完整解压到可写目录，保留 _internal 文件夹。',
            'Nori Camera', 0x10)
        raise SystemExit(1)
