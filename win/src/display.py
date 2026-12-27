"""Direct BGR presentation to a Tk child window, with a portable Tk fallback."""
import ctypes as ct
from ctypes import wintypes as wt
import struct
import sys


class Surface:
    def __init__(self, parent, width, height):
        import tkinter as tk
        self.widget = tk.Frame(parent, width=width, height=height, background='#121820',
                               borderwidth=0, highlightthickness=0)
        self.widget.pack()
        self.widget.pack_propagate(False)
        self.width, self.height = width, height
        self.frame = None
        self.label = None
        self.backend = 'ImageTk'
        if sys.platform == 'win32':
            self.user = ct.WinDLL('user32')
            self.user.GetDC.argtypes = [wt.HWND]
            self.user.GetDC.restype = wt.HDC
            self.user.ReleaseDC.argtypes = [wt.HWND, wt.HDC]
            self.draw = ct.WinDLL('gdi32').StretchDIBits
            self.draw.argtypes = [wt.HDC] + [ct.c_int]*8 + [ct.c_void_p, ct.c_void_p, wt.UINT, wt.DWORD]
            self.draw.restype = ct.c_int
            self.backend = 'GDI'
            self.widget.bind('<Expose>', self.on_expose)

    def on_expose(self, _event):
        # Redraw the last image after unminimizing, including while paused.
        if self.frame is not None and self.backend == 'GDI':
            self.widget.after_idle(self._blit)

    def _blit(self):
        image = self.frame
        h, w = image.shape[:2]
        if image.strides != (3*w, 3, 1) or w % 4 or image.dtype.name != 'uint8':
            return False
        # BITMAPINFOHEADER: negative height means top-down, 24-bit BI_RGB is BGR.
        header = struct.pack('<IiiHHIIiiII', 40, w, -h, 1, 24, 0, image.nbytes, 0, 0, 0, 0)
        hwnd = self.widget.winfo_id()
        dc = self.user.GetDC(hwnd)
        if not dc:
            return False
        try:
            lines = self.draw(dc, 0, 0, self.width, self.height, 0, 0, w, h,
                              image.ctypes.data, header, 0, 0x00CC0020)
            return lines not in (0, -1)
        finally:
            self.user.ReleaseDC(hwnd, dc)

    def show(self, image):
        self.frame = image
        if self.backend == 'GDI' and self._blit():
            return
        import tkinter as tk
        from PIL import Image, ImageTk
        self.backend = 'ImageTk'
        if self.label is None:
            self.label = tk.Label(self.widget, borderwidth=0, highlightthickness=0)
            self.label.pack()
        rgb = Image.frombytes('RGB', (image.shape[1],image.shape[0]), image, 'raw', 'BGR')
        if rgb.size != (self.width,self.height):
            rgb = rgb.resize((self.width,self.height), Image.Resampling.BILINEAR)
        self.photo = ImageTk.PhotoImage(rgb)
        self.label.configure(image=self.photo)
