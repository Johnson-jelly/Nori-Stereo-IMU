# -*- mode: python ; coding: utf-8 -*-
from pathlib import Path
from importlib.metadata import distribution
import sys
from PIL import Image, ImageDraw
from PyInstaller.utils.hooks.tcl_tk import tcltk_info

if not tcltk_info.available:
    raise RuntimeError('Tcl/Tk missing. Set TCL_LIBRARY and TK_LIBRARY to the Python 3.12 tcl8.6 and tk8.6 directories.')

project = Path(SPECPATH)
src = project / 'win/src'
icon = Path(workpath) / 'camera.ico'
icon.parent.mkdir(exist_ok=True, parents=True)
art = Image.new('RGBA',(256,256))
draw = ImageDraw.Draw(art)
draw.rounded_rectangle((4,4,251,251), radius=55, fill='#122336')
draw.rounded_rectangle((22,68,234,187), radius=32, fill='#62e5c2')
for x in (81,175):
    draw.ellipse((x-39,89,x+39,167), fill='#122336')
    draw.ellipse((x-22,106,x+22,150), fill='#5584aa')
    draw.ellipse((x-18,109,x-2,125), fill='#effbff')
draw.rounded_rectangle((99,44,157,53),radius=4,fill='#62e5c2')
art.save(icon)

data = [(str(icon), '.'), (str(project/'win/config/windows.yaml'), 'win/config'),
        (str(project/'win/VERSION.json'), 'win'), (str(project/'win/docs'), 'docs'),
        (str(project/'edge/nori-nanopi-aarch64-v2.0.0-rc1.tar.gz'), 'edge'),
        (str(Path(sys.base_prefix)/'LICENSE.txt'), 'licenses/python'),
        (str(project/'requirements.txt'), 'licenses')]
for name in (project/'requirements.txt').read_text().splitlines():
    dist = distribution(name.split('==')[0])
    for path in dist.files or ():
        if path.name.upper().startswith(('LICENSE','LICENCE','COPYING','NOTICE','AUTHORS')):
            data.append((str(dist.locate_file(path)), 'licenses/'+str(path.parent)))

a = Analysis([str(src/'desktop_entry.py')], pathex=[str(src),str(project/'offline')],
             binaries=[], datas=data, hiddenimports=['pystray._win32','_cffi_backend','PIL._tkinter_finder'],
             excludes=['pystray._appindicator','pystray._darwin','pystray._xorg','pystray._gtk'],
             hookspath=[], runtime_hooks=[], noarchive=False)
pyz = PYZ(a.pure)
exe = EXE(pyz,a.scripts,[],exclude_binaries=True,name='NoriCamera',console=False,
          icon=str(icon), version=str(project/'version_info.txt'), upx=False)
coll = COLLECT(exe, a.binaries, a.datas, name='NoriCamera', upx=False)
