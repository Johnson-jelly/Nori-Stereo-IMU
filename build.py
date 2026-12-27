"""Build Windows GUI and package only clean allowlisted inputs."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT=Path(__file__).resolve().parent
SRC=ROOT/'win/src'
sys.path.insert(0,str(SRC))
from paths import VERSION
from launch import settings
from board import ARCHIVE, ARCHIVE_SHA
NAME='Nori-Windows-x64-v'+VERSION


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def archive(folder, paths, target, name):
    path=target/(name+'.zip')
    with zipfile.ZipFile(path,'x',zipfile.ZIP_DEFLATED,compresslevel=5) as z:
        for f in sorted(paths):
            rel=f.relative_to(folder).as_posix()
            z.write(f,name+'/'+rel)
    checksum=digest(path)
    path.with_suffix('.zip.sha256').write_text(checksum+'  '+path.name+'\n',encoding='ascii')
    print(path, path.stat().st_size, checksum,flush=True)


def source_files():
    for fn in ('README.md','config.ini','NoriCamera.spec','requirements.txt','version_info.txt',
               'build_release.ps1','build.py','BUILD.md','win/config/windows.yaml','win/VERSION.json',
               'win/wheels.sha256','edge/'+ARCHIVE):
        yield ROOT/fn
    for pattern in ('tests/check_*.py','win/src/*.py','offline/*.py','win/docs/*.md'):
        yield from ROOT.glob(pattern)


def ensure_clean():
    if sys.version_info[:3] != (3,12,10) or sys.platform!='win32' or sys.maxsize<2**32:
        raise RuntimeError('Build with CPython 3.12.10 x64 on Windows.')
    board,stream=settings(ROOT/'config.ini')
    if board['password'] or board['ip']!='10.42.0.153' or board['user']!='pi':
        raise ValueError('Use the blank release template. Never package a personal config.ini.')
    if json.loads((ROOT/'win/VERSION.json').read_bytes())['version']!=VERSION:
        raise ValueError('Check version numbers.')
    if digest(ROOT/'edge'/ARCHIVE)!=ARCHIVE_SHA:
        raise ValueError('Invalid ARM64 archive.')


def build(target):
    ensure_clean()
    target.mkdir(exist_ok=True,parents=True)
    package=target/NAME
    if package.exists() or any((target/(NAME+suffix)).exists() for suffix in (
            '.zip','.zip.sha256','-source.zip','-source.zip.sha256')):
        raise FileExistsError('Please choose a new output directory.')
    with tempfile.TemporaryDirectory(dir=target, prefix='build_') as tmp:
        path=Path(tmp)
        subprocess.run([sys.executable,'-m','PyInstaller','--workpath',str(path/'work'),
                        '--distpath',str(path/'dist'),str(ROOT/'NoriCamera.spec')],cwd=ROOT,check=True)
        built=path/'dist/NoriCamera'
        for fn in ('NoriCamera.exe','_internal/_tk_data/tk.tcl','_internal/_tcl_data/init.tcl',
                   '_internal/python312.dll','_internal/edge/'+ARCHIVE,'_internal/win/config/windows.yaml'):
            if not (built/fn).is_file():
                raise FileNotFoundError(fn)
        shutil.copyfile(ROOT/'config.ini',built/'config.ini')
        shutil.copyfile(ROOT/'README.md',built/'README.txt')
        files=[f for f in built.rglob('*') if f.is_file()]
        for f in files:
            if (f.suffix.lower() in {'.cmd','.bat','.so','.log','.pem','.key'} or
                f.name.lower() in {'known_hosts','control.json','raw_frames.bin'} or
                f.suffix.lower()=='.exe' and f.name!='NoriCamera.exe'):
                raise ValueError('Unexpected release file: '+str(f))
        hashes=''.join(digest(f)+'  '+f.relative_to(built).as_posix()+'\n' for f in sorted(files))
        (built/'SHA256SUMS.txt').write_text(hashes,encoding='utf-8',newline='\n')
        shutil.copytree(built,package)
    archive(package,[f for f in package.rglob('*') if f.is_file()],target,NAME)
    # Archive the explicit list only, regardless of local venv or recordings.
    archive(ROOT,source_files(),target,NAME+'-source')


if __name__=='__main__':
    build(Path(sys.argv[1]).resolve())
