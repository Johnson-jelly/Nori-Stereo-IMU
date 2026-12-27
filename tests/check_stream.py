"""Source regression test. See BUILD.md."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'win/src'))
import json
import socket
import subprocess
import sys
import tarfile
import tempfile
from types import SimpleNamespace
from configuration import load
from tcp_receiver import run_session
from launch import ROOT
from validate_segment import validate


class ReplayBoard:
    def __init__(self, folder):
        self.folder = folder

    def start(self, c, run_id):
        sender = self.folder / 'tcp_sender.py'
        with tarfile.open(next((ROOT / 'edge').glob('*.gz'))) as package:
            sender.write_bytes(package.extractfile('nanopi-aarch64/src/tcp_sender.py').read())
        sample = Path(__file__).resolve().parents[2] / 'Nori-Windows-x64-v2.0.0-rc1' / 'sample'
        self.proc = subprocess.Popen([sys.executable, '-B', '-X', 'utf8', str(sender),
            '--host', '127.0.0.1', '--port', str(c['network']['tcp_port']),
            '--output', str(self.folder / 'sender'), 'replay', '--session', str(sample)],
            stdout=subprocess.DEVNULL)

    def check_starting(self):
        if self.proc.poll() is not None:
            raise RuntimeError('replay exited')


def main():
    with tempfile.TemporaryDirectory() as folder:
        cfg = load(ROOT / 'win/config/windows.yaml')
        cfg['_prefix'] = folder
        with socket.socket() as probe:
            probe.bind(('127.0.0.1',0))
            port = probe.getsockname()[1]
        cfg['network'].update(host_bind_ip='127.0.0.1',expected_peer_ip='127.0.0.1',tcp_port=port)
        tx = ReplayBoard(Path(folder))
        args = SimpleNamespace(run_id='replay',no_gui=False,close_after_end=1,exercise=None)
        code = run_session(cfg,args,board=tx)
        exitcode = tx.proc.wait(20)
        out = Path(folder)/'recordings/replay'
        s = json.loads((out/'stream_summary.json').read_bytes())
        print('receiver',code,'sender',exitcode,'GUI',s['gui_status'],'preview frames',s['gui_displayed_frames'],
              'frames',s['network_received_frames'],'IMU',s.get('diagnostics',{}).get('imu_samples'),
              'integrity',s['STREAM_TRANSPORT_INTEGRITY'],'errors',s['errors'])
        assert code == exitcode == 0 and s['gui_status'] == s['STREAM_TRANSPORT_INTEGRITY'] == 'PASS'
        assert s['network_received_frames'] == 273 and s['diagnostics']['imu_samples'] == 2731
        assert s['gui_displayed_frames']>0 and s['ack_sent']


if __name__ == '__main__':
    main()
