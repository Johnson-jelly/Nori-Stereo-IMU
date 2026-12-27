"""Explicit hardware acceptance. Use ONLY on a new, blank, extracted test copy."""
import configparser
import json
from pathlib import Path
import subprocess
import sys
import time

from check_window import env
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'win/src'))
from control_api import request
from validate_segment import validate


def run(home):
    control=home/'logs/runtime/control.json'
    ini=configparser.ConfigParser(interpolation=None)
    ini.read(home/'config.ini',encoding='utf-8-sig')
    if (control.exists() or ini['board']['password'] or ini.getint('stream','max_seconds')<110 or
            any((home/'recordings').glob('live_*'))):
        raise RuntimeError('Use a fresh test folder with an empty password and at least 110 seconds available.')
    app=subprocess.Popen([home/'NoriCamera.exe'],env=env())
    print('Waiting for graphical login, pid',app.pid,flush=True)
    end=time.monotonic()+420
    while not control.exists():
        if app.poll() is not None:
            raise RuntimeError('Login closed before receiving')
        if time.monotonic()>end:
            raise TimeoutError('Login timed out, no automated recording started')
        time.sleep(.3)
    endpoint=json.loads(control.read_bytes())
    out=None
    start=None
    steps=iter([(20,'record_start'),(30,'record_stop'),(90,'stop_stream')])
    step=next(steps)
    report=0
    try:
        while time.monotonic()<end:
            state=request(endpoint)
            out=Path(state['output'])
            if out.parent != home/'recordings':
                raise RuntimeError('Wrong session directory')
            if state['done'] or state['gui_unexpected_exit']:
                raise RuntimeError('Stream ended early or preview exited')
            if not state['network_received_frames']:
                time.sleep(.25)
                continue
            if start is None:
                start=time.monotonic()
            elapsed=time.monotonic()-start
            if elapsed>=report:
                print(round(elapsed,1),'s',state['network_received_frames'],'received',
                      state['recorder']['recorded_frames'],'saved',state['crc_errors'],'CRC errors',flush=True)
                report+=10
            if elapsed>=step[0]:
                ans=request(endpoint,step[1])
                print(step[1],ans,flush=True)
                if not ans.get('accepted'):
                    raise RuntimeError('Command rejected')
                step=next(steps,None)
                if step is None:
                    break
            time.sleep(.12)
    finally:
        if step and out and out.parent==home/'recordings' and control.exists():
            request(endpoint,'stop_stream')
    rc=app.wait(75)
    summary=json.loads((out/'stream_summary.json').read_bytes())
    print(out,flush=True)
    print({k:summary.get(k) for k in ('STREAM_TRANSPORT_INTEGRITY','ack_sent','gui_status','display_backend',
          'network_received_frames','imu_decoded_frames','gui_displayed_frames','gui_skipped_frames',
          'receiver_fps','gui_fps','panel_fps','crc_errors','imu_errors','errors','stop_trigger')},flush=True)
    print('IMU Hz',summary.get('diagnostics',{}).get('imu_hz'),flush=True)
    strict=validate(out/'segment_0001')
    print('Segment',strict['frames'],strict['status'],strict['checks'],flush=True)
    assert rc==0 and summary['STREAM_TRANSPORT_INTEGRITY']==summary['gui_status']=='PASS'
    assert summary['ack_sent'] and not summary['errors'] and not summary['crc_errors']
    assert summary['gui_fps']>=29.5 and summary['network_received_frames']==summary['imu_decoded_frames']
    assert strict['status']=='PASS' and strict['frames']==summary['recorder']['recorded_frames']>0
    assert not control.exists() and step is None
    print('PASS live acceptance',flush=True)


if __name__=='__main__':
    run(Path(sys.argv[1]).resolve())
