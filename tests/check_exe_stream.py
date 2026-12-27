"""End-to-end release test against an isolated mock SSH server with real NRT2 samples."""
import configparser
import csv
import hashlib
import json
import os
from pathlib import Path
import queue
import secrets
import shutil
import socket
import subprocess
import sys
import tempfile
import time

import paramiko

from check_window import env, ui, wait, window
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'win/src'))
from control_api import request
from tcp_protocol import ACK, END, FRAME, START, STOP, json_bytes, meta_from_row, receive_message, send_message, summary_envelope
from tools_ui import process


class MockBoard(paramiko.ServerInterface):
    def __init__(self, secret):
        self.secret = secret
        self.commands = queue.Queue()
        self.forward = None

    def check_auth_password(self, user, password):
        if user=='pi' and password==self.secret:
            return paramiko.AUTH_SUCCESSFUL
        return paramiko.AUTH_FAILED

    def check_channel_request(self, kind, channel_id):
        return paramiko.OPEN_SUCCEEDED if kind=='session' else paramiko.OPEN_FAILED_ADMINISTRATIVELY_PROHIBITED

    def check_channel_exec_request(self, channel, command):
        self.commands.put(command)
        return True  # Never execute SSH input.

    def check_port_forward_request(self, address, port):
        assert address=='127.0.0.1' and port==0
        self.forward = (address, 32001)
        return self.forward[1]

    def cancel_port_forward_request(self, address, port):
        assert (address,port)==self.forward

    def command(self, server, expected, response=None):
        channel=server.accept(20)
        assert channel
        cmd=self.commands.get(timeout=5)
        assert expected in cmd and self.secret.encode() not in cmd
        if response:
            channel.sendall(response)
            channel.send_exit_status(0)
            channel.close()
        return channel


def stream(ch, home, app, sample, early):
    sid=os.urandom(16)
    control=json.loads((home/'logs/runtime/control.json').read_bytes())
    digest=hashlib.sha256()
    total=0
    raw=(sample/'raw_frames.bin').read_bytes()
    with (sample/'raw_index.csv').open() as source:
        rows=list(csv.DictReader(source))
    send_message(ch,START,sid,0,json_bytes(dict(protocol_version=2,source='mock')))
    start=time.perf_counter()
    count=0
    stopped=False
    for i,row in enumerate(rows):
        time.sleep(max(0,start+i/30.445-time.perf_counter()))
        if i==18:
            assert request(control,'record_start')['accepted']
        if i==65:
            assert request(control,'show_gui')['accepted']
        if not early and i==133:
            assert request(control,'record_stop')['accepted']
        if early and i==90:
            assert subprocess.run([home/'NoriCamera.exe'],env=env(),timeout=5).returncode==0
            hwnd=wait(lambda:window(app.pid))
            assert ui.PostMessageW(hwnd,0x10,0,0)  # invoke the controller's safe shutdown
            start=time.perf_counter()-i/30.445
        if ch.recv_ready():
            assert receive_message(ch)[0]==STOP
            stopped=True
            break
        meta=meta_from_row(row)
        offset,n=int(row['byte_offset']),int(row['byte_length'])
        frame=raw[offset:offset+n]
        send_message(ch,FRAME,sid,i,frame,meta)
        digest.update(frame)
        count+=1
        total+=n
    assert stopped==early
    summary=json.loads((sample/'capture_summary.json').read_bytes())
    summary.update(frames_received=count,camera_frames_received=count,capture_pass=True,
                   stop_reason='mock_stop' if stopped else 'mock_end')
    end=dict(total_frames=count,total_payload_bytes=total,first_sequence=0,last_sequence=count-1,
             first_source_frame_index=int(rows[0]['frame_index']),last_source_frame_index=int(rows[count-1]['frame_index']),
             source_payload_sha256=digest.hexdigest(),run_status='PASS',**summary_envelope(json_bytes(summary)))
    send_message(ch,END,sid,count,json_bytes(end))
    ack=receive_message(ch)
    assert ack[0]==ACK and json.loads(ack[4])['stream_sha256']==digest.hexdigest()
    return count


def test(package,sample,early):
    with tempfile.TemporaryDirectory(dir=package.parent,prefix='本机 验收 ') as folder:
        home=Path(folder)
        shutil.copytree(package/'_internal',home/'_internal')
        shutil.copyfile(package/'NoriCamera.exe',home/'NoriCamera.exe')
        profile=home/'test_home'
        known=profile/'.nori-camera'
        known.mkdir(parents=True)
        cfg=configparser.ConfigParser(interpolation=None)
        cfg.read(package/'config.ini',encoding='utf-8-sig')
        assert not cfg['board']['password']
        testenv=env()
        testenv.update(USERPROFILE=str(profile))
        key=paramiko.RSAKey.generate(2048)
        mock=MockBoard(secrets.token_urlsafe(24)+'%$!中文')
        # Use a local interface, no 0.0.0.0 listener, accept only this same PC.
        ip=socket.gethostbyname(socket.gethostname())
        assert ip in socket.gethostbyname_ex(socket.gethostname())[2]
        with socket.socket() as listener:
            listener.bind((ip,0))
            port=listener.getsockname()[1]
            hosts=paramiko.HostKeys()
            hosts.add(f'[{ip}]:{port}',key.get_name(),key)
            hosts.save(str(known/'known_hosts'))
            cfg['board'].update(ip=ip,ssh_port=str(port),password=mock.secret)
            with (home/'config.ini').open('w',encoding='utf-8-sig') as f:
                cfg.write(f)
            listener.listen(1)
            listener.settimeout(12)
            app=subprocess.Popen([home/'NoriCamera.exe'],env=testenv)
            try:
                conn,peer=listener.accept()
                listener.close()
                assert peer[0]==ip
                with conn,paramiko.Transport(conn) as server:
                    server.add_server_key(key)
                    server.start_server(server=mock)
                    mock.command(server,b'NORI_INSTALLED',b'NORI_INSTALLED\n')
                    mock.command(server,b'timeout 40 ./bin/doctor',b'PASS\n')
                    sender=mock.command(server,b'./bin/start_sender --config')
                    with server.open_forwarded_tcpip_channel(('127.0.0.1',23000),mock.forward) as ch:
                        frames=stream(ch,home,app,sample,early)
                    sender.send_exit_status(0)
                    sender.close()
                    assert app.wait(timeout=18)==0
                assert not (home/'logs/runtime/control.json').exists()
                out,=list((home/'recordings').glob('live_*'))
                stats=json.loads((out/'stream_summary.json').read_bytes())
                print({k:stats[k] for k in ('STREAM_TRANSPORT_INTEGRITY','network_received_frames','gui_status',
                        'gui_displayed_frames','gui_fps','crc_errors','ack_sent','stop_trigger')},flush=True)
                assert stats['network_received_frames']==frames==stats['imu_decoded_frames']
                assert stats['STREAM_TRANSPORT_INTEGRITY']==stats['gui_status']=='PASS'
                assert stats['ack_sent'] and not stats['errors'] and not stats['crc_errors']
                assert stats['stop_sent']==early
                if not early:
                    assert stats['gui_fps']>=29 and stats['gui_displayed_frames']>=frames*.95
                seg=out/'segment_0001'
                assert stats['recorder']['recorded_frames']>40
                print(process(seg,not early),flush=True)
                for path in list((home/'logs').glob('*.log'))+list(out.rglob('*.json')):
                    assert mock.secret.encode() not in path.read_bytes()
            finally:
                if app.poll() is None:
                    hwnd=window(app.pid)
                    if hwnd:
                        ui.PostMessageW(hwnd,0x10,0,0)
                    try: app.wait(timeout=4)
                    except subprocess.TimeoutExpired: app.terminate()
                for path in (home/'logs').glob('*.log'):
                    trace=path.read_text('utf-8')
                    assert mock.secret not in trace
                    print(trace[-1700:],flush=True)
                    assert 'Traceback' not in trace


if __name__=='__main__':
    for early in (False,True):
        test(Path(sys.argv[1]).resolve(),Path(sys.argv[2]).resolve(),early)
    print('PASS: frozen SSH, preview, recording, readback, export and safe stop')
