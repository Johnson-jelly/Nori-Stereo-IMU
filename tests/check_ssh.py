"""Source regression test. See BUILD.md."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'win/src'))
import configparser
import socket
import tempfile
import threading
from unittest.mock import patch

import paramiko
from board import connect, run_command
from launch import ROOT, settings, camera_config


class TestHost(paramiko.ServerInterface):
    def check_auth_password(self, username, password):
        if (username,password)==('pi',demo):
            return paramiko.AUTH_SUCCESSFUL
        return paramiko.AUTH_FAILED

    def check_channel_request(self, kind, channel_id):
        if kind=='session':
            return paramiko.OPEN_SUCCEEDED
        return paramiko.OPEN_FAILED_ADMINISTRATIVELY_PROHIBITED

    def check_channel_exec_request(self, channel, command):
        assert command==b'echo TEST_CONNECTED'
        ready.set()
        return True


def serve():
    server.start_server(server=TestHost())
    channel=server.accept(10)
    if channel and ready.wait(10):
        channel.sendall(b'TEST_CONNECTED')
        channel.send_exit_status(0)
        channel.close()


demo='test-%_!~@=#$; &中文'
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)
    ini=path/'config.ini'
    ini.write_text((ROOT/'config.ini').read_text('utf-8').replace('password =','password = '+demo),encoding='utf-8-sig')
    b,s=settings(ini)
    key=paramiko.RSAKey.generate(2048)
    hostkeys=paramiko.HostKeys()
    hostkeys.add(b['ip'],key.get_name(),key)
    (path/'.ssh').mkdir()
    hostkeys.save(str(path/'.ssh'/'known_hosts'))
    ready=threading.Event()
    left,right=socket.socketpair()
    with left,right,paramiko.Transport(left) as server,paramiko.SSHClient() as client:
        server.add_server_key(key)
        thread=threading.Thread(target=serve,daemon=True)
        thread.start()
        original=client.connect
        with patch.object(Path,'home',return_value=path), patch.object(client,'connect',side_effect=lambda *a,**kw:original(*a,sock=right,**kw)),patch('getpass.getpass',side_effect=AssertionError('unexpected prompt')):
            ip=connect(client,b)
            assert run_command(client,'echo TEST_CONNECTED')=='TEST_CONNECTED'
            assert demo not in str(camera_config(b,s,ip))
        thread.join(10)
        print('Test host verified, config password login and command execution PASS')
