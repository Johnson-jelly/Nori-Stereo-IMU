"""Local JSON control for the GUI and windows_control.py. No TCP sockets or pickle."""
import json
import secrets
import threading
from multiprocessing.connection import Client, Listener

from configuration import atomic_json


def request(endpoint, command='status'):
    key = bytes.fromhex(endpoint['token'])
    with Client(endpoint['pipe'], family='AF_PIPE', authkey=key) as conn:
        conn.send_bytes(command.encode('ascii'))
        if not conn.poll(20):
            raise TimeoutError('接收端控制命令超时')
        return json.loads(conn.recv_bytes())


class ControlServer:
    def __init__(self, callback, runtime):
        key = secrets.token_bytes(32)
        self.listener = Listener(family='AF_PIPE', authkey=key)
        self.endpoint = {'pipe': self.listener.address, 'token': key.hex()}
        self.callback = callback
        self.closing = threading.Event()
        self.thread = threading.Thread(target=self._serve, name='NoriControl', daemon=True)
        try:
            atomic_json(runtime, self.endpoint)
            self.thread.start()
        except BaseException:
            self.listener.close()
            raise

    def _serve(self):
        from multiprocessing import AuthenticationError
        with self.listener:
            while True:
                try:
                    with self.listener.accept() as conn:
                        if not conn.poll(3):
                            continue
                        cmd = conn.recv_bytes(1024).decode('ascii')
                        shutdown = self.closing.is_set() and cmd == '_shutdown'
                        try:
                            answer = {'accepted': True} if shutdown else self.callback(cmd)
                            data = json.dumps(answer, allow_nan=False).encode('utf-8')
                        except Exception as exc:
                            data = json.dumps({'accepted': False, 'error': str(exc)}).encode()
                        conn.send_bytes(data)
                        if shutdown:
                            return
                except (AuthenticationError, EOFError, OSError, UnicodeError):
                    # A disconnected preview or CLI client must not affect acquisition.
                    if self.closing.is_set():
                        return

    def shutdown(self):
        self.closing.set()
        if self.thread.is_alive():
            try:
                request(self.endpoint, '_shutdown')
            except (EOFError, OSError):
                pass
            self.thread.join(2)


def serve(callback, runtime):
    server = ControlServer(callback, runtime)
    return server, server.endpoint
