"""Source regression test. See BUILD.md."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'win/src'))
import csv
import hashlib
import io
import json
import multiprocessing as mp
import tempfile
from unittest.mock import patch
import time

from configuration import load
from control_api import request, serve
from tcp_receiver import Receiver
from tcp_protocol import ACK, END, FRAME, START, STOP, encode, json_bytes, meta_from_row, receive_message, summary_envelope
from validate_segment import validate

SAMPLE = Path(__file__).resolve().parents[2] / 'Nori-Windows-x64-v2.0.0-rc1/sample'
from paths import ROOT


def crash_preview(signal):
    signal.wait(15)
    raise SystemExit(9)


class Replay:
    """Run the project's wire decoder on the original sample with no OS network socket."""
    def __init__(self, receiver, event, endpoint):
        self.receiver = receiver
        self.event = event
        self.endpoint = endpoint
        self.input = self.messages()
        self.block = b''
        self.outgoing = io.BytesIO()

    def messages(self):
        session = b'x'*16
        yield b''.join(encode(START, session, 0, json_bytes(dict(protocol_version=2,source='test_replay'))))
        raw = (SAMPLE/'raw_frames.bin').read_bytes()
        with (SAMPLE/'raw_index.csv').open() as fp:
            rows = list(csv.DictReader(fp))
        for i,row in enumerate(rows):
            if i==30:
                self.event.set()
                self.receiver.gui.join(6)
                assert self.receiver.gui.exitcode==9
            if i==230:
                state = request(self.endpoint)
                assert state['gui_unexpected_exit'] and not self.receiver.stop.is_set()
                assert state['recorder']['recorded_frames']>=180
                assert self.outgoing.tell()==0, 'GUI exit sent a premature STOP'
                assert request(self.endpoint,'stop_stream')['accepted']
            offset,n=int(row['byte_offset']),int(row['byte_length'])
            yield b''.join(encode(FRAME,session,i,raw[offset:offset+n],meta_from_row(row)))
        end = dict(total_frames=len(rows),total_payload_bytes=len(raw),first_sequence=0,
                   last_sequence=len(rows)-1,first_source_frame_index=int(rows[0]['frame_index']),
                   last_source_frame_index=int(rows[-1]['frame_index']),
                   source_payload_sha256=hashlib.sha256(raw).hexdigest(),run_status='PASS',
                   **summary_envelope((SAMPLE/'capture_summary.json').read_bytes()))
        yield b''.join(encode(END,session,len(rows),json_bytes(end)))

    def send(self,b):
        return self.outgoing.write(b)

    def recv(self,n):
        if not self.block:
            self.block=next(self.input)
        chunk,self.block=self.block[:n],self.block[n:]
        return chunk

    def settimeout(self,_):
        pass


def test_crash(ctx, folder):
    cfg=load(ROOT/'win/config/windows.yaml')
    rx=Receiver(cfg,folder,ctx=ctx)
    server,endpoint=serve(rx.command,folder/'ctrl.json')
    try:
        with patch('socket.socket', side_effect=OSError(10048,'No available TCP port')):
            for _ in range(200):
                assert not request(endpoint)['done']
            event=ctx.Event()
            child=ctx.Process(target=crash_preview,args=(event,))
            child.start()
            rx.gui=child
            assert request(endpoint,'record_start')['accepted']
            stream=Replay(rx,event,endpoint)
            assert rx.receive(stream),rx.state['errors']
            stream.outgoing.seek(0)
            stream.recv=stream.outgoing.read
            stop=receive_message(stream)
            assert stop[0]==STOP and stop[2]>=230,stop
            assert receive_message(stream)[0]==ACK and not stream.outgoing.read()
            assert rx.state['stop_trigger']=='stop_stream'
            saved=validate(folder/'segment_0001')
            assert saved['status']=='PASS' and saved['frames']==273
            print('PASS: no TCP, 200 commands, preview exited at 30, manual STOP at', stop[2], 'validated',saved['frames'])
    finally:
        if rx.worker.is_alive():
            rx.q.put(('end','PARTIAL','test exit'));rx.worker.join()
        server.shutdown()


def test_window(ctx,folder,keys):
    from gui import run
    cfg=load(ROOT/'win/config/windows.yaml')
    rx=Receiver(cfg,folder,ctx=ctx)
    server,endpoint=serve(rx.command,folder/'ctrl.json')
    from preview import SharedPreview, DEFAULTS
    q=SharedPreview(ctx,dict(DEFAULTS, fps=20))
    try:
        child=ctx.Process(target=run,args=(q,endpoint,folder,rx.done,rx.close_gui,rx.user_close,20,.1,keys))
        child.start()
        rx.gui=child
        until=time.monotonic()+9
        while time.monotonic()<until and not rx.stop.is_set():
            rx.check_preview()
            time.sleep(.05)
        assert rx.stop.is_set() and not rx.state['gui_unexpected_exit'],rx.state
        rx.done.set()
        child.join(5)
        stats=json.loads((folder/'gui_stats.json').read_bytes())
        assert not stats['errors'] and not stats['control_errors'],stats
        if keys[-1][1]=='F12':
            assert [e['command'] for e in stats['events']]==['record_start','record_stop','stop_stream']
            assert all(e['result']['accepted'] for e in stats['events'])
            assert rx.state['stop_trigger']=='stop_stream'
        else:
            assert rx.state['stop_trigger']=='window_closed'
        print('PASS: keys',keys,stats['exit_reason'],rx.state['stop_trigger'])
    finally:
        rx.close_gui.set()
        if rx.worker.is_alive():
            rx.q.put(('end','COMPLETE','test exit'));rx.worker.join()
        server.shutdown()


if __name__=='__main__':
    ctx=mp.get_context('spawn')
    with tempfile.TemporaryDirectory() as tmp:
        test_crash(ctx,Path(tmp))
    if '--gui' in __import__('sys').argv:
        for keys in [[(.4,'F9'),(.8,'F10'),(1.2,'F12')],[(.5,'Escape')]]:
            with tempfile.TemporaryDirectory() as tmp:
                test_window(ctx,Path(tmp),keys)
