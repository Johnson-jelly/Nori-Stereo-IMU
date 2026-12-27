"""V2 whole-stream validation plus bounded lossless diagnosis/selected recording."""
import argparse
import hashlib
import json
import multiprocessing as mp
import queue
import socket
import threading
import time
from contextlib import contextmanager
from pathlib import Path
from configuration import load,path_for,atomic_json
from tcp_protocol import *
from segment_recorder import SelectiveSegmentRecorder
from control_api import serve
from preview import DEFAULTS, SharedPreview

class Receiver:
    def __init__(self,c,out,previews=None,ctx=None):
        self.c=c;self.out=Path(out);self.previews=previews
        self.q=queue.Queue(c['stream']['queue_frames']);self.stop=threading.Event()
        signals=ctx or threading
        self.done=signals.Event();self.failed=threading.Event()
        self.close_gui=signals.Event();self.user_close=signals.Event()
        self.show_gui=signals.Event();self.gui_opened=signals.Event()
        self.gui=None
        self.rec=SelectiveSegmentRecorder(out,c['recording']['min_free_bytes'])
        self.state=dict(protocol_version=2,STREAM_TRANSPORT_INTEGRITY='RUNNING',
            SEGMENT_PERSISTENCE_INTEGRITY='SEPARATE',camera_frames=None,network_received_frames=0,
            imu_decoded_frames=0,gui_displayed_frames=None,gui_skipped_frames=None,
            crc_errors=0,camera_gaps=0,sequence_errors=0,metadata_errors=0,imu_errors=0,
            queue_overflow=0,queue_wait_events=0,queue_high_watermark=0,
            errors=[],output=str(out),source_session_complete=False,stop_trigger=None,
            gui_unexpected_exit=False,preview_publish_errors=0,
            preview_config={**DEFAULTS, **c['preview']})
        self.worker=threading.Thread(target=self.work,daemon=False);self.started=time.monotonic()
        self.worker.start()
    def snapshot(self):
        return dict(self.state,recorder=self.rec.snapshot(),done=self.done.is_set(),close_gui=self.close_gui.is_set())
    def command(self,command):
        if command=='status':return self.snapshot()
        if command=='show_gui':
            if self.gui is None or not self.gui.is_alive():
                return dict(accepted=False,reason='预览窗口已退出，仍可停止采集。')
            self.show_gui.set()
            return dict(accepted=True)
        if command=='close_gui':self.close_gui.set();return {'accepted':True}
        if self.done.is_set():return dict(accepted=False,reason='stream ended')
        if command not in ('record_start','record_stop','stop_stream','r','b','z'):raise ValueError('unknown command')
        event=threading.Event();answer={}
        try:self.q.put(('command',command,event,answer),timeout=min(2.,self.c['network']['timeout']))
        except queue.Full:return dict(accepted=False,reason='queue full')
        if not event.wait(15):return dict(accepted=False,reason='control timeout')
        return answer
    def work(self):
        try:
            import cv2
            from imu_decoder import Adapter
            cv2.setNumThreads(1);adapter=Adapter()
            while True:
                item=self.q.get()
                try:
                    if item[0]=='end':
                        self.rec.finish(item[1],item[2]);break
                    if item[0]=='command':
                        _,cmd,event,answer=item
                        try:
                            if cmd in ('record_start','record_stop'):answer.update(self.rec.command(cmd))
                            elif cmd=='stop_stream':
                                self.state['stop_trigger']='stop_stream'
                                self.stop.set();answer.update(accepted=True,state='STOPPING')
                            else:adapter.command(cmd);answer.update(accepted=True)
                        except Exception as exc:answer.update(accepted=False,error=str(exc))
                        finally:event.set()
                        with (self.out/'control_events.jsonl').open('a') as f:f.write(json.dumps(dict(t=time.monotonic_ns(),command=cmd,response=answer))+'\n')
                        continue
                    _,meta,raw=item
                    try:info=adapter.decode(meta,raw)
                    except Exception:
                        self.state['metadata_errors']+=1;raise
                    self.state['imu_decoded_frames']+=1
                    self.state['diagnostics']=adapter.summary()
                    self.state['imu_errors']=adapter.counts['invalid_imu']+adapter.counts['imu_old']+adapter.counts['diagnostic_missing_imu']
                    if self.state['imu_errors']:raise ValueError('IMU discontinuity')
                    self.rec.write(meta,raw,info)
                    previews=self.previews
                    if previews is not None:
                        try:
                            previews.publish(adapter,info,self.state,self.rec.snapshot())
                        except Exception as exc:
                            self.state['preview_publish_errors']+=1
                            self.state['last_preview_error']=str(exc)
                            if self.state['preview_publish_errors']==1:
                                print('预览更新失败，采集继续。',exc,flush=True)
                finally:self.q.task_done()
        except BaseException as exc:
            self.state['errors'].append('processing: '+repr(exc));self.failed.set();self.stop.set()
            try:self.rec.finish('PARTIAL','processing failure')
            except Exception as error:self.state['errors'].append(repr(error))
            # Release waiters; a failed worker must never leave q.join blocked.
            while True:
                try:
                    item=self.q.get_nowait()
                    if item[0]=='command':item[3].update(accepted=False,error='worker failed');item[2].set()
                    self.q.task_done()
                except queue.Empty:break
    def check_preview(self):
        # Only explicit user intent can propagate from the window to the camera.
        if self.user_close.is_set() and not self.stop.is_set():
            self.state['stop_trigger']='window_closed'
            self.stop.set()
        if self.gui is not None and not self.gui.is_alive():
            self.gui=None
            self.previews=None
            if not self.stop.is_set() and not self.close_gui.is_set():
                self.state['gui_unexpected_exit']=True
                print('预览意外退出，采集和已启动的录制将继续。再次双击 NoriCamera.exe 可安全结束。',flush=True)

    def receive(self,sock):
        digest=hashlib.sha256();count=size=0;sid=None;first=last=None;end=None;stop_sent=False
        timeout=self.c['network']['timeout']
        try:
            kind,sid,seq,_,payload=receive_message(sock,timeout)
            start=read_control(payload)
            if kind!=START or seq!=0 or start.get('protocol_version')!=2:raise ProtocolError('start','V2 START required')
            self.state['session_id']=sid.hex();atomic_json(self.out/'session_start.json',start)
            while True:
                if self.failed.is_set():raise RuntimeError('processing failed')
                self.check_preview()
                if self.stop.is_set() and not stop_sent:
                    send_message(sock,STOP,sid,count,json_bytes({'command':'stop_stream'}),timeout=timeout);stop_sent=True
                kind,session,seq,meta,payload=receive_message(sock,timeout)
                if session!=sid:raise ProtocolError('session','session changed')
                if seq!=count:self.state['sequence_errors']+=1;raise ProtocolError('sequence','sequence discontinuity')
                if kind==END:
                    end=read_control(payload);atomic_json(self.out/'session_end.json',end);break
                if kind!=FRAME:raise ProtocolError('order','FRAME/END required')
                idx=meta['frame_index']
                if last is not None and idx!=last+1:
                    self.state['camera_gaps']+=max(1,idx-last-1);raise ProtocolError('camera','frame discontinuity')
                if first is None:first=idx
                last=idx;digest.update(payload);count+=1;size+=len(payload)
                self.state['network_received_frames']=count
                arrival=time.monotonic()
                self.state.setdefault('first_arrival_s',arrival)
                self.state['last_arrival_s']=arrival
                frame = ('frame', meta, payload)
                try:
                    self.q.put_nowait(frame)
                except queue.Full:
                    # Pause socket reads during short bursts. All frames still
                    # pass through the same ordered decoder and recorder.
                    self.state['queue_wait_events'] += 1
                    try:
                        self.q.put(frame, timeout=timeout)
                    except queue.Full:
                        self.state['queue_overflow'] += 1
                        raise RuntimeError(f'lossless processing queue full for {timeout:g}s') from None
                self.state['queue_high_watermark'] = max(self.state['queue_high_watermark'], self.q.qsize())
            expected=dict(total_frames=count,total_payload_bytes=size,first_sequence=0 if count else None,
                last_sequence=count-1 if count else None,first_source_frame_index=first,last_source_frame_index=last,
                source_payload_sha256=digest.hexdigest())
            if any(end.get(k)!=v for k,v in expected.items()):raise ProtocolError('end','END count/hash/range mismatch')
            source_bytes,source=decode_summary(end)
            self.state['source_stop_reason']=source.get('stop_reason')
            (self.out/'source_capture_summary.json').write_bytes(source_bytes)
            self.state['camera_frames']=source.get('camera_frames_received',source.get('frames_received'))
            if not count or end.get('run_status')!='PASS' or not source.get('capture_pass') or source.get('frames_received')!=count:
                raise ProtocolError('source','source incomplete/failed')
            self.state['STREAM_TRANSPORT_INTEGRITY']='PASS'
        except BaseException as exc:
            code=getattr(exc,'code','')
            if code=='crc':self.state['crc_errors']+=1
            self.state['errors'].append(repr(exc))
            self.state['STREAM_TRANSPORT_INTEGRITY']='PARTIAL' if code=='early_eof' or isinstance(exc,KeyboardInterrupt) else 'FAIL'
        finally:
            # Drain queued complete frames before finalizing; no GUI dependencies.
            while self.worker.is_alive():
                try:self.q.put(('end','COMPLETE' if self.state['STREAM_TRANSPORT_INTEGRITY']=='PASS' else 'PARTIAL','stream end'),timeout=.2);break
                except queue.Full:continue
            self.worker.join()
            if self.failed.is_set():self.state['STREAM_TRANSPORT_INTEGRITY']='FAIL'
            if self.rec.error:self.state['errors'].append('persistence: '+self.rec.error)
            self.state.update(stream_sha256=digest.hexdigest(),payload_bytes=size,stop_sent=stop_sent,
                elapsed_s=time.monotonic()-self.started,session_end_valid=self.state['STREAM_TRANSPORT_INTEGRITY']=='PASS')
            self.state['receiver_fps']=max(0,count-1)/max(self.state.get('last_arrival_s',0)-self.state.get('first_arrival_s',0),.001)
            if self.state['STREAM_TRANSPORT_INTEGRITY']=='PASS':
                try:
                    ack=dict(STREAM_TRANSPORT_INTEGRITY='PASS',frames=count,stream_sha256=digest.hexdigest(),SEGMENT_PERSISTENCE_INTEGRITY='SEPARATE',protocol_version=2)
                    send_message(sock,ACK,sid,count,json_bytes(ack),timeout=timeout);self.state['ack_sent']=True
                except Exception as exc:self.state['errors'].append('ACK: '+str(exc));self.state['ack_sent']=False
            self.done.set();atomic_json(self.out/'stream_summary.json',self.snapshot())
        return not self.state['errors'] and self.state['STREAM_TRANSPORT_INTEGRITY']=='PASS'

def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--run-id',required=True)
    p.add_argument('--no-gui',action='store_true');p.add_argument('--close-after-end',type=float)
    p.add_argument('--exercise',help='test-only JSON [[seconds,key],...] through Tk key bindings')
    a=p.parse_args();c=load(a.config)
    if not a.run_id or any(x not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for x in a.run_id):p.error('invalid run id')
    return run_session(c,a)

@contextmanager
def tcp_listener(net):
    with socket.socket() as listener:
        if hasattr(socket,'SO_EXCLUSIVEADDRUSE'):
            listener.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
        else:
            listener.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        listener.bind((net['host_bind_ip'],net['tcp_port']))
        listener.listen(1)
        listener.settimeout(.25)

        def accept():
            try:
                sock,peer=listener.accept()
            except socket.timeout:
                return None
            if peer[0]!=net['expected_peer_ip']:
                sock.close()
                return None
            return sock

        yield accept


def run_session(c,a,board=None,ready=None):
    out=path_for(c,c['recording']['root'])/a.run_id;out.mkdir(parents=True,exist_ok=False)
    ctx=mp.get_context('spawn')
    previews=SharedPreview(ctx,{**DEFAULTS,**c['preview']}) if not a.no_gui else None
    receiver=Receiver(c,out,previews,ctx)
    mode=c.get('transport','tcp')
    receiver.state['transport']=mode
    runtime=Path(c.get('_control',Path(c['_prefix'])/'results/runtime/control.json'))
    try:
        server,endpoint=serve(receiver.command,runtime)
    except BaseException:
        receiver.q.put(('end','PARTIAL','control server failed'));receiver.worker.join()
        raise
    child=None;result=False;resources=[];resource_stop=threading.Event()
    def monitor():
        import psutil,os
        proc=psutil.Process(os.getpid())
        while not resource_stop.wait(.5):
            disk,net=psutil.disk_io_counters(),psutil.net_io_counters()
            resources.append(dict(t=time.monotonic(),cpu_percent=proc.cpu_percent(),rss=proc.memory_info().rss,
                disk=disk._asdict() if disk else {},network=net._asdict() if net else {}))
    thread=threading.Thread(target=monitor,daemon=True);thread.start()
    try:
        listener=board.ssh_listener() if mode=='ssh' else tcp_listener(c['network'])
        with listener as accept:
            if previews is not None:
                from gui import run
                child=ctx.Process(target=run,args=(previews,endpoint,out,receiver.done,receiver.close_gui,
                    receiver.user_close,c['preview']['fps'],a.close_after_end,json.loads(a.exercise) if a.exercise else [],
                    receiver.show_gui,receiver.gui_opened))
                child.start()
                receiver.gui=child
                if ready and not receiver.gui_opened.wait(8):
                    raise RuntimeError('预览窗口未能启动，已取消板卡采集。')
            if ready:
                ready(receiver)
            if receiver.user_close.is_set() or receiver.stop.is_set():
                raise InterruptedError('已取消启动。')
            atomic_json(out/'ready.json',dict(listening=True,transport=mode,output=str(out)))
            print('RECEIVER_READY='+str(out),flush=True)
            if board is not None:
                board.start(c,a.run_id)
            deadline=time.monotonic()+60
            while True:
                receiver.check_preview()
                if time.monotonic()>=deadline:
                    if mode=='ssh':raise TimeoutError('未收到板卡的 SSH 图像流，请检查板端发送日志。')
                    raise TimeoutError('板卡未回连，请检查 Windows IP、端口和入站防火墙，或改用 transport = ssh。')
                sock=accept()
                if sock is not None:break
                if board is not None:board.check_starting()
            with sock:
                result=receiver.receive(sock)
            if child:
                until=time.monotonic()+a.close_after_end+5 if a.close_after_end is not None else None
                while child.is_alive() and (until is None or time.monotonic()<until):
                    try:child.join(.5)
                    except KeyboardInterrupt:receiver.close_gui.set()
    except BaseException as exc:
        receiver.state['errors'].append(repr(exc));receiver.state['STREAM_TRANSPORT_INTEGRITY']='FAIL'
        print('Receiver:',exc,flush=True)
    finally:
        if receiver.worker.is_alive():receiver.q.put(('end','PARTIAL','receiver exit'));receiver.worker.join()
        receiver.done.set();receiver.close_gui.set()
        if child and child.is_alive():child.join(5)
        if child and child.is_alive():child.terminate();child.join(5)
        resource_stop.set();thread.join(2);server.shutdown()
        try:runtime.unlink(missing_ok=True)
        except OSError:pass
        gp=out/'gui_stats.json'
        if gp.exists():
            gs=json.loads(gp.read_text());receiver.state['gui_displayed_frames']=gs['gui_displayed_frames']
            receiver.state['gui_skipped_frames']=receiver.state['network_received_frames']-gs['gui_displayed_frames']
            receiver.state['gui_fps']=gs['gui_fps']
            receiver.state['panel_fps']=gs.get('panel_fps',0.)
            receiver.state['display_backend']=gs.get('display_backend')
            receiver.state['gui_exit_reason']=gs.get('exit_reason')
            receiver.state['gui_status']='PASS' if gs['window_opened'] and not gs['errors'] and child.exitcode==0 and not receiver.state['gui_unexpected_exit'] else 'FAIL'
            if receiver.state['gui_status']=='PASS' and not gs['gui_displayed_frames']:
                receiver.state['gui_status']='NO_FRAMES'
            elif receiver.state['gui_status']=='PASS' and (gs['render_errors'] or receiver.state['preview_publish_errors']):
                receiver.state['gui_status']='DEGRADED'
            if receiver.state['gui_status']=='FAIL':receiver.state['errors'].append(f"GUI exit {child.exitcode}: {gs['errors']}")
        elif child:
            receiver.state['gui_status']='FAIL'
            receiver.state['errors'].append('GUI exited without final statistics; exit='+str(child.exitcode))
        else:receiver.state['gui_status']='NOT_REQUESTED'
        receiver.state['gui_exit_code']=child.exitcode if child else None
        atomic_json(out/'resources.json',resources);atomic_json(out/'stream_summary.json',receiver.snapshot())
    return 0 if result and not receiver.state['errors'] else 3

if __name__=='__main__':raise SystemExit(main())
