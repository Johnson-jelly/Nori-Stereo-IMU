"""Selective original-payload recorder. One worker owns frame/control ordering."""
import csv
import hashlib
import json
import os
import shutil
import threading
import time
from pathlib import Path
from configuration import atomic_json
from tcp_protocol import FIELDS, row_from_meta, sha_file, fsync_directory

class SelectiveSegmentRecorder:
    def __init__(self, root, min_free_bytes=0):
        self.root=Path(root);self.min_free_bytes=min_free_bytes
        self.state='IDLE';self.number=0;self.completed=[];self.error=None
        self.raw=self.index=self.events=None;self.path=None;self.thread=None
        self.count=self.bytes=0;self.recorded_total=0;self.first=self.last=None
        self.digest=None;self.lock=threading.RLock()
    def event(self,event,**data):
        if self.events:
            self.events.write(json.dumps(dict(event=event,time_ns=time.monotonic_ns(),**data))+'\n');self.events.flush()
    def command(self,command):
        with self.lock:
            if command=='record_start':
                if self.state!='IDLE':return dict(accepted=False,state=self.state,reason='not idle')
                if shutil.disk_usage(self.root).free<self.min_free_bytes:
                    self.error='insufficient disk space';return dict(accepted=False,state=self.state,error=self.error)
                self.state='ARMING'
            elif command=='record_stop':
                if self.state=='ARMING':self.state='IDLE'
                elif self.state=='RECORDING':self.finalize('COMPLETE','F10')
                else:return dict(accepted=False,state=self.state,reason='not recording')
            else:raise ValueError(command)
            self.event(command,state=self.state)
            return dict(accepted=True,state=self.state)
    @staticmethod
    def boundary(meta,info):
        return dict(frame_index=meta['frame_index'],sdk_frame_time_ns=meta['sdk_frame_time_ns'],
                    camera_es_us=info['es'],camera_ee_us=info['ee'],
                    imu_first_us=info['imu_first_us'],imu_last_us=info['imu_timestamp_us'])
    def write(self,meta,payload,info):
        with self.lock:
            if self.state=='ARMING':
                self.number+=1;self.path=self.root/f'segment_{self.number:04d}'
                self.path.mkdir(exist_ok=False)
                self.count=self.bytes=0;self.first=self.last=None;self.digest=hashlib.sha256()
                self.state='RECORDING';self.started=time.monotonic()
                try:
                    atomic_json(self.path/'segment_summary.json',dict(status='PARTIAL',reason='recording in progress',source_session_complete=False))
                    self.raw=(self.path/'raw_frames.bin').open('xb',buffering=0)
                    self.index=(self.path/'raw_index.csv').open('x',newline='',buffering=1)
                    self.writer=csv.DictWriter(self.index,fieldnames=FIELDS);self.writer.writeheader()
                    self.events=(self.path/'recording_events.jsonl').open('x',buffering=1)
                    self.event('record_start',state=self.state,first_frame=meta['frame_index'])
                except Exception as exc:
                    self.error=str(exc);self.finalize('PARTIAL','open failure: '+str(exc));raise
            if self.state!='RECORDING':return
            index_position=self.index.tell()
            try:
                if shutil.disk_usage(self.root).free<max(self.min_free_bytes,len(payload)):
                    raise OSError('insufficient disk space')
                n=self.raw.write(payload)
                if n!=len(payload):raise OSError('short raw write')
                self.writer.writerow(row_from_meta(meta,self.count,self.bytes,len(payload)))
                self.digest.update(payload);self.count+=1;self.bytes+=len(payload);self.recorded_total+=1
                point=self.boundary(meta,info)
                if self.first is None:self.first=point
                self.last=point
            except Exception as exc:
                self.error=str(exc)
                try:
                    self.raw.seek(self.bytes);self.raw.truncate()
                    self.index.seek(index_position);self.index.truncate()
                except Exception as recovery:self.error+='; truncate recovery: '+str(recovery)
                self.finalize('PARTIAL','write failure: '+str(exc));raise
    def finalize(self,status,reason):
        with self.lock:
            if self.state=='ARMING':self.state='IDLE';return
            if self.state!='RECORDING':return
            self.state='FINALIZING';self.event('finalizing',status=status,reason=reason)
            # Fsync/hash in a separate thread; incoming preview/IMU work continues.
            self.thread=threading.Thread(target=self._finish,args=(status,reason),daemon=False)
            self.thread.start()
    def _finish(self,status,reason):
        errors=[];rawhash=None
        try:
            for f in (self.raw,self.index,self.events):f.flush();os.fsync(f.fileno());f.close()
            rawhash=sha_file(self.path/'raw_frames.bin')
            if rawhash!=self.digest.hexdigest():raise IOError('raw SHA256 readback mismatch')
            if (self.path/'raw_frames.bin').stat().st_size!=self.bytes:raise IOError('raw byte count mismatch')
            # Independently re-read index offsets; never disguise a source SDK session.
            offset=0;count=0
            with (self.path/'raw_index.csv').open() as f:
                for row in csv.DictReader(f):
                    if int(row['ordinal'])!=count or int(row['byte_offset'])!=offset:raise IOError('index mismatch')
                    offset+=int(row['byte_length']);count+=1
            if count!=self.count or offset!=self.bytes:raise IOError('index length mismatch')
        except Exception as exc:
            status='PARTIAL';errors.append(str(exc));self.error=str(exc)
        finally:
            for f in (self.raw,self.index,self.events):
                if f and not f.closed:
                    try:f.close()
                    except Exception as exc:errors.append(str(exc))
        summary=dict(format_version=2,status=status,SEGMENT_PERSISTENCE_INTEGRITY='PASS' if status=='COMPLETE' else 'FAIL',
            source_session_complete=False,scope='selected original frames within one V2 stream',
            frames=self.count,payload_bytes=self.bytes,raw_sha256=rawhash,first=self.first,last=self.last,
            reason=reason,errors=errors,elapsed_s=time.monotonic()-self.started,
            storage_persistence='NOT_PROVEN')
        try:
            atomic_json(self.path/'segment_summary.json',summary)
            names=['raw_frames.bin','raw_index.csv','recording_events.jsonl','segment_summary.json']
            with (self.path/'checksums.sha256').open('x') as f:
                for name in names:f.write(sha_file(self.path/name)+'  '+name+'\n')
                f.flush();os.fsync(f.fileno())
            fsync_directory(self.path)
        except Exception as exc:
            self.error=str(exc);summary.update(status='PARTIAL',SEGMENT_PERSISTENCE_INTEGRITY='FAIL')
            summary['errors'].append(str(exc))
            try:atomic_json(self.path/'segment_summary.json',summary)
            except OSError:pass  # Caller records the failure in stream state/stderr as well.
        with self.lock:
            self.completed.append(dict(path=str(self.path),**summary))
            self.raw=self.index=self.events=None
            self.state='FAIL' if self.error else 'IDLE'
    def finish(self,status,reason):
        self.finalize(status,reason)
        if self.thread:self.thread.join()
    def snapshot(self):
        with self.lock:return dict(state=self.state,recorded_frames=self.recorded_total,
            active_frames=self.count,segment=str(self.path) if self.path else None,error=self.error,
            segments=list(self.completed))
