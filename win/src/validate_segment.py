"""Strict frame-by-frame readback with original decoder; no fake capture_summary."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from imu_decoder import Adapter
from tcp_protocol import meta_from_row,sha_file
from configuration import atomic_json

def validate(path):
    import cv2
    cv2.setNumThreads(1)
    path=Path(path);summary=json.loads((path/'segment_summary.json').read_text());adapter=Adapter()
    count=size=0;first=last=None;digest=hashlib.sha256()
    for line in (path/'checksums.sha256').read_text().splitlines():
        expected,name=line.split('  ',1)
        if sha_file(path/name)!=expected:raise ValueError('checksum mismatch: '+name)
    with (path/'raw_index.csv').open() as index,(path/'raw_frames.bin').open('rb') as raw:
        for row in csv.DictReader(index):
            if int(row['ordinal'])!=count or int(row['byte_offset'])!=size:raise ValueError('index boundary')
            n=int(row['byte_length']);payload=raw.read(n)
            if len(payload)!=n or n<=0:raise ValueError('truncated raw')
            meta=meta_from_row(row);info=adapter.decode(meta,payload)
            if last is not None and meta['frame_index']!=last+1:raise ValueError('frame gap')
            if first is None:first=meta['frame_index']
            last=meta['frame_index'];count+=1;size+=n;digest.update(payload)
        if raw.read(1):raise ValueError('trailing bytes')
    checks=dict(complete=summary['status']=='COMPLETE',count=count==summary['frames'],bytes=size==summary['payload_bytes'],
        sha256=digest.hexdigest()==summary['raw_sha256'],first=first==summary['first']['frame_index'],last=last==summary['last']['frame_index'],
        imu_clean=not any(adapter.counts[k] for k in ('invalid_imu','imu_old','diagnostic_missing_imu','diagnostic_frame_gaps')))
    result=dict(status='PASS' if all(checks.values()) else 'FAIL',checks=checks,frames=count,payload_bytes=size,
        raw_sha256=digest.hexdigest(),diagnostics=adapter.summary(),scope='segment only; not full SDK source session')
    atomic_json(path/'strict_validation.json',result);return result

def main():
    p=argparse.ArgumentParser();p.add_argument('segment',type=Path);a=p.parse_args()
    try:r=validate(a.segment)
    except Exception as exc:r=dict(status='FAIL',error=repr(exc));atomic_json(a.segment/'strict_validation.json',r)
    print(json.dumps(r));return 0 if r['status']=='PASS' else 3
if __name__=='__main__':raise SystemExit(main())
