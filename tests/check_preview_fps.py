"""Source regression test. See BUILD.md."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'win/src'))
import argparse
import configparser
import csv
import json
import multiprocessing as mp
import sys
import tempfile
import time

import cv2
import numpy as np
from configuration import load
from control_api import serve
from gui import run
from imu_decoder import Adapter
from launch import ROOT, settings, camera_config
from preview import DEFAULTS, SharedPreview, preview_settings, panel_height, render_panel
from tcp_protocol import meta_from_row
from tcp_receiver import Receiver


def sample_data(folder):
    rows = []
    with (folder/'raw_frames.bin').open('rb') as raw,(folder/'raw_index.csv').open() as table:
        for row in csv.DictReader(table):
            rows.append((meta_from_row(row),raw.read(int(row['byte_length']))))
    return rows


def validate_config(ctx, frames):
    def parse(text):
        ini = configparser.ConfigParser()
        ini.read_string('[preview]\n'+text)
        return preview_settings(ini)

    assert preview_settings(configparser.ConfigParser()) == DEFAULTS
    original = (ROOT/'config.ini').read_text('utf-8')
    with tempfile.TemporaryDirectory() as tmp:
        ini = Path(tmp)/'config.ini'
        for fields, expected in [('', DEFAULTS), ('[preview]\nfps=15\nshow_curves=false',
                                                   dict(DEFAULTS, fps=15, show_curves=False))]:
            ini.write_text(original.split('[preview]')[0]+fields, encoding='utf-8-sig')
            b,s=settings(ini)
            assert camera_config(b,s,'10.42.0.1')['preview']==expected
    for bad in ('fps=31','image_width=641','image_width=0','imu_refresh_fps=0',
                'show_curves=maybe','image_height=2048','foo=1','fps=3.5'):
        try:
            parse(bad)
        except ValueError:
            continue
        raise AssertionError(bad)
    ad=Adapter()
    info=ad.decode(*frames[0])
    diag=ad.summary()
    params=parse('fps=15\nimage_width=640\nimage_height=360\nshow_curves=false')
    preview=SharedPreview(ctx,params)
    state=dict(first_arrival_s=0,last_arrival_s=1,network_received_frames=1,crc_errors=0,diagnostics=diag)
    preview.publish(ad,info,state,dict(recorded_frames=0,state='IDLE'))
    packet=preview.messages.get(timeout=3)
    image=preview.view(packet[0]).copy()
    assert image.shape==(360,1280,3) and not image[:,:80].any()
    for index,eye in enumerate(('left','right')):
        x=80+640*index
        assert np.array_equal(image[:,x:x+480],cv2.resize(info[eye],(480,360)))
    data=ad.preview_state(diag)
    for bits in range(8):
        opts=dict(DEFAULTS,show_imu=bool(bits&1),show_curves=bool(bits&2),show_attitude=bool(bits&4))
        if bits:
            panel=render_panel(opts,data)
            assert panel.shape==(panel_height(opts),1280,3)
        else:
            assert panel_height(opts)==0
    print('PASS: INI, legacy defaults, invalid values, stereo geometry and 8 panel combinations',flush=True)


def replay(ctx, frames, opts):
    with tempfile.TemporaryDirectory() as temp:
        path=Path(temp)
        cfg=load(ROOT/'win/config/windows.yaml')
        cfg['preview']=opts
        pre=SharedPreview(ctx,opts)
        rx=Receiver(cfg,path,pre,ctx)
        server,endpoint=serve(rx.command,path/'control.json')
        proc=ctx.Process(target=run,args=(pre,endpoint,path,rx.done,rx.close_gui,rx.user_close,opts['fps'],.25))
        proc.start()
        rx.gui=proc
        try:
            time.sleep(1.6)
            assert proc.is_alive()
            first=time.perf_counter()
            for i,(meta,raw) in enumerate(frames):
                time.sleep(max(0, first+i/30.445-time.perf_counter()))
                rx.state.update(first_arrival_s=first,last_arrival_s=time.perf_counter(),network_received_frames=i+1)
                assert not rx.failed.is_set()
                rx.q.put(('frame',meta,raw),timeout=2)
            rx.q.join()
            time.sleep(.25)
            print('Worker decoded',rx.state['imu_decoded_frames'],'errors',rx.state['errors'],rx.state.get('last_preview_error'),flush=True)
            assert rx.state['imu_decoded_frames']==len(frames) and not rx.state['preview_publish_errors']
        finally:
            if rx.worker.is_alive():
                rx.q.put(('end','COMPLETE','test'));rx.worker.join()
            rx.done.set()
            proc.join(5)
            if proc.is_alive():
                rx.close_gui.set();proc.join(2)
            server.shutdown()
        stat=json.loads((path/'gui_stats.json').read_bytes())
        print(json.dumps(stat,ensure_ascii=False),flush=True)
        assert not stat['errors'] and not stat['render_errors'] and not stat['control_errors']
        assert 0<stat['gui_displayed_frames']<=len(frames)
        assert stat['gui_fps']>=opts['fps']*.97 and stat['gui_fps']<opts['fps']*1.05
        if not panel_height(opts):
            assert stat['panel_updates']==0


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--sample',type=Path,default=Path(__file__).resolve().parents[2]/'Nori-Windows-x64-v2.0.0-rc1/sample')
    p.add_argument('--all',action='store_true')
    a=p.parse_args()
    ctx=mp.get_context('spawn')
    frames=sample_data(a.sample)
    validate_config(ctx,frames)
    b,s=settings(ROOT/'config.ini')
    replay(ctx,frames,camera_config(b,s,'10.42.0.1')['preview'])
    if a.all:
        replay(ctx,frames,dict(DEFAULTS,fps=15,image_width=480,image_height=360,
                               show_overlay=False,show_imu=False,show_attitude=False,show_curves=False))
