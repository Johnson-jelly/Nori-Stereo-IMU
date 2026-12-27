"""Paths are relative to installation root, never the shell's working directory."""
import json
import os
from pathlib import Path
import yaml

DEFAULT = {
 'camera': {'vid':'1bcf','pid':'2d52','sdk_mode_index':2,'device':0},
 'nanopi': {'ssh_host':'edge.example.invalid','ssh_user':'operator','ssh_port':22,
            'ssh_control':'~/.ssh/nori-v2-%C','prefix':'/opt/nori_edge_v2'},
 'network': {'host_bind_ip':'0.0.0.0','host_advertise_ip':'host.example.invalid',
             'expected_peer_ip':'192.0.2.2','tcp_port':9000,'timeout':15},
 'preview': {'fps':30}, 'stream': {'max_seconds':300,'queue_frames':32},
 'recording': {'enabled_on_start':False,'root':'./results/recordings','min_free_bytes':2147483648},
 'sdk': {'path':'./lib/libNori_Xvision_Std.so','version':'10.00.06','sha256':''}}

def load(path):
    path=Path(path).expanduser().resolve()
    obj=yaml.safe_load(path.read_text())
    if not isinstance(obj,dict) or set(obj)!=set(DEFAULT):raise ValueError('invalid configuration sections')
    for key, defaults in DEFAULT.items():
        if not isinstance(obj[key],dict) or set(obj[key])!=set(defaults):raise ValueError('invalid schema: '+key)
    if obj['recording']['enabled_on_start'] is not False:raise ValueError('V2 must start in PREVIEW ONLY')
    for port in (obj['network']['tcp_port'],obj['nanopi']['ssh_port']):
        if type(port) is not int or not 1<=port<=65535:raise ValueError('invalid port')
    if obj['camera']['sdk_mode_index']!=2:raise ValueError('only validated SDK mode 2 supported')
    if not 0<obj['stream']['max_seconds']<=86400:raise ValueError('max_seconds out of range')
    if not 1<=obj['stream']['queue_frames']<=64:raise ValueError('queue_frames out of range')
    if not 1<=obj['preview']['fps']<=60:raise ValueError('preview fps out of range')
    if obj['network']['timeout']<=0 or obj['recording']['min_free_bytes']<0:raise ValueError('invalid limits')
    if obj['network']['host_advertise_ip'] in ('0.0.0.0','::',''):raise ValueError('advertise address must be reachable')
    for section,key in [('nanopi','ssh_host'),('nanopi','ssh_user')]:
        value=obj[section][key]
        if not isinstance(value,str) or not value or value.startswith('-') or any(c.isspace() for c in value):raise ValueError('unsafe SSH identity')
    obj['_prefix']=str(path.parent.parent);obj['_config']=str(path)
    return obj

def path_for(c, value):
    p=Path(value).expanduser()
    return p if p.is_absolute() else Path(c['_prefix'])/p

def atomic_json(path, data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_name(path.name+'.tmp')
    with tmp.open('w') as f:
        json.dump(data,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    tmp.replace(path)
