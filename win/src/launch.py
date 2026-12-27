"""Portable Windows entry point. Keep SSH credentials outside the camera configuration."""
import configparser
import datetime
import ipaddress
import json
import socket
import sys
from types import SimpleNamespace

import paramiko

from board import Sender, connect, prepare
from configuration import load, path_for
from preview import preview_settings
from tcp_receiver import run_session

from paths import ROOT, RESOURCES, CONTROL, VERSION


def ipv4(value, key):
    try:
        ip = ipaddress.IPv4Address(value)
        if ip.is_unspecified or ip.is_multicast or ip.is_loopback or int(ip) == 0xffffffff:
            raise ValueError
        return str(ip)
    except ValueError:
        raise ValueError(f'config.ini 中的 {key} 需要填写有效 IPv4 地址。') from None


def settings(path):
    ini = configparser.ConfigParser(interpolation=None, delimiters=('=',), strict=True)
    try:
        with path.open(encoding='utf-8-sig') as config:
            ini.read_file(config)
        board, stream = ini['board'], ini['stream']
        if set(board) != {'ip', 'user', 'ssh_port', 'password'} or not board['user']:
            raise KeyError
        if set(stream) - {'transport'} != {'windows_ip', 'tcp_port', 'max_seconds'}:
            raise KeyError
    except (configparser.Error, UnicodeError, KeyError, FileNotFoundError):
        raise ValueError('请检查发布目录下的 config.ini，保留原有字段，使用 UTF-8 编码。') from None
    ipv4(board['ip'], 'ip')
    if stream.get('transport', 'ssh').lower() not in ('ssh', 'tcp'):
        raise ValueError('config.ini 中的 transport 可选 ssh 或 tcp。')
    if stream['windows_ip'].lower() != 'auto':
        ipv4(stream['windows_ip'], 'windows_ip')
    for section, key, limit in [(board, 'ssh_port', 65535), (stream, 'tcp_port', 65535),
                                (stream, 'max_seconds', 86400)]:
        try:
            if not 1 <= section.getint(key) <= limit:
                raise ValueError
        except ValueError:
            raise ValueError(f'config.ini 中的 {key} 必须是 1 到 {limit} 的整数。') from None
    preview_settings(ini)  # Fail before requesting credentials or contacting the camera.
    return board, stream


def camera_config(board, stream, local):
    cfg = load(RESOURCES / 'win/config/windows.yaml')
    cfg['_prefix'] = str(ROOT)
    cfg['_control'] = str(CONTROL)
    cfg['preview'] = preview_settings(stream.parser)
    cfg['transport'] = stream.get('transport', 'ssh').lower()
    ip = stream['windows_ip']
    if ip.lower() == 'auto':
        ip = local
    cfg['network'].update(host_bind_ip=ip, host_advertise_ip=ip,
                          expected_peer_ip=board['ip'], tcp_port=stream.getint('tcp_port'))
    cfg['nanopi'].update(ssh_user=board['user'], ssh_host=board['ip'], ssh_port=board.getint('ssh_port'))
    cfg['stream']['max_seconds'] = stream.getint('max_seconds')
    return cfg


def preflight(cfg):
    net = cfg['network']
    ip, port = net['host_bind_ip'], net['tcp_port']
    if cfg['transport'] == 'tcp':
        with socket.socket() as probe:
            try:
                probe.bind((ip, port))
            except OSError as exc:
                raise RuntimeError(f'无法监听 {ip}:{port}，请检查 Windows 网卡地址或端口占用。{exc}') from None
        print(f'Windows TCP 接收地址 {ip}:{port}')
    else:
        print('相机数据通过已认证的 SSH 会话接收，无需 Windows 入站端口。')
    print(f'采集上限 {cfg["stream"]["max_seconds"]} 秒。')
    opts = cfg['preview']
    print(f'单目预览 {opts["image_width"]} × {opts["image_height"]}，目标 {opts["fps"]} FPS。')
    root = path_for(cfg, cfg['recording']['root'])
    root.mkdir(parents=True, exist_ok=True)
    return root


def capture(board, stream, *, confirm=None, progress=print, ready=None):
    print(f'Nori {VERSION}  |  DECXIN 双目相机与 IMU')
    run_id = datetime.datetime.now().strftime('live_%Y%m%d_%H%M%S_%f')
    with paramiko.SSHClient() as client:
        progress('正在建立 SSH 连接')
        local = connect(client, board, confirm)
        progress('SSH 已连接，正在检查接收参数和录制目录')
        cfg = camera_config(board, stream, local)
        out = preflight(cfg) / run_id
        progress('板卡自检中，正在检查 USB、SDK 和相机取帧')
        prepare(client)
        progress('自检通过，正在启动预览')
        sender = Sender(client, out / 'board.log')
        args = SimpleNamespace(run_id=run_id, no_gui=False, close_after_end=2, exercise=None)
        print('F9 开始保存，F10 结束保存，F12 或关闭预览窗口停止采集。')
        print('预览意外退出时采集继续，可再次双击 NoriCamera.exe 停止。')
        print('会话目录', out)
        try:
            result = run_session(cfg, args, board=sender, ready=ready)
        finally:
            sender.finish()
    summary = json.loads((out / 'stream_summary.json').read_text(encoding='utf-8'))
    print('传输', summary['STREAM_TRANSPORT_INTEGRITY'], '接收帧数', summary['network_received_frames'],
          '保存帧数', summary['recorder']['recorded_frames'], '预览', summary['gui_status'])
    print('停止原因', summary.get('stop_trigger') or summary.get('source_stop_reason') or '见会话日志')
    print(f"平均接收 {summary.get('receiver_fps',0):.2f} FPS，平均预览 {summary.get('gui_fps',0):.2f} FPS。")
    if summary['errors']:
        print('错误', *summary['errors'])
    return result, summary


def main():
    return capture(*settings(ROOT / 'config.ini'))[0]


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('已中断。请用 F12 正常结束采集。')
        sys.exit(130)
    except Exception as exc:
        print('启动或采集失败。', exc)
        sys.exit(1)
