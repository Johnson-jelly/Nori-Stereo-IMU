"""SSH control for the existing Nori V2 edge package. Never pass a password to a command."""
import base64
import getpass
import hashlib
import json
import shlex
import socket
import time
from contextlib import contextmanager
from pathlib import Path

import paramiko

from paths import ROOT, RESOURCES

EDGE = RESOURCES / 'edge'
VENDOR = ROOT / 'edge'
SDK = 'libNori_Xvision_Std.so'
ARCHIVE = 'nori-nanopi-aarch64-v2.0.0-rc1.tar.gz'
SDK_SHA = '31287a04fe04de1c988b0ece1571bb7ec0cec839716be04d73a71bcd0bc3477b'
ARCHIVE_SHA = '9d30ed95b1cadb1c4686c9270738a85dfc307ac8bffa623d46eab7ac4473669c'


class ConfirmHost(paramiko.MissingHostKeyPolicy):
    def __init__(self, path, confirm=None):
        self.path = path
        self.confirm = confirm

    def missing_host_key(self, client, hostname, key):
        digest = hashlib.sha256(key.asbytes()).digest()
        fingerprint = base64.b64encode(digest).decode('ascii').rstrip('=')
        print(f'首次连接 {hostname}，请与板卡核对 {key.get_name()} 指纹 SHA256:{fingerprint}')
        approved = self.confirm(hostname, key.get_name(), fingerprint) if self.confirm else (
            input('确认指纹一致后输入 yes 继续 > ').strip().lower() == 'yes')
        if not approved:
            raise RuntimeError('未确认板卡身份，已取消登录。')
        self.path.parent.mkdir(parents=True, exist_ok=True)
        client.get_host_keys().add(hostname, key.get_name(), key)
        client.save_host_keys(str(self.path))


def connect(client, settings, confirm=None):
    host = settings['ip']
    port = settings.getint('ssh_port')
    known = Path.home() / '.nori-camera' / 'known_hosts'
    if known.is_file():
        client.load_host_keys(str(known))
    # Respect keys already trusted with OpenSSH. A changed key aborts before authentication.
    openssh = Path.home() / '.ssh' / 'known_hosts'
    if openssh.is_file():
        client.load_system_host_keys(str(openssh))
    client.set_missing_host_key_policy(ConfirmHost(known, confirm))
    print(f'正在连接 {settings["user"]}@{host}:{port} …')
    password = settings['password']
    if not password and confirm is None:
        password = getpass.getpass('请输入板卡 SSH 密码（不回显，不保存）> ')
    if not password:
        raise ValueError('未填写密码。')
    try:
        client.connect(host, port, settings['user'], password=password,
                       timeout=10, banner_timeout=12, auth_timeout=15, channel_timeout=15,
                       allow_agent=False, look_for_keys=False)
    except paramiko.BadHostKeyException:
        raise RuntimeError('SSH 主机密钥已变化。请先核实板卡身份，再更新本机信任记录。') from None
    except paramiko.AuthenticationException:
        raise RuntimeError('SSH 登录失败，请检查 config.ini 的 user 和 password。') from None
    except (OSError, paramiko.SSHException) as exc:
        raise RuntimeError(f'SSH 连接失败，请检查网线、IP 和 SSH 端口。{exc}') from None
    transport = client.get_transport()
    transport.set_keepalive(10)
    return transport.sock.getsockname()[0]


# These are fixed commands. The target must be absent and the SDK must be supplied locally.
INSTALL = r"""
set -eu
test ! -e "$HOME/nori_edge_v2"
test "$(uname -m)" = aarch64
python3 -c 'import sys; sys.exit(sys.version_info[:2] != (3,12))'
python3 -c '
import subprocess, sys, tempfile, pathlib
with tempfile.TemporaryDirectory(dir=pathlib.Path.home()) as folder:
    subprocess.run(["tar", "-xf", "-", "-C", folder], stdin=sys.stdin.buffer, check=True)
    root = pathlib.Path(folder)
    kit = root/"nanopi-aarch64"
    subprocess.run(["bash", "install_nanopi.sh", "--prefix", str(pathlib.Path.home()/"nori_edge_v2"),
                    "--sdk", str(root/"libNori_Xvision_Std.so")], cwd=kit, check=True)
'
"""


def prepare_new_board(client):
    """Install into a new prefix only. Stream the SDK via SSH without copying it to the release."""
    import tarfile
    import tempfile
    if not (VENDOR / SDK).is_file():
        raise RuntimeError(f'板卡未部署。请将厂商 ARM64 SDK 10.00.06 放到 edge/{SDK} 再启动。')
    for path, digest in [(VENDOR / SDK, SDK_SHA), (EDGE / ARCHIVE, ARCHIVE_SHA)]:
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'文件校验失败 {path.name}，未执行安装。')
    print('检测到全新板卡，正在安装 ARM64 离线发送端 …')
    with tempfile.TemporaryFile() as stream:
        with tarfile.open(EDGE / ARCHIVE) as source, tarfile.open(fileobj=stream, mode='w') as bundle:
            for member in source:
                bundle.addfile(member, source.extractfile(member) if member.isfile() else None)
            bundle.add(VENDOR / SDK, arcname=SDK)
        stream.seek(0)
        result = run_command(client, INSTALL, timeout=180, data=stream)
    if 'INSTALL_FILES=PASS' not in result:
        raise RuntimeError('板端安装未完成，请检查 ~/nori_edge_v2 和板端磁盘空间。')


def run_command(client, command, timeout=30, data=None):
    with client.get_transport().open_session(timeout=10) as channel:
        channel.settimeout(timeout)
        channel.set_combine_stderr(True)
        channel.exec_command(command)
        if data is not None:
            while block := data.read(256 * 1024):
                channel.sendall(block)
        channel.shutdown_write()
        output = bytearray()
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('板端执行超时。')
            channel.settimeout(remaining)
            block = channel.recv(65536)
            if not block:
                break
            output.extend(block)
        result = output.decode('utf-8', 'replace')
        if channel.recv_exit_status():
            raise RuntimeError('板端执行失败\n' + result[-2200:])
        return result


def prepare(client):
    status = run_command(client, """
if [ -x ~/nori_edge_v2/bin/start_sender ] && [ -x ~/nori_edge_v2/bin/doctor ]; then
    echo NORI_INSTALLED
elif [ -e ~/nori_edge_v2 ] || [ -L ~/nori_edge_v2 ]; then
    echo NORI_INCOMPLETE
else
    echo NORI_EMPTY
fi
""").strip().splitlines()[-1]
    if status == 'NORI_EMPTY':
        prepare_new_board(client)
    elif status != 'NORI_INSTALLED':
        raise RuntimeError('板端 ~/nori_edge_v2 不完整，已保留原目录。请检查 bin/doctor 和 bin/start_sender。')
    print('板卡自检中，正在检查 USB、SDK 和相机取帧 …')
    run_command(client, 'cd ~/nori_edge_v2 && timeout 40 ./bin/doctor', timeout=48)
    print('相机自检通过。')


# Load the installed board configuration to preserve the vendor SDK hash and device settings.
# The new file must live inside config/ because the edge resolves the SDK relative to its parent.
REMOTE_CONFIG = """
import sys, yaml
with open('config/rig.yaml', encoding='utf-8') as source:
    config = yaml.safe_load(source)
host, port, seconds, target = sys.argv[1:]
config['network'].update(host_advertise_ip=host, host_bind_ip=host, tcp_port=int(port))
config['stream']['max_seconds'] = int(seconds)
with open(target, 'w', encoding='utf-8') as out:
    yaml.safe_dump(config, out)
"""


def sender_command(config, run_id):
    net = config['network']
    values = [net['host_advertise_ip'], str(net['tcp_port']), str(config['stream']['max_seconds'])]
    return f"""
set -eu
cd "$HOME/nori_edge_v2"
umask 077
cfg=$(mktemp config/desktop_XXXXXXXX.yaml)
trap 'rm -f -- "$cfg"' EXIT
PYTHONPATH="$PWD/python_deps" "$(cat python_executable)" -B -s -c {shlex.quote(REMOTE_CONFIG)} {shlex.join(values)} "$cfg"
./bin/start_sender --config "$cfg" --run-id {shlex.quote(run_id)} || {{
    rc=$?
    result=results/sessions/{shlex.quote(run_id)}/sender/sender_result.json
    if [ -f "$result" ]; then
        printf '\\nNORI_SENDER_RESULT\\n'
        cat "$result"
    fi
    exit "$rc"
}}
"""


class Sender:
    def __init__(self, client, log):
        self.client = client
        self.log = log
        self.channel = None
        self.ssh_port = None

    @contextmanager
    def ssh_listener(self):
        """Accept one V2 stream from the NanoPi itself over this authenticated SSH session."""
        transport = self.client.get_transport()
        loopback = '127.0.0.1'
        try:
            port = transport.request_port_forward(loopback, 0)
        except paramiko.SSHException as exc:
            raise RuntimeError('板卡无法建立 SSH 数据通道。若板卡禁止转发，请在允许收流的网络使用 transport = tcp。') from exc
        if not 1 <= port <= 65535:
            raise RuntimeError('板端 SSH 服务未分配有效的相机端口。')
        self.ssh_port = port

        def accept():
            if not transport.is_active():
                raise ConnectionError('接收首帧前 SSH 连接中断。')
            channel = transport.accept(.25)
            if channel is not None and (not channel.origin_addr or channel.origin_addr[0] != loopback):
                channel.close()
                return None
            return channel

        try:
            yield accept
        finally:
            transport.cancel_port_forward(loopback, port)

    def start(self, config, run_id):
        if config.get('transport') == 'ssh':
            if self.ssh_port is None:
                raise RuntimeError('SSH 数据通道未就绪。')
            network = dict(config['network'], host_advertise_ip='127.0.0.1', tcp_port=self.ssh_port)
            config = dict(config, network=network)
        self.channel = channel = self.client.get_transport().open_session(timeout=10)
        channel.set_combine_stderr(True)
        channel.settimeout(15)
        channel.exec_command(sender_command(config, run_id))
        channel.shutdown_write()
        print('已请求板卡启动，等待相机数据 …')

    def check_starting(self):
        if self.channel.exit_status_ready():
            self.finish()
            raise RuntimeError('板卡已退出，未收到相机连接。')

    def finish(self):
        if self.channel is None:
            return
        channel, self.channel = self.channel, None
        with channel, self.log.open('wb') as output:
            channel.settimeout(25)
            try:
                while block := channel.recv(65536):
                    output.write(block)
            except socket.timeout:
                raise RuntimeError('等待板卡退出超时，请先检查板卡发送进程。') from None
            status = channel.recv_exit_status()
        if status != 0:
            detail = ''
            raw = self.log.read_text('utf-8', errors='replace')
            if 'NORI_SENDER_RESULT\n' in raw:
                try:
                    result = json.loads(raw.rsplit('NORI_SENDER_RESULT\n',1)[1])
                    detail = (result.get('error') or result.get('completion_error')
                              or result.get('capture_summary',{}).get('fatal_reason') or '')
                except (ValueError, AttributeError):
                    pass
            hint = '请检查板端相机和 SSH 数据通道。' if self.ssh_port else '请检查 Windows 入站防火墙，或使用 transport = ssh。'
            raise RuntimeError(f'板端发送失败（退出码 {status}）{detail}。{hint}日志 {self.log}')
