"""Nori TCP v1: bounded length framing, original payloads, explicit completion."""
import base64
import csv
import hashlib
import json
import os
import struct
import time
import zlib
from pathlib import Path

MAGIC = b'NRT2'
VERSION = 2
START, FRAME, END, ACK, STOP = 1, 2, 3, 4, 5
PREFIX = struct.Struct('!I')
HEADER = struct.Struct('!4sBBH16sQIqQIIIdII')
MAX_PAYLOAD = 16 * 1024 * 1024
MAX_CONTROL = 1024 * 1024
FIELDS = ['ordinal', 'frame_index', 'sdk_frame_time_ns', 'host_receive_monotonic_ns',
          'byte_offset', 'byte_length', 'fourcc', 'u_format', 'width', 'height', 'nominal_fps']


class ProtocolError(RuntimeError):
    def __init__(self, code, detail):
        self.code = code
        super().__init__(f'{code}: {detail}')


def json_bytes(obj):
    return (json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + '\n').encode()


def save_json(path, obj):
    path = Path(path)
    with path.open('xb') as f:
        f.write(json_bytes(obj)); f.flush(); os.fsync(f.fileno())


def fsync_directory(path):
    if os.name == 'nt':
        return  # Windows experimental: directory fsync is unavailable.
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def sha_file(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()


def fourcc(value):
    return ''.join(chr((value >> (8 * i)) & 255) for i in range(4))


def deadline_timeout(sock, deadline):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError('message deadline expired')
    sock.settimeout(remaining)


def send_all(sock, data, deadline):
    view = memoryview(data)
    while view:
        deadline_timeout(sock, deadline)
        n = sock.send(view)
        if n <= 0:
            raise ProtocolError('network_send', 'send returned zero')
        view = view[n:]


def recv_exact(sock, n, deadline):
    data = bytearray(n)
    pos = 0
    while pos < n:
        deadline_timeout(sock, deadline)
        part = sock.recv(n - pos)
        if not part:
            raise ProtocolError('early_eof', f'expected {n} bytes, received {pos}')
        data[pos:pos + len(part)] = part
        pos += len(part)
    return bytes(data)


def encode(kind, session, sequence, payload, meta=None):
    m = meta or {}
    limit = MAX_PAYLOAD if kind == FRAME else MAX_CONTROL
    if kind not in (START, FRAME, END, ACK, STOP) or not (0 < len(payload) <= limit):
        raise ProtocolError('invalid_length', f'kind={kind}, payload={len(payload)}')
    head = HEADER.pack(MAGIC, VERSION, kind, HEADER.size, session, sequence,
                       m.get('frame_index', 0), m.get('sdk_frame_time_ns', 0),
                       m.get('host_receive_monotonic_ns', 0), m.get('u_format', 0),
                       m.get('width', 0), m.get('height', 0), m.get('nominal_fps', 0.0),
                       len(payload), zlib.crc32(payload))
    return PREFIX.pack(len(head) + len(payload)) + head, payload


def send_message(sock, kind, session, sequence, payload, meta=None, timeout=15):
    head, body = encode(kind, session, sequence, payload, meta)
    deadline = time.monotonic() + timeout
    send_all(sock, head, deadline)
    send_all(sock, body, deadline)


def receive_message(sock, timeout=15):
    deadline = time.monotonic() + timeout
    length, = PREFIX.unpack(recv_exact(sock, PREFIX.size, deadline))
    if not HEADER.size < length <= HEADER.size + MAX_PAYLOAD:
        raise ProtocolError('invalid_length', f'record length {length}')
    values = HEADER.unpack(recv_exact(sock, HEADER.size, deadline))
    magic, version, kind, hlen, session, seq, idx, sdk, host, fmt, w, h, fps, n, crc = values
    if magic != MAGIC or version != VERSION or hlen != HEADER.size or kind not in (START, FRAME, END, ACK, STOP):
        raise ProtocolError('invalid_header', f'magic/version/type/header {values[:4]}')
    limit = MAX_PAYLOAD if kind == FRAME else MAX_CONTROL
    if not 0 < n <= limit or length != HEADER.size + n:
        raise ProtocolError('invalid_length', f'payload={n}, record={length}, limit={limit}')
    payload = recv_exact(sock, n, deadline)
    if zlib.crc32(payload) != crc:
        raise ProtocolError('crc', f'sequence {seq}')
    meta = dict(frame_index=idx, sdk_frame_time_ns=sdk, host_receive_monotonic_ns=host,
                u_format=fmt, width=w, height=h, nominal_fps=fps)
    return kind, session, seq, meta, payload


def read_control(payload):
    try:
        obj = json.loads(payload)
    except (ValueError, UnicodeError) as e:
        raise ProtocolError('invalid_control', str(e)) from e
    if not isinstance(obj, dict):
        raise ProtocolError('invalid_control', 'JSON object required')
    return obj


def summary_envelope(data):
    return dict(capture_summary_base64=base64.b64encode(data).decode('ascii'),
                capture_summary_sha256=hashlib.sha256(data).hexdigest())


def decode_summary(end):
    try:
        data = base64.b64decode(end['capture_summary_base64'], validate=True)
        if hashlib.sha256(data).hexdigest() != end['capture_summary_sha256']:
            raise ValueError('summary SHA256 mismatch')
        obj = read_control(data)
        return data, obj
    except (KeyError, ValueError) as e:
        raise ProtocolError('capture_summary', str(e)) from e


def row_from_meta(meta, ordinal, offset, n):
    return dict(ordinal=ordinal, frame_index=meta['frame_index'],
                sdk_frame_time_ns=meta['sdk_frame_time_ns'],
                host_receive_monotonic_ns=meta['host_receive_monotonic_ns'],
                byte_offset=offset, byte_length=n, fourcc=fourcc(meta['u_format']),
                u_format=f"0x{meta['u_format']:08X}", width=meta['width'], height=meta['height'],
                nominal_fps=format(meta['nominal_fps'], '.9g'))


def meta_from_row(row):
    return dict(frame_index=int(row['frame_index']), sdk_frame_time_ns=int(row['sdk_frame_time_ns']),
                host_receive_monotonic_ns=int(row['host_receive_monotonic_ns']),
                u_format=int(row['u_format'], 0), width=int(row['width']), height=int(row['height']),
                nominal_fps=float(row['nominal_fps']))


class RawSink:
    def __init__(self, directory):
        self.raw = (Path(directory) / 'raw_frames.bin').open('xb', buffering=8 * 1024 * 1024)
        self.index = (Path(directory) / 'raw_index.csv').open('x', newline='', buffering=1024 * 1024)
        self.writer = csv.DictWriter(self.index, fieldnames=FIELDS)
        self.writer.writeheader()
        self.count = self.bytes = 0

    def write(self, meta, payload):
        self.raw.write(payload)
        self.writer.writerow(row_from_meta(meta, self.count, self.bytes, len(payload)))
        self.count += 1; self.bytes += len(payload)

    def close(self):
        try:
            for f in (self.raw, self.index):
                f.flush(); os.fsync(f.fileno())
        finally:
            self.raw.close(); self.index.close()
