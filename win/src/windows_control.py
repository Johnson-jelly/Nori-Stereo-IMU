"""Send one command to this installation's current receiver."""
import argparse
import json
from paths import CONTROL

from control_api import request


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=['status', 'stop_stream', 'close_gui', 'record_start',
                                            'record_stop', 'b', 'r', 'z'])
    cmd = parser.parse_args().command
    path = CONTROL
    try:
        endpoint = json.loads(path.read_bytes())
        result = request(endpoint, cmd)
    except (OSError, EOFError, ValueError, KeyError):
        print('无法连接本目录的采集程序。请确认相机已启动且会话尚未结束。')
        return 2
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if result.get('accepted', True) else 3


if __name__ == '__main__':
    raise SystemExit(main())
