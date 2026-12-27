"""Desktop actions for existing strict validation and stereo export."""
from datetime import datetime
import sys
from pathlib import Path

from paths import ROOT


def process(folder, export):
    from validate_segment import validate
    folder = Path(folder)
    if not (folder / 'segment_summary.json').is_file():
        raise ValueError('请选择包含 segment_summary.json 的片段目录，例如 segment_0001。')
    result = validate(folder)
    if result['status'] != 'PASS':
        raise ValueError('片段校验未通过，请查看 strict_validation.json。')
    frames = result['frames']
    if not export:
        return f'校验通过，共 {frames} 帧。结果已写入片段目录的 strict_validation.json。'
    if not getattr(sys, 'frozen', False):
        sys.path.insert(0, str(ROOT / 'offline'))
    import nori_raw_process_v3 as offline
    dest = folder / datetime.now().strftime('export_%Y%m%d_%H%M%S_%f')
    dest.mkdir(exist_ok=False)
    args = offline.build_parser().parse_args([str(folder), '--output', str(dest),
                                             '--image-format', 'jpg', '--strict'])
    if offline.run(args):
        raise RuntimeError(f'导出未通过，请检查日志和目录 {dest}。')
    return f'校验并导出 {frames} 帧，左右目 JPG 和 IMU 数据保存在 {dest}。'
