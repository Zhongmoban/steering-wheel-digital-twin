"""Trajectory records and validation. All angles sent to SDK are radians."""
import hashlib
import importlib.util
import json
import math
import tempfile
from datetime import datetime
from pathlib import Path
ROOT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('reference_motion', str(ROOT/'reference/jaka_point_motion.py'))
motion = importlib.util.module_from_spec(spec)
spec.loader.exec_module(motion)
motion.AUTO_POWER_ON = False
motion.AUTO_ENABLE = False

def finite(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)

def validate_route(values):
    if not isinstance(values, list) or not 2 <= len(values) <= 100:
        raise ValueError('轨迹需要2到100个点')
    result = []
    for i, row in enumerate(values):
        q, tcp = row.get('joints'), row.get('tcp')
        speed, dwell = row.get('speed', 5), row.get('dwell', 0)
        tool, frame = row.get('tool', 2), row.get('frame', 0)
        if not isinstance(q, list) or len(q) != 6 or not isinstance(tcp, list) or len(tcp) != 6:
            raise ValueError('点%d的关节角和TCP必须各有6个值' % (i+1))
        if not all(finite(v) for v in q+tcp+[speed, dwell]):
            raise ValueError('点%d包含空白或非有限数值' % (i+1))
        if any(abs(v) > math.tau for v in q) or not 0 < speed <= 10 or not 0 <= dwell <= 10:
            raise ValueError('关节输入范围±360°，速度(0,10]°/s，停留[0,10]秒')
        if type(tool) is not int or type(frame) is not int or tool < 0 or frame < 0:
            raise ValueError('工具与坐标系ID无效')
        result.append(dict(name=str(row.get('name', 'P%02d' % (i+1)))[:40], joints=list(q), tcp=list(tcp), speed=speed, dwell=dwell, tool=tool, frame=frame))
    if len(set((p['tool'], p['frame']) for p in result)) != 1:
        raise ValueError('全部点须使用相同工具与用户坐标系')
    return result

def from_motion(points):
    return validate_route([dict(name='P%02d' % (i+1), joints=p['joints'], tcp=p['tcp'], tool=p['tool'], frame=p['frame'], speed=5, dwell=0) for i,p in enumerate(points)])

def default_route():
    return from_motion(motion.load_points(ROOT/'reference/机械臂移动顺序：从外到内.txt'))

def import_route(filename, text):
    if not isinstance(text, str) or len(text.encode('utf8')) > 1024*1024:
        raise ValueError('导入文本须小于1MB')
    suffix = Path(filename).suffix.lower()
    if suffix == '.txt':
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'points.txt';path.write_text(text, encoding='utf8')
            return from_motion(motion.load_points(path))
    if suffix == '.jsonl':
        rows=[json.loads(line) for line in text.splitlines() if line.strip()]
        return validate_route([dict(joints=p['joint_rad'], tcp=p['tcp_xyz_mm_rxryrz_rad'], tool=p['tool_id'], frame=p['user_frame_id']) for p in rows])
    if suffix != '.json':
        raise ValueError('请选择TXT、JSON或JSONL点位文件')
    value=json.loads(text)
    return validate_route(value.get('points') if isinstance(value, dict) else value)

def route_hash(points):
    return hashlib.sha256(json.dumps(points, sort_keys=True, ensure_ascii=False, separators=(',',':'), allow_nan=False).encode('utf8')).hexdigest()

def segments(points, origin=None):
    # Each item's settings govern the segment ARRIVING at that item, matching the supplied script.
    q0=origin if origin is not None else points[0]
    result=[]; previous=q0
    targets=list(enumerate(points)) if origin is not None else list(enumerate(points))[1:]
    targets += [(i, points[i-1] if i else q0) for i in range(len(points)-1, 0 if origin is None else -1, -1)]
    for settings_index, target in targets:
        settings=points[settings_index]
        secs=max(abs(a-b) for a,b in zip(previous['joints'], target['joints']))/math.radians(settings['speed'])
        result.append(dict(start=list(previous['joints']), end=list(target['joints']), speed=settings['speed'], dwell=settings['dwell'], duration=secs, name=target.get('name', '起点0'), tcp=list(target['tcp'])))
        previous=target
    return result

def sdk_points(points):
    return [dict(p, time=datetime.now().astimezone()) for p in points]
