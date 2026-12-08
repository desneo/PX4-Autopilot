"""分析独立运动学基座证据；缺少测量时报告 INCOMPLETE，不推定通过。"""
from __future__ import annotations

import argparse
import bisect
from collections import Counter
import csv
import importlib.util
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace

# 仅复用旧分析器的纯数值函数，不调用其入口或写入旧证据目录。
_spec = importlib.util.spec_from_file_location('cj_g3_analysis_math', ROOT.parent / 'g3/analyze.py')
m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(m)
RAD = 180 / math.pi


def short_cj_case(case):
    return case.get('source') in ('csv', 'cj')


def read_json(path, warnings):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError) as error:
        warnings.append(f'{path.name} 无法读取：{error}')
        return None


def read_lines(path, warnings):
    if not path.exists():
        warnings.append(f'缺少 {path.name}')
        return []
    values = []
    for index, line in enumerate(path.read_text().splitlines(), 1):
        try:
            value = json.loads(line)
            if not isinstance(value, dict):
                raise ValueError('记录不是对象')
            values.append(value)
        except ValueError as error:
            warnings.append(f'{path.name}:{index}：{error}')
    return values


def read_states(path, warnings):
    try:
        with path.open(newline='') as handle:
            rows = list(csv.DictReader(handle))
    except OSError as error:
        warnings.append(f'{path.name} 无法读取：{error}')
        return []
    for row in rows:
        row['_time'] = m.number(row.get('time'))
    return rows


class Checks:
    def __init__(self):
        self.items = {}

    def add(self, name, title, passed, evidence=None, incomplete=False):
        status = 'FAIL' if passed is False else 'INCOMPLETE' if passed is None or incomplete else 'PASS'
        self.items[name] = {'title': title, 'status': status, 'evidence': evidence or {}}

    def info(self, name, title, evidence):
        self.items[name] = {'title': title, 'status': 'INFO', 'evidence': evidence}

    def skip(self, name, reason):
        self.items[name] = {'title': reason, 'status': 'NOT_APPLICABLE', 'evidence': {}}

    def bound(self, name, title, values, limit, expected=None, unit=''):
        stats = m.stats(values)
        stats.update({'limit': limit, 'unit': unit, 'expected_samples': expected})
        self.add(name, title, None if stats['max'] is None else stats['max'] <= limit,
                 stats, incomplete=expected is not None and stats['samples'] != expected)


def aggregate(checks):
    values = {item['status'] for item in checks.values()}
    if 'FAIL' in values:
        return 'FAIL'
    if not values or 'INCOMPLETE' in values:
        return 'INCOMPLETE'
    return 'PASS'


def delta(row, actual, expected, kind):
    if kind == 'orientation':
        a, b = m.quat(row, actual), m.quat(row, expected)
        return m.qerror(a, b) if a is not None and b is not None else None
    function = m.position if kind == 'position' else m.vector
    a, b = function(row, actual), function(row, expected)
    return m.norm(m.sub(a, b)) if a is not None and b is not None else None


def consistency(checks, rows, actual, expected, title, limit=1e-6):
    for kind, suffix, unit in [('position', '', 'm'), ('orientation', '', 'rad'),
                               ('linear', '_vw', 'm/s'), ('angular', '_ww', 'rad/s')]:
        checks.bound(f'{actual}_vs_{expected}_{kind}', title + '：' + kind,
                     [delta(row, actual + suffix, expected + suffix, kind) for row in rows],
                     limit, len(rows), unit)


def geometry(run, aircraft, warnings):
    try:
        world = ET.parse(run / 'world.sdf').getroot().find('world')
        model = next(n for n in world.findall('model') if n.get('name') == aircraft['model'])
        links = {n.get('name'): n for n in model.findall('link')}
        root, mount = aircraft['root_link'], aircraft['mount_link']
        rp, rq = m.pose_xml(links[root])
        mp, mq = m.pose_xml(links[mount])
        edges = {}
        for joint in model.findall('joint'):
            if joint.get('type') == 'fixed':
                a, b = joint.findtext('parent'), joint.findtext('child')
                edges.setdefault(a, set()).add(b)
                edges.setdefault(b, set()).add(a)
        visited, pending = set(), [root]
        while pending:
            node = pending.pop()
            if node not in visited:
                visited.add(node)
                pending.extend(edges.get(node, set()) - visited)
        result = {'fixed_mount': mount in visited,
                  'offset': m.rotate(m.inverse(rq), m.sub(mp, rp)),
                  'rotation': m.multiply(m.inverse(rq), mq)}
        if aircraft.get('fixed'):
            camera = links[aircraft['camera_link']]
            cp, cq = m.pose_xml(camera)
            sensor = next(n for n in camera.findall('sensor') if n.get('name') == aircraft['sensor_name'])
            sp, sq = m.pose_xml(sensor)
            result.update({'sensor_offset': m.rotate(m.inverse(rq), m.sub(m.add(cp, m.rotate(cq, sp)), rp)),
                           'sensor_rotation': m.multiply(m.inverse(rq), m.multiply(cq, sq))})
        return result
    except (OSError, ET.ParseError, AttributeError, KeyError, StopIteration, ValueError) as error:
        warnings.append('无法确认夹具固定安装几何：' + str(error))
        return {}


def mount_checks(checks, rows, layout, fixed):
    if not layout.get('fixed_mount'):
        checks.add('mount_fixed_geometry', '安装座与根之间已确认固定连接', None, layout)
        return
    checks.add('mount_fixed_geometry', '安装座与根之间已确认固定连接', True, layout)
    values = {key: [] for key in ['position', 'orientation', 'linear', 'angular', 'sensor_position', 'sensor_orientation']}
    for row in rows:
        rp, rq, mp, mq = m.position(row, 'actual_root'), m.quat(row, 'actual_root'), m.position(row, 'actual_mount'), m.quat(row, 'actual_mount')
        rv, rw, mv, mw = [m.vector(row, p) for p in ['actual_root_vw', 'actual_root_ww', 'actual_mount_vw', 'actual_mount_ww']]
        if all(v is not None for v in [rp, rq, mp]):
            values['position'].append(m.norm(m.sub(mp, m.add(rp, m.rotate(rq, layout['offset'])))))
        if rq is not None and mq is not None:
            values['orientation'].append(m.qerror(mq, m.multiply(rq, layout['rotation'])))
        if all(v is not None for v in [rp, mp, rv, rw, mv]):
            values['linear'].append(m.norm(m.sub(mv, m.add(rv, m.cross(rw, m.sub(mp, rp))))))
        if rw is not None and mw is not None:
            values['angular'].append(m.norm(m.sub(mw, rw)))
        if fixed and rq is not None and rp is not None and 'sensor_offset' in layout:
            sp, sq = m.position(row, 'actual_camera_sensor'), m.quat(row, 'actual_camera_sensor')
            if sp is not None:
                values['sensor_position'].append(m.norm(m.sub(sp, m.add(rp, m.rotate(rq, layout['sensor_offset'])))))
            if sq is not None:
                values['sensor_orientation'].append(m.qerror(sq, m.multiply(rq, layout['sensor_rotation'])))
    for kind, unit in [('position', 'm'), ('orientation', 'rad'), ('linear', 'm/s'), ('angular', 'rad/s')]:
        checks.bound('mount_' + kind, '固定安装座闭合：' + kind, values[kind], 1e-6, len(rows), unit)
    if fixed:
        for kind, unit in [('sensor_position', 'm'), ('sensor_orientation', 'rad')]:
            checks.bound(kind, '捷联真实sensor刚性安装：' + kind, values[kind], 1e-6, len(rows), unit)


def telemetry_time(data):
    return m.number(data.get('ts_mono', data.get('sim_uptime_s')))


def track_valid(data, aircraft):
    if aircraft.get('fixed'):
        return data.get('tracking_state') == 'TRACKING' and data.get('locked_target_name') == aircraft.get('target_name')
    target = data.get('target', {})
    name = target.get('entity_name', target.get('name'))
    return data.get('mode') == 'TRACK' and bool(target.get('valid')) and (name is None or name == aircraft.get('target_name'))


def tracking_checks(checks, rows, telemetry, aircraft, case):
    phase = case.get('schedule', {}).get('track')
    if not phase:
        checks.skip('tracking', '本case未安排TRACK')
        return
    source_csv, fixed = short_cj_case(case), aircraft.get('fixed', False)
    window = [max(2., phase[0]), phase[1] - .1] if not source_csv else list(phase)
    target = aircraft.get('target_position')
    sensor = []
    for row in rows:
        p, axis = m.position(row, 'actual_camera_sensor'), m.vector(row, 'actual_camera_sensor_x_axis_w')
        if p is not None and axis is not None and target and m.number(row.get('camera_sensor_present')) == 1:
            value = m.angle(axis, m.sub(target, p))
            if value is not None:
                sensor.append((row['_time'], value * RAD))
    sensor_times = [x[0] for x in sensor]
    alignment = min(.02, 2 * case.get('step_s', .001) + .02)
    points = []
    for item in telemetry:
        t = telemetry_time(item)
        if t is None or not window[0] <= t <= window[1]:
            continue
        candidates = []
        if sensor:
            index = bisect.bisect_left(sensor_times, t)
            candidates = [sensor[i] for i in (index - 1, index) if 0 <= i < len(sensor)]
        match = min(candidates, key=lambda p: abs(p[0] - t)) if candidates else None
        if match and abs(match[0] - t) > alignment:
            match = None
        center = m.number(item.get('stability', {}).get('center_err_deg'))
        points.append({'time': t, 'valid': track_valid(item, aircraft),
                       'center': abs(center) if center is not None else None,
                       'los': match[1] if match else None})
    points.sort(key=lambda p: p['time'])
    coverage = sum(p['valid'] for p in points) / len(points) if points else None
    gaps = [b['time'] - a['time'] for a, b in zip(points, points[1:])]
    evidence = {'window_s': window, 'telemetry_samples': len(points), 'valid_ratio': coverage,
                'max_sample_gap_s': max(gaps) if gaps else None, 'alignment_limit_s': alignment}
    if source_csv:
        checks.info('tracking_csv_diagnostic', '短CJ动力学试播跟踪诊断；不作长稳像验收', evidence)
    else:
        spans = bool(points) and points[0]['time'] <= window[0] + .1 and points[-1]['time'] >= window[1] - .1
        checks.add('tracking_coverage', '2秒至TRACK结束的有效覆盖至少95%',
                   coverage >= .95 and spans and (not gaps or max(gaps) <= .1) if coverage is not None else None, evidence)
    for field, title in [('center', '控制器中心误差'), ('los', '真实sensor光轴误差')]:
        values = [(p['time'], p[field]) for p in points if p['valid'] and p[field] is not None]
        intervals = m.stable_intervals([(p['time'], p['valid'] and p[field] is not None and p[field] < 1) for p in points])
        longest = intervals[0]['duration_s'] if intervals else 0
        info = {**m.stats([v for _, v in values]), 'unit': 'deg', 'longest_below_1deg_s': longest,
                'intervals': intervals, 'peak_time_s': max(values, key=lambda p: p[1])[0] if values else None}
        if fixed or source_csv:
            checks.info('tracking_' + field, title + '（固定光轴/短回放不要求伺服居中）', info)
        else:
            checks.add('tracking_' + field, title + '<1°连续至少1秒', longest >= 1 if values else None, info,
                       incomplete=len(values) != sum(p['valid'] for p in points))
    stop = m.number(case.get('motion_stop_s'))
    if stop is not None:
        settled = [p for p in points if stop + .1 <= p['time'] <= window[1]]
        ratio = sum(p['valid'] for p in settled) / len(settled) if settled else None
        checks.add('tracking_after_motion_stop', '机体停止后仍持续有效TRACK',
                   ratio >= .95 and settled[-1]['time'] - settled[0]['time'] >= 1 if ratio is not None else None,
                   {'window_s': [stop + .1, window[1]], 'samples': len(settled), 'valid_ratio': ratio})
        if not fixed:
            los = [p['los'] for p in settled if p['valid'] and p['los'] is not None]
            # 无效TRACK由覆盖率单独验收；仅有效TRACK样本要求有独立sensor测量。
            checks.bound('tracking_stopped_true_los', '机体停止后真实光轴保持目标', los, 1.,
                         sum(p['valid'] for p in settled), 'deg')


def servo_checks(checks, rows, aircraft, case):
    if aircraft.get('fixed') or short_cj_case(case):
        checks.skip('servo', '捷联固定光轴/短CJ试播不安排伺服限位与回零验收')
        return
    schedule, limits = case.get('schedule', {}), aircraft.get('limits', {})
    duration = m.number(case.get('duration_s'))
    if case.get('tracking_only'):
        checks.skip('servo', '本case显式只验证跟踪，不作伺服全行程验收')
        return
    for axis in ('yaw', 'pitch'):
        bounds = limits.get(axis)
        records = [(r['_time'], m.number(r.get(axis + '_position')), m.number(r.get(axis + '_velocity'))) for r in rows]
        records = [(t, p * RAD, v * RAD) for t, p, v in records if p is not None and v is not None]
        if not bounds:
            checks.add(axis + '_limits', '缺少关节限位配置', None)
            continue
        low, high = bounds
        positions, speeds = [p for _, p, _ in records], [abs(v) for _, _, v in records]
        checks.add(axis + '_limits', axis + '实测角度不越硬限位（容差0.5°）',
                   min(positions) >= low - .5 and max(positions) <= high + .5 if positions else None,
                   {'min_deg': min(positions) if positions else None, 'max_deg': max(positions) if positions else None,
                    'limits_deg': bounds}, incomplete=len(records) != len(rows))
        rate = m.number(aircraft.get('max_rate_dps'))
        checks.bound(axis + '_speed', axis + '实测速度上限', speeds, rate + .5 if rate is not None else 0,
                     len(rows), 'deg/s') if rate is not None else checks.add(axis + '_speed', '缺少转速配置', None)
        for phase, target in [('upper', high), ('lower', low)]:
            span = schedule.get(phase)
            if span and duration is not None and span[1] > duration + 1e-9:
                checks.skip(axis + '_' + phase, phase + '阶段超出本case规定时长，未宣称完成')
                continue
            selected = [(t, p) for t, p, _ in records if span and span[0] <= t < span[1]]
            error = min((abs(p - target) for _, p in selected), default=None)
            checks.add(axis + '_' + phase, axis + '达到' + phase + '限位',
                       error <= .5 if error is not None else None, {'closest_error_deg': error, 'window_s': span})
        span = schedule.get('reverse')
        if span and duration is not None and span[1] > duration + 1e-9:
            checks.skip(axis + '_reverse', '反向阶段超出本case规定时长，未宣称完成')
        else:
            selected = [(t, p) for t, p, _ in records if span and span[0] <= t < span[1]]
            travel = selected[-1][1] - selected[0][1] if len(selected) >= 2 else None
            checks.add(axis + '_reverse', axis + '反向离开负限位', travel > 1 if travel is not None else None,
                       {'positive_travel_deg': travel, 'window_s': span})
        span = schedule.get('home')
        if span and duration is not None and span[1] > duration + 1e-9:
            checks.skip(axis + '_home', '回零阶段超出本case规定时长，未宣称完成')
            continue
        selected = [(t, p, v) for t, p, v in records if span and span[1] - .2 <= t <= span[1] + .02]
        checks.bound(axis + '_home', axis + '回零末段位置', [abs(p) for _, p, _ in selected], .5, unit='deg')
        checks.bound(axis + '_home_speed', axis + '回零末段停止', [abs(v) for _, _, v in selected], .5, unit='deg/s')


def reply_success(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return 'data: true' in value
    if isinstance(value, dict):
        code = value.get('returncode', value.get('exit_code', value.get('code')))
        return code == 0 and 'data: true' in value.get('stdout', value.get('reply', ''))
    return None


def paused_checks(checks, events, aircraft, case, last_time):
    if not events:
        if case.get('source') == 'csv':
            checks.skip('pause', '短CJ试播未安排暂停，不作长场景暂停验收')
        elif case.get('source') == 'cj':
            checks.add('pause', '逐步CJ源必须具有真实暂停与恢复证据', None)
        else:
            checks.add('pause', '运动及停止TRACK期间均有暂停实测', None)
        return
    identity = str(aircraft['id'])
    for index, event in enumerate(events):
        snapshots = [item.get('observers', {}).get(identity) for item in event.get('samples', [])]
        snapshots = [s for s in snapshots if isinstance(s, dict)]
        prefix = f'pause_{index}'
        requested = event.get('requested_time_s')
        if len(snapshots) < 2:
            checks.add(prefix + '_fresh', '暂停期间两次独立观测', None, {'requested_time_s': requested})
            continue
        first, last = snapshots[0], snapshots[-1]
        seq = [m.number(s.get('seq')) for s in snapshots]
        wall = [m.number(s.get('wall_mono')) for s in snapshots]
        sim = [m.number(s.get('sim_time')) for s in snapshots]
        fresh = all(x is not None for x in seq + wall + sim) and all(b > a for a, b in zip(seq, seq[1:])) \
            and all(b > a for a, b in zip(wall, wall[1:])) and wall[-1] - wall[0] >= .1
        frozen = all(s.get('paused') is True for s in snapshots) and all(x is not None for x in sim) and max(sim) - min(sim) <= 1e-12
        replies = [reply_success(event.get(k)) for k in ('reply_paused', 'reply_resumed')]
        checks.add(prefix + '_fresh', '暂停期间observer采样序号与墙钟真实推进', fresh,
                   {'seq': seq, 'wall_mono': wall, 'requested_time_s': requested})
        checks.add(prefix + '_time', '暂停冻结simTime且恢复后继续推进',
                   frozen and last_time is not None and last_time > sim[-1] + .02 and all(replies) if all(x is not None for x in replies) else None,
                   {'sim_time': sim, 'service_success': replies, 'last_physics_time': last_time})
        for body in ('root', 'mount', 'camera'):
            for field in ('position', 'quaternion_wxyz'):
                values = [s.get(body, {}).get('pose', {}).get(field) for s in snapshots]
                errors = []
                if all(isinstance(v, list) and all(m.number(x) is not None for x in v) for v in values):
                    errors = [m.qerror(m.normalize(values[0]), m.normalize(v)) if field == 'quaternion_wxyz'
                              else m.norm(m.sub(v, values[0])) for v in values[1:]]
                checks.bound(prefix + '_' + body + '_' + field, '暂停' + body + field + '保持', errors, 1e-8, len(snapshots) - 1)
            for field in ('linear', 'angular'):
                values = [s.get(body, {}).get(field) for s in snapshots]
                errors = [m.norm(m.sub(v, values[0])) for v in values[1:]] \
                    if all(isinstance(v, list) and len(v) == 3 and all(m.number(x) is not None for x in v) for v in values) else []
                checks.bound(prefix + '_' + body + '_' + field, '暂停' + body + field + '保持', errors, 1e-8, len(snapshots) - 1)
        sensor_pose = [s.get('sensor_pose', {}) for s in snapshots]
        for field in ('position', 'quaternion_wxyz'):
            values = [p.get(field) for p in sensor_pose]
            errors = []
            if all(s.get('sensor_present') is True for s in snapshots) and all(isinstance(v, list) and all(m.number(x) is not None for x in v) for v in values):
                errors = [m.qerror(m.normalize(values[0]), m.normalize(v)) if field == 'quaternion_wxyz'
                          else m.norm(m.sub(v, values[0])) for v in values[1:]]
            checks.bound(prefix + '_sensor_' + field, '暂停真实sensor' + field + '保持', errors, 1e-8, len(snapshots) - 1)
        if not aircraft.get('fixed'):
            joints = [s.get('joint') for s in snapshots]
            errors = []
            if all(isinstance(v, list) and len(v) == 4 and all(m.number(x) is not None for x in v) for v in joints):
                errors = [max(abs(x - y) for x, y in zip(v, joints[0])) for v in joints[1:]]
            checks.bound(prefix + '_joint', '暂停关节位置及速度保持', errors, 1e-8, len(snapshots) - 1)
        steps = [s.get('native_step') for s in snapshots]
        checks.add(prefix + '_native', '暂停期间native物理步不推进',
                   len(set(steps)) == 1 if all(x is not None for x in steps) else None,
                   {'native_step': steps, 'frame_seq': [s.get('frame_seq') for s in snapshots]})
        for field in ('frame_seq', 'native_seq'):
            values = [s.get(field) for s in snapshots]
            checks.add(prefix + '_' + field, '暂停期间' + field + '不推进',
                       len(set(values)) == 1 if all(x is not None for x in values) else None, {field: values})
        if case.get('source') == 'cj':
            worker_snapshots = [item.get('workers', {}).get(identity) for item in event.get('samples', [])]
            if len(worker_snapshots) < 2 or any(not isinstance(item, dict) for item in worker_snapshots):
                checks.add(prefix + '_cj_worker_frozen', '暂停时CJ进程具有两次独立状态快照', None)
            else:
                worker_values = {key: [m.number(item.get(key)) for item in worker_snapshots]
                                 for key in ('responses', 'seq', 'sample_time_s')}
                complete = all(x is not None for values in worker_values.values() for x in values)
                same = all(all(x == values[0] for x in values) for values in worker_values.values())
                checks.add(prefix + '_cj_worker_frozen', '暂停时CJ响应数、seq与sample_time严格保持',
                           same if complete else None, worker_values)
                aligned = []
                for sample, worker in zip(event.get('samples', []), worker_snapshots):
                    observer = sample.get('observers', {}).get(identity, {})
                    worker_time, sim_time = m.number(worker.get('sample_time_s')), m.number(observer.get('sim_time'))
                    seq, responses = m.number(worker.get('seq')), m.number(worker.get('responses'))
                    frame, native = m.number(observer.get('frame_seq')), m.number(observer.get('native_seq'))
                    aligned.append(all(x is not None for x in (worker_time, sim_time, seq, responses, frame, native))
                                   and abs(worker_time - sim_time) <= 1e-9 and seq == responses == frame == native and seq > 0)
                checks.add(prefix + '_cj_worker_endpoint', '暂停CJ主步与Gazebo/native端点和帧序号一致',
                           all(aligned) if complete else None,
                           {'sample_alignment': aligned, 'worker': worker_values, 'gazebo_sim_time': sim})
    if case.get('source') == 'synthetic':
        requested = [m.number(e.get('requested_time_s')) for e in events]
        checks.add('pause_schedule', '运动与停止后的TRACK阶段均有暂停',
                   any(t is not None and 2 < t < 10 for t in requested)
                   and any(t is not None and 10 < t < 12 for t in requested), {'requested_times': requested})


def analyze_aircraft(run, aircraft, case, events, run_info, warnings):
    checks = Checks()
    paths, identity = aircraft.get('paths', {}), str(aircraft['id'])
    rows = read_states(run / paths.get('states', f'states_{identity}.csv'), warnings)
    times = [r['_time'] for r in rows if r['_time'] is not None]
    checks.add('time_order', '物理状态时间严格递增且无无效时间',
               len(times) == len(rows) and all(b > a for a, b in zip(times, times[1:])) if rows else None,
               {'samples': len(rows), 'first': times[0] if times else None, 'last': times[-1] if times else None})
    valid_rows = [r for r in rows if r['_time'] is not None]
    step, duration = m.number(case.get('step_s')), m.number(case.get('duration_s'))
    checks.add('duration', '状态记录覆盖case要求时长',
               times[-1] >= duration - 2 * step if times and duration and step else None,
               {'requested_s': duration, 'actual_s': times[-1] if times else None})
    checks.bound('step_size', '逐步时间间隔吻合case步长',
                 [abs(b - a - step) for a, b in zip(times, times[1:])] if step is not None else [], 1e-9,
                 max(0, len(times) - 1), 's')
    for actual in ('actual_root', 'native_root'):
        consistency(checks, valid_rows, actual, 'expected_root', actual + '与规定终态')
    consistency(checks, valid_rows, 'actual_root', 'native_root', 'ECM与native终态一致')
    consistency(checks, valid_rows, 'native_start_root', 'command_root', 'native起点与规定起点一致')
    checks.add('native_fresh', '每步native观测新鲜且序号/时刻对齐',
               all(m.number(r.get('native_valid')) == 1 and m.number(r.get('native_fresh')) == 1
                   and m.number(r.get('frame_seq')) == m.number(r.get('native_seq'))
                   and abs(m.number(r.get('native_time')) - r['_time']) <= 1e-9
                   for r in valid_rows) if valid_rows and all(m.number(r.get('native_time')) is not None for r in valid_rows) else None)
    checks.add('native_kinematic', 'native实际关节为ACCELERATION(4)且isKinematic=true',
               all(m.number(r.get('native_is_kinematic')) == 1 and m.number(r.get('native_actuator_type')) == 4 for r in valid_rows)
               if valid_rows and all(m.number(r.get(k)) is not None for r in valid_rows
                                     for k in ('native_is_kinematic', 'native_actuator_type')) else None)
    for body in ('expected_root', 'actual_root', 'native_root', 'native_start_root'):
        quaternions = [m.vector(r, body, ('qw', 'qx', 'qy', 'qz')) for r in valid_rows]
        checks.bound(body + '_quaternion_norm', body + '四元数归一化',
                     [abs(m.norm(q) - 1) for q in quaternions if q is not None], 1e-6, len(valid_rows))
    pre_rows = [r for r in valid_rows if m.number(r.get('pre_time')) is not None and m.number(r['pre_time']) >= max(.01, 2 * (step or .001))]
    checks.info('pre_startup_exclusion', 'Pre消费验证排除最初10ms组件建立阶段', {'excluded_rows': len(valid_rows) - len(pre_rows)})
    checks.bound('pre_time', 'controller前采样对应本步起点',
                 [abs(m.number(r['pre_time']) - (r['_time'] - step)) for r in pre_rows] if step else [], 1e-9, len(pre_rows), 's')
    consistency(checks, pre_rows, 'pre_root', 'command_root', 'controller消费前根状态')
    for body in ('root', 'mount', 'camera'):
        key = 'pre_' + body + '_velocity_available'
        checks.add('pre_' + body + '_available', 'controller前' + body + '速度组件有效',
                   all(m.number(r.get(key)) == 1 for r in pre_rows)
                   if pre_rows and all(m.number(r.get(key)) is not None for r in pre_rows) else None)
    layout = geometry(run, aircraft, warnings)
    mount_checks(checks, valid_rows, layout, aircraft.get('fixed', False))
    sensor_rows = [r for r in valid_rows if r['_time'] >= .01]
    checks.add('camera_sensor_present', '初始化后真实sensor位姿始终可观测',
               all(m.number(r.get('camera_sensor_present')) == 1
                   and m.position(r, 'actual_camera_sensor') is not None
                   and m.quat(r, 'actual_camera_sensor') is not None for r in sensor_rows) if sensor_rows else None)
    stopped = m.number(case.get('motion_stop_s'))
    if stopped is None:
        checks.skip('stop_freshness', '本case无规定停止段，不能从短CJ轨迹推断静止刷新')
    else:
        stop_rows = [r for r in valid_rows if r['_time'] >= stopped + .01]
        for body in ('actual_root', 'actual_mount', 'pre_root', 'pre_mount', 'native_root'):
            for kind in ('vw', 'ww'):
                values = [m.vector(r, body + '_' + kind) for r in stop_rows]
                checks.bound(body + '_stopped_' + kind, body + '停止后' + kind + '归零',
                             [m.norm(v) for v in values if v is not None], 1e-8, len(stop_rows))
        for body in ('actual_root', 'actual_mount'):
            poses = [m.position(r, body) for r in stop_rows]
            qs = [m.quat(r, body) for r in stop_rows]
            checks.bound(body + '_stopped_pose', body + '停止段位移保持',
                         [m.norm(m.sub(p, poses[0])) for p in poses if p is not None] if poses and poses[0] is not None else [], 1e-6, len(stop_rows), 'm')
            checks.bound(body + '_stopped_rotation', body + '停止段姿态保持',
                         [m.qerror(q, qs[0]) for q in qs if q is not None] if qs and qs[0] is not None else [], 1e-6, len(stop_rows), 'rad')
    integrated = []
    for row in valid_rows:
        fields = [m.position(row, 'native_integrated_root'), m.quat(row, 'native_integrated_root'),
                  *[m.vector(row, 'native_integrated_root_' + x) for x in ('vw', 'ww', 'aw', 'alphaw')]]
        if all(v is not None for v in fields):
            integrated.append(row)
    checks.add('native_integrated_observable', 'DART solve后端点约束前真实状态完整可观测',
               len(integrated) == len(valid_rows) if valid_rows and 'native_integrated_root_px' in valid_rows[0] else None,
               {'samples': len(integrated), 'expected_samples': len(valid_rows)})
    for kind, suffix in [('position', ''), ('orientation', ''), ('linear', '_vw'), ('angular', '_ww')]:
        checks.info('native_integrated_endpoint_' + kind, 'native solve原态与规定终态差异诊断：' + kind,
                    m.stats([delta(r, 'native_integrated_root' + suffix, 'expected_root' + suffix, kind) for r in integrated]))
    telemetry = read_lines(run / paths.get('telemetry', f'telemetry_{identity}.jsonl'), warnings)
    tracking_checks(checks, valid_rows, telemetry, aircraft, case)
    servo_checks(checks, valid_rows, aircraft, case)
    paused_checks(checks, events, aircraft, case, times[-1] if times else None)
    commands = read_lines(run / paths.get('commands', f'commands_{identity}.jsonl'), warnings)
    results = read_lines(run / paths.get('results', f'results_{identity}.jsonl'), warnings)
    sent = [c.get('command', {}) for c in commands]
    sent_ids = {c.get('request_id') for c in sent if c.get('request_id')}
    got_ids = {r.get('request_id') for r in results if r.get('request_id')}
    rejected = [r for r in results if r.get('ok') is False]
    if aircraft.get('fixed'):
        missing = Counter(c.get('cmd') for c in sent) - Counter(r.get('cmd') for r in results)
    else:
        missing = sorted(sent_ids - got_ids)
    checks.add('command_results', '控制指令均有应答且无拒绝', not missing and not rejected if sent else None,
               {'commands': len(sent), 'results': len(results), 'missing': dict(missing) if isinstance(missing, Counter) else missing, 'rejected': rejected})
    images = sorted({*run.glob(f'image{identity}*.pb'), *run.glob(f'image_{identity}_*.pb')})
    count = m.number((run_info.get('image_counts') or {}).get(identity))
    checks.add('images', '真实图像回调及非空protobuf帧证据',
               count > 0 and bool(images) and all(p.stat().st_size > 0 for p in images) if count is not None else None,
               {'callback_count': count, 'files': [p.name for p in images], 'pixel_quality_checked': False})
    status = run_info.get('status', run_info.get('状态'))
    checks.add('run_completed', '运行脚本明确记录正常完成',
               status in ('completed', 'complete', 'finished', '完成') if status is not None else None,
               {'run_status': status})
    if case.get('source') == 'cj':
        worker_checks(checks, run, aircraft, valid_rows, warnings)
    return {'id': aircraft['id'], 'model': aircraft.get('model'), 'status': aggregate(checks.items),
            'samples': len(rows), 'geometry': layout, 'checks': checks.items}


def worker_checks(checks, run, aircraft, rows, warnings):
    """逐物理步对照真实库进程日志，不把预计算CSV当成在线请求证据。"""
    identity = str(aircraft['id'])
    paths = aircraft.get('paths', {})
    log_path = run / paths.get('worker_log', f'cj_worker_{identity}.jsonl')
    events = read_lines(log_path, warnings)
    requests = [e for e in events if e.get('event') == 'request']
    responses = [e for e in events if e.get('event') == 'response']
    samples = [e for e in events if e.get('event') == 'sample']
    closed = [e for e in events if e.get('event') == 'closed']
    checks.add('cj_worker_lifecycle', '独立CJ进程具有启动和正常关闭记录',
               any(e.get('event') == 'started' for e in events)
               and bool(closed) and closed[-1].get('status') == 'closed' if events else None,
               {'log': str(log_path), 'closed': closed[-1] if closed else None})
    checks.add('cj_worker_frame_count', '每个native物理步都有一次实际CJ请求和响应',
               len(requests) == len(responses) == len(rows) if rows and events else None,
               {'physical_steps': len(rows), 'requests': len(requests), 'responses': len(responses)})
    active = None
    scoped_errors = []
    for index, event in enumerate(events):
        kind = event.get('event')
        if kind == 'request':
            if active is not None:
                scoped_errors.append({'index': index, 'reason': '上一请求未响应便出现下一请求'})
            active = event
        elif kind == 'sample':
            stamp = m.number(event.get('sample_time_s'))
            if active is None or event.get('request_seq') != active.get('seq'):
                scoped_errors.append({'index': index, 'reason': '模型样本不属于当前请求'})
            else:
                start, end = m.number(active.get('start_ns')), m.number(active.get('end_ns'))
                if stamp is None or start is None or end is None or not start <= round(stamp * 1e9) <= end:
                    scoped_errors.append({'index': index, 'reason': '模型样本超出当前请求的时间区间'})
        elif kind == 'response':
            if active is None or event.get('seq') != active.get('seq'):
                scoped_errors.append({'index': index, 'reason': '响应不属于当前请求'})
            active = None
    if active is not None:
        scoped_errors.append({'reason': '最后一个请求尚无响应'})
    checks.add('cj_worker_request_scoped_samples', 'CJ主步计算仅在对应Gazebo请求内发生',
               not scoped_errors if events and samples else None, {'errors': scoped_errors[:10]})
    order_errors = []
    for index, row in enumerate(rows):
        if index >= len(requests) or index >= len(responses):
            break
        seq = m.number(row.get('frame_seq'))
        start = m.number(row.get('command_time'))
        end = row['_time']
        expected = (seq, round(start * 1e9) if start is not None else None, round(end * 1e9))
        for kind, record in [('request', requests[index]), ('response', responses[index])]:
            actual = tuple(m.number(record.get(k)) for k in ('seq', 'start_ns', 'end_ns'))
            if actual != expected:
                order_errors.append({'index': index, 'kind': kind, 'expected': expected, 'actual': actual})
    checks.add('cj_worker_native_frame_clock', 'CJ请求/响应seq与native帧起止时间逐步吻合',
               not order_errors if rows and len(requests) == len(responses) == len(rows) else None,
               {'mismatches': order_errors[:10]})
    by_time = {}
    sample_errors = []
    for index, sample in enumerate(samples):
        t = m.number(sample.get('sample_time_s'))
        trajectory = sample.get('trajectory')
        if t is None or not isinstance(trajectory, list) or len(trajectory) != 20 \
                or any(m.number(v) is None for v in trajectory):
            sample_errors.append({'index': index, 'reason': '轨迹样本缺少20个有限值'})
            continue
        if sample.get('index') != index or abs(t - index * .001) > 1e-9 or abs(trajectory[0] - t) > 1e-9:
            sample_errors.append({'index': index, 'reason': 'sample_time/index不吻合1ms模型主步'})
        stamp = round(t * 1e9)
        if stamp in by_time:
            sample_errors.append({'index': index, 'reason': 'sample_time重复'})
        by_time[stamp] = trajectory[1:]
    expected_samples = round(rows[-1]['_time'] / .001) + 1 if rows else None
    checks.add('cj_worker_sample_clock', 'CJ真实主步样本从t0连续覆盖Gazebo最后端点',
               not sample_errors and len(samples) == expected_samples if samples and rows else None,
               {'samples': len(samples), 'expected_samples': expected_samples, 'errors': sample_errors[:10]})
    endpoint_errors = []
    state_errors = {key: [] for key in ('position', 'orientation', 'linear', 'angular')}
    offset = aircraft.get('position_offset', [0, 0, 0])
    for index, response in enumerate(responses):
        for key, stamp_key, prefix in [('start', 'start_ns', 'command_root'), ('end', 'end_ns', 'expected_root')]:
            state = response.get(key)
            stamp = m.number(response.get(stamp_key))
            sample = by_time.get(round(stamp)) if stamp is not None else None
            if not isinstance(state, list) or len(state) != 19 or any(m.number(v) is None for v in state):
                continue
            if sample is not None:
                endpoint_errors.append(max(abs(a - b) for a, b in zip(state, sample)))
            if index >= len(rows):
                continue
            row = rows[index]
            p, q = m.position(row, prefix), m.quat(row, prefix)
            v, w = m.vector(row, prefix + '_vw'), m.vector(row, prefix + '_ww')
            if p is not None:
                state_errors['position'].append(m.norm(m.sub(p, m.add(state[:3], offset))))
            sq = m.normalize(state[3:7])
            if q is not None and sq is not None:
                state_errors['orientation'].append(m.qerror(q, sq))
            if v is not None:
                state_errors['linear'].append(m.norm(m.sub(v, state[7:10])))
            if w is not None:
                state_errors['angular'].append(m.norm(m.sub(w, state[10:13])))
    checks.bound('cj_worker_response_vs_sample', 'CJ响应来自同sample_time主步快照（全部19状态）',
                 endpoint_errors, 1e-9, 2 * len(rows))
    for kind, values in state_errors.items():
        checks.bound('cj_worker_driver_' + kind, 'CJ响应与驱动规定状态一致：' + kind,
                     values, 1e-6, 2 * len(rows))
    manifest_path = run / paths['worker_manifest'] if paths.get('worker_manifest') else log_path.with_suffix('.manifest.json')
    manifest = read_json(manifest_path, warnings) or {}
    checks.add('cj_worker_provenance', 'CJ动态库、输入和转换来源已记录',
               bool(manifest.get('library', {}).get('sha256'))
               and bool(manifest.get('input', {}).get('sha256'))
               and manifest.get('sample_clock') == 'cj_g2_sample_time'
               and manifest.get('frame_bytes') == 336 and manifest.get('abi_version') == 1
               if manifest else None,
               {'library': manifest.get('library'), 'input': manifest.get('input'),
                'worker_anchor_enu_m': manifest.get('anchor_enu_m'),
                'driver_position_offset_enu_m': offset, 'manifest': str(manifest_path)})


def compare_integrated(run, reference, case, warnings):
    checks = Checks()
    ref_case = read_json(reference / 'case.json', warnings) or {}
    comparable = all(case.get(k) == ref_case.get(k) for k in ('world', 'step_s', 'source', 'motion_stop_s'))
    checks.add('compatible_cases', '对照case具有相同步长与轨迹来源', comparable)
    ref_aircraft = {a.get('id'): a for a in ref_case.get('aircraft', [])}
    for aircraft in case.get('aircraft', []):
        identity = aircraft['id']
        other = ref_aircraft.get(identity)
        if not other or any(aircraft.get(k) != other.get(k) for k in ('aircraft_model', 'position_offset')):
            checks.add(str(identity) + '_compatible', '对照机型与位置偏移一致', None)
            continue
        left = read_states(run / aircraft['paths']['states'], warnings)
        right = read_states(reference / other['paths']['states'], warnings)
        by_time = {round(r['_time'] * 1e9): r for r in right if r['_time'] is not None}
        pairs = [(r, by_time.get(round(r['_time'] * 1e9))) for r in left if r['_time'] is not None]
        pairs = [(a, b) for a, b in pairs if b is not None]
        # 同时检验未投影状态和规定命令；只比native end会遗漏投影掩盖的受力差异。
        for source in ('expected_root', 'native_integrated_root'):
            for kind, suffix in [('position', ''), ('orientation', ''), ('linear', '_vw'), ('angular', '_ww'),
                                 ('acceleration', '_aw'), ('angular_acceleration', '_alphaw')]:
                if source == 'expected_root' and suffix in ('_aw', '_alphaw'):
                    continue
                values = []
                for a, b in pairs:
                    prefix = source + suffix
                    if kind == 'orientation':
                        x, y = m.quat(a, prefix), m.quat(b, prefix)
                        value = m.qerror(x, y) if x is not None and y is not None else None
                    else:
                        function = m.position if kind == 'position' else m.vector
                        x, y = function(a, prefix), function(b, prefix)
                        value = m.norm(m.sub(x, y)) if x is not None and y is not None else None
                    values.append(value)
                checks.bound(f'{identity}_{source}_{kind}', f'机{identity}扰动开关对照：{source}/{kind}', values,
                             1e-6, min(len(left), len(right)))
        force_l = any(m.number(r.get('disturbance_id')) not in (None, 0) for r in left)
        force_r = any(m.number(r.get('disturbance_id')) not in (None, 0) for r in right)
        checks.add(str(identity) + '_opposite_force', '对照记录确实一组受扰动、一组关闭扰动', force_l != force_r)
    return {'reference': str(reference), 'status': aggregate(checks.items), 'checks': checks.items}


def analyze(run, compare=None):
    warnings = []
    case = read_json(run / 'case.json', warnings) or {}
    events = read_json(run / 'pause_evidence.json', warnings)
    events = events if isinstance(events, list) else []
    run_info = read_json(run / 'run.json', warnings) or {}
    aircraft = case.get('aircraft', [])
    report = {'case': case, 'warnings': warnings, 'aircraft': [],
              'limits': {'root_position_m': 1e-6, 'root_orientation_rad': 1e-6,
                         'root_velocity': 1e-6, 'stopped_velocity': 1e-8},
              'notes': ['native integrated为端点约束前真实solve结果；单case端点对齐不能替代扰动开关对照。',
                        'TRACK连续1秒达标与全窗口瞬态峰值分别报告。',
                        'CSV或逐步CJ短片段不证明长时间稳像、停止刷新或伺服全行程。']}
    for item in aircraft:
        report['aircraft'].append(analyze_aircraft(run, item, case, events, run_info, warnings))
    if compare is not None:
        report['force_comparison'] = compare_integrated(run, compare, case, warnings)
    statuses = [a['status'] for a in report['aircraft']]
    if compare is not None:
        statuses.append(report['force_comparison']['status'])
    report['status'] = 'FAIL' if 'FAIL' in statuses else 'INCOMPLETE' if not statuses or 'INCOMPLETE' in statuses else 'PASS'
    text = [f'运动学基座分析：{report["status"]}', f'目录：{run}']
    for item in report['aircraft']:
        text.append(f'机{item["id"]} {item["model"]}：{item["status"]}，状态样本{item["samples"]}')
        for name, check in item['checks'].items():
            if check['status'] in ('FAIL', 'INCOMPLETE'):
                text.append(f'  {check["status"]} {name}：{check["title"]}')
    if compare is not None:
        text.append('扰动开关native原态对照：' + report['force_comparison']['status'])
    text.extend('注意：' + warning for warning in warnings)
    (run / 'analysis.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    (run / '分析报告.txt').write_text('\n'.join(text) + '\n')
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--compare', type=Path, help='相同轨迹的无扰动/有扰动对照目录')
    args = parser.parse_args(argv)
    assert_workspace()
    run = args.run.resolve()
    if not run.is_dir():
        parser.error('run 必须是现存独立运行目录')
    report = analyze(run, args.compare.resolve() if args.compare else None)
    print(f'{report["status"]}：{run / "analysis.json"}')
    return 0 if report['status'] == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
