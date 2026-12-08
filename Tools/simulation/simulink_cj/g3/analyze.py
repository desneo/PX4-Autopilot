"""分析独立 G3 原始记录；缺失证据不得作为通过结果。"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import statistics
import sys
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace
RAD = 180.0 / math.pi


def number(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def vector(row, prefix, suffixes=('x', 'y', 'z')):
    values = [number(row.get(prefix + '_' + key)) for key in suffixes]
    return values if all(v is not None for v in values) else None


def position(row, prefix):
    return vector(row, prefix, ('px', 'py', 'pz'))


def quat(row, prefix):
    return normalize(vector(row, prefix, ('qw', 'qx', 'qy', 'qz')))


def norm(v):
    return math.sqrt(sum(x*x for x in v))


def normalize(v):
    if v is None:
        return None
    v = [number(x) for x in v]
    if any(x is None for x in v):
        return None
    length = norm(v)
    return [x / length for x in v] if length > 1e-15 else None


def add(a, b):
    return [x+y for x, y in zip(a, b)]


def sub(a, b):
    return [x-y for x, y in zip(a, b)]


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def multiply(a, b):
    w, x, y, z = a
    u, v, s, t = b
    return [w*u-x*v-y*s-z*t, w*v+x*u+y*t-z*s,
            w*s-x*t+y*u+z*v, w*t+x*s-y*v+z*u]


def inverse(q):
    return [q[0], -q[1], -q[2], -q[3]]


def rotate(q, v):
    return multiply(multiply(q, [0.0] + list(v)), inverse(q))[1:]


def qerror(a, b):
    delta = normalize(multiply(inverse(a), b))
    return 2.0 * math.atan2(norm(delta[1:]), abs(delta[0]))


def angle(a, b):
    a, b = normalize(a), normalize(b)
    if a is None or b is None:
        return None
    # atan2 在小角误差处比 acos(dot) 更稳定。
    return math.atan2(norm(cross(a, b)), max(-1.0, min(1.0, sum(x*y for x, y in zip(a, b)))))


def stats(values):
    values = sorted(v for v in values if v is not None and math.isfinite(v))
    if not values:
        return {'samples': 0, 'max': None, 'p95': None, 'rms': None}
    return {'samples': len(values), 'min': values[0], 'max': values[-1],
            'p95': values[min(len(values)-1, math.ceil(.95*len(values))-1)],
            'rms': math.sqrt(statistics.fmean(v*v for v in values))}


def stable_intervals(series, gap_limit=.05):
    """只计算采样证实的连续区间；无效、超阈值或过大采样间隔均中断。"""
    intervals = []
    start = previous = None
    for t,good in series:
        if not good or (previous is not None and t-previous>gap_limit):
            if start is not None:
                intervals.append({'start_s':start,'end_s':previous,'duration_s':previous-start})
            start = previous = None
        if good:
            if start is None:
                start=t
            previous=t
    if start is not None:
        intervals.append({'start_s':start,'end_s':previous,'duration_s':previous-start})
    return sorted(intervals,key=lambda item:item['duration_s'],reverse=True)


def read_json(path, warnings):
    if not path.exists():
        warnings.append('缺少文件：' + path.name)
        return {}
    try:
        return json.loads(path.read_text())
    except (ValueError, OSError) as exc:
        warnings.append(f'{path.name} 无法读取：{exc}')
        return {}


def read_jsonl(path, warnings):
    if not path.exists():
        warnings.append('缺少文件：' + path.name)
        return []
    result = []
    for index, line in enumerate(path.read_text().splitlines(), 1):
        try:
            item = json.loads(line)
            if not isinstance(item, dict):
                raise ValueError('记录不是对象')
            result.append(item)
        except ValueError:
            warnings.append(f'{path.name}:{index} 无效 JSON，未计入有效样本')
    return result


def pose_xml(node):
    if node is None:
        raise ValueError('缺少 link')
    p = node.find('pose')
    if p is not None and p.get('relative_to'):
        raise ValueError('当前分析器不猜测 relative_to 帧')
    values = [float(x) for x in node.findtext('pose', '0 0 0 0 0 0').split()]
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError('link pose 无效')
    roll, pitch, yaw = values[3:]
    qx = [math.cos(roll/2), math.sin(roll/2), 0, 0]
    qy = [math.cos(pitch/2), 0, math.sin(pitch/2), 0]
    qz = [math.cos(yaw/2), 0, 0, math.sin(yaw/2)]
    return values[:3], multiply(multiply(qz, qy), qx)


def fixture_geometry(path):
    world = ET.parse(path).getroot().find('world')
    model = world.find("model[@name='g3_aircraft']")
    base_p, base_q = pose_xml(model.find("link[@name='base_link']"))
    mount_p, mount_q = pose_xml(model.find("link[@name='mount_link']"))
    joint = model.find("joint[@name='pod_mount_joint']")
    fixed = (joint is not None and joint.get('type') == 'fixed'
             and joint.findtext('parent') == 'base_link' and joint.findtext('child') == 'mount_link')
    offset = rotate(inverse(base_q), sub(mount_p, base_p))
    relative_q = multiply(inverse(base_q), mount_q)
    target = world.find("model[@name='g3_target']")
    target_p, _ = pose_xml(target)
    return {'mount_offset_in_root_m': offset, 'mount_rotation_in_root_wxyz': relative_q,
            'fixed_mount_joint_confirmed': fixed, 'target_world_m': target_p}


def analyze(run):
    warnings = []
    checks = {}

    def check(key, title, passed, evidence=None, missing=False):
        status = 'FAIL' if passed is False else 'INCOMPLETE' if missing or passed is None else 'PASS'
        checks[key] = {'title': title, 'status': status, 'evidence': evidence or {}}

    def bounded(key, title, values, limit, expected=None, unit=''):
        result = stats(values)
        result.update({'limit': limit, 'unit': unit, 'expected_samples': expected})
        incomplete = not result['samples'] or (expected is not None and result['samples'] != expected)
        passed = None if result['max'] is None else result['max'] <= limit
        check(key, title, passed, result, incomplete)

    def diagnostic(key, title, values, unit='', **extra):
        evidence = stats(values)
        evidence.update({'unit': unit, **extra})
        checks[key] = {'title': title, 'status': 'INFO', 'evidence': evidence}

    metadata = read_json(run/'run.json', warnings)
    manifest = read_json(run/'manifest.json', warnings)
    telemetry = read_jsonl(run/'telemetry.jsonl', warnings)
    results = read_jsonl(run/'results.jsonl', warnings)
    commands = read_jsonl(run/'commands.jsonl', warnings)
    world_stats = read_jsonl(run/'stats.jsonl', warnings)
    rows = []
    if (run/'states.csv').exists():
        with (run/'states.csv').open(newline='') as handle:
            rows = list(csv.DictReader(handle))
    else:
        warnings.append('缺少 states.csv，真实物理状态不能由吊舱遥测替代')
    timed = []
    for row in rows:
        t = number(row.get('time'))
        if t is not None:
            timed.append((t, row))
    if len(timed) != len(rows):
        warnings.append('states.csv 有无效时间记录')
    times_original = [t for t, _ in timed]
    check('state_time_order', '物理状态仿真时间严格递增',
          all(b > a for a, b in zip(times_original, times_original[1:])) if len(timed)>1 else None,
          {'samples': len(timed), 'first': times_original[0] if timed else None,
           'last': times_original[-1] if timed else None})
    timed.sort(key=lambda item: item[0])
    n = len(timed)
    check('run_completed', '运行完成且覆盖20秒试验',
          metadata.get('状态') == '完成' and timed[-1][0] >= 19.9 if metadata and timed else None,
          {'run_status': metadata.get('状态'), 'last_state_time': timed[-1][0] if timed else None},
          not metadata or not timed)
    geometry = {}
    try:
        geometry = fixture_geometry(run/'world.sdf')
    except (OSError, ValueError, AttributeError, ET.ParseError) as exc:
        warnings.append('夹具刚体几何未确认：' + str(exc))

    metrics = {key: [] for key in ['position', 'orientation', 'linear_velocity', 'angular_velocity',
        'mount_position', 'mount_orientation', 'mount_linear_velocity', 'mount_angular_velocity',
        'mount_velocity_expected_root']}
    sensor_los = []
    sensor_by_time = []
    disturbances = {}
    joint_records = []
    sensor_missing = 0
    sensor_missing_after_startup = 0
    state_metric_rows = []
    for t, row in timed:
        ep, eq = position(row, 'expected_root'), quat(row, 'expected_root')
        ap, aq = position(row, 'actual_root'), quat(row, 'actual_root')
        av, aw = vector(row, 'actual_root_vw'), vector(row, 'actual_root_ww')
        available = number(row.get('root_velocity_available')) == 1
        current = {}
        if ep is not None and ap is not None:
            current['position'] = norm(sub(ap, ep))
        if eq is not None and aq is not None:
            current['orientation'] = qerror(eq, aq)
        for key, suffix in [('linear_velocity', 'vw'), ('angular_velocity', 'ww')]:
            actual, expected = vector(row, 'actual_root_'+suffix), vector(row, 'expected_root_'+suffix)
            if available and actual is not None and expected is not None:
                current[key] = norm(sub(actual, expected))
        for key, value in current.items():
            metrics[key].append(value)
        state_metric_rows.append((t, current))
        disturbance = str(row.get('disturbance_id', 'missing'))
        bucket = disturbances.setdefault(disturbance, {'samples': 0, 'position': [], 'orientation': []})
        bucket['samples'] += 1
        for key in ['position', 'orientation']:
            if key in current:
                bucket[key].append(current[key])
        mp, mq = position(row, 'actual_mount'), quat(row, 'actual_mount')
        mv, mw = vector(row, 'actual_mount_vw'), vector(row, 'actual_mount_ww')
        if aq is not None and ap is not None and geometry.get('fixed_mount_joint_confirmed'):
            if mp is not None:
                predicted_p = add(ap, rotate(aq, geometry['mount_offset_in_root_m']))
                metrics['mount_position'].append(norm(sub(mp, predicted_p)))
            if mq is not None:
                predicted_q = multiply(aq, geometry['mount_rotation_in_root_wxyz'])
                metrics['mount_orientation'].append(qerror(mq, predicted_q))
        mount_available = number(row.get('mount_velocity_available')) == 1
        if mount_available and available and all(v is not None for v in [mv, av, aw, ap, mp]):
            predicted_v = add(av, cross(aw, sub(mp, ap)))
            metrics['mount_linear_velocity'].append(norm(sub(mv, predicted_v)))
        if mount_available and available and mw is not None and aw is not None:
            metrics['mount_angular_velocity'].append(norm(sub(mw, aw)))
        expected_mv = vector(row, 'rigid_mount_vw_from_expected_root')
        if mount_available and mv is not None and expected_mv is not None:
            metrics['mount_velocity_expected_root'].append(norm(sub(mv, expected_mv)))
        sp, sq = position(row, 'actual_camera_sensor'), quat(row, 'actual_camera_sensor')
        axis = vector(row, 'actual_camera_sensor_x_axis_w')
        if number(row.get('camera_sensor_present')) == 1 and sp is not None and sq is not None:
            axis = axis if axis is not None else rotate(sq, [1, 0, 0])
            los = angle(axis, sub(geometry.get('target_world_m', [0, 0, 35]), sp))
            if los is not None:
                sensor_los.append((t, los*RAD))
                sensor_by_time.append((t, sq, los*RAD))
        else:
            sensor_missing += 1
            sensor_missing_after_startup += t >= .5
        values = [number(row.get(x)) for x in ['yaw_position','pitch_position','yaw_velocity','pitch_velocity']]
        if all(v is not None for v in values):
            joint_records.append((t, *[v*RAD for v in values]))

    bounded('root_position_strict', '根位置严格误差', metrics['position'], 1e-6, n, 'm')
    bounded('root_orientation_strict', '根姿态严格误差', metrics['orientation'], 1e-6, n, 'rad')
    bounded('root_position_loose', '根位置宽松误差', metrics['position'], .001, n, 'm')
    bounded('root_orientation_loose', '根姿态宽松误差', metrics['orientation'], math.radians(.1), n, 'rad')
    for key, title, unit in [('linear_velocity','根线速度误差','m/s'),
                             ('angular_velocity','根角速度误差','rad/s')]:
        diagnostic('root_'+key+'_all', title+'（全程含2/10秒速度不连续点）', metrics[key], unit,
                   expected_samples=n, discontinuity_times_s=[2,10])
        smooth = [(t,m[key]) for t,m in state_metric_rows if 2.01<t<9.99 and key in m]
        diagnostic('root_'+key+'_smooth', title+'（平滑窗口2.01<t<9.99）', [v for _,v in smooth], unit,
                   window_s=[2.01,9.99], peak_at_sim_time_s=max(smooth,key=lambda x:x[1])[0] if smooth else None,
                   note='仅报告量级，不将未经约定的速度阈值作为产品通过标准')
    bounded('mount_position', '安装座固定连接位置闭合', metrics['mount_position'], 1e-6, n, 'm')
    bounded('mount_orientation', '安装座固定连接姿态闭合', metrics['mount_orientation'], 1e-6, n, 'rad')
    bounded('mount_linear_velocity', '安装座v=root_v+omega×offset闭合', metrics['mount_linear_velocity'], 1e-6, n, 'm/s')
    bounded('mount_angular_velocity', '安装座与根角速度闭合', metrics['mount_angular_velocity'], 1e-6, n, 'rad/s')
    check('sensor_present', '初始化0.5秒后真实相机sensor姿态可观测',
          True if n and timed[-1][0] >= .5 and sensor_missing_after_startup == 0 else None,
          {'state_samples': n, 'missing_sensor_samples_all': sensor_missing,
           'missing_sensor_samples_after_0_5s':sensor_missing_after_startup, 'los_samples': len(sensor_los)})

    # 根轨迹10秒后停止。刚体速度闭合即使成立，也可能所有反馈一起保留了旧值。
    # 独立比较静止段位姿变化与返回的速度，排除人为速度阶跃后的前10毫秒。
    stationary_diagnostics = {}
    for body in ['root', 'mount']:
        stationary = []
        available_field = body+'_velocity_available'
        for t,row in timed:
            if t <= 10.01:
                continue
            p,q = position(row,'actual_'+body), quat(row,'actual_'+body)
            v,w = vector(row,'actual_'+body+'_vw'), vector(row,'actual_'+body+'_ww')
            if p is not None and q is not None and v is not None and w is not None and number(row.get(available_field))==1:
                stationary.append((t,p,q,v,w))
        if stationary:
            first = stationary[0]
            pd = [norm(sub(x[1],first[1])) for x in stationary]
            qd = [qerror(x[2],first[2]) for x in stationary]
            fd_v, fd_w = [],[]
            for a,b in zip(stationary,stationary[1:]):
                dt = b[0]-a[0]
                if dt>0:
                    fd_v.append(norm(sub(b[1],a[1]))/dt)
                    fd_w.append(qerror(a[2],b[2])/dt)
            details = {'samples':len(stationary),'window_start_s':first[0],
                       'window_end_s':stationary[-1][0],
                       'position_change_from_first_m':stats(pd),'orientation_change_from_first_rad':stats(qd),
                       'position_finite_difference_speed_mps':stats(fd_v),
                       'orientation_finite_difference_speed_rps':stats(fd_w),
                       'reported_linear_velocity_mps':stats([norm(x[3]) for x in stationary]),
                       'reported_angular_velocity_rps':stats([norm(x[4]) for x in stationary]),
                       'first_reported_linear_world':first[3],'first_reported_angular_world':first[4],
                       'note':'不根据刚体速度互相闭合就推断反馈已正确刷新；静止非零反馈不等于物体实际继续运动'}
            stationary_diagnostics[body] = details
            bounded(body+'_stopped_pose_position', body+'停止段位置保持', pd, 1e-6, unit='m')
            bounded(body+'_stopped_pose_orientation', body+'停止段姿态保持', qd, 1e-6, unit='rad')
            bounded(body+'_stopped_linear_feedback', body+'停止段线速度反馈归零（需刷新）',
                    [norm(x[3]) for x in stationary],1e-6,unit='m/s')
            bounded(body+'_stopped_angular_feedback', body+'停止段角速度反馈归零（需刷新）',
                    [norm(x[4]) for x in stationary],1e-6,unit='rad/s')
        else:
            check(body+'_stopped_feedback',body+'停止段独立速度刷新检查',None,
                  {'reason':'缺少t>10.01秒的位姿及速度反馈'})

    for axis, pindex, vindex, low, high in [('yaw',1,3,-60,60),('pitch',2,4,-80,30)]:
        positions = [r[pindex] for r in joint_records]
        speeds = [abs(r[vindex]) for r in joint_records]
        check(axis+'_limits', axis+'关节硬限位（±0.5°测量容差）',
              all(low-.5 <= p <= high+.5 for p in positions) if positions else None,
              {'min_deg': min(positions) if positions else None, 'max_deg': max(positions) if positions else None,
               'limits_deg': [low, high], 'samples': len(positions)}, len(positions)!=n)
        bounded(axis+'_speed', axis+'关节实际速度', speeds, 60.5, n, 'deg/s')
        upper = [r[pindex] for r in joint_records if 10 <= r[0] < 12]
        lower = [r[pindex] for r in joint_records if 12 <= r[0] < 15]
        reverse = [r[pindex] for r in joint_records if 15.3 <= r[0] < 16.8]
        home = [abs(r[pindex]) for r in joint_records if 19 <= r[0] <= 20.1]
        check(axis+'_upper_reached', axis+'到达上限邻域', max(upper)>=high-2 if upper else None,
              {'max_deg': max(upper) if upper else None, 'threshold_deg': high-2})
        check(axis+'_lower_reached', axis+'到达下限邻域', min(lower)<=low+2 if lower else None,
              {'min_deg': min(lower) if lower else None, 'threshold_deg': low+2})
        check(axis+'_reverse', axis+'反向脱离下限且发生真实运动',
              max(reverse)-min(lower)>=5 if reverse and lower else None,
              {'reverse_max_deg': max(reverse) if reverse else None,
               'lower_min_deg': min(lower) if lower else None, 'minimum_exit_deg': 5})
        bounded(axis+'_home', axis+'末段回零（19至20秒）', home, .5, unit='deg')

    aligned = []
    sampled_times = [x[0] for x in sensor_by_time]
    dts = [number(row.get('dt')) for _,row in timed]
    max_match = max(.02, 2*max((x for x in dts if x is not None), default=0))
    track_rows = []
    valid_track_rows = []
    center = []
    actual_track_los = []
    center_series, los_series, joint_stable_series = [], [], []
    center_pairs, actual_los_pairs = [], []
    quat_disagreement = []
    for data in telemetry:
        t = number(data.get('ts_mono'))
        if t is None:
            continue
        match = None
        if sampled_times:
            i = bisect.bisect_left(sampled_times, t)
            candidates = [sensor_by_time[k] for k in [i-1, i] if 0 <= k < len(sampled_times)]
            match = min(candidates, key=lambda x: abs(x[0]-t))
            if abs(match[0]-t)>max_match:
                match = None
        if match:
            q = normalize(data.get('camera',{}).get('quat_world'))
            if q is not None:
                quat_disagreement.append(qerror(q,match[1])*RAD)
            aligned.append((t,match[0],match[2]))
        if 2 <= t <= 8.9:
            track_rows.append((t,data))
            valid = data.get('mode')=='TRACK' and data.get('target',{}).get('valid')
            error = number(data.get('stability',{}).get('center_err_deg'))
            center_good = bool(valid and error is not None and abs(error)<1.0)
            los_good = bool(valid and match and match[2]<1.0)
            center_series.append((t,center_good))
            los_series.append((t,los_good))
            joint_stable_series.append((t,center_good and los_good))
            if valid:
                valid_track_rows.append((t,data))
                if error is not None:
                    center.append(abs(error))
                    center_pairs.append((t,abs(error)))
                if match:
                    actual_track_los.append(match[2])
                    actual_los_pairs.append((t,match[2]))
    ratio = len(valid_track_rows)/len(track_rows) if track_rows else None
    track_span = valid_track_rows[-1][0]-valid_track_rows[0][0] if valid_track_rows else 0
    check('tracking_coverage', '2至8.9秒有效TRACK覆盖（试验要求95%）',
          ratio>=.95 and track_span>=1 if ratio is not None else None,
          {'telemetry_samples':len(track_rows),'valid_samples':len(valid_track_rows),
           'valid_ratio':ratio,'valid_time_span_s':track_span,'window_s':[2,8.9]})
    for key,title,values,series,pairs in [
            ('tracking_center','有效TRACK中心误差<1°连续至少1秒',center,center_series,center_pairs),
            ('tracking_true_los','有效TRACK真实sensor光轴误差<1°连续至少1秒',actual_track_los,los_series,actual_los_pairs)]:
        intervals=stable_intervals(series)
        longest=intervals[0]['duration_s'] if intervals else 0
        evidence=stats(values)
        evidence.update({'unit':'deg','threshold_deg':1.0,'required_continuous_duration_s':1.0,
                         'longest_continuous_duration_s':longest,'stable_intervals':intervals,
                         'max_sample_gap_s':.05,'peak_at_sim_time_s':max(pairs,key=lambda x:x[1])[0] if pairs else None,
                         'steady_window_4_to_8_9_s':stats([v for t,v in pairs if 4<=t<=8.9]),
                         'expected_valid_samples':len(valid_track_rows),
                         'note':'保留全窗口启动/恢复瞬态峰值，按既定连续1秒标准判定，不要求全窗口最大值<1°'})
        check(key,title,longest>=1.0 if values else None,evidence,
              len(values)!=len(valid_track_rows))
    joint_intervals=stable_intervals(joint_stable_series)
    checks['tracking_simultaneous_center_and_sensor']={'title':'中心误差与真实sensor光轴同时达标区间',
        'status':'INFO','evidence':{'stable_intervals':joint_intervals,
                                  'longest_duration_s':joint_intervals[0]['duration_s'] if joint_intervals else None}}
    diagnostic('camera_telemetry_vs_sensor', '计算相机遥测与真实sensor姿态差（不同采样相位诊断）',
               quat_disagreement, 'deg', max_alignment_time_s=max_match)
    sensor_window = [v for t,v in sensor_los if 2 <= t <= 8.9]

    image_count = number(metadata.get('图像帧数'))
    image_files = sorted(p.name for p in run.glob('image*.pb'))
    frame_stamps = sorted(set(t for d in telemetry
        if (t:=number(d.get('frame',{}).get('sim_stamp'))) is not None))
    check('images', '真实图像回调与原始帧证据',
          image_count>0 and bool(image_files) if image_count is not None else None,
          {'callback_count':image_count,'protobuf_files':image_files,
           'unique_telemetry_frame_stamps':len(frame_stamps),
           'pixel_quality_checked':False})
    pause = metadata.get('暂停恢复',{})
    before, after = number(pause.get('before')), number(pause.get('after'))
    reply_ok = (all(pause.get(k)==0 for k in ['pause_exit','resume_exit'])
                and all('data: true' in pause.get(k,'') for k in ['pause_reply','resume_reply']))
    if before is not None and after is not None:
        frozen = abs(after-before)<=1e-9
        resumed = bool(timed) and timed[-1][0]>after+.1
        passed = frozen and resumed and reply_ok
    else:
        passed = None
    check('pause_resume', '暂停观测期间simTime冻结且恢复后推进', passed,
          {'evidence':pause,'sim_delta_s':after-before if before is not None and after is not None else None,
           'stats_paused_samples':sum(bool(x.get('paused')) for x in world_stats),
           'wall_duration_s':.4, 'duration_source':'run_probe.py固定观测间隔，run.json未记录实际墙钟端点',
           'physical_state_frozen_during_pause':'未独立采样；探针在paused时不输出，不能由时间冻结代替证明'})
    check('pause_state_freeze', '暂停期间真实关节/相机状态保持（需暂停独立采样）', None,
          {'reason':'探针在paused时不输出，当前仅有simTime冻结证据'})
    command_ids = {x.get('command',{}).get('request_id') for x in commands}
    ack_ids = {x.get('request_id') for x in results}
    rejected = [x for x in results if x.get('ok') is False]
    check('command_acknowledgments', '命令应答完整且无拒绝',
          not (command_ids-ack_ids) and not rejected if commands else None,
          {'command_count':len(commands),'result_count':len(results),
           'missing_request_ids':sorted(str(x) for x in command_ids-ack_ids), 'rejected':rejected})

    check('input_integrity','输入文件与记录可完整解析',True if not warnings else None,{'warnings':warnings})
    counts = {s:sum(x['status']==s for x in checks.values()) for s in ['PASS','FAIL','INCOMPLETE','INFO']}
    summary = 'FAIL' if counts['FAIL'] else 'INCOMPLETE' if counts['INCOMPLETE'] else 'PASS'
    report = {'run':str(run),'status':summary,'counts':counts,'checks':checks,'warnings':warnings,
              'fixture':geometry,'manifest':manifest,'state_samples':n,
              'physical_sensor_los_track_window_all_states_deg':stats(sensor_window),
              'mount_velocity_vs_expected_root_mps':stats(metrics['mount_velocity_expected_root']),
              'stationary_velocity_feedback':stationary_diagnostics,
              'root_pose_peak_times_s':{key:max(((t,m[key]) for t,m in state_metric_rows if key in m),
                                               key=lambda x:x[1],default=[None,None])[0]
                                        for key in ['position','orientation']},
              'disturbances':{k:{'samples':v['samples'],'position_m':stats(v['position']),
                                   'orientation_rad':stats(v['orientation'])} for k,v in disturbances.items()},
              'limits_of_inference':[
                  '端点误差即使满足严格或宽松容差，也不证明没有重复积分或约束反力。',
                  '安装座和根速度闭合不能排除双方一起保留了旧速度；静止段另行检查速度归零。',
                  '真实sensor光轴来自probe，未用遥测camera计算姿态替代。',
                  '近邻对齐最多容许'+str(max_match)+'秒；遥测在PreUpdate、探针在PostUpdate，姿态差不能直接解释为装配破坏。',
                  '暂停时探针停止输出，当前证据仅验证时间冻结与恢复推进，未独立验证paused期间物理状态不变。',
                  '稳像标准为有效TRACK且误差<1度持续至少1秒；瞬态峰值单独报告，不要求全窗口峰值<1度。此为最小实验判据，不是产品精度认证。',
                  '图像文件存在不等于渲染画面质量合格，像素内容须另外检查。']}
    (run/'analysis.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    labels = {'PASS':'通过','FAIL':'未通过','INCOMPLETE':'证据不足','INFO':'诊断'}
    lines = [f'G3独立实验分析：{run.name}',f'结论：{labels[summary]}；通过{counts["PASS"]}项，未通过{counts["FAIL"]}项，证据不足{counts["INCOMPLETE"]}项。',
             f'真实物理状态样本：{n}。严格根误差阈值1e-6 m/rad；宽松阈值1 mm/0.1°分别报告。']
    for item in checks.values():
        detail = item['evidence']
        value = ('；最大值='+format(detail['max'],'.8g')+' '+detail.get('unit','')) if detail.get('max') is not None else ''
        if 'longest_continuous_duration_s' in detail:
            value += '；连续<1°最长='+format(detail['longest_continuous_duration_s'],'.6g')+'秒'
        lines.append(f'[{labels[item["status"]]}] {item["title"]}{value}')
    lines += ['','判读边界：'] + report['limits_of_inference']
    if warnings:
        lines += ['','缺失/格式提示：'] + warnings
    (run/'analysis.txt').write_text('\n'.join(lines)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',help='run目录，例如 runs/raw_4ms')
    args = parser.parse_args()
    assert_workspace()
    run = Path(args.run)
    if not run.is_absolute() and not run.exists():
        run = ROOT/run
    run = run.resolve()
    if not run.is_relative_to((ROOT/'runs').resolve()):
        parser.error('仅分析本分支 g3/runs 下的新运行，固化 evidence 不原地覆盖')
    if not run.is_dir():
        parser.error('run目录不存在：'+str(run))
    result = analyze(run)
    print(json.dumps({'status':result['status'],'counts':result['counts'],
                      'json':str(run/'analysis.json'),'report':str(run/'analysis.txt')},ensure_ascii=False))


if __name__=='__main__':
    main()
