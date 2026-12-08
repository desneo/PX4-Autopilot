"""正式 CJ 运行的进程登记和定向回收；不使用全局进程搜索发送信号。"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def write_json(path, value):
    temporary = path.with_name(path.name + '.new')
    with temporary.open('w', encoding='utf-8') as output:
        json.dump(value, output, ensure_ascii=False, indent=2, allow_nan=False)
        output.write('\n')
    temporary.replace(path)


def process_identity(pid):
    """start_ticks 防止 PID 复用；session/uid/命令及环境令牌共同限制停止范围。"""
    proc = Path('/proc') / str(pid)
    fields = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    command = (proc / 'cmdline').read_bytes()
    environment = (proc / 'environ').read_bytes().split(b'\0')
    token = next((entry.split(b'=', 1)[1].decode() for entry in environment
                  if entry.startswith(b'CJ_RUN_TOKEN=')), '')
    return {'pid': pid, 'ppid': int(fields[1]), 'pgid': os.getpgid(pid), 'session': os.getsid(pid),
            'start_ticks': int(fields[19]), 'state': fields[0], 'uid': proc.stat().st_uid,
            'command_sha256': hashlib.sha256(command).hexdigest(), 'run_token': token}


def identity_matches(record, run_token):
    try:
        current = process_identity(record['pid'])
    except (OSError, ValueError, KeyError):
        return False
    # 仅登记的独立 session leader 可以被用于 killpg，绝不推断其他进程组。
    return (current['state'] != 'Z' and record.get('run_token') == run_token and
            record.get('uid') == os.getuid() and current['pid'] == current['pgid'] == current['session'] and
            all(current.get(key) == record.get(key) for key in
                ('pid', 'pgid', 'session', 'start_ticks', 'uid', 'run_token')))


def owned_group_alive(record, run_token):
    if identity_matches(record, run_token):
        return True
    # gz等入口的leader可能先退出；仅在剩余整个原session组均带本run令牌时回收。
    # command摘要只作审计，合法exec不会改变start_ticks/session或继承的令牌。
    if (record.get('run_token') != run_token or record.get('uid') != os.getuid() or
            not isinstance(record.get('start_ticks'), int)):
        return False
    try:
        leader = process_identity(record['pid'])
        if leader['state'] != 'Z' and leader['pgid'] == record['pgid']:
            return False
    except (OSError, ValueError):
        pass
    members = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            item = process_identity(int(proc.name))
        except (OSError, ValueError):
            continue
        if item['pgid'] != record['pgid'] or item['state'] == 'Z':
            continue
        if (item['session'] != record['session'] or item['uid'] != record['uid'] or
                item['run_token'] != run_token or item['start_ticks'] < record['start_ticks']):
            return False
        members.append(item)
    return bool(members)


def adopt_detached(data):
    """登记本run继承令牌的另起session子服务，例如原吊舱的共享RTSP relay。"""
    records = data.get('processes', [])
    starts = [item['start_ticks'] for item in records if isinstance(item.get('start_ticks'), int)]
    if not starts:
        return
    known = {(item['pid'], item.get('start_ticks')) for item in records}
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            item = process_identity(int(proc.name))
            if (item['state'] == 'Z' or item['uid'] != data['uid'] or item['run_token'] != data['run_token'] or
                    item['start_ticks'] < min(starts) or item['pid'] != item['pgid'] or item['pid'] != item['session'] or
                    (item['pid'], item['start_ticks']) in known):
                continue
            command = (proc / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
            item.update(name=f'owned_session_{item["pid"]}', command=command,
                        persistent=False, identity_note='继承本run随机令牌的自建独立session子服务')
            records.append(item)
        except (OSError, ValueError):
            continue


def terminate_record(record, run_token, timeout_s=3., child=None):
    result = {'name': record.get('name'), 'pid': record.get('pid'), 'signals': []}
    if not owned_group_alive(record, run_token):
        if child is not None:
            child.poll()
        return {**result, 'status': 'already_exited_or_identity_mismatch'}
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if not owned_group_alive(record, run_token):
            break
        try:
            os.killpg(record['pgid'], sig)
            result['signals'].append(sig.name)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if child is not None:
                child.poll()
            if not owned_group_alive(record, run_token):
                break
            time.sleep(.03)
        if not owned_group_alive(record, run_token):
            break
    if child is not None:
        try:
            child.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            return {**result, 'status': 'failed_to_reap'}
    result['status'] = 'still_running' if owned_group_alive(record, run_token) else 'stopped'
    return result


class Registry:
    def __init__(self, directory, token, partition, timeout_s=3.):
        self.directory, self.token = Path(directory), token
        self.path = self.directory / 'processes.json'
        self.timeout_s = timeout_s
        self.children = []
        self.child_roles = []
        self.data = {'run_token': token, 'uid': os.getuid(), 'partition': partition,
                     'status': 'preparing', 'processes': [], 'cleanup': []}
        write_json(self.path, self.data)

    def save(self, **values):
        self.data.update(values)
        write_json(self.path, self.data)

    def spawn(self, name, command, env=None, cwd=None, persistent=True):
        if (self.directory / 'stop.request').exists():
            raise RuntimeError('本次运行已收到定向停止请求')
        log_path = self.directory / 'logs' / f'{name}.log'
        log_path.parent.mkdir(exist_ok=True)
        output = log_path.open('x', encoding='utf-8')
        child_env = dict(os.environ if env is None else env)
        child_env['CJ_RUN_TOKEN'] = self.token
        try:
            child = subprocess.Popen([str(item) for item in command], cwd=cwd, env=child_env,
                                     stdin=subprocess.DEVNULL, stdout=output,
                                     stderr=subprocess.STDOUT, start_new_session=True)
        except BaseException:
            output.close()
            raise
        try:
            # exec附近/proc的多文件读取不是原子快照，短暂重试取得同一启动身份。
            deadline = time.monotonic() + 1.
            while True:
                record = process_identity(child.pid)
                record.update(name=name, command=[str(item) for item in command], log=str(log_path),
                              persistent=persistent)
                if identity_matches(record, self.token):
                    break
                if child.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f'{name} 启动后身份校验失败')
                time.sleep(.005)
        except BaseException:
            if not persistent and child.poll() is not None:
                record = {'pid': child.pid, 'pgid': child.pid, 'session': child.pid,
                          'start_ticks': None, 'uid': os.getuid(), 'run_token': self.token,
                          'name': name, 'command': [str(item) for item in command],
                          'log': str(log_path), 'persistent': False,
                          'identity_note': '短任务在读取proc前已退出，无存活进程可回收'}
                self.children.append((child, output, record))
                self.data['processes'].append(record)
                self.save()
                return child
            # Popen 是本进程刚创建的对象，登记失败时仍必须回收，不进行全局搜索。
            if child.poll() is None:
                try: os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError: pass
            child.wait(timeout=self.timeout_s)
            output.close()
            raise
        self.children.append((child, output, record))
        self.data['processes'].append(record)
        self.save()
        return child

    def ensure_alive(self):
        for child, _, record in self.children:
            code = child.poll()
            if code is not None and record['persistent']:
                raise RuntimeError(f'{record["name"]} 意外退出（{code}），见 {record["log"]}')
        if self.child_roles:
            now = time.monotonic()
            for watch in self.child_roles:
                found = False
                for proc in Path('/proc').iterdir():
                    if not proc.name.isdigit(): continue
                    try:
                        item = process_identity(int(proc.name))
                        arguments = (proc / 'cmdline').read_bytes().split(b'\0')
                        if (item['state'] != 'Z' and item['ppid'] == watch['parent'] and
                                item['uid'] == self.data['uid'] and item['run_token'] == self.token and
                                watch['module'].encode() in arguments):
                            found = True; break
                    except (OSError, ValueError): continue
                if found: watch['last_seen'] = now
                elif now - watch['last_seen'] > watch['grace_s']:
                    raise RuntimeError('吊舱子服务退出：' + watch['module'])
        before = len(self.data['processes'])
        adopt_detached(self.data)
        if len(self.data['processes']) != before: self.save()

    def watch_child_module(self, parent, module, grace_s=1.):
        self.child_roles.append({'parent': parent.pid, 'module': module,
                                 'last_seen': time.monotonic(), 'grace_s': grace_s})

    def run(self, name, command, timeout_s=300., env=None, cwd=None):
        child = self.spawn(name, command, env, cwd, persistent=False)
        deadline = time.monotonic() + timeout_s
        while child.poll() is None:
            if (self.directory / 'stop.request').exists():
                raise RuntimeError('构建期间收到定向停止请求')
            if time.monotonic() >= deadline:
                raise TimeoutError(f'{name} 超时')
            time.sleep(.05)
        self.save()
        if child.returncode:
            raise RuntimeError(f'{name} 失败（{child.returncode}），见 logs/{name}.log')

    def wait_file(self, path, timeout_s):
        deadline = time.monotonic() + timeout_s
        while not Path(path).is_file():
            self.ensure_alive()
            if (self.directory / 'stop.request').exists():
                raise RuntimeError('启动期间收到定向停止请求')
            if time.monotonic() >= deadline:
                raise TimeoutError(f'等待就绪文件超时：{path}')
            time.sleep(.05)
        self.ensure_alive()

    def wait_log(self, name, marker, timeout_s):
        path = self.directory / 'logs' / (name + '.log')
        deadline = time.monotonic() + timeout_s
        while not path.is_file() or marker not in path.read_text(errors='replace'):
            self.ensure_alive()
            if (self.directory / 'stop.request').exists():
                raise RuntimeError('启动期间收到定向停止请求')
            if time.monotonic() >= deadline:
                raise TimeoutError(f'{name} 未完成启动，见{path}')
            time.sleep(.05)
        self.ensure_alive()

    def close(self, status, error=None):
        results = []
        # 一个进程回收失败不能阻止其他已登记进程的回收。
        adopt_detached(self.data)
        children = {record['pid']: (child, output) for child, output, record in self.children}
        for record in reversed(self.data['processes']):
            child, output = children.get(record['pid'], (None, None))
            try:
                results.append(terminate_record(record, self.token, self.timeout_s, child))
            except Exception as failure:
                results.append({'name': record['name'], 'status': 'cleanup_failed', 'error': str(failure)})
            finally:
                if output is not None: output.close()
        self.save(status=status, error=error, cleanup=results)
        return results


def stop_registered(directory, timeout_s=3.):
    directory = Path(directory)
    data = json.loads((directory / 'processes.json').read_text())
    if data.get('uid') != os.getuid() or not data.get('run_token'):
        raise RuntimeError('运行登记身份无效，拒绝停止')
    # 先阻止监督者再创建新进程。保留登记和日志，不删除整个运行目录。
    (directory / 'stop.request').touch(exist_ok=True)
    adopt_detached(data)
    write_json(directory / 'stop_scope.json', data)
    results = []
    for record in reversed(data.get('processes', [])):
        try:
            results.append(terminate_record(record, data['run_token'], timeout_s))
        except Exception as failure:
            results.append({'name': record.get('name'), 'status': 'cleanup_failed', 'error': str(failure)})
    write_json(directory / 'stop_result.json', {'run_token': data['run_token'], 'results': results})
    return results
