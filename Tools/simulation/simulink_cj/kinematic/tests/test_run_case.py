"""独立运行器生命周期验证；仅替换本次创建的子进程，不启动真实 Gazebo。"""
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, call, patch


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run_case


def process(pid=765432):
    child = Mock()
    child.pid = pid
    child.poll.return_value = None
    return child


class StopProcessTests(unittest.TestCase):
    def test_already_exited_child_is_not_signalled(self):
        child = process()
        child.poll.return_value = 0
        with patch.object(run_case.os, 'killpg') as kill:
            run_case.stop_process(child)
        kill.assert_not_called()
        child.wait.assert_not_called()

    def test_cooperative_child_is_reaped_without_escalation(self):
        child = process()
        child.wait.return_value = 0
        with patch.object(run_case.os, 'killpg') as kill:
            run_case.stop_process(child)
        kill.assert_called_once_with(child.pid, signal.SIGINT)
        child.wait.assert_called_once_with(timeout=8)

    def test_unresponsive_child_escalates_then_is_reaped(self):
        child = process()
        child.wait.side_effect = [subprocess.TimeoutExpired('private-child', 8),
                                  subprocess.TimeoutExpired('private-child', 5), -signal.SIGKILL]
        with patch.object(run_case.os, 'killpg') as kill:
            run_case.stop_process(child)
        self.assertEqual(kill.call_args_list, [call(child.pid, sig) for sig in
                         (signal.SIGINT, signal.SIGTERM, signal.SIGKILL)])
        self.assertEqual(child.wait.call_args_list, [call(timeout=8), call(timeout=5), call(timeout=5)])

    def test_exit_race_still_reaps_child(self):
        child = process()
        child.wait.return_value = 0
        with patch.object(run_case.os, 'killpg', side_effect=ProcessLookupError) as kill:
            run_case.stop_process(child)
        kill.assert_called_once_with(child.pid, signal.SIGINT)
        child.wait.assert_called_once_with(timeout=8)

    def test_unreapable_child_reports_failure_without_unbounded_wait(self):
        child = process()
        child.wait.side_effect = subprocess.TimeoutExpired('private-child', 5)
        with patch.object(run_case.os, 'killpg') as kill:
            with self.assertRaisesRegex(RuntimeError, '无法回收独立进程组'):
                run_case.stop_process(child)
        self.assertEqual(kill.call_count, 3)
        self.assertEqual(child.wait.call_count, 3)
        self.assertTrue(all('timeout' in item.kwargs for item in child.wait.call_args_list))


class WorkerManagerTests(unittest.TestCase):
    def case(self, root):
        return {'source': 'cj', 'cj_input': '/readonly/input.csv', 'cj_library': '/readonly/current.so',
                'aircraft': [{'id': ident, 'paths': {'worker_socket': str(root / f'{ident}.sock'),
                                                    'worker_log': f'{ident}.jsonl'}} for ident in (1, 2)]}

    def test_scene_failure_closes_both_owned_workers_and_sockets(self):
        children, outputs, commands = [], [], []
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            case = self.case(root)

            def start(command, **kwargs):
                child = process(765430 + len(children))
                Path(command[command.index('--socket') + 1]).touch()
                children.append(child)
                outputs.append(kwargs['stdout'])
                commands.append(command)
                self.assertTrue(kwargs['start_new_session'])
                return child

            with patch.object(run_case.subprocess, 'Popen', side_effect=start), \
                    patch.object(run_case, 'stop_process') as stop:
                with self.assertRaisesRegex(RuntimeError, '场景故障'):
                    with run_case.cj_workers(case, root):
                        self.assertEqual(len(children), 2)
                        raise RuntimeError('场景故障')
            self.assertEqual(stop.call_args_list, [call(child) for child in children])
            self.assertTrue(all(output.closed for output in outputs))
            self.assertFalse(any(Path(a['paths']['worker_socket']).exists() for a in case['aircraft']))
            sockets = [cmd[cmd.index('--socket') + 1] for cmd in commands]
            self.assertEqual(len(set(sockets)), 2)
            self.assertTrue(all(cmd[cmd.index('--input') + 1] == case['cj_input'] for cmd in commands))
            self.assertTrue(all(cmd[cmd.index('--library') + 1] == case['cj_library'] for cmd in commands))

    def test_second_spawn_failure_also_closes_first_worker_and_new_output(self):
        outputs = []
        first = process()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            case = self.case(root)

            def start(command, **kwargs):
                outputs.append(kwargs['stdout'])
                if len(outputs) == 2:
                    raise OSError('模拟无法创建第二机进程')
                Path(command[command.index('--socket') + 1]).touch()
                return first

            with patch.object(run_case.subprocess, 'Popen', side_effect=start), \
                    patch.object(run_case, 'stop_process') as stop:
                with self.assertRaisesRegex(OSError, '第二机'):
                    with run_case.cj_workers(case, root):
                        self.fail('启动失败后不应进入场景')
            stop.assert_called_once_with(first)
            self.assertEqual(len(outputs), 2)
            self.assertTrue(all(output.closed for output in outputs))
            self.assertFalse(Path(case['aircraft'][0]['paths']['worker_socket']).exists())

    def test_normal_worker_exit_is_awaited_before_final_cleanup(self):
        children = []
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            case = self.case(root)

            def start(command, **kwargs):
                child = process(765430 + len(children))
                child.wait.return_value = 0
                Path(command[command.index('--socket') + 1]).touch()
                children.append(child)
                return child

            with patch.object(run_case.subprocess, 'Popen', side_effect=start), \
                    patch.object(run_case, 'stop_process') as stop:
                with run_case.cj_workers(case, root):
                    self.assertTrue(all(not child.wait.called for child in children))
            self.assertEqual(stop.call_args_list, [call(child) for child in children])
            for child in children:
                child.wait.assert_called_once_with(timeout=8)


if __name__ == '__main__':
    unittest.main()
