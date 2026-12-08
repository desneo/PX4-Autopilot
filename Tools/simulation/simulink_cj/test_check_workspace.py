"""使用临时 Git 仓库验证分支约束，不修改真实项目仓库。"""
from __future__ import annotations

import contextlib
import importlib.util
import io
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

_SPEC = importlib.util.spec_from_file_location(
    'check_workspace', Path(__file__).with_name('check_workspace.py'))
check_workspace = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(check_workspace)


class WorkspaceTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='cj workspace ')
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name)
        self.px4 = self._new_repo('PX4 repo')
        self.assets = self._new_repo('px4-gazebo-assets')

    def _git(self, root, *args):
        return subprocess.check_output(
            ['git', '-C', str(root), *args], text=True,
            stderr=subprocess.PIPE).strip()

    def _new_repo(self, name):
        root = self.base / name
        root.mkdir()
        self._git(root, 'init', '-q', '-b', 'simulink-sim')
        self._git(root, '-c', 'user.name=CJ测试', '-c', 'user.email=cj@example.invalid',
                  '-c', 'commit.gpgsign=false', 'commit', '-q', '--allow-empty', '-m', '测试基线')
        return root

    def test_matching_branches_return_roots_head_tree(self):
        result = check_workspace.assert_workspace(self.px4, self.assets)
        for key, root in [('px4', self.px4), ('assets', self.assets)]:
            self.assertEqual(result[key]['root'], root)
            self.assertEqual(result[key]['branch'], 'simulink-sim')
            self.assertEqual(result[key]['head'], self._git(root, 'rev-parse', 'HEAD'))
            self.assertEqual(result[key]['tree'], self._git(root, 'rev-parse', 'HEAD^{tree}'))

    def test_default_roots_follow_script_location(self):
        self.assertEqual(check_workspace.DEFAULT_PX4_ROOT,
                         Path(check_workspace.__file__).resolve().parents[3])
        with patch.object(check_workspace, 'DEFAULT_PX4_ROOT', self.px4):
            self.assertEqual(check_workspace.assert_workspace()['assets']['root'], self.assets)

    def test_dirty_workspaces_are_allowed(self):
        for root in (self.px4, self.assets):
            (root / '新文件.txt').write_text('开发期修改', encoding='utf-8')
            self._git(root, 'add', '--', '新文件.txt')
            (root / '新文件.txt').write_text('未暂存修改', encoding='utf-8')
            (root / '未跟踪.txt').touch()
        check_workspace.assert_workspace(self.px4, self.assets)

    def test_each_mismatched_branch_is_rejected(self):
        for root, label in [(self.px4, 'PX4'), (self.assets, 'Gazebo 资产')]:
            with self.subTest(root=root):
                self._git(root, 'checkout', '-q', '-b', 'other-branch')
                try:
                    with self.assertRaisesRegex(RuntimeError, label + ' 必须处于 simulink-sim'):
                        check_workspace.assert_workspace(self.px4, self.assets)
                finally:
                    self._git(root, 'checkout', '-q', 'simulink-sim')

    def test_detached_head_is_rejected(self):
        self._git(self.assets, 'checkout', '-q', '--detach')
        with self.assertRaisesRegex(RuntimeError, 'detached HEAD'):
            check_workspace.assert_workspace(self.px4, self.assets)

    def test_nonrepository_is_rejected(self):
        root = self.base / '非仓库'
        root.mkdir()
        with self.assertRaisesRegex(RuntimeError, 'Git 检查失败'):
            check_workspace.assert_workspace(self.px4, root)

    def test_missing_directory_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, '目录不存在'):
            check_workspace.assert_workspace(self.px4, self.base / '不存在')

    def test_nested_directory_is_not_accepted_as_root(self):
        child = self.assets / '子目录'
        child.mkdir()
        with self.assertRaisesRegex(RuntimeError, '不是仓库根目录'):
            check_workspace.assert_workspace(self.px4, child)

    def test_same_repository_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, '两个不同的仓库'):
            check_workspace.assert_workspace(self.px4, self.px4)

    def test_cli_success_prints_both_summaries(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = check_workspace.main([
                '--px4-root', str(self.px4), '--assets-root', str(self.assets)])
        self.assertEqual(code, 0)
        self.assertEqual(output.getvalue().count('  HEAD '), 2)
        self.assertEqual(output.getvalue().count('  tree '), 2)

    def test_cli_failure_is_chinese_and_nonzero(self):
        self._git(self.assets, 'checkout', '-q', '-b', 'main')
        output = io.StringIO()
        with contextlib.redirect_stderr(output):
            code = check_workspace.main([
                '--px4-root', str(self.px4), '--assets-root', str(self.assets)])
        self.assertEqual(code, 1)
        self.assertIn('工作区检查失败', output.getvalue())
        self.assertIn('当前为 main', output.getvalue())


if __name__ == '__main__':
    unittest.main()
