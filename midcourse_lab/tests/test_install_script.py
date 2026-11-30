#!/usr/bin/env python3
"""正式安装器的离线模式不得访问宿主机软件源。"""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class InstallScriptTest(unittest.TestCase):
    def test_offline_docker_install_is_hard_offline(self) -> None:
        script = (ROOT / "install.sh").read_text(encoding="utf-8")

        self.assertIn('Dir::Etc::sourcelist=', script)
        self.assertIn('Dir::Etc::sourceparts=', script)
        self.assertIn('Dir::State::lists=', script)
        self.assertIn('deb [trusted=yes] file:', script)
        self.assertIn('debs/Packages 本地仓库索引', script)
        self.assertIn('install -y --no-install-recommends docker.io docker-compose-v2', script)
        self.assertIn('本地 debs/ 不完整，未访问任何软件源', script)

if __name__ == "__main__":
    unittest.main()
