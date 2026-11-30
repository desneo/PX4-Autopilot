#!/usr/bin/env python3
"""目标开发机 Git 更新源脚本的回归测试。"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


def load_module(name: str, relative: str):
    path = ROOT / relative
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


configure_git = load_module("configure_development_git", "scripts/configure_development_git.py")
update_sources = load_module("update_plane_sources", "scripts/update_plane_sources.py")


def git(path: Path, *arguments: str) -> str:
    return subprocess.check_output(["git", "-C", str(path), *arguments], text=True).strip()


class DevelopmentGitTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        repositories = {
            "midcourse_alg": "sources/algorithm/midcourse_alg",
            "onboard": "sources/onboard",
            "common": "sources/common",
        }
        for name, relative in repositories.items():
            path = self.root / relative
            path.mkdir(parents=True)
            subprocess.run(["git", "-C", str(path), "init", "--quiet"], check=True)
            subprocess.run(["git", "-C", str(path), "config", "user.email", "test@example.invalid"], check=True)
            subprocess.run(["git", "-C", str(path), "config", "user.name", "Test User"], check=True)
            (path / "source.txt").write_text(name, encoding="utf-8")
            subprocess.run(["git", "-C", str(path), "add", "."], check=True)
            subprocess.run(["git", "-C", str(path), "commit", "--quiet", "-m", "基线"], check=True)
        subprocess.run(
            ["git", "-C", str(self.root / repositories["onboard"]), "branch", "-m", "midcourse-lab/integration"],
            check=True,
        )
        self.config = self.root / "config/development-sources.ini"
        self.config.parent.mkdir(parents=True)
        self.config.write_text(
            """[midcourse_alg]
path = sources/algorithm/midcourse_alg
remote = origin
remote_url = git@example.invalid:team/midcourse_alg.git
branch = master

[onboard]
path = sources/onboard
remote = origin
remote_url = user@host:/srv/onboard
upstream_url = git@example.invalid:team/onboard.git
branch = midcourse-lab/integration

[common]
path = sources/common
remote = origin
remote_url = user@host:/srv/common
upstream_url = git@example.invalid:team/common.git
branch = master
""",
            encoding="utf-8",
        )

    def tearDown(self) -> None:
        self.temporary.cleanup()

    def test_configures_origins_upstreams_and_tracking(self) -> None:
        specs = configure_git.configure_repositories(config_path=self.config, root=self.root)

        by_name = {spec.name: spec for spec in specs}
        self.assertEqual(git(by_name["midcourse_alg"].path, "remote", "get-url", "origin"), "git@example.invalid:team/midcourse_alg.git")
        self.assertEqual(git(by_name["onboard"].path, "remote", "get-url", "origin"), "user@host:/srv/onboard")
        self.assertEqual(git(by_name["onboard"].path, "remote", "get-url", "upstream"), "git@example.invalid:team/onboard.git")
        self.assertEqual(
            git(by_name["onboard"].path, "config", "--get", "branch.midcourse-lab/integration.remote"),
            "origin",
        )
        configure_git.configure_repositories(config_path=self.config, root=self.root, check=True)

    def test_update_refuses_dirty_repository_before_pull(self) -> None:
        algorithm = self.root / "sources/algorithm/midcourse_alg"
        (algorithm / "source.txt").write_text("dirty", encoding="utf-8")

        with self.assertRaisesRegex(configure_git.DevelopmentGitError, "未提交修改"):
            update_sources.update_sources(
                "midcourse_alg", config_path=self.config, root=self.root, dry_run=True
            )

    def test_production_66_sources_use_gitlab_ssh_account(self) -> None:
        specs = configure_git.load_repository_specs(
            ROOT / "config/development-sources.ini", root=ROOT
        )

        urls = []
        for spec in specs:
            urls.append(spec.remote_url)
            if spec.upstream_url is not None:
                urls.append(spec.upstream_url)
        sources_on_66 = [url for url in urls if "@192.168.1.66:" in url]
        self.assertTrue(sources_on_66)
        self.assertTrue(all(url.startswith("git@192.168.1.66:") for url in sources_on_66))


if __name__ == "__main__":
    unittest.main()
