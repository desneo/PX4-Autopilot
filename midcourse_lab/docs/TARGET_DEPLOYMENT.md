# 目标机开发基线部署与 plane 调试手册

本文档用于 Ubuntu 24.04 x86_64 目标机，示例用户名为 `dylan`，构建机为
`aeroarx@192.168.1.56`。目标机可以修改 `midcourse_alg` 与 `onboard`，并在本机一键重编译、测试和
替换 `plane-uav1`；PX4、Gazebo 和其他五个服务不参与日常 plane 构建。

## 首次部署

在目标机拉取完整开发基线。目标目录无需预先创建，`rsync` 会创建末级目录：

```bash
cd /home/dylan
rsync -a --info=progress2 \
  aeroarx@192.168.1.56:/home/aeroarx/zsh/midcourse-lab-dev-20261105-plane-dev/ \
  /home/dylan/midcourse-lab-dev-20261105-plane-dev/
```

开发基线携带六份运行 OCI 镜像、可选 plane builder 缓存、三份可迭代源码仓库及其 Git 元数据。
标准运行配置已禁用图像订阅、NVENC、RTP 和 RTSP，不需要 NVIDIA Container Toolkit。

目标机允许联网安装 Git 基础依赖：

```bash
cd /home/dylan/midcourse-lab-dev-20261105-plane-dev/midcourse_lab
sudo python3 scripts/install_development_host_dependencies.py
```

Docker Engine 与 Compose v2 必须已经可用。首次初始化会校验并导入镜像、配置三个源码仓库的更新
源，并生成本机运行配置：

```bash
python3 scripts/init_development_baseline.py
python3 scripts/labctl.py doctor
python3 scripts/labctl.py up
python3 scripts/labctl.py status
```

WSL2 还必须提供 `/dev/dxg` 和 `/usr/lib/wsl/lib`；`labctl.py` 会自动应用 WSL Compose 覆盖。

## Git 更新源

初始化后的固定关系如下：

| 仓库 | 分支 | `origin` |
| --- | --- | --- |
| `sources/algorithm/midcourse_alg` | `main` | `git@192.168.1.66:caoyuhui/midcourse_alg.git` |
| `sources/onboard` | `midcourse-lab/integration` | 56 上本项目内的 `sources/onboard` |
| `sources/common` | `main` | 56 上本项目内的 `sources/common` |

`onboard` 和 `common` 的真实上游地址保存在 `upstream`，只用于来源识别；本项目脚本不会向任何远程
推送。可随时检查配置：

```bash
python3 scripts/configure_development_git.py --check
git -C sources/algorithm/midcourse_alg remote -v
git -C sources/onboard remote -v
git -C sources/common remote -v
```

访问算法真实源需要把目标机的 SSH public key 注册到 `192.168.1.66` 的 GitLab 账号并获得项目权限；
GitLab clone 地址使用固定服务账户 `git`，设备操作系统登录账户 `aeroarx` 不用于 GitLab clone。
访问机载和公共源码需要能够 SSH 登录 56。首次连接可能要求确认主机指纹。

## 更新源码

只更新算法：

```bash
python3 scripts/update_plane_sources.py --repo midcourse_alg
```

只更新机载集成基线：

```bash
python3 scripts/update_plane_sources.py --repo onboard
```

需要同步公共契约时：

```bash
python3 scripts/update_plane_sources.py --repo common
```

一次更新全部仓库可省略 `--repo`。更新脚本要求目标工作树干净，并使用 `git pull --rebase`，避免
静默覆盖目标机的本地提交。若存在未提交修改，应先提交或 stash：

```bash
git -C sources/onboard status
git -C sources/onboard add <文件>
git -C sources/onboard commit -m '调试机载中制导集成'
```

## 修改后的一键重集成

直接修改以下任一目录：

```text
sources/algorithm/midcourse_alg/
sources/onboard/
```

完成修改后只执行一个入口：

```bash
python3 scripts/reintegrate_plane.py --jobs 2
```

该命令会依次显示并执行：

1. 查询控制 API；任务处于 `preparing` 或 `running` 时请求停止，并逐秒显示等待状态；
2. 调用 `build_dev_plane.py` 编译 `midcourse_alg` 与完整 `onboard/plane`，运行算法和机载 CTest；
3. 只更新 `config/images.ini` 的 plane 镜像引用，执行 `labctl.py up` 替换 `plane-uav1` 并显示状态。

它不会执行 `labctl.py down`，不会构建 PX4/Gazebo、Zenoh、雷达桥接、控制 API 或 Web 镜像。
需要固定构建标识时使用唯一的 `dev-*` tag：

```bash
python3 scripts/reintegrate_plane.py --tag dev-guidance-001 --jobs 2
```

只检查构建输入和流程，不修改镜像或容器：

```bash
python3 scripts/reintegrate_plane.py --tag dev-guidance-001 --jobs 2 --dry-run
```

## 验收与日志

重集成后执行只读验收：

```bash
python3 scripts/runtime_regression.py
```

需要实际启动一次中制导流程：

```bash
python3 scripts/runtime_regression.py --start-midcourse --timeout 180
```

机载程序与算法标准输出统一保存在：

```text
runtime/logs/plane-uav1/plane.console.log
```

实时查看：

```bash
tail -F runtime/logs/plane-uav1/plane.console.log
```

控制编排日志可执行：

```bash
docker logs -f midcourse-lab-control-api-1
```

验收报告保存在 `runtime/results/`。不要手工编辑 `runtime/` 中由 `labctl.py render` 生成的配置。

## 日常启停

```bash
python3 scripts/labctl.py up
python3 scripts/labctl.py status
python3 scripts/labctl.py down
```

`down` 会停止并移除本项目容器，但不会删除源码、Git 提交、运行镜像、日志或验收报告。
