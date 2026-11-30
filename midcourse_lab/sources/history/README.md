# 核心源码历史归档

`sources/algorithm/midcourse_alg`、`sources/common` 和 `sources/onboard` 在本目录中以普通源码快照保存，便于从 `midcourse` 分支直接读取和构建。对应的 Git bundle 保存归档时仍未全部进入远端分支的提交历史：

- `midcourse_alg.bundle`：当前 `main`，提交 `9f6740afe33a1b8ab3115b1905ed6f83925bccee`；
- `common.bundle`：当前 `main`，提交 `b8b9e4e8ac711673c3c299ffc3a8beeaf4babf10`；
- `onboard.bundle`：当前 `midcourse-lab/integration`，提交 `28d025ebbee387bfaec759572aa75b00dc57b236`，同时包含 `main`。

恢复独立仓库时执行：

```bash
git clone midcourse_alg.bundle midcourse_alg
git clone common.bundle common
git clone onboard.bundle onboard
```

bundle 只保存源码提交历史，不包含构建目录、运行日志、镜像或本机配置。
