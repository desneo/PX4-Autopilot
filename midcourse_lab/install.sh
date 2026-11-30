#!/usr/bin/env bash
# Ubuntu 24.04 x86_64 单机中制导试验台安装器。
set -euo pipefail

SOURCE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
PREFIX="/opt/midcourse-lab"
MODE="online"
START_AFTER_INSTALL=1
CONFIG_SOURCE=""

usage() {
    cat <<'EOF'
用法: sudo ./install.sh [选项]

选项:
  --prefix <目录>       安装目录，默认 /opt/midcourse-lab
  --config <文件>       使用指定的 lab.toml 配置
  --offline             禁止访问软件源；要求发布包提供 Docker DEB 与 OCI 镜像
  --no-start            仅安装与生成配置，不启动服务
  -h, --help            显示本帮助
EOF
}

fail() {
    echo "错误: $*" >&2
    exit 1
}

while (($#)); do
    case "$1" in
        --prefix)
            (($# >= 2)) || fail "--prefix 缺少目录"
            PREFIX="$2"
            shift 2
            ;;
        --config)
            (($# >= 2)) || fail "--config 缺少文件"
            CONFIG_SOURCE="$2"
            shift 2
            ;;
        --offline)
            MODE="offline"
            shift
            ;;
        --no-start)
            START_AFTER_INSTALL=0
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *) fail "未知选项: $1" ;;
    esac
done

[[ "$(id -u)" -eq 0 ]] || fail "请使用 sudo 运行安装器"
OPERATOR_USER="${SUDO_USER:-root}"
id "$OPERATOR_USER" >/dev/null 2>&1 || fail "无法识别部署操作用户: $OPERATOR_USER"
OPERATOR_GROUP="$(id -gn "$OPERATOR_USER")"

run_as_operator() {
    if [[ "$OPERATOR_USER" == "root" ]]; then
        "$@"
    else
        runuser -u "$OPERATOR_USER" -- "$@"
    fi
}

[[ "$(uname -m)" == "x86_64" ]] || fail "当前发布包仅支持 x86_64"
[[ -r /etc/os-release ]] || fail "无法识别操作系统"
# shellcheck disable=SC1091
source /etc/os-release
[[ "${ID:-}" == "ubuntu" && "${VERSION_ID:-}" == "24.04" ]] || fail "当前发布包仅支持 Ubuntu 24.04"

if [[ -n "$CONFIG_SOURCE" ]]; then
    [[ -f "$CONFIG_SOURCE" ]] || fail "配置文件不存在: $CONFIG_SOURCE"
    CONFIG_SOURCE="$(readlink -f -- "$CONFIG_SOURCE")"
fi

install_docker_online() {
    export DEBIAN_FRONTEND=noninteractive
    apt-get update
    if ! apt-get install -y docker.io docker-compose-v2; then
        apt-get install -y docker.io docker-compose-plugin
    fi
}

install_docker_offline() {
    local packages_dir="$SOURCE_DIR/debs"
    local apt_isolation
    compgen -G "$packages_dir/*.deb" >/dev/null || fail "离线包缺少 debs/*.deb，且系统未安装 Docker"
    [[ -s "$packages_dir/Packages" ]] || fail "离线包缺少 debs/Packages 本地仓库索引"
    apt_isolation="$(mktemp -d)"
    install -d -m 0755 "$apt_isolation/sources.list.d"
    install -d -m 0755 "$apt_isolation/lists/partial"
    printf 'deb [trusted=yes] file:%s ./\n' "$packages_dir" >"$apt_isolation/sources.list"
    export DEBIAN_FRONTEND=noninteractive
    if ! apt-get \
        -o "Dir::Etc::sourcelist=$apt_isolation/sources.list" \
        -o "Dir::Etc::sourceparts=$apt_isolation/sources.list.d" \
        -o "Dir::State::lists=$apt_isolation/lists" \
        -o APT::Get::List-Cleanup=0 \
        update; then
        rm -rf -- "$apt_isolation"
        fail "无法读取 debs/ 本地仓库索引；未访问任何外部软件源"
    fi
    if ! apt-get \
        -o "Dir::Etc::sourcelist=$apt_isolation/sources.list" \
        -o "Dir::Etc::sourceparts=$apt_isolation/sources.list.d" \
        -o "Dir::State::lists=$apt_isolation/lists" \
        -o APT::Get::List-Cleanup=0 \
        install -y --no-install-recommends docker.io docker-compose-v2; then
        rm -rf -- "$apt_isolation"
        fail "离线 Docker 依赖安装失败；本地 debs/ 不完整，未访问任何软件源"
    fi
    rm -rf -- "$apt_isolation"
}

if ! command -v docker >/dev/null 2>&1; then
    echo "安装 Docker 运行时（模式: $MODE）…"
    if [[ "$MODE" == "offline" ]]; then
        install_docker_offline
    else
        install_docker_online
    fi
fi
command -v docker >/dev/null 2>&1 || fail "Docker 安装后仍不可用"
docker compose version >/dev/null 2>&1 || fail "Docker Compose v2 不可用"
systemctl enable --now docker
if [[ "$OPERATOR_USER" != "root" ]]; then
    getent group docker >/dev/null || fail "Docker 安装后未创建 docker 用户组"
    usermod -aG docker "$OPERATOR_USER"
fi

MANIFEST="$SOURCE_DIR/images/manifest.json"
[[ -f "$MANIFEST" ]] || fail "发布包缺少 images/manifest.json；当前目录不是可部署发布包"

echo "校验并导入 OCI 镜像…"
python3 - "$SOURCE_DIR" "$MANIFEST" <<'PY'
import hashlib
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
manifest = json.loads(Path(sys.argv[2]).read_text(encoding="utf-8"))
images = manifest.get("images")
if not isinstance(images, list) or not images:
    raise SystemExit("images/manifest.json 未声明镜像")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


for item in images:
    if (not isinstance(item, dict) or not isinstance(item.get("archive"), str)
            or not isinstance(item.get("sha256"), str) or not isinstance(item.get("reference"), str)):
        raise SystemExit("images/manifest.json 条目不完整")
    archive = root / item["archive"]
    if not archive.is_file():
        raise SystemExit(f"镜像归档不存在: {archive}")
    digest = sha256(archive)
    if digest != item["sha256"]:
        raise SystemExit(f"镜像归档校验失败: {archive.name}")
PY

while IFS=$'\t' read -r archive reference; do
    archive_path="$SOURCE_DIR/$archive"
    case "$archive_path" in
        *.tar) docker load --input "$archive_path" ;;
        *.tar.zst) zstd --decompress --stdout "$archive_path" | docker load ;;
        *) fail "不支持的 OCI 归档格式: $archive" ;;
    esac
    docker image inspect "$reference" >/dev/null 2>&1 \
        || fail "导入镜像后未找到期望引用: $reference"
done < <(python3 - "$MANIFEST" <<'PY'
import json
from pathlib import Path
import sys
for item in json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))["images"]:
    print(f'{item["archive"]}\t{item["reference"]}')
PY
)

previous_config=""
if [[ -f "$PREFIX/config/lab.toml" ]]; then
    previous_config="$(mktemp)"
    cp -a "$PREFIX/config/lab.toml" "$previous_config"
fi
previous_runtime=""
if [[ -d "$PREFIX/runtime" ]]; then
    previous_runtime="$PREFIX/runtime.backup-$(date -u +%Y%m%dT%H%M%SZ)"
    mv "$PREFIX/runtime" "$previous_runtime"
    echo "已保留旧运行记录: $previous_runtime"
fi
install -d -m 0755 "$PREFIX"
cp -a "$SOURCE_DIR/." "$PREFIX/"
install -d -m 0755 "$PREFIX/runtime"
touch "$PREFIX/runtime/.gitkeep"
if [[ -n "$CONFIG_SOURCE" ]]; then
    install -D -m 0644 "$CONFIG_SOURCE" "$PREFIX/config/lab.toml"
elif [[ -n "$previous_config" ]]; then
    install -m 0644 "$previous_config" "$PREFIX/config/lab.toml"
else
    "$PREFIX/scripts/labctl.py" init
fi
rm -f "$previous_config"
chmod 0755 \
    "$PREFIX/install.sh" \
    "$PREFIX/scripts/labctl.py" \
    "$PREFIX/scripts/install_algorithm_artifact.py" \
    "$PREFIX/scripts/runtime_regression.py"
chown -R "$OPERATOR_USER:$OPERATOR_GROUP" "$PREFIX/runtime"
chown "$OPERATOR_USER:$OPERATOR_GROUP" "$PREFIX/config/lab.toml"
ln -sfn "$PREFIX/scripts/labctl.py" /usr/local/bin/midcourse-lab

run_as_operator "$PREFIX/scripts/labctl.py" render
if ((START_AFTER_INSTALL)); then
    run_as_operator "$PREFIX/scripts/labctl.py" up
fi

echo "安装完成。部署操作用户: $OPERATOR_USER；使用 midcourse-lab status 查看状态。"
