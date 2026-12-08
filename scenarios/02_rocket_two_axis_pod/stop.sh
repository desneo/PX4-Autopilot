#!/usr/bin/env bash
set -euo pipefail

SIMULINK_MODE=false
SIMULINK_MODE_SET=0
SIMULINK_ARGV=("$@")

set_simulink_mode() {
	if ((SIMULINK_MODE_SET)); then
		echo "ERROR: --simulink 只能指定一次" >&2
		exit 2
	fi
	case "$1" in
		true|false) SIMULINK_MODE=$1 ;;
		*) echo "ERROR: --simulink 只接受小写 true 或 false" >&2; exit 2 ;;
	esac
	SIMULINK_MODE_SET=1
}

while (($# > 0)); do
	case "$1" in
		--simulink)
			if (($# < 2)) || [[ -z $2 || $2 == --* ]]; then
				echo "ERROR: 参数 --simulink 缺少值" >&2
				exit 2
			fi
			set_simulink_mode "$2"
			shift 2
			;;
		--simulink=*)
			set_simulink_mode "${1#*=}"
			shift
			;;
		*)
			echo "ERROR: 用法：stop.sh [--simulink true|false]；缺省/false全局停止当前 PX4 SITL/Gazebo/吊仓场景进程" >&2
			exit 2
			;;
	esac
done

# 当前尚无正式CJ进程登记，不允许新模式落入下方旧全局停止路径。
if [[ $SIMULINK_MODE == true ]]; then
	SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
	PX4_DIR=$(cd -- "${SCRIPT_DIR}/../.." && pwd)
	exec python3 -B "$PX4_DIR/Tools/simulation/simulink_cj/runtime/stop.py" "${SIMULINK_ARGV[@]}"
fi

RUNTIME_DIR="${TMPDIR:-/tmp}/px4-scenarios/02_rocket_two_axis_pod"

declare -A seen=()
pids=()
add_pid() {
	local pid=$1
	[[ $pid =~ ^[0-9]+$ ]] || return 0
	[[ -n ${seen[$pid]:-} ]] && return 0
	seen[$pid]=1
	pids+=("$pid")
}

if [[ -d $RUNTIME_DIR/pids ]]; then
	while IFS= read -r pid_file; do
		pid=$(<"$pid_file")
		kill -0 "$pid" 2>/dev/null && add_pid "$pid"
	done < <(find "$RUNTIME_DIR/pids" -type f -name '*.pid' -print)
fi

while IFS= read -r pid; do add_pid "$pid"; done < <(
	{
		pgrep -f '[/]build/px4_sitl[^/]*/bin/px4' || true
		pgrep -f '(^|[ /])gz sim([ ]|$)' || true
		pgrep -f '[g]imbal_bridge[.]py' || true
		pgrep -f '[z]hongke-d80/controller/service/rtsp_relay[.]py' || true
		pgrep -f '[a]isheng-d75/gateway/(main|video_worker|rtsp_server)[.]py' || true
		pgrep -f '[j]ielian-A2416A/(gateway/main|video/rtsp_server)[.]py' || true
		pgrep -f '[c]ollision_manager[.]py.*--aircraft-count' || true
		pgrep -f '[t]arget_manager[.]py.*--world geo_32_217857_119_105878' || true
		pgrep -f '[r]adar_manager[.]py.*--world geo_32_217857_119_105878' || true
	} | sort -nu
)

if ((${#pids[@]} == 0)); then
	echo "当前没有 PX4 SITL 场景进程。"
	rm -rf -- "$RUNTIME_DIR"
	exit 0
fi

echo "停止当前 PX4 SITL/Gazebo/吊仓网关/靶机管理进程：${pids[*]}"
for pid in "${pids[@]}"; do
	kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
done

for _ in {1..50}; do
	remaining=0
	for pid in "${pids[@]}"; do
		kill -0 "$pid" 2>/dev/null && remaining=1
	done
	((remaining == 0)) && break
	sleep 0.1
done

for pid in "${pids[@]}"; do
	if kill -0 "$pid" 2>/dev/null; then
		kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
	fi
done

rm -rf -- "$RUNTIME_DIR"
echo "当前 PX4 SITL、Gazebo、吊仓网关、靶机、雷达与碰撞致损服务已停止。共享 RTSP 中继会在无视频路后自动退出。"
