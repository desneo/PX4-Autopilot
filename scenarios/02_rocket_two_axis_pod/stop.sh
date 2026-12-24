#!/usr/bin/env bash
set -euo pipefail

SIMULINK_MODE=false
SIMULINK_ARGV=("$@")

enable_simulink_mode() {
	if [[ $SIMULINK_MODE == true ]]; then
		echo "ERROR: --simulink 只能指定一次" >&2
		exit 2
	fi
	SIMULINK_MODE=true
}

while (($# > 0)); do
	case "$1" in
		--simulink)
			enable_simulink_mode
			shift
			;;
		*)
			echo "ERROR: 用法：stop.sh [--simulink]；指定开关仅停止登记的 CJ 场景，省略时按本场景分区定向停止" >&2
			exit 2
			;;
	esac
done

# CJ定向停止只处理自己的进程登记，不落入下方旧全局停止路径。
if [[ $SIMULINK_MODE == true ]]; then
	SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
	PX4_DIR=$(cd -- "${SCRIPT_DIR}/../.." && pwd)
	exec python3 -B "$PX4_DIR/Tools/simulation/simulink_cj/runtime/stop.py" "${SIMULINK_ARGV[@]}"
fi

RUNTIME_DIR="${TMPDIR:-/tmp}/px4-scenarios/02_rocket_two_axis_pod"
DEFAULT_PARTITION="px4_scenario_02_rocket_two_axis_pod"
PROC_ROOT="${SCENARIO02_PROC_ROOT:-/proc}"
PARTITION="$DEFAULT_PARTITION"
if [[ -f $RUNTIME_DIR/partition ]]; then
	IFS= read -r saved_partition < "$RUNTIME_DIR/partition" || true
	[[ -n $saved_partition ]] && PARTITION=$saved_partition
fi

proc_is_zombie() {
	local pid=$1
	local stat_line=""
	[[ -r "$PROC_ROOT/$pid/stat" ]] || return 1
	IFS= read -r stat_line < "$PROC_ROOT/$pid/stat" 2>/dev/null || return 1
	stat_line=${stat_line##*') '}
	[[ ${stat_line:0:1} == Z ]]
}

is_scenario02_process() {
	local cmdline=$1
	[[ $cmdline =~ (^|[[:space:]])[^[:space:]]*/build/px4_sitl[^/]*/bin/px4([[:space:]]|$) ]] \
		|| [[ $cmdline =~ (^|[[:space:]/])gz[[:space:]]+sim([[:space:]]|$) ]] \
		|| [[ $cmdline == *"gimbal_bridge.py"* ]] \
		|| [[ $cmdline == *"two_axis_pod/controller/service/rtsp_relay.py"* ]] \
		|| [[ $cmdline == *"zhongke-d80/controller/service/rtsp_relay.py"* ]] \
		|| [[ $cmdline =~ aisheng-d(75|65)/gateway/(main|video_worker|rtsp_server)[.]py ]] \
		|| [[ $cmdline =~ hf-2603/gateway/(main|video_worker|rtsp_server)[.]py ]] \
		|| [[ $cmdline == *"gateway.video_worker"* ]] \
		|| [[ $cmdline =~ jielian-A2416A/(gateway/main|video/rtsp_server)[.]py ]] \
		|| [[ $cmdline =~ collision_manager[.]py.*--aircraft-(count|ids) ]] \
		|| [[ $cmdline =~ target_manager[.]py.*--world[[:space:]]+geo_32_217857_119_105878 ]] \
		|| [[ $cmdline =~ radar_manager[.]py.*--world[[:space:]]+geo_32_217857_119_105878 ]]
}

proc_owned_by_run() {
	local pid=$1
	local cmdline=$2
	if [[ $cmdline == *"$RUNTIME_DIR"* ]]; then
		return 0
	fi
	[[ -r "$PROC_ROOT/$pid/environ" ]] || return 1
	local -a env_entries=()
	local entry=""
	mapfile -d '' -t env_entries < "$PROC_ROOT/$pid/environ" 2>/dev/null || return 1
	for entry in "${env_entries[@]}"; do
		if [[ $entry == "GZ_PARTITION=$PARTITION" || $entry == "GIMBAL_RUNDIR=${RUNTIME_DIR}/"* ]]; then
			return 0
		fi
	done
	return 1
}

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
		[[ $pid =~ ^[0-9]+$ ]] || continue
		kill -0 "$pid" 2>/dev/null || continue
		proc_is_zombie "$pid" && continue
		[[ -r "$PROC_ROOT/$pid/cmdline" ]] || continue
		proc_argv=()
		mapfile -d '' -t proc_argv < "$PROC_ROOT/$pid/cmdline" 2>/dev/null || continue
		((${#proc_argv[@]} > 0)) || continue
		proc_cmdline="${proc_argv[*]}"
		proc_owned_by_run "$pid" "$proc_cmdline" && add_pid "$pid"
	done < <(find "$RUNTIME_DIR/pids" -type f -name '*.pid' -print)
fi

# 仅按本场景的 GZ_PARTITION / GIMBAL_RUNDIR / RUNTIME_DIR 和受限服务白名单
# 补齐脱离父进程组的子服务（例如共享 RTSP 中继、video_worker），绝不跨槽位误杀。
for proc_dir in "$PROC_ROOT"/[0-9]*; do
	[[ -d $proc_dir ]] || continue
	pid=${proc_dir##*/}
	[[ $pid =~ ^[0-9]+$ ]] || continue
	((pid == $$ || pid == BASHPID)) && continue
	proc_is_zombie "$pid" && continue
	[[ -r "$proc_dir/cmdline" ]] || continue
	proc_argv=()
	mapfile -d '' -t proc_argv < "$proc_dir/cmdline" 2>/dev/null || continue
	((${#proc_argv[@]} > 0)) || continue
	proc_cmdline="${proc_argv[*]}"
	is_scenario02_process "$proc_cmdline" || continue
	proc_owned_by_run "$pid" "$proc_cmdline" && add_pid "$pid"
done

if ((${#pids[@]} == 0)); then
	echo "当前场景（GZ_PARTITION=${PARTITION}）没有运行中的 PX4 SITL 场景进程。"
	rm -rf -- "$RUNTIME_DIR"
	exit 0
fi

echo "停止当前场景（GZ_PARTITION=${PARTITION}）的 PX4 SITL/Gazebo/吊仓网关/靶机管理进程：${pids[*]}"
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
