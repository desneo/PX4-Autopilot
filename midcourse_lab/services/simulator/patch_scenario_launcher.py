#!/usr/bin/env python3
"""为固定的场景 02 快照添加中制导运行入口与视频禁用覆盖。"""

from __future__ import annotations

from pathlib import Path


SCENARIO = Path("/opt/PX4-Autopilot/scenarios/02_rocket_two_axis_pod/start.sh")
GIMBAL_BRIDGE = Path(
    "/opt/px4-gazebo-assets/models/gimbals/two_axis_pod/controller/service/gimbal_bridge.py"
)


def replace_once(source: str, old: str, new: str, description: str) -> str:
    count = source.count(old)
    if count != 1:
        raise RuntimeError(f"场景启动器与已锁定快照不匹配，无法应用 {description}: 匹配数={count}")
    return source.replace(old, new, 1)


def patch_midcourse_video_launcher(source: str) -> str:
    """让镜像内场景保留吊舱 UDP 网关，但不启动视频输出。"""
    source = replace_once(
        source,
        'rtsp_url="rtsp://${ADVERTISE_HOST}:${RTSP_PORT}/two_axis_pod_${aircraft_id}"',
        'rtsp_url="disabled"',
        "中制导 RTSP 接口说明",
    )
    source = replace_once(
        source,
        '''\t\t\t--world "$WORLD" --gimbal-model "$entity"
\t\t\t--topic-prefix "$topic_prefix" --image-topic "$topic_prefix/image"
\t\t\t--udp-port "$udp_port" --rtsp-port "$RTSP_PORT"
\t\t\t--mount /two_axis_pod --aircraft-id "$aircraft_id" --encoder "$ENCODER")''',
        '''\t\t\t--world "$WORLD" --gimbal-model "$entity"
\t\t\t--topic-prefix "$topic_prefix" --image-topic "$topic_prefix/image"
\t\t\t--udp-port "$udp_port" --rtsp-port "$RTSP_PORT"
\t\t\t--mount /two_axis_pod --aircraft-id "$aircraft_id" --encoder "$ENCODER"
\t\t\t--disable-video)''',
        "中制导吊舱视频禁用参数",
    )
    source = replace_once(
        source,
        '''\tif [[ $BRIDGE_KIND == two_axis ]]; then
\t\techo "  吊仓视频：      ${rtsp_url}"
\t\tprintf '  地面站 command: '
\t\tprintf '%q ' bash \\
\t\t\t"$ASSETS_ROOT/models/gimbals/two_axis_pod/ground_station/run.sh" \\
\t\t\t--no-manage-bridge \\
\t\t\t--udp-host "$ADVERTISE_HOST" --udp-port "$udp_port" \\
\t\t\t--aircraft-id "$aircraft_id" --rtsp-port "$RTSP_PORT" \\
\t\t\t--mount /two_axis_pod --decoder nvdec --window-title "Aircraft${aircraft_id}Gimbal"
\telse''',
        '''\tif [[ $BRIDGE_KIND == two_axis ]]; then
\t\techo "  吊仓视频：      中制导运行模式已禁用"
\telse''',
        "中制导吊舱视频说明",
    )
    source = replace_once(
        source,
        '''\tif [[ $BRIDGE_KIND == two_axis ]]; then
\t\twait_for_log "bridge_${aircraft_id}" '遥测/指令服务' 30 || exit 1
\t\twait_for_log "bridge_${aircraft_id}" 'RTSP 服务已启动' 60 || exit 1
\t\tprintf '%s\\t%s\\t%s\\t%s\\t%s\\t%s\\n' "$aircraft_id" "$entity" "$mavsdk_port" "$udp_port" \\
\t\t\t"$dyt_udp_port" "$rtsp_url" \\
\t\t\t>> "$RUNTIME_DIR/interfaces.tsv"''',
        '''\tif [[ $BRIDGE_KIND == two_axis ]]; then
\t\twait_for_log "bridge_${aircraft_id}" '遥测/指令服务' 30 || exit 1
\t\twait_for_log "bridge_${aircraft_id}" '中制导运行模式已禁用视频输出' 30 || exit 1
\t\tprintf '%s\\t%s\\t%s\\t%s\\t%s\\t%s\\n' "$aircraft_id" "$entity" "$mavsdk_port" "$udp_port" \\
\t\t\t"$dyt_udp_port" "$rtsp_url" \\
\t\t\t>> "$RUNTIME_DIR/interfaces.tsv"''',
        "中制导视频禁用就绪检查",
    )
    return source


def patch_midcourse_gimbal_bridge(source: str) -> str:
    """向镜像内资产快照加入仅供中制导场景使用的无视频模式。"""
    source = replace_once(
        source,
        '''        self.source.node.subscribe(Image, img_topic, self._on_image)
        print(f"[bridge] 订阅图像 {img_topic}")''',
        '''        if args.disable_video:
            print("[video] 中制导运行模式已禁用视频输出；未启动相机订阅、NVENC、RTP 或 RTSP", flush=True)
        else:
            self.source.node.subscribe(Image, img_topic, self._on_image)
            print(f"[bridge] 订阅图像 {img_topic}")''',
        "中制导相机订阅禁用",
    )
    source = replace_once(
        source,
        '''        out["video_rtsp_path"] = self.args.mount
        out["frame_table"] = [[int(s), round(t0, 6)] for (s, t0) in table]
        out["video"] = {
            "pushed": self.video.frames_pushed if self.video else 0,''',
        '''        out["video_rtsp_path"] = None if self.args.disable_video else self.args.mount
        out["frame_table"] = [[int(s), round(t0, 6)] for (s, t0) in table]
        out["video"] = {
            "enabled": not self.args.disable_video,
            "pushed": self.video.frames_pushed if self.video else 0,''',
        "中制导视频遥测状态",
    )
    source = replace_once(
        source,
        '''            "video_rtsp_path": self.args.mount,
            "aircraft_id": getattr(self.args, "aircraft_id", 1),
            "capabilities": ["vision_mode", "server_video_overlay", "auto_lock", "frame_exact_track"],''',
        '''            "video_rtsp_path": None if self.args.disable_video else self.args.mount,
            "aircraft_id": getattr(self.args, "aircraft_id", 1),
            "capabilities": ([] if self.args.disable_video else [
                "vision_mode", "server_video_overlay", "auto_lock", "frame_exact_track"]),''',
        "中制导视频能力声明",
    )
    source = replace_once(
        source,
        '''    parser.add_argument("--encoder", choices=["nvenc"], default="nvenc",
                        help="视频编码器：仅支持 NVIDIA NVENC；不可用时拒绝启动")
    parser.add_argument("--vision-config", type=Path, default=DEFAULT_VISION_CONFIG,''',
        '''    parser.add_argument("--encoder", choices=["nvenc"], default="nvenc",
                        help="视频编码器：仅支持 NVIDIA NVENC；不可用时拒绝启动")
    parser.add_argument("--disable-video", action="store_true",
                        help="仅保留云台 UDP 指令和遥测，不启动相机订阅、NVENC、RTP 或 RTSP")
    parser.add_argument("--vision-config", type=Path, default=DEFAULT_VISION_CONFIG,''',
        "中制导无视频参数",
    )
    source = replace_once(
        source,
        '''    bridge = GimbalBridge(args)
    threading.Thread(target=bridge.video_thread, daemon=True).start()
    threading.Thread(target=bridge.telemetry_thread, daemon=True).start()''',
        '''    bridge = GimbalBridge(args)
    if not args.disable_video:
        threading.Thread(target=bridge.video_thread, daemon=True).start()
    threading.Thread(target=bridge.telemetry_thread, daemon=True).start()''',
        "中制导视频线程禁用",
    )
    return source


def main() -> int:
    source = SCENARIO.read_text(encoding="utf-8")
    source = replace_once(source, "GUI=0\nENCODER=nvenc", "GUI=0\nTARGET_CONTROL=0\nENCODER=nvenc", "TARGET_CONTROL 默认值")
    source = replace_once(source, "      --gui               启动 Gazebo GUI\n", "      --gui               启动 Gazebo GUI\n      --target-control    启动靶机与雷达控制服务，不启动 Gazebo GUI\n", "帮助文本")
    source = replace_once(source, "\t\t--gui)\n\t\t\tGUI=1\n\t\t\tshift\n\t\t\t;;\n", "\t\t--gui)\n\t\t\tGUI=1\n\t\t\tshift\n\t\t\t;;\n\t\t--target-control)\n\t\t\tTARGET_CONTROL=1\n\t\t\tshift\n\t\t\t;;\n", "参数解析")
    source = replace_once(source, "echo \"增量构建 02 场景碰撞监控与靶机插件。\"\nif ((GUI)); then", "echo \"增量构建 02 场景碰撞监控与靶机插件。\"\nif ((GUI || TARGET_CONTROL)); then", "靶机插件构建")
    source = replace_once(source, "((GUI)) && prepare_world_command+=(--target-control)", "((GUI || TARGET_CONTROL)) && prepare_world_command+=(--target-control)", "world 靶机插件")
    source = replace_once(source, "if ((GUI)); then\n\ttarget_manager_command=", "if ((GUI || TARGET_CONTROL)); then\n\ttarget_manager_command=", "靶机和雷达服务")
    source = replace_once(source, "\n\tprintf 'Gazebo GUI command: '", "\nfi\n\nif ((GUI)); then\n\tprintf 'Gazebo GUI command: '", "GUI 与控制服务拆分")
    source = replace_once(source, "if ((GUI)); then\n\techo \"雷达/靶机控制：", "if ((GUI || TARGET_CONTROL)); then\n\techo \"雷达/靶机控制：", "就绪信息")

    asset_start = source.index("ASSETS_ROOT=$(realpath -m -- \"$ASSETS_ROOT\")")
    asset_end = source.index("WORLD_SOURCE=", asset_start)
    snapshot_check = """ASSETS_ROOT=$(realpath -m -- \"$ASSETS_ROOT\")
if [[ ! -d $ASSETS_ROOT ]]; then
\techo \"ERROR: 未找到已锁定的资产快照：${ASSETS_ROOT}\" >&2
\texit 1
fi
ASSETS_REV=release-snapshot
echo \"资产仓版本：${ASSETS_REV}\"

"""
    source = source[:asset_start] + snapshot_check + source[asset_end:]
    source = patch_midcourse_video_launcher(source)
    SCENARIO.write_text(source, encoding="utf-8")
    bridge = GIMBAL_BRIDGE.read_text(encoding="utf-8")
    GIMBAL_BRIDGE.write_text(patch_midcourse_gimbal_bridge(bridge), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
