#!/usr/bin/env python3
"""中制导场景构建时覆盖的回归测试。"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "services/simulator/patch_scenario_launcher.py"
SPEC = importlib.util.spec_from_file_location("patch_scenario_launcher", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
patcher = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(patcher)


class MidcourseVideoOverlayTest(unittest.TestCase):
    def test_launcher_disables_only_two_axis_video_endpoint(self) -> None:
        source = '''rtsp_url="rtsp://${ADVERTISE_HOST}:${RTSP_PORT}/two_axis_pod_${aircraft_id}"
\t\t\t--world "$WORLD" --gimbal-model "$entity"
\t\t\t--topic-prefix "$topic_prefix" --image-topic "$topic_prefix/image"
\t\t\t--udp-port "$udp_port" --rtsp-port "$RTSP_PORT"
\t\t\t--mount /two_axis_pod --aircraft-id "$aircraft_id" --encoder "$ENCODER")
\tif [[ $BRIDGE_KIND == two_axis ]]; then
\t\techo "  吊仓视频：      ${rtsp_url}"
\t\tprintf '  地面站 command: '
\t\tprintf '%q ' bash \\
\t\t\t"$ASSETS_ROOT/models/gimbals/two_axis_pod/ground_station/run.sh" \\
\t\t\t--no-manage-bridge \\
\t\t\t--udp-host "$ADVERTISE_HOST" --udp-port "$udp_port" \\
\t\t\t--aircraft-id "$aircraft_id" --rtsp-port "$RTSP_PORT" \\
\t\t\t--mount /two_axis_pod --decoder nvdec --window-title "Aircraft${aircraft_id}Gimbal"
\telse
\tif [[ $BRIDGE_KIND == two_axis ]]; then
\t\twait_for_log "bridge_${aircraft_id}" '遥测/指令服务' 30 || exit 1
\t\twait_for_log "bridge_${aircraft_id}" 'RTSP 服务已启动' 60 || exit 1
\t\tprintf '%s\\t%s\\t%s\\t%s\\t%s\\t%s\\n' "$aircraft_id" "$entity" "$mavsdk_port" "$udp_port" \\
\t\t\t"$dyt_udp_port" "$rtsp_url" \\
\t\t\t>> "$RUNTIME_DIR/interfaces.tsv"'''

        patched = patcher.patch_midcourse_video_launcher(source)

        self.assertIn('rtsp_url="disabled"', patched)
        self.assertIn("--disable-video)", patched)
        self.assertIn("中制导运行模式已禁用", patched)
        self.assertIn("中制导运行模式已禁用视频输出", patched)
        self.assertNotIn("ground_station/run.sh", patched)

    def test_bridge_keeps_udp_but_removes_video_work(self) -> None:
        source = '''        self.source.node.subscribe(Image, img_topic, self._on_image)
        print(f"[bridge] 订阅图像 {img_topic}")
        out["video_rtsp_path"] = self.args.mount
        out["frame_table"] = [[int(s), round(t0, 6)] for (s, t0) in table]
        out["video"] = {
            "pushed": self.video.frames_pushed if self.video else 0,
            "video_rtsp_path": self.args.mount,
            "aircraft_id": getattr(self.args, "aircraft_id", 1),
            "capabilities": ["vision_mode", "server_video_overlay", "auto_lock", "frame_exact_track"],
    parser.add_argument("--encoder", choices=["nvenc"], default="nvenc",
                        help="视频编码器：仅支持 NVIDIA NVENC；不可用时拒绝启动")
    parser.add_argument("--vision-config", type=Path, default=DEFAULT_VISION_CONFIG,
    bridge = GimbalBridge(args)
    threading.Thread(target=bridge.video_thread, daemon=True).start()
    threading.Thread(target=bridge.telemetry_thread, daemon=True).start()'''

        patched = patcher.patch_midcourse_gimbal_bridge(source)

        self.assertIn("if args.disable_video:", patched)
        self.assertIn("--disable-video", patched)
        self.assertIn("if not args.disable_video:", patched)
        self.assertIn('"enabled": not self.args.disable_video', patched)
        self.assertIn('"capabilities": ([] if self.args.disable_video else [', patched)


if __name__ == "__main__":
    unittest.main()
