"""正式CJ启动入口；链路未就绪时明确拒绝，不执行任何启动或回退。"""
from __future__ import annotations

import sys


def main(argv: list[str] | None = None) -> int:
    # 参数已由正式场景入口校验。本入口不导入CJ、Gazebo或模型依赖。
    print('ERROR: Simulink/CJ 正式链路尚未就绪；未启动场景，未切换到旧动力学。',
          file=sys.stderr)
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
