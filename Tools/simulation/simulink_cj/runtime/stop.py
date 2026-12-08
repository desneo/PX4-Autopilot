"""正式CJ停止入口；尚未建立进程登记，不搜索或停止任何进程。"""
from __future__ import annotations

import sys


def main(argv: list[str] | None = None) -> int:
    print('ERROR: Simulink/CJ 正式停止链路尚未就绪，尚无进程登记机制；未停止任何进程。',
          file=sys.stderr)
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
