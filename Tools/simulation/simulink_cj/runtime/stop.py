"""只停止CJ正式入口登记且身份匹配的进程；保留运行及失败日志。"""
from __future__ import annotations
import argparse
import json
import os
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parent
try:
    from .lifecycle import stop_registered
except ImportError:
    from lifecycle import stop_registered


def main(argv=None):
    arguments=list(sys.argv[1:] if argv is None else argv)
    if sum(item=='--simulink' or item.startswith('--simulink=') for item in arguments)>1:
        print('ERROR: --simulink只能指定一次',file=sys.stderr);return 2
    parser=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    parser.add_argument('--simulink',action='store_true',help='仅停止登记的CJ场景，无需指定值')
    args=parser.parse_args(arguments)
    if not args.simulink:
        parser.error('CJ定向停止需要--simulink；原全局停止请使用stop.sh并省略该开关')
    pointer=ROOT/'_local/active.json'
    if not pointer.is_file():
        print('ERROR: 正式停止链路尚未就绪：没有CJ正式进程登记；未停止任何进程。',file=sys.stderr);return 1
    try:
        active=json.loads(pointer.read_text());directory=Path(active['run']).resolve()
        if not directory.is_relative_to((ROOT/'_local').resolve()) or active.get('uid')!=os.getuid():
            raise ValueError('运行目录或所有者无效')
        data=json.loads((directory/'processes.json').read_text())
        if data.get('run_token')!=active.get('run_token'): raise ValueError('运行登记令牌不匹配')
        results=stop_registered(directory)
        print(json.dumps({'run':str(directory),'results':results},ensure_ascii=False,indent=2))
        return 1 if any(item['status'] in ('still_running','failed_to_reap','cleanup_failed') for item in results) else 0
    except Exception as error:
        print(f'ERROR: CJ定向停止失败：{error}；未调用旧全局停止。',file=sys.stderr);return 1


if __name__=='__main__': raise SystemExit(main())
