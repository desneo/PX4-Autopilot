"""依次执行隔离验收矩阵并固化结果，不并发占用原主场景的进程或端口。"""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent))
from check_workspace import assert_workspace

CASES={
 'd75_1ms':[],
 'd75_4ms':['--step','.004'],
 'd75_no_force':['--no-disturbance'],
 'two_axis':['--model','rocket_two_axis_pod'],
 'd80':['--model','rocket_zhongke_d80'],
 'jielian':['--model','rocket_jielian_a2416a'],
 'dual':['--count','2'],
 'cj_zero':['--source-csv',str(ROOT/'_local/playback_validation/zero_library.csv')],
 'cj_wind':['--source-csv',str(ROOT/'_local/playback_validation/wind_library.csv')],
 'live_zero':['--cj-input',str(ROOT.parent/'g2/wind_current/g2_reference_input.csv')],
 'live_wind':['--cj-input',str(ROOT.parent/'g2/wind_current/g2_wind_input.csv')],
 'live_wind_4ms':['--cj-input',str(ROOT.parent/'g2/wind_current/g2_wind_input.csv'),'--step','.004'],
 'live_dual':['--cj-input',str(ROOT.parent/'g2/wind_current/g2_wind_input.csv'),'--count','2'],
}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix',required=True)
    parser.add_argument('--cases',nargs='+',choices=CASES,default=list(CASES))
    parser.add_argument('--resume',action='store_true',help='只复用已明确完成的独立运行，不覆盖失败证据')
    args=parser.parse_args();assert_workspace()
    if not args.prefix or Path(args.prefix).name!=args.prefix:parser.error('prefix必须为单层名称')
    outcomes={};root=ROOT/'_local/runs'
    for key in args.cases:
        name=args.prefix+'_'+key;run=root/name
        if run.exists():
            status=json.loads((run/'run.json').read_text()).get('status') if (run/'run.json').exists() else None
            if not args.resume or status!='completed':raise RuntimeError('请使用新prefix；此运行不能覆盖：'+str(run))
        else:
            log=ROOT/'_local'/f'{name}_execution.log'
            with log.open('w') as stream:
                subprocess.run(['/usr/bin/python3','-B',str(ROOT/'run_case.py'),'--name',name,*CASES[key]],stdout=stream,stderr=subprocess.STDOUT,check=True)
        subprocess.run([sys.executable,'-B',str(ROOT/'analyze_case.py'),str(run)],check=True)
        outcomes[key]={'run':str(run),'status':json.loads((run/'analysis.json').read_text())['status']}
        (ROOT/'_local'/f'{args.prefix}_summary.json').write_text(json.dumps(outcomes,ensure_ascii=False,indent=2)+'\n')
        if outcomes[key]['status']!='PASS':raise RuntimeError('验收未通过，见独立报告：'+str(run))
    if 'd75_1ms' in outcomes and 'd75_no_force' in outcomes:
        subprocess.run([sys.executable,'-B',str(ROOT/'analyze_case.py'),outcomes['d75_1ms']['run'],
                        '--compare',outcomes['d75_no_force']['run']],check=True)
        report=json.loads((Path(outcomes['d75_1ms']['run'])/'analysis.json').read_text())
        if report['status']!='PASS':raise RuntimeError('有/无扰动 native积分对照未通过')
    print(json.dumps(outcomes,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
