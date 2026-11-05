#!/usr/bin/env python3
"""A no-slip fix must preserve actual gait response; keep the 0.1 test separate."""
import argparse
import json
import statistics
from pathlib import Path
from acceptance import run

def main():
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    events=[(1.1,'0'),(5,'1')]
    axes=[('w','vx',1),('s','vx',-1),('a','vy',1),('d','vy',-1),('q','wz',1),('e','wz',-1)]
    for i,(key,axis,sign) in enumerate(axes):
        begin=7+12*i
        events.extend((begin+.005*j,key) for j in range(3))
        events.append((begin+10,' '))
    events.append((80,'9'))
    rows,report=run(args.binary,args.output,'walking_03',['--terrain','flat','--duration','90','--events',','.join(f'{t}:{key}' for t,key in events)])
    report['tracking']=[]
    for i,(_,axis,sign) in enumerate(axes):
        begin=7+12*i
        segment=[r for r in rows if begin+6<=r['time']<begin+9 and r['state']=='RL']
        measured=statistics.mean(r['body_'+axis] for r in segment)
        lifted=any(any(r[f'{leg}_contact']==0 for leg in ('FL','FR','RL','RR')) for r in segment)
        report['tracking'].append(dict(axis=axis,command=sign*.3,measured=measured,feet_lifted=lifted,
                                       passed=measured*sign>.15 and abs(measured-sign*.3)<.12 and lifted))
    report['ended_passive']=rows[-1]['state']=='Passive'
    report['passed']=report['finite'] and report['torque_envelope_ok'] and report['speed_guard_clips']==0 and report['max_tilt_deg']<20 and report['ended_passive'] and all(t['passed'] for t in report['tracking'])
    (args.output/'walking_03.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return 0 if report['passed'] else 1

if __name__=='__main__':
    raise SystemExit(main())
