#!/usr/bin/env python3
"""Physical acceptance uses simulation seconds, never assumed row counts."""
import argparse
import csv
import json
import math
import statistics
import subprocess
from pathlib import Path

JOINTS = [f'{leg}_{part}_joint' for leg in ('FL','FR','RL','RR') for part in ('hip','thigh','calf')]

def run(binary, out, name, args):
    log, table = out / f'{name}.log', out / f'{name}.csv'
    with log.open('w') as stream:
        result = subprocess.run([str(binary), '--headless', '--output', str(table), *args], stdout=stream, stderr=subprocess.STDOUT, timeout=120)
    if result.returncode:
        raise RuntimeError(f'{name} exited {result.returncode}: {log}')
    with table.open() as stream:
        rows = [{k: v if k in ('lie_phase','state','protection_reason','input_source','input_gate','stop_reason','velocity_phase_x','velocity_phase_y','velocity_phase_yaw','velocity_mode','velocity_fallback_x','velocity_fallback_y','velocity_fallback_yaw') else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
    if not rows:
        raise RuntimeError(f'{name}: no physics samples')
    finite = all(math.isfinite(v) for r in rows for v in r.values() if isinstance(v,float))
    torque = max(abs(r[j+'_tau']) for r in rows for j in JOINTS)
    envelope_ok = all(abs(r[j+'_tau']) <= r[j+'_torque_cap']+1e-6 for r in rows for j in JOINTS)
    return rows, dict(finite=finite, max_torque_nm=torque, torque_limit_ok=torque<=36+1e-6,
                      torque_envelope_ok=envelope_ok,
                      speed_guard_clips=max(r['speed_clips'] for r in rows),
                      max_tilt_deg=max(r['tilt_deg'] for r in rows),
                      max_limit_violation_rad=max(r['limit_violation'] for r in rows))

def last_second(rows):
    if not rows or rows[-1]['time']-rows[0]['time']<.995:
        raise RuntimeError('Insufficient steady-state window')
    return [r for r in rows if r['time']>rows[-1]['time']-1+1e-8]

def main():
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    report={}
    rows, check=run(args.binary,args.output,'standlie',['--auto-cycle','--cycles','3'])
    cycles=[]
    for cycle in range(3):
        sample=[r for r in rows if int(r['cycle'])==cycle]
        stand=last_second([r for r in sample if r['state']=='Stand'])
        rest=last_second([r for r in sample if r['state']=='Passive'])
        item=dict(cycle=cycle+1,
                  four_feet=all(all(r[f'{leg}_contact']==1 for leg in ('FL','FR','RL','RR')) for r in stand),
                  tilt_deg=max(r['tilt_deg'] for r in stand),
                  joint_error_rad=max(abs(r[j+'_q']-r[j+'_target']) for r in stand for j in JOINTS),
                  joint_speed_rad_s=max(abs(r[j+'_dq']) for r in stand for j in JOINTS),
                  rest_supported=all(r['support_force']>.1 for r in rest),
                  rest_speed_m_s=max(r['base_speed'] for r in rest))
        item['pass']=item['four_feet'] and item['tilt_deg']<10 and item['joint_error_rad']<.15 and item['joint_speed_rad_s']<.5 and item['rest_supported'] and item['rest_speed_m_s']<.05
        cycles.append(item)
    check.update(cycles=cycles,passed=check['finite'] and check['torque_limit_ok'] and check['torque_envelope_ok'] and all(c['pass'] for c in cycles))
    report['standlie']=check
    rows,check=run(args.binary,args.output,'zero_command',['--events','1.1:0,5:1,66:9','--duration','75'])
    rl=[r for r in rows if r['state']=='RL']
    check.update(rl_seconds=rl[-1]['time']-rl[0]['time'] if rl else 0,
                 rl_max_tilt_deg=max((r['tilt_deg'] for r in rl),default=180),
                 ended_passive=rows[-1]['state']=='Passive')
    check['passed']=check['finite'] and check['torque_limit_ok'] and check['torque_envelope_ok'] and check['rl_seconds']>=60 and check['rl_max_tilt_deg']<45 and check['ended_passive']
    report['zero_command']=check
    events=[(1.1,'0'),(5,'1')]
    segments=[]
    for index,(key,axis,sign) in enumerate([('w','vx',1),('s','vx',-1),('a','vy',1),('d','vy',-1),('q','wz',1),('e','wz',-1)]):
        begin=7+index*12;events.extend([(begin,key),(begin+10,' ')])
        segments.append((begin,axis,sign))
    events.extend([(80,'9'),(86,'0'),(93,'9')])
    rows,check=run(args.binary,args.output,'motion',['--events',','.join(f'{t}:{key}' for t,key in events),'--duration','100'])
    tracking=[]
    for begin,axis,sign in segments:
        steady=[r for r in rows if begin+6<=r['time']<begin+9 and r['state']=='RL']
        measured=statistics.mean(r['body_'+axis] for r in steady) if steady else 0
        tracking.append(dict(axis=axis,command=sign*.1,mean_measured=measured,passed=bool(steady) and measured*sign>.02 and abs(measured-sign*.1)<.2))
    rl=[r for r in rows if r['state']=='RL']
    post_stand=last_second([r for r in rows if 86<r['time']<93 and r['state']=='Stand'])
    post_stand_ok=all(all(r[f'{leg}_contact']==1 for leg in ('FL','FR','RL','RR')) and r['tilt_deg']<10
                      and all(abs(r[j+'_q']-r[j+'_target'])<.15 and abs(r[j+'_dq'])<.5 for j in JOINTS) for r in post_stand)
    check.update(tracking=tracking,rl_max_tilt_deg=max((r['tilt_deg'] for r in rl),default=180),ended_passive=rows[-1]['state']=='Passive')
    check['post_policy_stand_passed']=post_stand_ok
    check['passed']=check['finite'] and check['torque_limit_ok'] and check['torque_envelope_ok'] and check['rl_max_tilt_deg']<45 and check['ended_passive'] and post_stand_ok and all(t['passed'] for t in tracking)
    report['motion']=check
    report['passed']=all(v['passed'] for v in report.values())
    (args.output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return 0 if report['passed'] else 1

if __name__=='__main__':
    raise SystemExit(main())
