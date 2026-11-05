#!/usr/bin/env python3
"""Zero-command RL must remain in RL, with measured feet and body drift bounded."""
import argparse
import csv
import json
import math
import statistics
import subprocess
from pathlib import Path

def measure(table):
    with table.open() as f:
        rows=[{k:v if k in ('lie_phase','state','protection_reason','input_source','input_gate','stop_reason','velocity_phase_x','velocity_phase_y','velocity_phase_yaw','velocity_mode','velocity_fallback_x','velocity_fallback_y','velocity_fallback_yaw') else float(v) for k,v in r.items()}
              for r in csv.DictReader(f) if float(r['time'])>=10]
    assert rows and all(r['state']=='RL' for r in rows), 'Zero command must not silently replace RL with Stand'
    assert rows[-1]['inferences']-rows[0]['inferences']>=2749, 'Policy history/inference stopped'
    first,last=rows[0],rows[-1]
    slip=[r[leg+'_contact_slip'] for r in rows for leg in ('FL','FR','RL','RR') if r[leg+'_contact']>0]
    result=dict(base_displacement_m=math.hypot(last['base_x']-first['base_x'],last['base_y']-first['base_y']),
                yaw_change_deg=abs(math.remainder(last['base_yaw']-first['base_yaw'],2*math.pi))*180/math.pi,
                max_foot_xy_extent_m=max(math.hypot(max(r[leg+'_foot_x'] for r in rows)-min(r[leg+'_foot_x'] for r in rows),
                                                      max(r[leg+'_foot_y'] for r in rows)-min(r[leg+'_foot_y'] for r in rows)) for leg in ('FL','FR','RL','RR')),
                mean_contact_slip_m_s=statistics.mean(slip),p95_contact_slip_m_s=sorted(slip)[int(.95*len(slip))],
                max_tilt_deg=max(r['tilt_deg'] for r in rows),
                four_contacts=all(all(r[leg+'_contact']==1 for leg in ('FL','FR','RL','RR')) for r in rows))
    result['passed']=result['base_displacement_m']<.01 and result['yaw_change_deg']<1 and result['max_foot_xy_extent_m']<.005 and result['p95_contact_slip_m_s']<.001 and result['max_tilt_deg']<10 and result['four_contacts']
    return result

def main():
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    result={}
    for terrain in ('flat','course'):
        table=args.output/f'zero_{terrain}.csv'
        with (args.output/f'zero_{terrain}.log').open('w') as log:
            subprocess.run([str(args.binary),'--terrain',terrain,'--headless','--duration','65','--events','1.1:0,5:1','--output',str(table)],stdout=log,stderr=subprocess.STDOUT,check=True,timeout=120)
        result[terrain]=measure(table)
    (args.output/'zero-drift.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    return 0 if all(r['passed'] for r in result.values()) else 1

if __name__=='__main__':
    raise SystemExit(main())
