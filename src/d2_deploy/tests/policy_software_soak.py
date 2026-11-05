#!/usr/bin/env python3
"""Explicit ARM qualification through the real entry with its software backend."""
import argparse,csv,json,os,subprocess
from pathlib import Path
import yaml

p=argparse.ArgumentParser(description=__doc__)
for field in ['source','binary','policy-bundle','output']:p.add_argument('--'+field,type=Path,required=True)
p.add_argument('--seconds',type=int,default=600)
a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
config=a.source/'src/d2_deploy/config'
settings=yaml.safe_load((config/'rl31500_simulation.yaml').read_text())
settings.update(simulation=True,commissioned=True,require_model_qualification=False)
settings['input']['require_joystick']=False
settings.setdefault('battery_protection',{})['enabled']=False
settings['policy_contract']=str(config/'d2_policy_contract.yaml')
fixture=a.output/'software.yaml';fixture.write_text(yaml.safe_dump(settings))
csv_path=a.output/'control.csv';log=a.output/'console.log'
command=[str(a.binary),'--simulate','--simulate-rt','--config',str(fixture),'--motion-config',str(config/'d2_motion_v1.yaml'),
         '--mapping-config',str(config/'d2_mapping.yaml'),'--policy-bundle',str(a.policy_bundle),
         '--events',f'1.1:0,5:1,{a.seconds+7}:9','--duration-s',str(a.seconds+16),'--output',str(csv_path)]
with log.open('w') as stream:
    result=subprocess.run(command,stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT,
        env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1'),timeout=a.seconds+35)
latency=[];end_to_end=[];rl_start=None;rl_end=None;last=None;faults=set();states=set();samples=0
with csv_path.open() as stream:
    for row in csv.DictReader(stream):
        states.add(row['state']);samples+=1
        if row['protection_reason']:faults.add(row['protection_reason'])
        if row['state']=='RL':
            rl_start=rl_start if rl_start is not None else float(row['time']);rl_end=float(row['time'])
        key=(row['epoch'],row['sequence'])
        if key!=last and int(row['sequence'])>0:
            latency.append(float(row['inference_ms']));end_to_end.append(float(row['end_to_end_ms']))
        last=key;final_state=row['state']
def stats(values):
    values=sorted(values)
    return {name:values[min(len(values)-1,int(q*(len(values)-1)))] for name,q in [('p50',.5),('p95',.95),('p99',.99),('max',1)]} if values else {}
duration=rl_end-rl_start if rl_start is not None else 0
report=dict(passed=result.returncode==0 and not faults and duration>=a.seconds and final_state=='Passive' and
            bool(latency) and max(latency)<=20 and max(end_to_end)<=20,
            exit_code=result.returncode,rl_seconds=duration,policy_samples=len(latency),control_samples=samples,
            inference_ms=stats(latency),end_to_end_ms=stats(end_to_end),faults=sorted(faults),states=sorted(states),
            hardware_opened=False,command=command)
(a.output/'result.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
raise SystemExit(0 if report['passed'] else 1)
