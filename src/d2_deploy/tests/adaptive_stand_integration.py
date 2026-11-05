#!/usr/bin/env python3
"""Native executable coverage of adaptive standing; software backend only."""
import argparse,csv,json,os,signal,subprocess,time
from pathlib import Path
import yaml

def main():
 p=argparse.ArgumentParser(description=__doc__)
 for key in ['source','rl','stand','output']:p.add_argument('--'+key,type=Path,required=True)
 p.add_argument('--motion-config',type=Path)
 p.add_argument('--policy-bundle',type=Path)
 a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True);config=a.source/'src/d2_deploy/config';results=[]
 for mode in ['rl','stand']:
  profile=yaml.safe_load((config/('rl31500_simulation.yaml' if mode=='rl' else 'stand_simulation.yaml')).read_text())
  profile.update(simulation=True,commissioned=True,require_model_qualification=False)
  profile['input']['require_joystick']=False;profile.setdefault('battery_protection',{})['enabled']=False
  profile['policy_contract']=str((config/profile['policy_contract']).resolve())
  fixture=a.output/(mode+'-software.yaml');fixture.write_text(yaml.safe_dump(profile))
  for kind in ['normal','prepare-B','repeat','select-prepare']+(['return'] if mode=='rl' else []):
   name=mode+'-'+kind;table=a.output/(name+'.csv');log=a.output/(name+'.log');r,w=os.pipe2(os.O_NONBLOCK|os.O_CLOEXEC)
   env=dict(os.environ,D2_SELECT_STOP_FD=str(r),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
   prep_test=kind in ['prepare-B','select-prepare']
   cmd=[str(getattr(a,mode)),'--simulate','--config',str(fixture),'--motion-config',str(a.motion_config or config/'d2_stand_ruckig.yaml'),
        '--mapping-config',str(config/'d2_mapping.yaml'),'--events','1.1:0,5:9' if prep_test else '1.1:0','--duration-s','20','--output',str(table)]
   if mode=='rl':cmd+=['--policy-bundle',str(a.policy_bundle or a.source/'policy/d2_active')]
   sent=False;finished=False;policy=False;returning=False;prep_requested=False;stage_at=0;began=time.monotonic()
   with log.open('w') as stream:
    child=subprocess.Popen(cmd,env=env,pass_fds=(r,),stdin=subprocess.PIPE,stdout=stream,stderr=stream);os.close(r)
    try:
     while child.poll() is None and time.monotonic()-began<25:
      text=log.read_text()
      if prep_test and not prep_requested and 'Adaptive lie: completed' in text:
       child.stdin.write(b'0\n');child.stdin.flush();prep_requested=True
      if not sent:
       if prep_test and prep_requested and 'Adaptive stand: preparing' in text:
        if kind=='select-prepare':os.write(w,b'L')
        else:child.stdin.write(b'9\n');child.stdin.flush()
        sent=True
       elif kind=='repeat' and 'Adaptive stand: rising' in text:child.stdin.write(b'0\n0\n0\n');child.stdin.flush();sent=True
       elif kind=='return' and 'Getting up completed' in text:child.stdin.write(b'1\n');child.stdin.flush();sent=policy=True
       elif kind=='normal':sent=True
      if policy and not returning and '[FSM] Switch from Blend to RL' in text:
       if not stage_at:stage_at=time.monotonic()
       if time.monotonic()-stage_at>.5:child.stdin.write(b'0\n');child.stdin.flush();returning=True
      if kind=='select-prepare' and sent and 'Select exit: motion inputs blocked' in text and not returning:
       child.stdin.write(b'0\n');child.stdin.flush();returning=True
      done=(text.count('Adaptive lie: completed')>=2 if kind=='prepare-B' else
            'Getting up completed' in text if kind in ['normal','repeat'] else
            'Adaptive stand: returning' in text and text.count('Adaptive stand: completed')>=2 if kind=='return' else False)
      if done:finished=True;child.send_signal(signal.SIGINT);break
      time.sleep(.01)
     child.wait(timeout=5)
    finally:
     os.close(w)
     if child.poll() is None:child.kill();child.wait()
     child.stdin.close()
   text=log.read_text();rows=list(csv.DictReader(table.open()));assert sent and child.returncode==0,name+': '+text[-2500:]
   if kind=='select-prepare':assert 'Select lie-down completed:' in text and 'manual stand reversal' not in text,name
   else:assert finished,name+': did not finish'
   first=0;boundaries=0
   for before,after in zip(rows,rows[1:]):
    if before['state']==after['state'] or after['state'] not in ['Prepare','GetUp','ReturnStand','GetDown']:continue
    boundaries+=1
    for joint in ['FL','FR','RL','RR']:
     for axis in ['hip','thigh','calf']:
      prefix=joint+'_'+axis+'_joint'
      for suffix in (['_sent_target','_sent_dq','_sent_kp','_sent_kd'] if mode=='rl' else ['_sent_q','_sent_dq','_sent_kp','_sent_kd']):
       first=max(first,abs(float(after[prefix+suffix])-float(before[prefix+suffix])))
   assert boundaries>0 and first<1e-8,(name,boundaries,first)
   if kind=='repeat':assert text.count('[FSM] Switch from Prepare to GetUp')<=1 and text.count('Adaptive stand: rising')==1,name
   if kind=='return':assert any(r['stand_phase']=='returning' for r in rows),name
   periods=[float(r['motor_period_ns'])/1e6 for r in rows if float(r['motor_period_ns'])>0]
   result=dict(case=name,passed=True,first_difference=first,boundaries=boundaries,exit_code=child.returncode,
       max_plan_us=max(float(r['stand_plan_us']) for r in rows),max_period_ms=max(periods),hardware_opened=False)
   results.append(result);print(json.dumps(result),flush=True);(a.output/'results.json').write_text(json.dumps(results,indent=2))
if __name__=='__main__':main()
