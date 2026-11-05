#!/usr/bin/env python3
"""Native RL/stand input, cancellation and Select priority; software backend only."""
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
  for phase in ['descending','unloading','select-blocks-A']:
   name=mode+'-'+phase;table=a.output/(name+'.csv');log=a.output/(name+'.log')
   r,w=os.pipe2(os.O_NONBLOCK|os.O_CLOEXEC)
   env=dict(os.environ,D2_SELECT_STOP_FD=str(r),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
   events='1.1:0,5:1,8:9' if mode=='rl' else '1.1:0,6:9'
   cmd=[str(getattr(a,mode)),'--simulate','--config',str(fixture),'--motion-config',str(a.motion_config or config/'d2_lie_bidir.yaml'),
        '--mapping-config',str(config/'d2_mapping.yaml'),'--events',events,'--duration-s','22','--output',str(table)]
   if mode=='rl':cmd+=['--policy-bundle',str(a.policy_bundle or a.source/'policy/d2_active')]
   sent=False;selected=False;finished=False;sent_at=0;began=time.monotonic()
   with log.open('w') as stream:
    child=subprocess.Popen(cmd,env=env,pass_fds=(r,),stdin=subprocess.PIPE,stdout=stream,stderr=stream)
    os.close(r)
    try:
     while child.poll() is None and time.monotonic()-began<27:
      text=log.read_text()
      trigger='Adaptive lie: unloading' if phase=='unloading' else 'Adaptive lie: approaching'
      if not sent and trigger in text:
       if phase=='select-blocks-A' and not selected:os.write(w,b'L');selected=True
       # Wait for the supervisor latch to be consumed before A.
       if phase!='select-blocks-A' or 'Select exit: motion inputs blocked' in text:
        child.stdin.write(b'0\n');child.stdin.flush();sent=True;sent_at=time.monotonic()
      if sent and phase!='select-blocks-A' and ('Stand reversal: completed' in text or
         ('Getting down cancelled: manual stand reversal' in text and 'Adaptive stand: completed' in text.split('Getting down cancelled: manual stand reversal')[-1])) and time.monotonic()-sent_at>.2:
       finished=True;child.send_signal(signal.SIGINT);break
      time.sleep(.01)
     child.wait(timeout=5)
    finally:
     os.close(w)
     if child.poll() is None:child.kill();child.wait()
     child.stdin.close()
   text=log.read_text();rows=list(csv.DictReader(table.open()))
   assert sent and child.returncode==0,name+': '+text[-3000:]
   first=0
   if phase=='select-blocks-A':
    assert selected and 'manual stand reversal' not in text and 'Select lie-down completed:' in text,name
   else:
    assert finished and 'Getting down cancelled: manual stand reversal' in text,name
    entry=next(i for i in range(1,len(rows)) if rows[i-1]['state']=='GetDown' and rows[i]['state']=='GetUp')
    for joint in ['FL','FR','RL','RR']:
     for axis in ['hip','thigh','calf']:
      prefix=joint+'_'+axis+'_joint'
      for suffix in (['_sent_target','_sent_dq','_sent_kp','_sent_kd'] if mode=='rl' else ['_sent_q','_sent_dq','_sent_kp','_sent_kd']):
       first=max(first,abs(float(rows[entry][prefix+suffix])-float(rows[entry-1][prefix+suffix])))
    assert first<1e-8,(name,first)
   result=dict(case=name,passed=True,first_difference=first,exit_code=child.returncode,hardware_opened=False)
   results.append(result);print(json.dumps(result),flush=True);(a.output/'results.json').write_text(json.dumps(results,indent=2))
if __name__=='__main__':main()
