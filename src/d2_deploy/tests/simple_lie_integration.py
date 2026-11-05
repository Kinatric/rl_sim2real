#!/usr/bin/env python3
"""Software backend only: Select, cancellation, fault result and final-output logs.

Use MuJoCo for contact dynamics; this test checks the real stand executable's
pipe, send, shutdown and terminal/CSV paths without opening any hardware.
"""
import argparse,csv,json,os,subprocess,time
from pathlib import Path
import yaml

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,required=True)
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    config=a.source/'src/d2_deploy/config';results=[]
    profile=yaml.safe_load((config/'stand_simulation.yaml').read_text())
    profile.update(simulation=True,commissioned=True,require_model_qualification=False)
    profile['input']['require_joystick']=False;profile.setdefault('battery_protection',{})['enabled']=False
    profile['policy_contract']=str((config/profile['policy_contract']).resolve())
    fixture=a.output/'software.yaml';fixture.write_text(yaml.safe_dump(profile))
    for name in ['select-unloading','select-after-complete','manual-cancel','feedback-fault']:
        table=a.output/(name+'.csv');log=a.output/(name+'.log');report=a.output/(name+'.exit')
        r,w=os.pipe2(os.O_NONBLOCK|os.O_CLOEXEC)
        env=dict(os.environ,D2_SELECT_STOP_FD=str(r),D2_LAUNCH_EXIT_REPORT=str(report),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
        events='1.1:0,8:9'+(',10.6:P' if name=='manual-cancel' else '')
        cmd=[str(a.binary),'--simulate','--config',str(fixture),'--motion-config',str(config/'d2_motion_v1.yaml'),
             '--mapping-config',str(config/'d2_mapping.yaml'),'--events',events,'--duration-s','17','--output',str(table)]
        if name=='feedback-fault':cmd+=['--fault','feedback_damping_persistent']
        selected=False;began=time.monotonic()
        with log.open('w') as stream:
            child=subprocess.Popen(cmd,env=env,pass_fds=(r,),stdin=subprocess.PIPE,stdout=stream,stderr=stream)
            os.close(r)
            try:
                while child.poll() is None and time.monotonic()-began<23:
                    text=log.read_text()
                    trigger='Adaptive lie: unloading' if name=='select-unloading' else ' to Passive'
                    if name.startswith('select-') and not selected and trigger in text:
                        os.write(w,b'L');selected=True
                    time.sleep(.01)
                if child.poll() is None:raise AssertionError(name+': process timeout')
            finally:
                os.close(w)
                if child.poll() is None:child.kill();child.wait()
                child.stdin.close()
        text=log.read_text();rows=list(csv.DictReader(table.open()));detail=report.read_text() if report.exists() else ''
        complete=[row for row in rows if row['lie_result']=='Completed']
        assert not any(row['lie_phase'] in ('settling','support_restore') for row in rows),name
        if name.startswith('select-'):
            assert selected and child.returncode==0 and complete,name+': '+text[-2500:]
            assert text.count('Getting down completed')==1,name
            assert ('select_lie_completed=1' if name=='select-unloading' else 'select_exit_phase=passive_no_lie') in detail,detail
            expected='Completed'
        else:
            expected='Cancelled' if name=='manual-cancel' else 'Aborted'
            assert any(row['lie_result']==expected for row in rows),name+': '+text[-2500:]
            assert not complete and 'Getting down completed' not in text,name+': false completion'
            assert 'Getting down '+expected.lower()+':' in text,name
        result=dict(case=name,passed=True,result=expected,exit_code=child.returncode,hardware_opened=False)
        results.append(result);print(json.dumps(result),flush=True)
        (a.output/'results.json').write_text(json.dumps(results,indent=2))

if __name__=='__main__':main()
