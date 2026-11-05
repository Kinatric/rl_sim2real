#!/usr/bin/env python3
"""Both adapters through the current Xbox reader and native software controller."""
import argparse,csv,json,os,signal,struct,subprocess,time
from pathlib import Path
import yaml

def event(kind,index,value,initial=False):return struct.pack('<IhBB',0,value,kind|(0x80 if initial else 0),index)
def button(i,v):return event(1,i,v)
def axis(i,v):return event(2,i,v)
def tap(i):return button(i,1)+button(i,0)
def chord():return button(5,1)+axis(7,-32767)+axis(7,0)+button(5,0)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ['source','bin-dir','policy-bundle','output']:parser.add_argument('--'+key,type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True);results=[]
    config=args.source/'src/d2_deploy/config'
    settings=yaml.safe_load((config/'rl31500_simulation.yaml').read_text())
    settings.update(simulation=True,commissioned=True,require_model_qualification=False)
    settings['policy_contract']=str(config/'d2_policy_contract.yaml');settings.setdefault('battery_protection',{})['enabled']=False
    profile=args.output/'software.yaml';profile.write_text(yaml.safe_dump(settings))
    for scenario in ['damping','disconnect','stand-lie']:
        folder=args.output/(scenario+'-'+str(time.time_ns()));folder.mkdir();fifo=folder/'joystick';os.mkfifo(fifo)
        writer=os.open(fifo,os.O_RDWR|os.O_NONBLOCK);log=folder/'console.log';table=folder/'control.csv'
        command=[str(args.bin_dir/'rl_real_d2'),'--simulate','--config',str(profile),'--motion-config',str(config/'d2_motion_v1.yaml'),
            '--mapping-config',str(config/'d2_mapping.yaml'),'--policy-bundle',str(args.policy_bundle),'--input','joystick',
            '--joystick-profile','xbox','--joystick-device',str(fifo),'--headless','--duration-s','30','--output',str(table)]
        env=dict(os.environ,LD_PRELOAD=str(args.bin_dir/'libjoystick_fixture.so'),D2_TEST_JOYSTICK_FIFO=str(fifo),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
        os.write(writer,b''.join(event(1,i,0,True) for i in range(11))+b''.join(event(2,i,-32767 if i in [2,5] else 0,True) for i in range(8)))
        with log.open('w') as stream:
            child=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT,env=env)
            def wait(marker,timeout=15):
                limit=time.monotonic()+timeout
                while marker not in log.read_text():
                    assert child.poll() is None and time.monotonic()<limit,(scenario,marker,log.read_text()[-3000:])
                    time.sleep(.01)
            try:
                wait('Ready for A:');time.sleep(.1);os.write(writer,tap(0));wait('Getting up completed')
                if scenario=='stand-lie':
                    os.write(writer,tap(1));wait('GetDown to Passive',20)
                else:
                    os.write(writer,chord());wait('Blend to RL');time.sleep(.25)
                    os.write(writer,axis(1,-32767)+axis(0,-32767)+axis(3,-32767));time.sleep(.12)
                    if scenario=='disconnect':os.close(writer);writer=-1;wait('joystick disconnected')
                    else:
                        os.write(writer,button(4,1)+button(2,1));wait('RL to Passive')
                        os.write(writer,tap(0)+chord());time.sleep(.15)
                child.send_signal(signal.SIGINT);child.wait(timeout=5)
            finally:
                if writer>=0:os.close(writer)
                if child.poll() is None:child.kill();child.wait()
        rows=list(csv.DictReader(table.open()));text=log.read_text();states={r['state'] for r in rows}
        assert child.returncode==(1 if scenario=='disconnect' else 0),(scenario,text[-3000:])
        assert 'stopped=1 parameters_restored=1' in text,(scenario,text[-2000:])
        assert {'Passive','GetUp','Stand'}<=states
        if scenario=='stand-lie':assert 'GetDown' in states and rows[-1]['state']=='Passive'
        else:
            assert {'Warmup','Blend','RL'}<=states
            for name,limit in [('vx',2),('vy',1),('wz',2)]:
                values=[float(row['requested_'+name]) for row in rows if row['state']=='RL']
                assert max(values)>0 and max(values)<=limit,(name,values)
            if scenario=='damping':assert rows[-1]['state']=='Passive'
        result=dict(case=scenario,passed=True,states=sorted(states),hardware_opened=False);results.append(result);print(json.dumps(result),flush=True)
    (args.output/'results.json').write_text(json.dumps(results,indent=2))
if __name__=='__main__':main()
