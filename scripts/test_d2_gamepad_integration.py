#!/usr/bin/env python3
"""Explicit software-only integration acceptance; feeds joydev events via a FIFO.

The test fixture changes ioctl only for this FIFO and only in --simulate processes.
No CAN, IMU, uinput or physical gamepad is opened. Not part of unittest discovery.
"""
import argparse,csv,json,os,pathlib,struct,subprocess,tempfile,time

ROOT=pathlib.Path(__file__).resolve().parents[1]
def event(kind,index,value,initial=False):return struct.pack('<IhBB',0,value,kind|(0x80 if initial else 0),index)
def button(index,value):return event(1,index,value)
def axis(index,value):return event(2,index,value)
def tap(index):return button(index,1)+button(index,0)
def combo(kind):
    if kind=='rl':return button(5,1)+axis(7,-32767)+axis(7,0)+button(5,0)
    return button(4,1)+button(2,1)+button(2,0)+button(4,0)

def run_case(root,library,name,mode,actions,duration=12,expected=0,held=False,stall=False):
    folder=root/name;folder.mkdir();fifo=folder/'joystick';os.mkfifo(fifo)
    writer=os.open(fifo,os.O_RDWR|os.O_NONBLOCK)
    logfile=folder/'console.log';csvfile=folder/'control.csv'
    env=os.environ.copy();env.update(LD_PRELOAD=str(library),D2_TEST_JOYSTICK_FIFO=str(fifo))
    if stall:env['D2_TEST_STALL_READER']='1'
    args=['ros2','launch','rl_sar','rl_real_d2_headless.launch.py',
          'mode:='+mode,'simulate:=true','simulate_rt:=true','sys_joystick_device:='+str(fifo),
          'duration_s:='+str(duration),'csv_output:='+str(csvfile)]
    init=b''.join(event(1,i,int(held and i==0),True) for i in range(11))
    init+=b''.join(event(2,i,-32767 if i in [2,5] else 0,True) for i in range(8))
    os.write(writer,init)
    with logfile.open('a') as output:
        process=subprocess.Popen(args,env=env,stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT)
        try:
            # Wait until the real Reader has opened the fixture, before starting events.
            deadline=time.monotonic()+15
            while 'release buttons and center' not in logfile.read_text():
                if process.poll() is not None or time.monotonic()>deadline:raise AssertionError(name+' failed startup: '+logfile.read_text())
                time.sleep(.02)
            began=time.monotonic()
            for when,data in actions:
                while time.monotonic()-began<when:
                    if process.poll() is not None:break
                    time.sleep(.01)
                if process.poll() is not None:break
                if data is None:os.close(writer);writer=-1
                else:os.write(writer,data)
            code=process.wait(timeout=duration+8)
        finally:
            if writer>=0:os.close(writer)
            if process.poll() is None:process.terminate();process.wait(timeout=10)
    text=logfile.read_text();assert code==expected,(name,code,text)
    assert 'stopped=1 parameters_restored=1' in text,(name,'cleanup missing',text)
    rows=list(csv.DictReader(csvfile.open())) if csvfile.exists() else []
    assert rows,(name,'no CSV')
    return rows,text

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=pathlib.Path,required=True)
    args=parser.parse_args();args.output_dir.mkdir(parents=True,exist_ok=True)
    library=args.output_dir/'libgamepad_fixture.so'
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-shared','-fPIC','-pthread',
                    str(ROOT/'src/d2_deploy/tests/gamepad_fixture.cpp'),'-ldl','-o',str(library)],check=True)
    results=[]
    def record(name):results.append(name);print('PASS',name,flush=True)
    rows,text=run_case(args.output_dir,library,'stand_buttons','stand',
        [(1.3,tap(0)),(4.6,combo('rl')),(4.9,tap(1)),(9.2,tap(0)),(9.5,combo('damp'))],11)
    states={r['state'] for r in rows};assert {'Passive','Prepare','GetUp','Stand','GetDown'}<=states,states
    assert 'Policy unavailable' in text,text
    assert rows[-1]['state']=='Passive',rows[-1]['state'];record('stand_buttons')
    rows,text=run_case(args.output_dir,library,'rl_axes_and_lie','rl',
        [(1.3,tap(0)),(4.6,combo('rl')),
         (5.8,axis(1,-32767)+axis(0,-32767)+axis(3,-32767)),(10.5,tap(1))],23)
    states={r['state'] for r in rows};assert {'RL','Warmup','Blend','ReturnStand','GetDown','Passive'}<=states,states
    active=[r for r in rows if r['state']=='RL']
    for suffix,limit in [('vx',2.),('vy',1.),('wz',2.)]:
        assert max(float(r['cmd_'+suffix]) for r in active)>limit-.01
        assert all(abs(float(r['requested_'+suffix]))<=limit+.000001 for r in rows)
        assert all(float(r['requested_'+suffix])==0 for r in rows if 10.6<float(r['time'])<13)
    assert rows[-1]['state']=='Passive';record('rl_axes_and_lie')
    for mode in ['stand','rl']:
        rows,text=run_case(args.output_dir,library,mode+'_disconnect',mode,[(1.3,tap(0)),(2.2,None)],8,1)
        assert 'joystick disconnected' in text,text;record(mode+'_disconnect')
    rows,text=run_case(args.output_dir,library,'reader_stall','stand',[],8,1,stall=True)
    assert 'reader heartbeat timeout' in text,text;record('reader_stall')
    rows,text=run_case(args.output_dir,library,'held_at_start','stand',[(1.2,button(0,0)),(3.0,tap(0))],5,held=True)
    assert all(r['state']=='Passive' for r in rows if float(r['time'])<1.5)
    assert any(r['state']=='Prepare' for r in rows);record('held_at_start')
    (args.output_dir/'result.json').write_text(json.dumps({'passed':results,'hardware_opened':False},indent=2)+'\n')

if __name__=='__main__':main()
