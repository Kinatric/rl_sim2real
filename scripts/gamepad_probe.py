#!/usr/bin/env python3
"""Read-only joydev probe: never opens CAN or IMU and never commands motors."""
import argparse, array, fcntl, json, os, select, struct, time

BUTTONS = {0:'A / stand',1:'B / lie',2:'X / LB+X damping',3:'Y',4:'LB',5:'RB / RB+DPadUp RL',6:'Back',7:'Start',8:'Guide',9:'LStick',10:'RStick'}
AXES = {0:'left X -> lateral (inverted)',1:'left Y -> forward (inverted)',2:'left trigger',3:'right X -> yaw (inverted)',4:'right Y',5:'right trigger',6:'DPad horizontal',7:'DPad vertical (negative=up)'}

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device',default='/dev/input/d2-gamepad')
    parser.add_argument('--duration-s',type=float,default=30)
    parser.add_argument('--output',help='Optional JSON-lines evidence file')
    args=parser.parse_args()
    if not 0<args.duration_s<=3600:parser.error('duration must be in (0,3600]')
    fd=os.open(args.device,os.O_RDONLY|os.O_NONBLOCK)
    log=open(args.output,'a',buffering=1) if args.output else None
    def emit(item):
        line=json.dumps(item,ensure_ascii=False)
        print(line,flush=True)
        if log:log.write(line+'\n')
    try:
        name=bytearray(128);fcntl.ioctl(fd,0x80806a13,name)
        axes=bytearray(1);buttons=bytearray(1)
        fcntl.ioctl(fd,0x80016a11,axes);fcntl.ioctl(fd,0x80016a12,buttons)
        amap=bytearray(64);bmap=array.array('H',[0]*512)
        fcntl.ioctl(fd,0x80406a32,amap);fcntl.ioctl(fd,0x84006a34,bmap)
        emit({'device':args.device,'resolved':os.path.realpath(args.device),'name':name.split(b'\0')[0].decode(),
              'axes':axes[0],'buttons':buttons[0],'axis_codes':list(amap[:axes[0]]),'button_codes':list(bmap[:buttons[0]]),
              'mode':'READ ONLY / no CAN or IMU'})
        poll=select.poll();poll.register(fd,select.POLLIN|select.POLLHUP|select.POLLERR)
        deadline=time.monotonic()+args.duration_s;start=time.monotonic();seen=set()
        while time.monotonic()<deadline:
            for _,flags in poll.poll(100):
                if flags&(select.POLLERR|select.POLLHUP|select.POLLNVAL):
                    emit({'disconnected':True});return 2
                while True:
                    try:data=os.read(fd,8)
                    except BlockingIOError:break
                    except OSError as error:emit({'read_error':str(error)});return 2
                    if len(data)!=8:emit({'read_error':len(data)});return 2
                    stamp,value,kind,number=struct.unpack('<IhBB',data)
                    initial=bool(kind&0x80);kind&=0x7f
                    role=(BUTTONS if kind==1 else AXES).get(number,'unmapped')
                    if not initial:seen.add(('button' if kind==1 else 'axis',number))
                    emit({'elapsed_s':round(time.monotonic()-start,3),'type':'button' if kind==1 else 'axis',
                          'number':number,'value':value,'initial':initial,'role':role})
        emit({'observed_live_controls':sorted(seen),'note':'Initial events alone do not validate physical button labels or direction.'})
        return 0
    except KeyboardInterrupt:
        emit({'stopped':'Ctrl+C','note':'Read-only probe ended normally.'})
        return 0
    finally:
        os.close(fd)
        if log:log.close()

if __name__=='__main__':raise SystemExit(main())
