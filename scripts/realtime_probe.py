"""Check process privileges briefly, without creating a hardware backend."""
import ctypes
import json
import os
libc=ctypes.CDLL('libc.so.6',use_errno=True)
original=os.sched_getaffinity(0)
locked=False
try:
    os.sched_setaffinity(0,{4})
    if libc.mlockall(1|2):raise OSError(ctypes.get_errno(),'mlockall')
    locked=True
    os.sched_setscheduler(0,os.SCHED_FIFO,os.sched_param(60))
    result=dict(motor_cpu=list(os.sched_getaffinity(0)),scheduler=os.sched_getscheduler(0),priority=os.sched_getparam(0).sched_priority,mlockall=True)
    os.sched_setscheduler(0,os.SCHED_OTHER,os.sched_param(0))
    os.sched_setaffinity(0,{5});result['policy_cpu']=list(os.sched_getaffinity(0))
finally:
    os.sched_setscheduler(0,os.SCHED_OTHER,os.sched_param(0))
    if locked:libc.munlockall()
    os.sched_setaffinity(0,original)
print(json.dumps(result))
