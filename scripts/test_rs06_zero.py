#!/usr/bin/env python3
"""Offline protocol/workflow tests. No CAN device or robot is accessed."""
import importlib.util
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

SOURCE = Path(__file__).resolve().with_name('set_rs06_zero.py')
spec = importlib.util.spec_from_file_location('rs06_zero12', SOURCE)
z = importlib.util.module_from_spec(spec); sys.modules[spec.name] = z; spec.loader.exec_module(z)


class Clock:
    def __init__(self): self.now = 0.
    def monotonic(self): self.now += .001; return self.now
    def monotonic_ns(self): return int(self.monotonic() * 1e9)
    def sleep(self, seconds): self.now += seconds


def fbits(value): return struct.unpack('<I', struct.pack('<f', value))[0]


class FakeBus:
    def __init__(self, audit, fault=''):
        self.audit, self.fault, self.pending, self.sent = audit, fault, [], []
        self.motors = {(f'can{bus}', i): dict(uid=f'{bus * 16+i:016x}', q=1.2+i/10, mode=2,
                                            run_mode=0, zero_sta=1, zeros=0)
                       for bus in range(4) for i in range(1, 4)}
        if fault == 'missing': del self.motors[('can3', 3)]
        if fault == 'pp': self.motors[('can3', 3)]['run_mode'] = 1
        self.read_count = 0

    def feedback(self, bus, ident, host):
        m=self.motors[bus, ident]
        pos=int((m['q']+12.57)*65535/25.14)
        data=struct.pack('>HHHH', pos, 32767, 32767, 300)
        self.pending.append((bus,(2<<24)|(m['mode']<<22)|(ident<<8)|host,data))

    def send(self, bus, cid, data):
        z.validate_tx(cid, data, True)
        typ, ident, host=cid>>24,cid&255,(cid>>8)&255
        self.sent.append((bus,typ,ident,data))
        m=self.motors.get((bus,ident))
        if m is None:return
        if typ==0:
            self.pending.append((bus,(ident<<8)|254,bytes.fromhex(m['uid'])))
            if self.fault=='duplicate_id' and (bus,ident)==('can1',2):
                self.pending.append((bus,(ident<<8)|254,bytes.fromhex('ffffffffffffffff')))
        elif typ==4:
            if self.fault!='stop_missing':
                m['mode']=0;self.feedback(bus,ident,host)
        elif typ==17:
            index=int.from_bytes(data[:2],'little')
            if self.fault=='moving' and index==0x7019:m['q']+=.003
            values={0x7005:m['run_mode'],0x7019:fbits(m['q']),0x701C:fbits(48.),0x7029:m['zero_sta']}
            value=values[index]
            if self.fault=='nan' and index==0x7019:value=0x7fc00000
            reply=data[:4]+value.to_bytes(4,'little')
            self.pending.append((bus,(17<<24)|(ident<<8)|host,reply))
        elif typ==6:
            # All 12 old positions must be durably recorded before the FIRST zero.
            r=json.loads((self.audit.directory/'result.json').read_text())
            assert len(r['motors'])==len(self.motors) and all('position_before' in x for x in r['motors'])
            assert r['motors'][sum(x['zeros'] for x in self.motors.values())]['status']=='zero_send_pending_or_uncertain'
            m['zeros']+=1
            if not (self.fault=='zero_ignored' and (bus,ident)==('can0',2)):m['q']=0.
            if self.fault!='zero_ack_lost':self.feedback(bus,ident,host)

    def receive(self, timeout):
        out=self.pending;self.pending=[];return out
    def drain(self):self.pending=[]


class ZeroTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.audit=z.Audit(Path(self.tmp.name)/'run')
        self.clock=patch.object(z,'time',Clock());self.clock.start()

    def tearDown(self):
        self.clock.stop();self.audit.close();self.tmp.cleanup()

    def engine(self, fault=''):
        b=FakeBus(self.audit,fault);e=z.Zero12(b,['can0','can1','can2','can3'],0,self.audit)
        return b,e

    def prepare(self, e):
        motors=e.discover()
        self.audit.report['motors']=[dict(**z.asdict(m),status='identified') for m in motors]

    def test_manual_frame_and_allowlist(self):
        self.assertEqual(z.frame_id(6,127,253),0x0600fd7f)
        self.assertEqual(z.frame_id(6,3,0),0x06000003)
        self.assertEqual(z.ZERO_DATA,bytes([1,0,0,0,0,0,0,0]))
        z.validate_tx(0x0600fd7f,z.ZERO_DATA,True)
        with self.assertRaises(ValueError):z.validate_tx(0x0600fd7f,z.ZERO_DATA,False)
        for kind in (1,3,7,18,22,25):
            with self.assertRaises(ValueError):z.validate_tx(z.frame_id(kind,1,0),bytes(8),True)
        with self.assertRaises(ValueError):z.validate_tx(z.frame_id(4,1,0),z.ZERO_DATA,True)

    def test_version_not_zero_feedback(self):
        self.assertIsNone(z.parse_feedback(0x02000100,bytes.fromhex('00C4560006000600'),1,0))
        self.assertIsNone(z.parse_feedback(0x02000200,bytes(8),1,0))
        self.assertIsNone(z.parse_feedback(0x18000100,bytes(8),1,0))

    def test_all_twelve_same_ids_on_different_buses(self):
        b,e=self.engine();self.prepare(e);e.apply();e.cleanup()
        self.assertEqual(len(e.targets),12)
        self.assertTrue(all(m['zeros']==1 and m['mode']==0 for m in b.motors.values()))
        self.assertTrue(all(r['status']=='zero_verified' for r in self.audit.report['motors']))
        self.assertTrue(self.audit.report['final_stop_confirmed'])
        self.assertEqual({typ for _,typ,_,_ in b.sent},{0,4,6,17})

    def test_missing_motor_changes_no_zero(self):
        b,e=self.engine('missing')
        with self.assertRaisesRegex(RuntimeError,'exactly 12'):e.discover()
        self.assertFalse(any(typ==6 for _,typ,_,_ in b.sent))
        self.assertEqual(len(self.audit.report['observed_motors']),11)

    def test_duplicate_id_rejected(self):
        b,e=self.engine('duplicate_id')
        with self.assertRaisesRegex(RuntimeError,'Duplicate motor ID'):e.discover()
        self.assertFalse(any(typ==6 for _,typ,_,_ in b.sent))

    def test_preflight_failures_change_no_zero(self):
        for fault in ('pp','moving','nan','stop_missing'):
            with self.subTest(fault=fault):
                b,e=self.engine(fault);self.prepare(e)
                with self.assertRaises((RuntimeError,TimeoutError)):e.apply()
                e.cleanup()
                self.assertFalse(any(typ==6 for _,typ,_,_ in b.sent))

    def test_lost_zero_ack_is_not_retried(self):
        b,e=self.engine('zero_ack_lost');self.prepare(e)
        with self.assertRaises(TimeoutError):e.apply()
        e.cleanup()
        self.assertEqual(sum(m['zeros'] for m in b.motors.values()),1)
        self.assertEqual(self.audit.report['motors'][0]['status'],'zero_send_pending_or_uncertain')
        self.assertTrue(all(m['mode']==0 for m in b.motors.values()))

    def test_partial_failure_stops_batch_and_preserves_record(self):
        b,e=self.engine('zero_ignored');self.prepare(e)
        with self.assertRaisesRegex(RuntimeError,'zero readback'):e.apply()
        e.cleanup()
        self.assertEqual(sum(m['zeros'] for m in b.motors.values()),2)
        self.assertEqual(self.audit.report['motors'][0]['status'],'zero_verified')
        self.assertNotEqual(self.audit.report['motors'][1]['status'],'zero_verified')
        self.assertTrue(all(m['mode']==0 for m in b.motors.values()))

    def test_zero_boundary_and_nonfinite(self):
        self.assertLess(z.zero_error(2*z.math.pi-.0001,0),.001)
        self.assertGreater(z.zero_error(2*z.math.pi,1),6)
        self.assertGreater(z.zero_error(4*z.math.pi,0),6)
        self.assertEqual(z.zero_error(float('nan'),0),float('inf'))

    def test_dry_run_never_opens_can(self):
        with patch.object(z,'CANBus',side_effect=AssertionError('no hardware allowed')):
            self.assertEqual(z.main(['--dry-run','--apply']),0)


if __name__=='__main__':unittest.main()
