"""Regression for diagnostic state notices on the real CAN-ID receive path."""
import contextlib
import copy
import io
import unittest
from unittest.mock import Mock, patch

import d2_motor_tools_common as common
import set_d2_can_ids as tool


class StateNoticeTests(unittest.TestCase):
    def receive(self, can_id, payload, dlc=8):
        bus = tool.CANBus.__new__(tool.CANBus)
        sock = Mock()
        bus.sockets, bus.audit = {'can0': sock}, Mock()
        sock.recvmsg.return_value = (tool.WIRE.pack(can_id, dlc, payload), [], 0, None)
        with patch.object(tool.select, 'select', return_value=([sock], [], [])), contextlib.redirect_stdout(io.StringIO()):
            result = bus.receive(.01)
        return result, bus.audit

    def test_warning_passive_active_do_not_abort_or_become_motor_replies(self):
        for flag in (4, 8, 0x10, 0x20, 0x40):
            for detail in (0, 0x200, 0x220, 0x208):
                data = bytes([0, flag, 0, 0, 0, 0, 136, 0])
                result, audit = self.receive(tool.ERR | 4 | detail, data)
                self.assertEqual(result, [])
                self.assertTrue(any(c.kwargs.get('event') == 'can_state_notice' for c in audit.event.call_args_list))

    def test_busoff_timeout_overflow_and_unknown_still_abort(self):
        for code, flag, dlc in ((1, 0, 8), (0x40, 0, 8), (0x244, 0x20, 8),
                                (0x225, 0x20, 8), (4, 1, 8), (4, 2, 8),
                                (4, 0x80, 8), (4, 0, 8), (0x404, 0x20, 8),
                                (4, 0x20, 7)):
            with self.subTest(code=code, flag=flag, dlc=dlc), self.assertRaises(RuntimeError):
                self.receive(tool.ERR | code, bytes([0, flag, 0, 0, 0, 0, 136, 0]), dlc)

    def test_uid_reply_is_unchanged(self):
        uid = bytes.fromhex('123456789abcdef0')
        result, _ = self.receive(tool.EFF | 0x1fe, uid)
        self.assertEqual(result, [('can0', 0x1fe, uid)])

    def test_relaxed_link_is_explicit_and_does_not_accept_busoff(self):
        baseline = {'flags': ['UP'], 'mtu': 16, 'linkinfo': {'info_data': {
            'state': 'ERROR-ACTIVE', 'bittiming': {'bitrate': 1000000}, 'ctrlmode': []}}}
        for state in ('ERROR-WARNING', 'ERROR-PASSIVE'):
            value = copy.deepcopy(baseline)
            value['linkinfo']['info_data']['state'] = state
            with self.assertRaises(RuntimeError):
                common.validate_link('can0', value)
            common.validate_link('can0', value, allow_state_notices=True)
        for state in ('BUS-OFF', 'STOPPED', 'UNKNOWN'):
            value = copy.deepcopy(baseline)
            value['linkinfo']['info_data']['state'] = state
            with self.assertRaises(RuntimeError):
                common.validate_link('can0', value, allow_state_notices=True)

    def test_fatal_message_includes_cause_and_counters(self):
        with self.assertRaisesRegex(RuntimeError, 'BUS-OFF.*No ACK.*TEC=136 REC=0'):
            self.receive(tool.ERR | 0x260, bytes.fromhex('0000000000008800'))


if __name__ == '__main__':
    unittest.main()
