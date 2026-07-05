#!/usr/bin/env python3

import threading
import unittest

from atlas_do_node import AtlasDONode


class FakeI2CDevice:
    def __init__(self, responses):
        self.responses = responses
        self.pending = b''
        self.writes = []

    def write(self, cmd):
        self.writes.append(cmd)
        self.pending = self.responses.get(cmd, b'\xff')  # 255 = no data by default

    def read(self, num_bytes=32):
        return self.pending

    def close(self):
        pass


def _reply(code, text=''):
    return bytes([code]) + text.encode('ascii') + b'\x00'


class AtlasDOProtocolTest(unittest.TestCase):
    def make_node(self, responses):
        node = object.__new__(AtlasDONode)
        node.dev = FakeI2CDevice(responses)
        node._lock = threading.Lock()
        node.temp_comp_deadband = 0.5
        node._last_temp_sent = None
        node.latest_temp_c = None
        return node

    def test_query_parses_success_reply(self):
        node = self.make_node({'R': _reply(1, '6.500,84.2')})

        result = node._query('R')

        self.assertEqual(result, '6.500,84.2')

    def test_query_warns_and_returns_none_on_error_code(self):
        node = self.make_node({'BadCmd': _reply(2)})

        result = node._query('BadCmd')

        self.assertIsNone(result)

    def test_query_no_data_ok_when_not_required(self):
        node = self.make_node({'C,0': _reply(255)})

        result = node._query('C,0', require_data=False)

        self.assertEqual(result, '')

    def test_read_do_parses_both_fields(self):
        node = self.make_node({'R': _reply(1, '6.500,84.2')})

        mgl, sat = node._read_do()

        self.assertAlmostEqual(mgl, 6.500)
        self.assertAlmostEqual(sat, 84.2)

    def test_read_do_handles_mgl_only(self):
        node = self.make_node({'R': _reply(1, '6.500')})

        mgl, sat = node._read_do()

        self.assertAlmostEqual(mgl, 6.500)
        self.assertIsNone(sat)

    def test_read_do_returns_none_on_no_data(self):
        node = self.make_node({})  # 'R' not in responses -> default 255 (no data)

        mgl, sat = node._read_do()

        self.assertIsNone(mgl)
        self.assertIsNone(sat)

    def test_temperature_compensation_sent_once_past_deadband(self):
        node = self.make_node({'T,21.50': _reply(1)})
        node.latest_temp_c = 21.5

        node._maybe_send_temp_compensation()
        self.assertIn('T,21.50', node.dev.writes)
        self.assertEqual(node._last_temp_sent, 21.5)

        # Small change within the deadband should not trigger another write.
        node.latest_temp_c = 21.7
        writes_before = len(node.dev.writes)
        node._maybe_send_temp_compensation()
        self.assertEqual(len(node.dev.writes), writes_before)


if __name__ == '__main__':
    unittest.main()
