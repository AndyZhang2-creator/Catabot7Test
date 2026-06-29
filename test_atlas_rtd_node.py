#!/usr/bin/env python3

import threading
import unittest

from atlas_rtd_node import AtlasRTDNode


class FakeSerial:
    def __init__(self, responses):
        self.responses = responses
        self.chunks = []
        self.writes = []

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def reset_input_buffer(self):
        self.chunks = []

    def write(self, data):
        cmd = data.decode('ascii').strip()
        self.writes.append(cmd)
        self.chunks = list(self.responses.get(cmd, []))

    def flush(self):
        pass

    def read(self, size):
        if not self.chunks:
            return b''
        return self.chunks.pop(0)


class AtlasRTDProtocolTest(unittest.TestCase):
    def make_node(self, responses):
        node = object.__new__(AtlasRTDNode)
        node.ser = FakeSerial(responses)
        node._lock = threading.Lock()
        return node

    def test_query_waits_for_data_after_status_token(self):
        node = self.make_node({
            'R': [b'*OK\r', b'23.456\r'],
        })

        data, status = node._query('R', wait=0.1, require_data=True)

        self.assertEqual(status, ['*OK'])
        self.assertEqual(data, ['23.456'])

    def test_command_can_return_status_only(self):
        node = self.make_node({
            'C,0': [b'*OK\r'],
        })

        data, status = node._query('C,0', wait=0.1, require_data=False)

        self.assertEqual(status, ['*OK'])
        self.assertEqual(data, [])

    def test_read_temperature_skips_status_tokens(self):
        node = self.make_node({
            'R': [b'*OK\r', b'not-a-number\r', b'21.125\r'],
        })

        self.assertEqual(node._read_temperature(), 21.125)

    def test_temperature_scale_conversion(self):
        node = self.make_node({})

        node.scale = 'c'
        self.assertEqual(node._to_celsius(20.0), 20.0)

        node.scale = 'f'
        self.assertAlmostEqual(node._to_celsius(68.0), 20.0)

        node.scale = 'k'
        self.assertAlmostEqual(node._to_celsius(293.15), 20.0)


if __name__ == '__main__':
    unittest.main()
