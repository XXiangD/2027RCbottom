#!/usr/bin/env python3
"""Protocol-level client tests; no serial device, no motor commands leave this process."""
import unittest
from agx_response_test import measure, summarize


class FakePort:
    def __init__(self, normal=False, partial=False):
        self.sent = []
        self.lines = []
        self.normal, self.partial = normal, partial

    def send(self, data):
        self.sent.append(data)
        if data.startswith(b'P,'):
            query = data.decode().strip().split(',')[1]
            self.lines.append(f'POSE {query} 0 0 0 0 0 3 0 0' if self.normal else
                              f'RESPONSE_INFO {query} 7 1 1 300 300')
        elif data.startswith(b'R,'):
            self.lines.extend(['RESPONSE_RX 7 1 4294967290', 'RESPONSE_CMD 7 1 4294967291'])
            if not self.partial:
                self.lines.extend(f'RESPONSE_WHEEL 7 1 {i} 2 4 5' for i in range(4))
            self.lines.append('RESPONSE_END 7 1 350 5 0 0 0' if self.partial else
                              'RESPONSE_END 7 1 350 5 15 0 0')

    def readline(self, timeout):
        return self.lines.pop(0) if self.lines else None


class ClientTests(unittest.TestCase):
    def test_single_trigger_and_rollover(self):
        port, logs = FakePort(), []
        result = measure(port, 1, 0, logs.append)
        self.assertEqual(sum(message.startswith(b'R,') for message in port.sent), 1)
        self.assertEqual(result['status'], 'all_started')
        self.assertEqual(result['board_rx_to_command_ms'], 1)
        self.assertEqual(result['board_rx_to_all_wheels_ms'], 8)
        self.assertIsNone(result['exact_agx_send_to_motor_start_ms'])
        self.assertTrue(logs)

    def test_normal_firmware_never_triggered(self):
        port = FakePort(normal=True)
        with self.assertRaisesRegex(RuntimeError, 'Normal OPS firmware'):
            measure(port, 1, 0, lambda value: None)
        self.assertFalse(any(message.startswith(b'R,') for message in port.sent))

    def test_no_start_is_not_zero_latency(self):
        result = measure(FakePort(partial=True), 1, 0, lambda value: None)
        self.assertEqual(result['status'], 'no_start')
        self.assertIsNone(result['board_rx_to_first_wheel_ms'])

    def test_dropped_or_missing_logs_incomplete(self):
        result = summarize(['RESPONSE_RX 7 1 10', 'RESPONSE_END 7 1 350 5 15 0 1'], 1, 2)
        self.assertEqual(result['status'], 'incomplete')
        self.assertIn('RESPONSE_CMD', result['missing'])
        self.assertIn('firmware_tx_dropped_nonzero', result['missing'])

    def test_fault_without_command(self):
        result = summarize(['RESPONSE_RX 7 1 10', 'RESPONSE_END 7 1 1000 6 0 4 0'], 1, 2)
        self.assertEqual(result['status'], 'fault')
        self.assertIsNone(result['board_rx_to_command_ms'])


if __name__ == '__main__':
    unittest.main()
