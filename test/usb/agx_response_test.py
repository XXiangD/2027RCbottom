#!/usr/bin/env python3
"""One bounded motor-start test on AGX. Requires dedicated no-OPS test firmware.

This sends ONE motion request, never retries it, and saves raw USB records.
Stop other USB readers first. Re-arm the RC switches before each new run.
"""
import argparse
import array
import fcntl
import json
import os
import select
import termios
import time
import tty
from pathlib import Path


class Port:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.pending = bytearray()
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            tty.setraw(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[2] |= termios.CLOCAL | termios.CREAD | termios.HUPCL
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            fcntl.ioctl(self.fd, termios.TIOCMBIS, array.array('i', [termios.TIOCM_DTR]))
        except Exception:
            self.close()
            raise

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def send(self, data):
        deadline = time.monotonic() + 2
        while data:
            if time.monotonic() >= deadline:
                raise TimeoutError('USB write timeout; request will NOT be retried')
            _, writable, _ = select.select([], [self.fd], [], 0.1)
            if writable:
                try:
                    data = data[os.write(self.fd, data):]
                except BlockingIOError:
                    pass

    def readline(self, timeout):
        deadline = time.monotonic() + timeout
        while True:
            if b'\n' in self.pending:
                line, _, rest = self.pending.partition(b'\n')
                self.pending = bytearray(rest)
                return line.rstrip(b'\r').decode('ascii')
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            readable, _, _ = select.select([self.fd], [], [], remaining)
            if readable:
                try:
                    data = os.read(self.fd, 4096)
                except BlockingIOError:
                    continue
                if not data:
                    raise ConnectionError('USB disconnected; firmware still stops by its own timer')
                self.pending.extend(data)
                if len(self.pending) > 8192:
                    raise ValueError('Oversized USB record')


def delta_ms(later, earlier):
    value = (later - earlier) & 0xffffffff
    if value > 5000:
        raise ValueError('Inconsistent board timestamps')
    return value


def summarize(records, send_ns, end_host_ns, first_report_ns=None):
    rx, command, end, wheels = None, None, None, {}
    for line in records:
        fields = line.split()
        kind = fields[0]
        if kind == 'RESPONSE_RX' and len(fields) == 4:
            rx = int(fields[3])
        elif kind == 'RESPONSE_CMD' and len(fields) == 4:
            command = int(fields[3])
        elif kind == 'RESPONSE_WHEEL' and len(fields) == 7:
            index, first, confirmed, observed = map(int, fields[3:])
            if index not in range(4):
                raise ValueError('Invalid wheel index')
            wheels[index] = (first, confirmed, observed)
        elif kind == 'RESPONSE_END' and len(fields) == 8:
            end = list(map(int, fields[3:]))
    if end is None:
        raise ValueError('Missing end record')
    _, state, mask, fault, dropped = end
    missing = []
    if rx is None:
        missing.append('RESPONSE_RX')
    if (state == 5 or mask or wheels) and command is None:
        missing.append('RESPONSE_CMD')
    for index in range(4):
        if bool(mask & (1 << index)) != (index in wheels):
            missing.append(f'wheel_{index}_mask_mismatch')
    if dropped:
        missing.append('firmware_tx_dropped_nonzero')
    result = {
        'status': 'fault' if fault or state != 5 else
                  'all_started' if mask == 15 else 'partial_start' if mask else 'no_start',
        'fault': fault, 'wheel_mask': mask, 'tx_dropped': dropped,
        'missing': missing, 'wheels': {},
        'send_to_end_report_ms_includes_return': (end_host_ns - send_ns) / 1e6,
        'send_to_first_wheel_report_ms_includes_confirmation_and_return':
            None if first_report_ns is None else (first_report_ns - send_ns) / 1e6,
        'exact_agx_send_to_motor_start_ms': None,
    }
    if missing:
        result['status'] = 'incomplete'
    if rx is not None:
        result['board_rx_to_command_ms'] = None if command is None else delta_ms(command, rx)
        for index, (first, confirmed, observed) in sorted(wheels.items()):
            result['wheels'][str(index)] = {
                'rx_to_first_threshold_frame_ms': delta_ms(first, rx),
                'rx_to_confirming_frame_ms': delta_ms(confirmed, rx),
                'rx_to_detection_ms': delta_ms(observed, rx),
            }
        times = [w['rx_to_first_threshold_frame_ms'] for w in result['wheels'].values()]
        result['board_rx_to_first_wheel_ms'] = min(times) if times else None
        result['board_rx_to_all_wheels_ms'] = max(times) if mask == 15 and len(times) == 4 else None
    return result


def measure(port, forward, left, record, ready_timeout=30):
    def receive(timeout):
        line = port.readline(timeout)
        if line is not None:
            record({'event': 'rx', 'host_ns': time.monotonic_ns(), 'line': line})
        return line

    deadline = time.monotonic() + ready_timeout
    query = 0
    session = None
    while time.monotonic() < deadline:
        query += 1
        request = f'P,{query}\n'
        record({'event': 'query', 'host_ns': time.monotonic_ns(), 'line': request.rstrip()})
        port.send(request.encode('ascii'))
        until = time.monotonic() + 0.5
        while time.monotonic() < until:
            line = receive(max(0, until - time.monotonic()))
            if line is None:
                break
            fields = line.split()
            if fields and fields[0] == 'POSE':
                raise RuntimeError('Normal OPS firmware detected; no motion request was sent')
            if len(fields) == 7 and fields[0] == 'RESPONSE_INFO' and int(fields[1]) == query:
                if int(fields[3]) == 1:
                    session = int(fields[2])
                break
        if session is not None:
            break
    if session is None:
        raise TimeoutError('Test firmware not ready: re-arm right UP / left UP, check CAN and stopped wheels')

    identifier = 1  # each RC session permits exactly one accepted request
    request = f'R,{session},{identifier},{forward},{left}\n'
    send_ns = time.monotonic_ns()
    port.send(request.encode('ascii'))  # Never retry a motion request.
    record({'event': 'motion_send', 'host_ns': send_ns, 'write_finished_ns': time.monotonic_ns(),
            'line': request.rstrip()})
    records = []
    first_report_ns = None
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        line = receive(max(0, deadline - time.monotonic()))
        if line is None:
            break
        fields = line.split()
        if len(fields) < 3 or fields[0] not in {
                'RESPONSE_RX', 'RESPONSE_CMD', 'RESPONSE_WHEEL', 'RESPONSE_END', 'RESPONSE_REJECT'}:
            continue
        if fields[1:3] != [str(session), str(identifier)]:
            continue
        if fields[0] == 'RESPONSE_REJECT':
            raise RuntimeError(line)
        records.append(line)
        if fields[0] == 'RESPONSE_WHEEL' and first_report_ns is None:
            first_report_ns = time.monotonic_ns()
        if fields[0] == 'RESPONSE_END':
            return summarize(records, send_ns, time.monotonic_ns(), first_report_ns)
    raise TimeoutError('No complete result; no retry sent. Check raw log and re-arm explicitly')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='USB CDC path, preferably /dev/serial/by-id/...')
    parser.add_argument('--direction', choices=['forward', 'back', 'left', 'right'], default='forward')
    parser.add_argument('--log', type=Path, default=Path('response-' + time.strftime('%Y%m%d-%H%M%S') + '.jsonl'))
    parser.add_argument('--ready-timeout', type=float, default=30)
    args = parser.parse_args()
    directions = {'forward': (1, 0), 'back': (-1, 0), 'left': (0, 1), 'right': (0, -1)}
    with args.log.open('x', encoding='utf-8') as log:
        def record(value):
            log.write(json.dumps(value, ensure_ascii=False) + '\n')
            log.flush()
        port = None
        try:
            print('等待测试固件与遥控使能；就绪后发送一次300 rpm / 300 ms起步测试。', flush=True)
            port = Port(args.port)
            summary = measure(port, *directions[args.direction], record, args.ready_timeout)
            record({'event': 'summary', 'result': summary})
            print(json.dumps(summary, ensure_ascii=False, indent=2))
            return 0 if summary['status'] == 'all_started' else 1
        except Exception as error:
            record({'event': 'error', 'message': str(error)})
            print(f'测试未完成：{error}；原始日志：{args.log}')
            return 1
        finally:
            if port is not None:
                port.close()


if __name__ == '__main__':
    raise SystemExit(main())
