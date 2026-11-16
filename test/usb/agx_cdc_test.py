#!/usr/bin/env python3
"""Exercise the C-board coordinate protocol using only Python's standard library."""
import argparse
import array
import fcntl
import os
import select
import termios
import time
import tty


class Port:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            tty.setraw(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[2] |= termios.CLOCAL | termios.CREAD | termios.HUPCL
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            fcntl.ioctl(self.fd, termios.TIOCMBIS, array.array('i', [termios.TIOCM_DTR]))
            time.sleep(0.1)
            termios.tcflush(self.fd, termios.TCIFLUSH)
            self.pending = bytearray()
        except Exception:
            self.close()
            raise

    def close(self):
        if self.fd is not None:
            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            finally:
                os.close(self.fd)
                self.fd = None

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def send(self, data):
        deadline = time.monotonic() + 3
        while data:
            if time.monotonic() >= deadline:
                raise TimeoutError('USB write timeout')
            _, writable, _ = select.select([], [self.fd], [], 0.1)
            if writable:
                try:
                    count = os.write(self.fd, data)
                    data = data[count:]
                except BlockingIOError:
                    pass

    def expect(self, expected):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            while b'\n' in self.pending:
                line, _, rest = self.pending.partition(b'\n')
                self.pending = bytearray(rest)
                line = line.rstrip(b'\r')
                if line.startswith((b'OK ', b'ERR ')):
                    assert line == expected, (line, expected)
                    return line.decode()
            readable, _, _ = select.select([self.fd], [], [], 0.1)
            if readable:
                data = os.read(self.fd, 4096)
                if not data:
                    raise ConnectionError('USB device disconnected')
                self.pending.extend(data)
        raise TimeoutError(f'No reply matching {expected!r}; buffered {self.pending!r}')


def reply(y, x):
    return f'OK uart_y={y} uart_x={x}'.encode()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('port', nargs='?', default='/dev/ttyACM0')
    ap.add_argument('--count', type=int, default=200)
    args = ap.parse_args()
    with Port(args.port) as port:
        port.send(b'120,80\n')
        print(port.expect(reply(120, 80)), flush=True)
        port.send(b'-12,')
        time.sleep(0.03)
        port.send(b'34\r\n1,2\n3,4\n')
        for y, x in [(-12, 34), (1, 2), (3, 4)]:
            port.expect(reply(y, x))
        port.send(b'2147483647,-2147483648\n')
        port.expect(reply(2147483647, -2147483648))
        for invalid in [b'1,2junk\n', b'2147483648,0\n', b'1,2\x003\n', b'9' * 160 + b'120,80\n']:
            port.send(invalid)
            port.expect(b'ERR invalid coordinates')
        port.send(b'5,6\n')
        port.expect(reply(5, 6))
        # Exactly 64 bytes exercises endpoint packet boundaries.
        port.send(b' ' * 56 + b'120,80\r\n')
        port.expect(reply(120, 80))
        for start in range(0, args.count, 8):
            values = list(range(start, min(start + 8, args.count)))
            port.send(b''.join(f'{value},{-value}\n'.encode() for value in values))
            for value in values:
                port.expect(reply(value, -value))
        # Close with a partial line; reopening must discard that old prefix.
        port.send(b'123,')
        time.sleep(0.05)
    time.sleep(0.1)
    for attempt in range(3):
        with Port(args.port) as port:
            if attempt == 0:
                port.send(b'456\n')
                port.expect(b'ERR invalid coordinates')
            port.send(b'120,80\n')
            port.expect(reply(120, 80))
        time.sleep(0.1)
    print(f'PASS: mapping, split packets, multiple lines, int32 limits, invalid/long lines, '
          f'64-byte boundary, {args.count} burst coordinates and 3 reopen cycles', flush=True)


if __name__ == '__main__':
    main()
