"""Bounded terminal input without blocking capture supervision."""
import fcntl
import os
import select


class EnterInput:
    def __init__(self, stream):
        self.fd = stream.fileno()
        self.flags = fcntl.fcntl(self.fd, fcntl.F_GETFL)
        fcntl.fcntl(self.fd, fcntl.F_SETFL, self.flags | os.O_NONBLOCK)
        self.pending = 0
        self.partial = 0
        self.eof = False

    def poll(self, timeout=.1):
        if self.pending:
            self.pending -= 1
            return True
        if self.eof:
            raise RuntimeError('Calibration stdin closed before two Enter transitions')
        if not select.select([self.fd], [], [], timeout)[0]:
            return False
        try:
            data = os.read(self.fd, 4096)
        except (BlockingIOError, InterruptedError):
            return False
        if not data:
            self.eof = True
            raise RuntimeError('Calibration stdin closed before two Enter transitions')
        # Read only bounded bytes, including when a pipe supplies a partial line.
        self.pending += data.count(b'\n')
        self.partial = len(data.rsplit(b'\n', 1)[-1]) if b'\n' in data else self.partial + len(data)
        if self.partial > 65536:
            raise RuntimeError('Calibration terminal line exceeds 64 KiB')
        if self.pending:
            self.pending -= 1
            return True
        return False

    def close(self):
        fcntl.fcntl(self.fd, fcntl.F_SETFL, self.flags)
