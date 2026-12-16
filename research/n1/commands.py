import os, select, signal, sys


class Commands:
    def __init__(self, folder):
        self.cancel = folder / "CANCEL"
        self.signal = self.source = None
        self.buffer = b""
        try:
            self.fd = sys.stdin.fileno()
        except (AttributeError, OSError):
            self.fd = None

    def interrupt(self, n, frame):
        self.signal = signal.Signals(n).name

    def __call__(self):
        if self.signal:
            self.source = "signal"
            yield self.signal
        if self.cancel.exists():
            self.source = "cancel_file"
            yield "CANCEL"
        if self.fd is not None and select.select([self.fd], [], [], 0)[0]:
            self.source = "stdin"
            block = os.read(self.fd, 4096)
            self.buffer += block
            if not block:
                self.fd = None
                self.buffer += b"\n"
            *lines, self.buffer = self.buffer.split(b"\n")
            for line in lines:
                if line.strip():
                    yield line.strip().decode(errors="replace")[:256]
            if self.fd is None:
                yield "EOF"
