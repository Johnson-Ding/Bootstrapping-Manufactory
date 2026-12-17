import os, select, signal, sys


def readable(fd):
    if os.name != "nt":
        return bool(select.select([fd], [], [], 0)[0])
    # Windows select() accepts sockets only. Ask the pipe itself. A closed pipe reads as EOF.
    import ctypes, msvcrt
    from ctypes import wintypes

    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.PeekNamedPipe.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.c_void_p, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
    ready = wintypes.DWORD()
    if kernel.PeekNamedPipe(msvcrt.get_osfhandle(fd), None, 0, None, ctypes.byref(ready), None):
        return ready.value > 0
    return ctypes.get_last_error() == 109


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
        if self.fd is not None and readable(self.fd):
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
