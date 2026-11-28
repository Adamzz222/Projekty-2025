"""Bounded, local-only input. A malformed packet never replaces a good sample."""
import json
import socket


class UdpSource:
    def __init__(self, host, port, buffer):
        self.buffer = buffer
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.rejected = 0
        self.last_error = ""

    def poll(self, now_ns):
        for _ in range(128):
            try:
                raw, peer = self.sock.recvfrom(4097)
            except BlockingIOError:
                break
            try:
                if peer[0] != "127.0.0.1" or len(raw) > 4096:
                    raise ValueError("Non-local or oversized packet")
                self.buffer.accept(json.loads(raw), now_ns)
            except (ValueError, TypeError, UnicodeError) as exc:
                self.rejected += 1
                self.last_error = str(exc)
        return self.buffer.latest(now_ns)

    def close(self):
        self.sock.close()
