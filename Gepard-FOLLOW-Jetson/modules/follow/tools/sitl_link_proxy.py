"""Test-only, single-client TCP link cutter for a localhost SITL instance.

The proxy never interprets MAVLink or sends flight commands. Both listener and
upstream are hardcoded to IPv4 loopback. It does not reconnect after a cut.
"""

from __future__ import annotations

import select
import socket
import threading


class SITLProxy:
    def __init__(self, upstream_port: int):
        if type(upstream_port) is not int or not 1 <= upstream_port <= 65535:
            raise ValueError("upstream_port must be an integer in 1..65535")
        self.upstream_port = upstream_port
        self._port: int | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._sockets: set[socket.socket] = set()
        self.connected = threading.Event()
        self.error: Exception | None = None

    @property
    def port(self) -> int:
        if self._port is None:
            raise RuntimeError("start the proxy before reading its port")
        return self._port

    def _remember(self, sock: socket.socket) -> None:
        with self._lock:
            if self._stop.is_set():
                sock.close()
                raise OSError("proxy already closed")
            self._sockets.add(sock)

    def start(self) -> SITLProxy:
        if self._thread is not None or self._stop.is_set():
            raise RuntimeError("a SITLProxy instance can only be started once")
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            listener.settimeout(0.1)
            self._port = listener.getsockname()[1]
            self._remember(listener)
            self._thread = threading.Thread(target=self._run, args=(listener,),
                                            name=f"sitl-proxy-{self._port}", daemon=True)
            self._thread.start()
        except Exception:
            listener.close()
            self.cut()
            raise
        return self

    def _run(self, listener: socket.socket) -> None:
        try:
            while not self._stop.is_set():
                try:
                    client, _ = listener.accept()
                    break
                except socket.timeout:
                    continue
            else:
                return
            self._remember(client)
            client.settimeout(0.25)
            upstream = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._remember(upstream)
            upstream.settimeout(0.25)
            upstream.connect(("127.0.0.1", self.upstream_port))
            self.connected.set()
            peers = {client: upstream, upstream: client}
            while not self._stop.is_set():
                readable, _, _ = select.select(tuple(peers), (), (), 0.1)
                for source in readable:
                    chunk = source.recv(65536)
                    if not chunk:
                        return
                    peers[source].sendall(chunk)
        except (OSError, ValueError) as exc:
            if not self._stop.is_set():
                self.error = exc
        finally:
            self._stop.set()
            self._close_sockets()

    def _close_sockets(self) -> None:
        with self._lock:
            sockets = tuple(self._sockets)
            self._sockets.clear()
        for sock in sockets:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    def cut(self) -> None:
        """Close the listener and both directions, then join for at most 1 s."""
        self._stop.set()
        self._close_sockets()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread() and thread.ident is not None:
            thread.join(timeout=1.0)

    close = cut

    def __enter__(self) -> SITLProxy:
        return self.start()

    def __exit__(self, *_):
        self.cut()
