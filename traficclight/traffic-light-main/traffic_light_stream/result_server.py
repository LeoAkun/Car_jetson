"""Non-blocking latest-result TCP service for the navigation bridge."""

import socket
import threading
import time
from typing import Callable

from .result_protocol import encode_result


LogMessage = Callable[[str], None]


def _default_log(message: str) -> None:
    print(message, flush=True)


class ResultServer:
    """Send NDJSON results without allowing a slow client to block inference.

    There is one bridge client at a time.  At normal rates every result is sent;
    if publishing outruns the TCP client, the unsent value is replaced with the
    newest observation.  Values produced with no client connected are dropped.
    """

    def __init__(
        self,
        host: str,
        port: int,
        send_timeout: float = 2.0,
        log: LogMessage = _default_log,
    ):
        if send_timeout <= 0:
            raise ValueError("send_timeout must be greater than zero")
        self.host = host
        self.port = port
        self.send_timeout = send_timeout
        self.log = log

        self._condition = threading.Condition()
        self._stop_event = threading.Event()
        self._listener: socket.socket | None = None
        self._client: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._pending: tuple[int, bytes] | None = None
        self._next_sequence = 0
        self._delivered_sequence = 0

    @property
    def address(self):
        listener = self._listener
        if listener is None:
            return None
        return listener.getsockname()

    def start(self):
        if self._thread is not None:
            raise RuntimeError("result server has already been started")

        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((self.host, self.port))
            listener.listen(1)
            listener.settimeout(0.5)
        except BaseException:
            listener.close()
            raise

        self._listener = listener
        self._thread = threading.Thread(
            target=self._serve,
            name="traffic-light-result-server",
            daemon=False,
        )
        self._thread.start()
        bound_host, bound_port = listener.getsockname()[:2]
        self.log(f"result listener ready: {bound_host}:{bound_port}")
        return self

    def publish(self, result: dict) -> bool:
        """Queue the newest result and return whether a client accepted it."""

        payload = encode_result(result)
        with self._condition:
            if self._stop_event.is_set() or self._client is None:
                return False
            self._next_sequence += 1
            self._pending = (self._next_sequence, payload)
            self._condition.notify_all()
            return True

    def wait_for_client(self, timeout: float) -> bool:
        """Wait until the navigation bridge is connected."""

        if timeout < 0:
            raise ValueError("timeout must not be negative")
        deadline = time.monotonic() + timeout
        with self._condition:
            while self._client is None and not self._stop_event.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._condition.wait(remaining)
            return self._client is not None

    def flush(self, timeout: float) -> bool:
        """Wait for the newest queued result to be sent."""

        if timeout < 0:
            raise ValueError("timeout must not be negative")
        deadline = time.monotonic() + timeout
        with self._condition:
            target = self._pending[0] if self._pending is not None else self._next_sequence
            while self._delivered_sequence < target:
                if self._client is None:
                    return False
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._condition.wait(remaining)
            return True

    def stop(self, join_timeout: float = 3.0) -> None:
        if join_timeout <= 0:
            raise ValueError("join_timeout must be greater than zero")

        self._stop_event.set()
        with self._condition:
            listener = self._listener
            client = self._client
            self._condition.notify_all()

        self._shutdown_socket(client)
        self._shutdown_socket(listener)

        thread = self._thread
        if thread is not None:
            thread.join(join_timeout)
            if thread.is_alive():
                raise RuntimeError("result server thread did not stop")

        with self._condition:
            self._listener = None
            self._client = None
            self._pending = None
            self._condition.notify_all()

    @staticmethod
    def _shutdown_socket(sock: socket.socket | None) -> None:
        if sock is None:
            return
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass

    def _serve(self) -> None:
        listener = self._listener
        if listener is None:
            return

        while not self._stop_event.is_set():
            try:
                connection, address = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                if self._stop_event.is_set():
                    break
                self.log("result listener failed while accepting a client")
                continue

            peer = f"{address[0]}:{address[1]}"
            try:
                connection.settimeout(self.send_timeout)
                connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self._condition:
                    if self._stop_event.is_set():
                        break
                    self._client = connection
                    self._pending = None
                    self._condition.notify_all()
                self.log(f"result client connected: {peer}")
                self._serve_client(connection)
            except (BrokenPipeError, ConnectionResetError, socket.timeout, OSError) as error:
                if not self._stop_event.is_set():
                    self.log(f"result client send failed: peer={peer} error={error}")
            finally:
                with self._condition:
                    if self._client is connection:
                        self._client = None
                    self._pending = None
                    self._condition.notify_all()
                self._shutdown_socket(connection)
                if not self._stop_event.is_set():
                    self.log(f"result client disconnected: {peer}")

    def _serve_client(self, connection: socket.socket) -> None:
        while not self._stop_event.is_set():
            with self._condition:
                while self._pending is None and not self._stop_event.is_set():
                    self._condition.wait(0.5)
                if self._stop_event.is_set():
                    return
                sequence, payload = self._pending
                self._pending = None

            connection.sendall(payload)

            with self._condition:
                self._delivered_sequence = max(self._delivered_sequence, sequence)
                self._condition.notify_all()
