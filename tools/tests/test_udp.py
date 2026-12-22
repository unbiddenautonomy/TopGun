"""tglp/udp.py: a receive that finds nothing, or a stale reset report, is not an error."""

import socket

from tglp import udp


class FakeSocket:
    def __init__(self, *results):
        self.results = list(results)

    def recvfrom(self, size):
        r = self.results.pop(0)
        if isinstance(r, BaseException):
            raise r
        return r


def test_reset_reports_and_timeouts_count_as_nothing_waiting():
    # WinError 10054 after the peer quit, as Windows raises it on an unconnected UDP socket.
    s = FakeSocket(ConnectionResetError(10054, "reset"), socket.timeout(), BlockingIOError(),
                   ConnectionRefusedError(), (b"x", ("127.0.0.1", 9)))
    assert [udp.recv(s, 2048) for _ in range(5)] == [None, None, None, None, (b"x", ("127.0.0.1", 9))]


def test_a_real_socket_keeps_working_after_its_peer_is_gone():
    a = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    b = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    a.bind(("127.0.0.1", 0))
    b.bind(("127.0.0.1", 0))
    gone = b.getsockname()
    b.close()
    a.settimeout(0.05)
    a.sendto(b"to nobody", gone)         # on Windows the ICMP reply turns the next receive into WSAECONNRESET
    assert udp.recv(a, 2048) is None
    c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    c.sendto(b"hello", a.getsockname())
    assert udp.recv(a, 2048)[0] == b"hello"
    a.close()
    c.close()
