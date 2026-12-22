"""UDP receive helper shared by mock_drone.py, mock_app.py, and link_shaper.py."""

from __future__ import annotations

import socket


def recv(sock: socket.socket, size: int):
    """One datagram as (data, address), or None when nothing is waiting.

    On Windows an unconnected UDP socket reports an ICMP port-unreachable from one of its earlier sends as
    WSAECONNRESET (10054) on the next receive, for example after the app on the other end quit. That says nothing
    about this socket, so it counts as nothing waiting instead of ending the tool.
    """
    try:
        return sock.recvfrom(size)
    except (socket.timeout, BlockingIOError, ConnectionResetError, ConnectionRefusedError):
        return None
