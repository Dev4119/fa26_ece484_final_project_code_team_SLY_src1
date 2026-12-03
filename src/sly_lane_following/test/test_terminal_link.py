"""Exercise the Linux control socket without ROS or vehicle hardware."""
import os
import socket
import time

from sly_lane_following import terminal_permit as term


def test_old_start_and_duplicate_terminal_cannot_arm(monkeypatch):
    monkeypatch.setattr(term, 'address', lambda: f'\0sly-test-{os.getpid()}')
    link = term.TerminalLink()
    arms = []
    def arm():
        arms.append(1)
        return True, 'accepted'
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as old:
            old.connect(term.address())
            old.send(b'START 0')
            assert link.poll(arm) is None
            assert arms == [] and not link.connected()
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as owner:
            owner.connect(term.address())
            owner.send(term.packet('START'))
            assert link.poll(arm) is None
            assert owner.recv(80).startswith(b'OK')
            with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as other:
                other.connect(term.address())
                link.poll(arm)
                assert other.recv(80) == b''
            assert arms == [1] and link.connected()
            # A backlog must never renew an expired connection.
            link.last = time.monotonic() - term.TIMEOUT - .01
            owner.send(term.packet('LIVE'))
            assert link.poll(arm) == 'TERMINAL_LOST'
            assert not link.connected()
    finally:
        link.close()
