"""Local foreground run/stop client and nonblocking GEM07 adapter endpoint (Linux)."""
import os
import signal
import socket
import struct
import sys
import time

TIMEOUT = .35


def address():
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    return f'\0sly.gem07.terminal.{os.getuid()}.{domain}'


def packet(action):
    return f'{action} {time.monotonic_ns()}'.encode('ascii')


class TerminalLink:
    """One local client. Only the first fresh START may request engagement."""
    def __init__(self):
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.listener.setblocking(False)
        self.listener.bind(address())
        self.listener.listen(2)
        self.peer = None
        self.last = 0.
        self.started = False

    def connected(self):
        return self.started and 0 <= time.monotonic() - self.last <= TIMEOUT

    def drop(self):
        if self.peer is not None:
            self.peer.close()
        was_started = self.started
        self.peer = None
        self.started = False
        return was_started

    def poll(self, arm):
        """Return a stop reason on orderly withdrawal or loss of a granted connection."""
        now = time.monotonic()
        if self.peer is not None and now - self.last > TIMEOUT:
            return 'TERMINAL_LOST' if self.drop() else None
        try:
            incoming, _ = self.listener.accept()
        except BlockingIOError:
            pass
        else:
            uid = struct.unpack('3i', incoming.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))[1]
            if uid != os.getuid() or self.peer is not None:
                incoming.close()
            else:
                incoming.setblocking(False)
                self.peer, self.last = incoming, now
        if self.peer is None:
            return None
        try:
            data = self.peer.recv(80)
            if data == b'STOP':
                return 'OPERATOR_STOP' if self.drop() else None
            action, stamp = data.split()
            stamp = int(stamp) / 1e9
            if not 0 <= time.monotonic()-stamp <= TIMEOUT:
                raise ValueError('stale terminal packet')
            if not self.started and action == b'START':
                self.started, self.last = True, stamp
                ok, reason = arm()
                self.peer.send((('OK ' if ok else 'REFUSED ')+reason).encode())
                if not ok:
                    self.drop()
            elif self.started and action == b'LIVE' and stamp > self.last:
                self.last = stamp
            else:
                raise ValueError('unexpected terminal packet')
        except BlockingIOError:
            pass
        except (OSError, ValueError):
            return 'TERMINAL_LOST' if self.drop() else None
        return None

    def close(self):
        self.drop()
        self.listener.close()


def main():
    if not (sys.stdin.isatty() and sys.stdout.isatty()) or any(
            os.getenv(k) for k in ('SSH_CONNECTION', 'SSH_TTY', 'TMUX', 'STY')):
        raise SystemExit('请在车内本机的前台终端运行。')
    fd = sys.stdin.fileno()
    def foreground():
        return os.tcgetpgrp(fd) == os.getpgrp()
    if not foreground():
        raise SystemExit('终端不在前台。')
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as sock:
        try:
            sock.settimeout(TIMEOUT)
            sock.connect(address())
            sock.sendall(packet('START'))
            reply = sock.recv(256).decode()
            if not reply.startswith('OK '):
                raise SystemExit(reply or '许可连接已关闭。')
            print('使能请求已接受。驾驶员留在驾驶位；Ctrl+C 请求停车。', flush=True)
            while foreground():
                sock.sendall(packet('LIVE'))
                time.sleep(.08)
        except KeyboardInterrupt:
            pass
        except (TimeoutError, OSError) as exc:
            raise SystemExit(f'许可连接失败或已结束：{exc}。请核对 session 终端。') from exc
        finally:
            try:
                sock.sendall(b'STOP')
                print('已发出停车请求，请在会话终端确认停车和空挡。', flush=True)
            except OSError:
                pass


if __name__ == '__main__':
    main()
