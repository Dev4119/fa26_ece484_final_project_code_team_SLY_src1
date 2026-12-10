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


def operator_address():
    from hashlib import sha256
    directory = os.environ.get("SLY_SESSION_DIR")
    suffix = "." + sha256(os.fsencode(os.path.realpath(directory))).hexdigest()[:16] if directory else ""
    return address() + ".operator" + suffix


def packet(action):
    return f'{action} {time.monotonic_ns()}'.encode('ascii')


class TerminalLink:
    """One local client. Only the first fresh START may request engagement."""
    def __init__(self, endpoint=None):
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.listener.setblocking(False)
        self.listener.bind(address() if endpoint is None else endpoint)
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


class OperatorLink(TerminalLink):
    """One local keyboard owner; stale input, disconnect and focus loss revoke."""
    def __init__(self):
        super().__init__(operator_address())
        self.keys = frozenset()
        self.braked = False

    def drop(self):
        self.keys = frozenset()
        self.braked = False
        return super().drop()

    def poll(self, arm, resume):
        now = time.monotonic()
        if self.peer is not None and now - self.last > TIMEOUT:
            return 'OPERATOR_LOST' if self.drop() else None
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
            # Process queued releases before selecting any positive command.
            for _ in range(32):
                msg = self.peer.recv(80)
                if msg == b'STOP':
                    return 'OPERATOR_STOP' if self.drop() else None
                action, raw_stamp = msg.split()
                stamp = int(raw_stamp) / 1e9
                if not 0 <= time.monotonic()-stamp <= TIMEOUT or (self.started and stamp <= self.last):
                    raise ValueError('invalid input time')
                self.last = stamp
                if not self.started and action == b'START':
                    self.started = True
                    ok, reason = arm()
                    self.peer.send((('OK ' if ok else 'REFUSED ')+reason).encode())
                    if not ok:
                        self.drop()
                        return None
                elif self.started and action.startswith(b'KEYS:'):
                    keys = frozenset(action[5:].decode('ascii'))
                    if not keys <= frozenset('WASD'):
                        raise ValueError('invalid held keys')
                    self.keys = keys
                    if 'S' in keys:
                        self.braked = True
                elif self.started and action == b'BRAKE':
                    self.braked = True
                elif self.started and action == b'RESUME':
                    ok, reason = (False, 'RELEASE_HELD_KEYS') if self.keys else resume()
                    if ok:
                        self.braked = False
                    self.peer.send(b'RESUMED' if ok else ('RESUME_REFUSED '+reason).encode())
                else:
                    raise ValueError('unexpected operator packet')
            raise ValueError('operator packet flood')
        except BlockingIOError:
            return None
        except (OSError, ValueError):
            return 'OPERATOR_LOST' if self.drop() else None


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
