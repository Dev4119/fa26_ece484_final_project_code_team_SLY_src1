"""Start selected sensor drivers once and display their actual streams."""
import argparse
from contextlib import ExitStack
from datetime import datetime
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from e4_streams import DRIVERS, StreamMonitor


def devices(names):
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Node('sly_device_monitor')
    streams = StreamMonitor(node, [t for n in names for t in DRIVERS[n][0]])
    root = Path(os.environ.get('SLY_SESSION_DIR', 'results/e4'))
    out = root / datetime.now().strftime('devices_%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with ExitStack() as files:
        owned = {}
        reported_exits = set()
        try:
            # Kernel locks also cover the launcher's discovery/startup race.
            locks = {}
            for name in names:
                lock = files.enter_context((root / ('.driver_' + name + '.lock')).open('a'))
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    locks[name] = lock
                except BlockingIOError:
                    print('REUSE supervisor', name, flush=True)
            start = time.monotonic()
            while not stopping and time.monotonic() - start < 1.5:
                rclpy.spin_once(node, timeout_sec=.05)
            for name in locks:
                topics, cmd = DRIVERS[name]
                if stopping:
                    break
                if any(node.count_publishers(t) for t in topics):
                    print('REUSE existing publisher', name, flush=True)
                    continue
                log = files.enter_context((out / (name + '.log')).open('w'))
                try:
                    owned[name] = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                except OSError as exc:
                    print('DEVICE_START_FAILED', name, str(exc), flush=True)
                    continue
                print('START', name, log.name, flush=True)
            next_report = 0.
            while not stopping:
                rclpy.spin_once(node, timeout_sec=.03)
                for name, child in owned.items():
                    if child.poll() is not None and name not in reported_exits:
                        reported_exits.add(name)
                        print('DEVICE_EXIT', name, child.returncode, out/(name+'.log'), flush=True)
                if time.monotonic() < next_report:
                    continue
                next_report = time.monotonic() + 2.
                for topic, hz, age, reason in streams.measures():
                    rate = f'{hz:.1f}Hz' if hz is not None else '--Hz'
                    last = f'{age:.3f}s' if age is not None else '--s'
                    recent = streams.samples[topic]
                    stamp = f'{recent[-1][1]:.6f}' if recent else '--'
                    print(topic, reason, rate, 'stamp', stamp, 'age', last, flush=True)
        finally:
            for child in owned.values():
                if child.poll() is None:
                    os.killpg(child.pid, signal.SIGINT)
            for child in owned.values():
                try:
                    child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=5)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('names', nargs='*', metavar='camera|ouster|dbw')
    names = parser.parse_args().names or list(DRIVERS)
    if any(n not in DRIVERS for n in names):
        parser.error('Available devices: camera, ouster, dbw')
    devices(list(dict.fromkeys(names)))
