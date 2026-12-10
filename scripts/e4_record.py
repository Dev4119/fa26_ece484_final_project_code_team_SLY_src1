"""Operator-started, size-split bag. This process has no control interfaces."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

from e4_streams import CLOUD, INFO, PAC_CMDS, PAC_REPORTS, RGB

RESERVE = 2 << 30
LITE = [*PAC_REPORTS, *PAC_CMDS, '/sly/lane/status', '/sly/lane/local_path', '/sly/lane/footprint_status',
        '/sly/lane/path_frame', '/sly/auto/frame', '/sly/control/startup_event', '/sly/control/request', '/sly/control/status', '/sly/objects/observations', '/sly/objects/raw_candidates',
        '/sly/objects/timing', '/sly/objects/model_status', '/sly/session/ready', '/sly/session/alive',
        '/sly/objects/stop_observations', '/sly/objects/branch_status', '/sly/lane/cache_preview']
PROFILES = {'lite': LITE, 'vision': LITE + [RGB, INFO],
            'fusion': LITE + [RGB, INFO, CLOUD, '/tf', '/tf_static', '/ouster/imu']}


def topics_for(profile, add, exclude):
    return [t for t in dict.fromkeys([*PROFILES[profile], *add]) if t not in exclude]


def record(profile, topics, root, *, reserve=RESERVE):
    out = root / datetime.now().strftime('record_' + profile + '_%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True)
    print('Topics requested:', *topics, sep='\n  ', flush=True)
    if shutil.disk_usage(out).free <= reserve:
        raise RuntimeError(f'INSUFFICIENT_DISK_SPACE {out}')
    path = out / 'bag'
    print('Saving to', path, flush=True)
    ending = False

    def stop(*_):
        nonlocal ending
        ending = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    # rosbag2 reports the exact topics it subscribes to in this terminal.
    proc = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'sqlite3', '--max-bag-size', str(1 << 30),
                             '-o', str(path), *topics], start_new_session=True)
    total = 0
    last = time.monotonic()
    disk_low = False
    try:
        while not ending and proc.poll() is None:
            time.sleep(.2)
            now = time.monotonic()
            if now - last < 1:
                continue
            size = sum(f.stat().st_size for f in path.glob('*') if f.is_file())
            free = shutil.disk_usage(out).free
            print(f'{profile}  {(size-total)/(now-last)/1e6:.1f} MB/s  free {free/(1<<30):.1f} GiB', flush=True)
            total, last = size, now
            if free <= reserve:
                print('DISK_RESERVE_REACHED', path, flush=True)
                disk_low = True
                break
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=60)
    if proc.returncode != 0 or not (path / 'metadata.yaml').is_file():
        raise RuntimeError(f'RECORDER_NOT_FINALIZED {proc.returncode} {path}')
    import yaml
    info = yaml.safe_load((path/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']:t['message_count'] for t in info['topics_with_message_count']}
    print('Finalized', path, 'messages by topic', counts, flush=True)
    if disk_low:
        raise RuntimeError('RECORDING_STOPPED_AT_DISK_RESERVE')


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('profile', choices=PROFILES)
    p.add_argument('--add', action='append', default=[], metavar='TOPIC')
    p.add_argument('--exclude', action='append', default=[], metavar='TOPIC')
    args = p.parse_args()
    topics = topics_for(args.profile, args.add, args.exclude)
    if not topics or any(not t.startswith('/') for t in [*topics,*args.exclude]):
        p.error('Select at least one topic and use absolute ROS topic names.')
    record(args.profile, topics, Path(os.environ.get('SLY_SESSION_DIR', 'results/e4')))
