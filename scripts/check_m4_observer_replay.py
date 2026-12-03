"""Exercise the read-only e4 ROS observer on a short real rosbag2 approach."""
import argparse
import json
import os
import subprocess
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from sly_lane_following.m4_objects import ObjectObserver


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID', '0') == '0':
        parser.error('Use an isolated localhost ROS domain')
    args.out.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=['--ros-args', '-p', 'platform:=e4', '-p', 'device:=cuda', '-p', 'use_sim_time:=true'])
    node = ObjectObserver()
    frames = []

    def collect(message):
        objects = []
        for item in message.status:
            fields = {value.key: value.value for value in item.values}
            objects.append(dict(name=item.name, **fields))
        frames.append(dict(src_ns=message.header.stamp.sec * 10**9 + message.header.stamp.nanosec,
                           frame=message.header.frame_id, objects=objects))

    node.create_subscription(DiagnosticArray, '/sly/objects/observations', collect, 10)
    with (args.out / 'player.log').open('w') as log:
        command = ['ros2', 'bag', 'play', str(args.bag), '--clock', '30', '--start-offset', '70',
                   '--playback-duration', '7', '--rate', '0.5', '--delay', '1',
                   '--topics', '/oak/rgb/image_raw', '/oak/rgb/camera_info', '/ouster/points']
        with subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT) as player:
            try:
                deadline = time.monotonic() + 65
                while player.poll() is None and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.1)
                if player.poll() != 0:
                    raise RuntimeError('Bag playback did not complete; inspect player.log')
                drain = time.monotonic() + 1
                while time.monotonic() < drain:
                    rclpy.spin_once(node, timeout_sec=.05)
            finally:
                if player.poll() is None:
                    player.terminate()
                node.close()
                node.destroy_node()
                rclpy.try_shutdown()
    (args.out / 'observations.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in frames))
    valid = [obj for row in frames for obj in row['objects']
             if obj['name'] == 'stop sign' and obj['valid'] == 'true']
    scans = {obj['range_scan_stamp_ns'] for obj in valid}
    summary = dict(frames=len(frames), valid_face_frames=len(valid), unique_valid_scans=len(scans),
                   minimum_x_m=min((float(obj['forward_m']) for obj in valid), default=None),
                   maximum_x_m=max((float(obj['forward_m']) for obj in valid), default=None),
                   passed=len(scans) >= 3)
    (args.out / 'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(summary)
    if not summary['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()

