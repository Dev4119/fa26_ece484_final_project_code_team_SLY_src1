"""Track a live or replayed metric path; never owns a PACMod publisher."""
import json
from pathlib import Path

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String

from .geometry import load_control_config
from .lane_frame import PathFollower
from .node import main as run


class PursuitNode(Node):
    def __init__(self):
        super().__init__('sly_pure_pursuit')
        default = Path(get_package_share_directory('sly_lane_following'))/'config/e4_pure_pursuit.yaml'
        config = self.declare_parameter('control_config', str(default)).value
        self.follower = PathFollower(load_control_config(config))
        self.output = self.create_publisher(String, '/sly/auto/frame', 2)
        self.request = None
        if not self.declare_parameter('perception_only', False).value:
            self.request = self.create_publisher(AckermannDriveStamped, '/sly/control/request', 2)
        self.create_subscription(String, '/sly/lane/path_frame', self.on_path, 2)
        self.last_stamp = None
        self.state = self.create_publisher(String, '/sly/auto/status', 2)
        self.create_timer(.2, self.report)
        self.valid = False
        self.last_clock = self.get_clock().now().nanoseconds

    def report(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_clock:
            self.follower.servo.reset()
            self.last_stamp = None
            self.valid = False
        self.last_clock = now
        fresh = self.last_stamp is not None and -.05e9 <= now-self.last_stamp <= 500_000_000
        self.state.publish(String(data='TRACKING' if self.valid and fresh else 'WAIT_LANE'))

    def on_path(self, msg):
        try:
            path = json.loads(msg.data)
            stamp = path['stamp_ns']
            if self.last_stamp is not None and (stamp < self.last_stamp or
                    (stamp == self.last_stamp and path['valid'])):
                return
            now = self.get_clock().now().nanoseconds
            frame = self.follower.follow(path, now)
            wire = json.dumps(frame, allow_nan=False)
            self.output.publish(String(data=wire))
            # A clock-skewed replay must not advance the watermark into the future.
            if stamp <= now + 50_000_000:
                self.last_stamp = stamp
            self.valid = frame['valid']
            if self.request is not None:
                request = AckermannDriveStamped()
                request.header.stamp.sec, request.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
                request.header.frame_id = frame['image_frame']
                request.drive.speed = frame['speed']
                request.drive.steering_angle = frame['steering_angle']
                self.request.publish(request)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            self.valid = False
            self.get_logger().warning(f'INVALID_PATH_FRAME {exc}', throttle_duration_sec=2.)


def main(args=None):
    run(args, node_type=PursuitNode)


if __name__ == '__main__':
    main()
