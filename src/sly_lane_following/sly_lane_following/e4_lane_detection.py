"""OAK RGB and CameraInfo -> one acquisition-stamped, rectified mask observation."""
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from sly_lane_interfaces.msg import StampedLaneMask
from std_msgs.msg import Header

from .node import LaneNode, camera_dict, main as run


class RecognitionNode(LaneNode):
    node_name = 'sly_lane_detection'
    reset_topic = '/sly/lane/detection_reset'
    default_config = 'real_enet.yaml'

    def configure_io(self, qos):
        self.output = self.create_publisher(StampedLaneMask, '/sly/lane/evidence', 1)
        if not self.declare_parameter('match_camera_qos', False).value:
            self.subscribe_camera(qos)
            return
        self.camera_inputs = {}
        self.refresh_camera_qos(qos)
        self.create_timer(1., lambda: self.refresh_camera_qos(qos))

    def refresh_camera_qos(self, fallback):
        for parameter, message, callback in (
                ('image_topic', Image, self.on_image),
                ('camera_info_topic', CameraInfo, self.on_info)):
            topic = self.get_parameter(parameter).value
            publishers = self.get_publishers_info_by_topic(topic)
            previous = self.camera_inputs.get(topic)
            if not publishers and previous:
                continue
            reliability = fallback.reliability
            if publishers:
                reliable = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in publishers)
                reliability = ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT
            if previous and previous[0] == reliability:
                continue
            qos = QoSProfile(depth=fallback.depth, reliability=reliability, durability=fallback.durability)
            if previous:
                self.destroy_subscription(previous[1])
            subscription = self.create_subscription(message, topic, callback, qos)
            self.camera_inputs[topic] = reliability, subscription
            self.get_logger().info(f'Camera input {topic} uses {reliability.name}')

    def process_camera_frame(self, raw, info, stamp, header):
        self.detector.configure_image(raw, camera_dict(info))
        rectified, mask = self.detector.segment(raw)
        msg = StampedLaneMask(header=header, reason='OK', camera=info,
                              rectified=self.bridge.cv2_to_imgmsg(rectified, 'bgr8'),
                              mask=self.bridge.cv2_to_imgmsg(mask, 'mono8'))
        msg.rectified.header = msg.mask.header = header
        self.output.publish(msg)

    def failure(self, reason, header=None, image=None, detail=''):
        if header is None:
            reason = 'NO_IMAGE' if reason == 'STALE_IMAGE' else reason
            header = Header()
        self.output.publish(StampedLaneMask(header=header, reason=reason))
        if reason != self.last_reason:
            self.get_logger().warning(f'{reason} {detail}'.strip())
            self.last_reason = reason


def main(args=None):
    run(args, node_type=RecognitionNode)


if __name__ == '__main__':
    main()
