"""Track boundary identities, project a centerline, and report observation support."""
from collections import OrderedDict
import json
from uuid import uuid4

import cv2
from cv_bridge import CvBridgeError
from sly_lane_interfaces.msg import StampedLaneMask
from std_msgs.msg import Header, String

from .lane_frame import current_paint_spans, path_frame
from .node import LaneNode, camera_dict, main as run, stamp_ns


class CenterlineNode(LaneNode):
    node_name = 'sly_centerline'
    default_config = 'real_enet.yaml'
    default_control = 'e4_pure_pursuit.yaml'
    path_only = True
    load_mask = False

    def configure_io(self, qos):
        self.configure_outputs()
        self.island_motion = None
        if (self.servo and self.servo.cfg.get('field_island_turn') and
                self.servo.cfg.get('geometry_source') == 'official_e4_and_depthai_nominal_no_eeprom'):
            from .e4_continuation import MeasuredPath, subscribe
            self.island_motion = self.shadow
            if self.island_motion is None:
                memory = MeasuredPath(self.servo.cfg)
                try:
                    subscribe(self, memory)
                except ModuleNotFoundError as exc:
                    if exc.name != 'pacmod2_msgs':
                        raise
                    self.get_logger().warning('PACMod messages unavailable for island boundary handoff')
                else:
                    self.island_motion = memory
        self.source_epoch = uuid4().hex
        self.path_frames = self.create_publisher(String, '/sly/lane/path_frame', 2)
        self.create_subscription(StampedLaneMask, '/sly/lane/evidence', self.on_evidence, 1)
        self.create_subscription(String, '/sly/auto/frame', self.on_target, 2)
        self.debug_frames = OrderedDict()

    def reset(self):
        super().reset()
        self.source_epoch = uuid4().hex
        self.last_path_image = None
        self.debug_frames.clear()

    def tick(self):
        now = self.check_clock()
        if now-self.last_received > self.timeout*1e9 and not self.timeout_sent:
            self.timeout_sent = True
            self.failure('STALE_IMAGE' if self.last_header else 'NO_IMAGE',
                         self.last_header or Header())

    def on_evidence(self, msg):
        now = self.check_clock()
        stamp = stamp_ns(msg.header)
        if self.last_processed is not None and stamp < self.last_processed:
            return
        if msg.reason != 'OK':
            self.failure(msg.reason, msg.header)
            return
        if self.last_processed == stamp:
            return
        self.last_received = now
        self.timeout_sent = False
        self.last_header = msg.header
        if not -.05e9 <= now-stamp <= self.timeout*1e9:
            self.failure('STALE_IMAGE_HEADER', msg.header)
            return
        self.last_processed = stamp
        if any(part.header != msg.header for part in (msg.camera, msg.rectified, msg.mask)):
            self.failure('CAMERA_INFO_FRAME_MISMATCH', msg.header)
            return
        try:
            rectified = self.bridge.imgmsg_to_cv2(msg.rectified, 'bgr8')
            mask = self.bridge.imgmsg_to_cv2(msg.mask, 'mono8')
            self.current_camera = camera_dict(msg.camera)
            self.current_mask = mask
            self.process_camera_frame(rectified, msg.camera, stamp, msg.header, observed_mask=mask)
        except (ValueError, TypeError, CvBridgeError, cv2.error) as exc:
            self.failure('PROCESSING_ERROR', msg.header, detail=str(exc))

    def publish(self, result, header, debug=None):
        generation = getattr(self.servo.corridor, 'epoch', 0)
        epoch = f'{self.source_epoch}:{generation}'
        control = result.get('control', {})
        if control.get('metric_valid') and control.get('observation_mode') not in ('predicted_cached_path', 'field_turn_reference'):
            sides = getattr(self.servo.corridor, 'ids', dict(zip(('left', 'right'), result.get('selected', []))))
            if control.get('resolved_pair'):
                sides = dict(zip(('left', 'right'), control['resolved_pair']))
            roles = {identity: side for side, identity in sides.items()
                     if control.get('observed_id', identity) == identity}
            if control.get('observed_role'):
                roles = {control['observed_id']: control['observed_role']}
            candidates = result.get('candidates', [])
            measured = control.pop('observed_pixels', None)
            if measured is not None:
                candidates = [dict(id=control['observed_id'], knots=measured)]
            result['observed_paint_x_m'] = current_paint_spans(
                candidates, roles, self.servo.projector,
                self.current_camera, self.current_mask, self.detector.cfg['row_step'])
        frame = path_frame(stamp_ns(header), header.frame_id, result, epoch)
        if control.get('turn_evidence') == 'motion_matched_island':
            frame['handoff_evidence'] = dict(current_side=control['observed_role'],
                                             opposite_observation_ns=control['opposite_observation_ns'])
        if frame['valid'] and frame['mode']=='field_turn_reference':
            frame['source']='registered_reference'
            frame['reference_stamp_ns']=control['reference_stamp_ns']
            frame['epoch']=f"{self.source_epoch}:{control['reference_epoch']}"
            frame['observed_paint_x_m']={}
        if debug is not None and frame['valid'] and self.debug_pub.get_subscription_count():
            self.debug_frames[frame['stamp_ns']] = (header, self.current_camera, debug)
            while len(self.debug_frames) > 3:
                self.debug_frames.popitem(last=False)
        self.path_frames.publish(String(data=json.dumps(frame, allow_nan=False)))
        super().publish(result, header, debug)

    def on_target(self, msg):
        # Display only. Control and the published centerline never wait for the overlay.
        if not self.debug_frames:
            return
        try:
            frame = json.loads(msg.data)
            sample = self.debug_frames.pop(frame['stamp_ns'], None)
            if not sample or not frame.get('valid') or not frame.get('target_rear_m'):
                return
            if self.debug_frames and frame['stamp_ns'] < max(self.debug_frames):
                return
            header, camera, image = sample
            target = self.servo.projector.image([frame['target_rear_m']], camera)[0]
            cv2.circle(image, tuple(int(x) for x in target), 7, (255, 0, 255), 2)
            label = f"Pure Pursuit  v={frame['speed']:.2f}  steer={frame['steering_angle']:.3f}"
            cv2.putText(image, label, (10, image.shape[0]-15), cv2.FONT_HERSHEY_SIMPLEX,
                        .5, (255,255,255), 1)
            overlay = self.bridge.cv2_to_imgmsg(image, 'bgr8')
            overlay.header = header
            self.debug_pub.publish(overlay)
        except (TypeError, KeyError, ValueError, OverflowError, cv2.error):
            self.get_logger().warning('INVALID_TARGET_OVERLAY', throttle_duration_sec=2.)


def main(args=None):
    run(args, node_type=CenterlineNode)


if __name__ == '__main__':
    main()
