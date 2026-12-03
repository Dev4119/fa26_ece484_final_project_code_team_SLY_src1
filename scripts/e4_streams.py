"""Common GEM07 device inventory and passive timestamp monitoring."""
from collections import deque
import struct
import time

from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Path
from pacmod2_msgs.msg import GlobalRpt, SystemRptFloat, SystemRptInt, VehicleSpeedRpt
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

PAC_REPORTS = ['/pacmod/'+k+'_rpt' for k in ('vehicle_speed', 'global', 'steering', 'brake', 'shift')]
PAC_CMDS = ['/pacmod/'+k+'_cmd' for k in ('global', 'steering', 'accel', 'brake', 'shift')]
RGB, INFO, CLOUD = '/oak/rgb/image_raw', '/oak/rgb/camera_info', '/ouster/points'
SENSORS = [RGB, INFO, CLOUD, *PAC_REPORTS]
TYPES = dict(zip(SENSORS, (Image, CameraInfo, PointCloud2, VehicleSpeedRpt, GlobalRpt,
                            SystemRptFloat, SystemRptFloat, SystemRptInt)))
TYPES.update({'/sly/lane/status': DiagnosticArray, '/sly/lane/local_path': Path,
              '/sly/control/request': AckermannDriveStamped, '/sly/objects/stop_observations': DiagnosticArray})
DRIVERS = {
    'camera': ([RGB, INFO], ['ros2', 'launch', 'depthai_ros_driver', 'rgbd_pcl.launch.py', 'parent_frame:=oak_link']),
    'ouster': ([CLOUD], ['ros2', 'launch', 'basic_launch', 'ouster_driver.launch.py']),
    'dbw': (PAC_REPORTS, ['ros2', 'launch', 'basic_launch', 'dbw_only.launch.py']),
}


class StreamMonitor:
    def __init__(self, node, topics):
        self.node = node
        self.samples = {topic: deque(maxlen=20) for topic in topics}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic in topics:
            node.create_subscription(TYPES[topic], topic, lambda data, t=topic: self.receive(t, data), qos, raw=True)

    def receive(self, topic, data):
        # Every monitored interface begins with Header. Read only its CDR timestamp;
        # materializing an additional Python image/PointCloud2 at sensor rate is costly.
        if len(data) < 12 or data[:2] not in (b'\x00\x00', b'\x00\x01'):
            return
        seconds, nanos = struct.unpack_from('<iI' if data[1] else '>iI', data, 4)
        if not 0 <= nanos < 1000000000:
            return
        self.samples[topic].append((time.monotonic(), seconds + nanos * 1e-9))

    def lane_timing(self):
        topics=(RGB,INFO,'/sly/lane/status','/sly/lane/local_path','/sly/control/request')
        now=self.node.get_clock().now().nanoseconds*1e-9
        wall=time.monotonic()
        timing={}
        for key in topics:
            recent=self.samples.get(key)
            if recent:
                rx,stamp=recent[-1]
                timing[key]=dict(stamp_s=stamp,source_age_s=now-stamp,receipt_age_s=wall-rx)
            else:
                timing[key]=None
        missing=[k for k,v in timing.items() if v is None]
        stale={k:v['stamp_s'] for k,v in timing.items() if v and now-v['stamp_s']>.5}
        oldest=min(stale.values()) if stale else None
        return dict(never_seen=missing,first_expired=[k for k,v in stale.items() if v==oldest],
                    latest_by_topic=timing)

    def measures(self):
        now = self.node.get_clock().now().nanoseconds * 1e-9
        for topic, samples in self.samples.items():
            if not samples:
                yield topic, None, None, 'NO_DATA'
                continue
            age = now - samples[-1][1]
            elapsed = samples[-1][0] - samples[0][0]
            hz = (len(samples) - 1) / elapsed if elapsed > 0 else None
            fresh = -.05 <= age <= .5 and time.monotonic() - samples[-1][0] <= .5
            yield topic, hz, age, 'OK' if fresh else 'STALE'

    def first_failure(self):
        return next((f'{reason} {topic}' for topic, _, _, reason in self.measures() if reason != 'OK'), '')
