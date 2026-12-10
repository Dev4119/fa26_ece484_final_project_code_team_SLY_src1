"""Rear-axle motion and finite path preview from timestamped GEM07 feedback."""
from bisect import bisect_right
from collections import deque
import math

import numpy as np

from .finite_path import FinitePathCache, PathCommand


def front_angle(wheel):
    """Inverse of the monotone official front_to_steering_wheel mapping."""
    degrees = abs(math.degrees(wheel))
    if not math.isfinite(degrees) or degrees > 21.775*35-.1084*35**2:
        raise ValueError('STEERING_FEEDBACK_RANGE')
    return math.copysign(math.radians(2*degrees/(21.775+math.sqrt(21.775**2-4*.1084*degrees))), wheel)


class MeasuredPath:
    def __init__(self, cfg):
        self.cfg = cfg
        self.wheelbase = cfg['wheelbase']
        self.samples = deque(maxlen=800)
        self.gear = deque(maxlen=64)
        self.wheel = deque(maxlen=128)
        self.gyro = deque(maxlen=128)
        self.camera = None
        self.camera_stamp = None
        self.reference = None
        self.simulation = False
        self.imu_observation = None
        self.command = PathCommand(cfg)

    @staticmethod
    def prior(queue, stamp):
        for t, value in reversed(queue):
            if t <= stamp:
                if stamp-t <= .1:
                    return value
                break
        return None

    def speed(self, stamp, speed):
        gear = self.prior(self.gear, stamp)
        angle = self.prior(self.wheel, stamp)
        if self.samples and stamp <= self.samples[-1][0]:
            if stamp == self.samples[-1][0]:
                return None
            self.samples.clear()
            self.reference = None
        if gear != 3 or angle is None or not math.isfinite(speed) or speed < 0:
            self.samples.clear()
            self.reference = None
            return None
        try:
            delta = front_angle(angle)
        except ValueError:
            self.samples.clear()
            self.reference = None
            return None
        yaw_rate = speed*math.tan(delta)/self.wheelbase
        gyro = self.prior(self.gyro, stamp)
        self.samples.append((stamp,speed,delta,None if gyro is None else abs(gyro-yaw_rate)))
        return yaw_rate

    def observe(self, stamp, path, epoch):
        if path is not None and len(path)>=2 and epoch is not None:
            self.reference = stamp, np.asarray(path, dtype=float).copy(), epoch

    def predict(self, now, *, active=False):
        if self.reference is None or not self.samples or self.camera is None:
            raise ValueError('CACHE_INPUT_MISSING')
        source, path, epoch = self.reference
        if not 0 < now-source <= 3. or not 0 <= now-self.samples[-1][0] <= .1:
            raise ValueError('CACHE_EXPIRED')
        if self.camera_stamp is None or abs(now-self.camera_stamp)>3.:
            raise ValueError('CAMERA_INFO_STALE')
        bounds = self.cfg.get('verified_cache_motion_bounds')
        if active and not (bounds or self.simulation):
            raise ValueError('MOTION_CALIBRATION_PENDING')
        cache, error = self._integrate(source, path, epoch, now, bounds)
        points, extra = cache.predict(round(now*1e9),'FRAME_DROPPED',conflict=False,motion_error_bound_m=error)
        out = self.command.compute(points,round(now*1e9),self.camera,extra)
        if not out['valid']:
            raise ValueError(out['reason'])
        out['motion_bound_verified'] = bool(bounds) or self.simulation
        return out

    def align_identity(self, reference, stamp):
        """Move historical paint into the candidate frame only for comparison."""
        source, path, epoch = reference
        if not 0 < stamp-source < 20.:
            raise ValueError('IDENTITY_REFERENCE_EXPIRED')
        cache, error = self._integrate(source, path, epoch, stamp, self.cfg.get('verified_cache_motion_bounds'))
        if error > .1 or cache.travel > 1.25 or abs(cache.pose[2]) > math.radians(10):
            raise ValueError('IDENTITY_MOTION_TOO_LARGE')
        x, y, yaw = cache.pose
        c, s = math.cos(yaw), math.sin(yaw)
        return (np.asarray(path)-[x,y]) @ np.array([[c,-s],[s,c]])

    def align_turn(self, source, path, stamp, sign, width):
        """Compare a measured incoming arc within one lane width of travel."""
        if not 0 < stamp-source < 5. or not self.samples or stamp-self.samples[-1][0] > .1:
            raise ValueError('TURN_MOTION_STALE')
        cache, error = self._integrate(source,path,'turn',stamp,self.cfg.get('verified_cache_motion_bounds'))
        x,y,yaw = cache.pose
        if error > .1 or cache.travel > width or not math.radians(2) <= sign*yaw <= math.radians(35):
            raise ValueError('TURN_MOTION_INCONSISTENT')
        c,s = math.cos(yaw),math.sin(yaw)
        return (np.asarray(path)-[x,y]) @ np.array([[c,-s],[s,c]])

    def _integrate(self, source, path, epoch, now, bounds):
        samples = list(self.samples)
        start = bisect_right([row[0] for row in samples],source)-1
        if start < 0 or source-samples[start][0] > .1:
            raise ValueError('MOTION_TIME_GAP')
        cache = FinitePathCache(self.wheelbase,max_age_s=3.,max_travel_m=.6)
        cache.motion_stamp = round(source*1e9)
        cache.observe(path, cache.motion_stamp, {'epoch':epoch})
        last = source
        error = 0.
        current = samples[start]
        for end in [row for row in samples[start+1:] if row[0]<=now]+[(now,None,None,None)]:
            stop = end[0]
            if stop>last:
                t,v,angle,disagreement = current
                if stop-t>.1 or not cache.advance(round(stop*1e9),v,angle,round(t*1e9)):
                    raise ValueError('MOTION_TIME_GAP')
                if bounds:
                    dv, dw = (float(bounds[k]) for k in ('speed_error_mps','yaw_error_rps'))
                    if not (math.isfinite(dv) and math.isfinite(dw) and min(dv,dw)>0):
                        raise ValueError('MOTION_ERROR_UNKNOWN')
                    if disagreement is not None and disagreement>dw:
                        raise ValueError('MOTION_GYRO_DISAGREEMENT')
                    error += (dv+7*dw)*(stop-last)
                last = stop
            current = end
        return cache, error


def subscribe_camera(node,memory,topic):
    from sensor_msgs.msg import CameraInfo
    from rclpy.qos import qos_profile_sensor_data
    def camera(msg):
        memory.camera = dict(height=msg.height,width=msg.width,K=list(msg.k))
        memory.camera_stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    node.create_subscription(CameraInfo,topic,camera,qos_profile_sensor_data)


def subscribe(node, memory):
    from pacmod2_msgs.msg import SystemRptFloat, SystemRptInt, VehicleSpeedRpt
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    def stamp(msg):
        return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def imu(msg):
        memory.imu_observation = (stamp(msg), msg.header.frame_id, float(msg.angular_velocity.z))
        if msg.header.frame_id.lstrip('/') == memory.cfg.get('verified_upright_imu_frame'):
            memory.gyro.append((stamp(msg),msg.angular_velocity.z))

    subscribe_camera(node,memory,'/oak/rgb/camera_info')
    node.create_subscription(Imu,'/ouster/imu',imu,qos_profile_sensor_data)
    node.create_subscription(SystemRptInt,'/pacmod/shift_rpt',
                             lambda m:memory.gear.append((stamp(m),m.output)),10)
    node.create_subscription(SystemRptFloat,'/pacmod/steering_rpt',
                             lambda m:memory.wheel.append((stamp(m),m.output)),10)
    node.create_subscription(VehicleSpeedRpt,'/pacmod/vehicle_speed_rpt',
                             lambda m:memory.speed(stamp(m),m.vehicle_speed if m.vehicle_speed_valid else float('nan')),10)
