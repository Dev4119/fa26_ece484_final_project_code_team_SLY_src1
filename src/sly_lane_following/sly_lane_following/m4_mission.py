"""Highbay-only traffic behavior. All positions in metres; positive y is left."""
from typing import Optional
from dataclasses import dataclass
import math
from statistics import median

FRONT = 1.442002    # base_link to most forward collision point, simulated GEM
REAR = 0.87         # base_link lies ahead of the rear-axle path reference
MAX_AGE = 0.5
LANE_INPUT_DELAYS = frozenset({'STALE_IMAGE','STALE_IMAGE_HEADER','CAMERA_INFO_MISSING'})
NO_LANE = {'NO_SUPPORTED_EGO_PAIR', 'INITIALIZING_CORRIDOR', 'VISION_VALID_PIXELS_ONLY'}
STARTUP_METRIC = {'NO_RELIABLE_SINGLE_BOUNDARY', 'INITIALIZING_METRIC_WIDTH',
                  'INITIALIZING_CORRIDOR', 'NO_SUPPORTED_EGO_PAIR',
                  'CENTER_SUPPORT_TOO_SHORT', 'BOUNDARY_SUPPORT_TOO_SHORT'}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class Lane:
    stamp: float
    speed: float
    steer: float
    vision: str
    metric: str
    mode: str
    path: tuple              # sequence of (x, y), rear-axle frame

    epoch: Optional[str] = None  # changes when both historical identities are lost

    def error(self):
        if not all(math.isfinite(v) for v in (self.speed, self.steer, self.stamp)):
            return 'INVALID_LANE_COMMAND'
        if self.speed < 0 or self.speed > 1.001 or abs(self.steer) > .6:
            return 'INVALID_LANE_COMMAND'
        if self.speed > 0:
            if self.metric != 'MODEL_GROUND_PROJECTION' or len(self.path) < 2:
                return 'UNSUPPORTED_LANE_REQUEST'
            if any(not math.isfinite(v) for p in self.path for v in p):
                return 'NONFINITE_PATH'
            return ''
        if self.vision in NO_LANE and self.metric in STARTUP_METRIC:
            return 'NO_START_PATH'
        return self.metric if self.metric not in ('VISION_INVALID', 'INVALID') else self.vision

    def aligned(self):
        if self.speed <= 0 or self.mode == 'predicted_cached_path':
            return False
        near = self.path[0]
        far = next((p for p in self.path[1:] if p[0] - near[0] >= .4), None)
        if far is None or not (0 < near[0] < 7):
            return False
        slope = (far[1] - near[1]) / (far[0] - near[0])
        # Lateral position at the first measured point, relative to launch heading.
        return abs(math.atan(slope)) <= math.radians(18) and abs(near[1]) <= .7


class LaneStartWindow:
    """Require continuous fresh, usable observations before GEM07 operator enable."""
    def __init__(self):
        self.frames = 0
        self.first_stamp = self.last_stamp = self.first_receipt = self.last_receipt = None
        self.epoch = None

    def observe(self, lane, now):
        stamp = lane.stamp
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        continuous = (self.frames and self.epoch == lane.epoch
                      and self.last_receipt <= now
                      and -.05 <= now - self.last_stamp <= MAX_AGE
                      and stamp - self.last_stamp <= MAX_AGE)
        if not continuous:
            self.frames = 0
        self.last_stamp, self.last_receipt, self.epoch = stamp, now, lane.epoch
        if lane.error() or lane.mode == 'predicted_cached_path' or not -.05 <= now - stamp <= MAX_AGE:
            self.frames = 0
            return
        if not self.frames:
            self.first_stamp, self.first_receipt = stamp, now
        self.frames += 1

    def blocker(self, now, min_duration=1.):
        if self.last_stamp is None or not -.05 <= now - self.last_stamp <= MAX_AGE:
            return 'STALE_LANE'
        if (self.frames >= 3 and self.last_stamp - self.first_stamp >= min_duration
                and self.last_receipt - self.first_receipt >= min_duration and now >= self.last_receipt):
            return ''
        return 'WAIT_STABLE_LANE'


def sign_station(path, forward, lateral, rear=REAR, front=FRONT):
    """Right roadside of this observed path, arc station relative to base_link."""
    if not math.isfinite(forward) or not math.isfinite(lateral) or forward <= front:
        return None
    if not path:
        return forward if -3.4 <= lateral <= -.95 else None
    # Reach from the sensor blind region to the first measured center point;
    # extending past the observed far endpoint is limited to two metres.
    pts = [(0., 0.)] + [(x - rear, y) for x, y in path if x > rear]
    if len(pts) < 2:
        return None
    best = None
    distance = 0.
    for i, ((x, y), (xx, yy)) in enumerate(zip(pts, pts[1:])):
        dx, dy = xx - x, yy - y
        length = math.hypot(dx, dy)
        if length < .02:
            continue
        ux, uy = dx / length, dy / length
        along = (forward-x)*ux + (lateral-y)*uy
        hi = length + (2. if i == len(pts)-2 else 0.)
        u = max(0., min(hi, along))
        residual = math.hypot(forward-x-u*ux, lateral-y-u*uy)
        side = (lateral-y)*ux - (forward-x)*uy
        if 0 <= along <= hi and (best is None or residual < best[0]):
            best = (residual, side, distance+along)
        distance += length
    if best and -3.4 <= best[1] <= -.95:
        return best[2]
    return None


def box_overlap(a,b):
    if len(a)!=4 or len(b)!=4 or not all(math.isfinite(x) for x in (*a,*b)):
        return False
    ix = max(0., min(a[2],b[2])-max(a[0],b[0]))
    iy = max(0., min(a[3],b[3])-max(a[1],b[1]))
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-ix*iy
    return union>0 and ix*iy/union >= .4


def confirmed_other_side(path, x, y):
    # Only a measured left-side roadside face within the longitudinal span of
    # a current path can disprove the right-side route association.
    from math import hypot
    matches = []
    for a,b in zip(path,path[1:]):
        dx,dy = b[0]-a[0],b[1]-a[1]
        length = hypot(dx,dy)
        if length<1e-4:
            continue
        along = ((x-a[0])*dx+(y-a[1])*dy)/length
        if 0<=along<=length:
            matches.append(((y-a[1])*dx-(x-a[0])*dy)/length)
    return bool(matches) and all(d>=.95 for d in matches)


class HighbayMission:
    """One authorization per trial; motion/clock faults never automatically rearm."""
    def __init__(self, mode='wait_lane', budget=20., *, profile='commissioning', front=FRONT, rear=REAR,
                 max_speed=.2, adaptive=False, sign_to_line=0., zero_speed_tolerance=1e-6, recover_lane=False, lidar_mode="clearance",
                 obstacle_blind_margin=0.):
        if mode not in ('wait_lane', 'debug_straight') or not .5 <= budget <= 20:
            raise ValueError('Invalid Highbay start mode or travel budget')
        if profile not in ('commissioning','marked_lap') or (profile=='marked_lap' and mode!='wait_lane'):
            raise ValueError('Marked-lap operation requires wait_lane')
        if not all(math.isfinite(v) for v in (front,rear,max_speed,sign_to_line)) or not .05<=max_speed<=1.:
            raise ValueError('Invalid traffic geometry or speed limit')
        self.obstacle_blind_margin = float(obstacle_blind_margin)
        if not math.isfinite(self.obstacle_blind_margin) or self.obstacle_blind_margin < 0:
            raise ValueError("INVALID_OBSTACLE_BLIND_MARGIN")
        if lidar_mode not in ('clearance', 'stop-range') or (lidar_mode == 'stop-range' and profile != 'marked_lap'):
            raise ValueError('Invalid LiDAR mission mode')
        self.lidar_mode = lidar_mode
        self.range_wait = False
        self.range_misses = 0
        self.recover_lane = recover_lane
        self.wait_lane_recovery = False
        self.recovery_epoch = None
        self.recovery_count = 0
        self.recovery_first = None
        self.last_measured_lane = None
        self.recovery_started = None
        self.recovery_previous = None
        self.reauth_required = False
        self.recovery_reason = None
        self.scan_without_path = False
        self.scan_path_stamp = None
        self.zero_pending = None
        self.zero_pending_since = None
        self.zero_speed_tolerance=zero_speed_tolerance
        self.stop_zero_speed=None
        self.hold_duration=0.
        self.profile, self.front, self.rear = profile, front, rear
        self.max_speed, self.sign_to_line = max_speed, sign_to_line
        self.terminal_limit = max_speed
        self.smoother = None
        self.acceleration = self.jerk = 0.
        if adaptive:
            from .speed_profile import SmoothSpeed
            self.smoother = SmoothSpeed()
        self.mode, self.budget = mode, budget
        self.armed = self.used = self.handoff = False
        self.state, self.reason = 'DISARMED', 'OPERATOR_ENABLE_REQUIRED'
        self.pose = self.origin = self.lane = None
        self.speed = self.travel = self.out_speed = self.out_steer = 0.
        self.odom_stamp = self.scan_stamp = self.objects_stamp = -math.inf
        self.clearance = self.near_obstacle_station = self.scan_obstacle = None
        self.lane_count = self.stops = self.resumes = 0
        self.event_station = self.served_station = self.still_since = None
        self.sightings = []
        self.last_face_scan = self.last_face_frame = -math.inf
        self.last_tick = None

    def stop(self, reason):
        self.armed = False
        self.reauth_required = False
        self.state, self.reason = 'STOPPED', reason
        self.out_speed = self.out_steer = 0.

    def odom(self, stamp, x, y, yaw, speed):
        if not all(math.isfinite(v) for v in (stamp, x, y, yaw, speed)):
            self.odom_stamp = -math.inf
            if self.armed:
                self.stop('INVALID_ODOMETRY')
            return
        if self.pose and stamp <= self.odom_stamp:
            if stamp < self.odom_stamp and self.armed:
                self.stop('ODOM_TIME_REVERSED')
            return
        if self.pose and self.armed:
            step = math.hypot(x-self.pose[0], y-self.pose[1])
            if step > .08 + 1.1 * (stamp-self.odom_stamp) or speed < -.05:
                self.stop('ODOM_DISCONTINUITY')
            else:
                self.travel += step
        self.pose, self.odom_stamp, self.speed = (x, y, yaw), stamp, speed
        if self.wait_lane_recovery and abs(speed)>=.05:
            self.still_since=self.stop_zero_speed=None
            self.hold_duration=0.

    def begin_lane_wait(self, reason='WAIT_CURRENT_OBSERVATION'):
        if self.recovery_started is None:
            self.recovery_started = self.last_measured_lane
            self.recovery_reason = reason
        self.recovery_previous = None
        self.wait_lane_recovery = True
        self.recovery_count = 0
        self.recovery_first = None
        self.out_speed = self.out_steer = 0.
        if self.smoother:
            self.smoother.reset()
        self.state, self.reason = 'WAIT_LANE_RECOVERY', reason

    def pending_zero(self, stamp, now):
        if not self.recover_lane:
            self.stop('LANE_STOP_REQUEST')
            return
        if self.lane and stamp <= self.lane.stamp:
            return
        self.begin_lane_wait()
        if self.zero_pending is None:
            self.zero_pending, self.zero_pending_since = stamp,now
        elif stamp != self.zero_pending:
            self.zero_pending, self.zero_pending_since = stamp, now

    def scan(self, stamp, clearance, obstacle=None, *, missing_path=False, path_stamp=None):
        if stamp < self.scan_stamp:
            if self.armed:
                self.stop('SCAN_TIME_REVERSED')
            return
        # A previously measured stationary obstruction may disappear beneath
        # the roof scanner. Keep its distance in this straight commissioning
        # trial so advancing through the near blind wedge never clears it.
        if self.profile=='commissioning' and obstacle is not None and 0 <= obstacle <= 4.:
            station = self.travel + obstacle
            self.near_obstacle_station = (station if self.near_obstacle_station is None
                                          else min(self.near_obstacle_station, station))
        if clearance is not None and self.near_obstacle_station is not None:
            clearance = min(clearance, self.near_obstacle_station-self.travel)
        self.scan_without_path = missing_path
        self.scan_path_stamp = path_stamp
        self.scan_stamp, self.clearance, self.scan_obstacle = stamp, clearance, obstacle
        if self.armed and self._clearance_fault():
            self.stop(self._clearance_fault())

    def reject_lane(self, reason):
        self.stop(reason)

    def observe_lane(self, lane):
        if self.lane and lane.stamp <= self.lane.stamp:
            return
        if (self.armed and self.handoff and self.recover_lane and not self.wait_lane_recovery
                and self.lane is not None and lane.stamp-self.lane.stamp > MAX_AGE):
            self.begin_lane_wait('STALE_LANE')
        if self.zero_pending is not None:
            if lane.stamp > self.zero_pending:
                self.begin_lane_wait('INCOMPLETE_ZERO_LANE_FRAME')
            if lane.stamp >= self.zero_pending:
                self.zero_pending = self.zero_pending_since = None
        self.lane = lane
        err = lane.error()
        if self.armed and self.recover_lane and (self.handoff or self.wait_lane_recovery):
            from .observed_corridor import SUPPORT_FAILURES
            # A one-frame RGB alignment disagreement withholds a target.
            # Explicit near conflicts and observed obstacles retain their faults.
            if err in LANE_INPUT_DELAYS:
                self.begin_lane_wait(err)
                self.recovery_reason=err
                return
            if err in ('NO_START_PATH','CENTER_TEMPORAL_DISAGREEMENT','CACHE_EXPIRED',
                       'CACHE_SUPPORT_EXHAUSTED','CACHE_EMPTY','MOTION_TIME_GAP','MOTION_STALE',
                       'MOTION_UNCERTAIN') or err in SUPPORT_FAILURES:
                self.begin_lane_wait()
                return
            if not err and lane.epoch != self.recovery_epoch:
                if self.wait_lane_recovery and lane.epoch is not None and self.recovery_epoch is not None:
                    # A tracker can start a new epoch after losing both markings.
                    # Retain the original deadline and STOP event while stationary.
                    self.begin_lane_wait('LANE_IDENTITY_RECONFIRM_REQUIRED')
                    return
                self.reject_lane('LANE_IDENTITY_RECONFIRM_REQUIRED')
                return
            if not err and self.wait_lane_recovery:
                if lane.epoch is None:
                    self.reject_lane('LANE_IDENTITY_RECONFIRM_REQUIRED')
                    return
                if lane.mode == 'predicted_cached_path':
                    self.begin_lane_wait()
                else:
                    previous = self.recovery_previous
                    if previous is not None:
                        from .observed_corridor import agreement
                        import numpy as np
                        if (lane.stamp - previous.stamp > MAX_AGE or
                                not agreement(np.asarray(lane.path), np.asarray(previous.path), .25)):
                            self.recovery_count = 0
                            self.recovery_first = None
                    self.recovery_previous = lane
                    self.recovery_count += 1
                    if self.recovery_first is None:
                        self.recovery_first = lane.stamp
        if self.armed and self.wait_lane_recovery and err:
            self.recovery_count = 0
            self.recovery_first = self.recovery_previous = None
        if err and self.armed and (self.handoff or err != 'NO_START_PATH'):
            self.reject_lane(err)
        if not err and lane.mode != 'predicted_cached_path' and not self.wait_lane_recovery:
            self.last_measured_lane = lane.stamp
        self.lane_count = self.lane_count+1 if not err and lane.aligned() else 0

    def objects(self, stamp, signs, travel_at_image, *, near_sign_unranged=False):
        """Input signs: (base forward, base left, independent LiDAR stamp in s)."""
        if stamp <= self.objects_stamp:
            return
        consecutive = stamp - self.objects_stamp <= MAX_AGE
        self.objects_stamp = stamp
        if self.served_station is not None and self.travel > self.served_station + 2.:
            self.served_station = None
        if self.lidar_mode == 'stop-range' and self.served_station is None and self.event_station is None:
            if near_sign_unranged:
                self.range_misses = self.range_misses + 1 if consecutive else 1
                if self.range_misses >= 3:
                    self.range_wait = True
            else:
                self.range_misses = 0
        if (self.range_wait and near_sign_unranged) or travel_at_image is None or self.served_station is not None or (not self.armed and not self.range_wait):
            self.sightings.clear()
            return
        if self.lane is None or abs(self.lane.stamp-stamp) > MAX_AGE:
            self.sightings.clear()
            return
        if self.handoff and not self.lane.path:
            self.sightings.clear()
            return
        if self.event_station is not None:
            return  # keep the confirmed stationary event through missed RGB/range
        if stamp-self.last_face_frame > MAX_AGE:
            self.sightings.clear()
        stations = []
        for x, y, scan_stamp in signs:
            distance = sign_station(self.lane.path, x, y, self.rear, self.front)
            if distance is not None and abs(scan_stamp-stamp) <= .15:
                stations.append((travel_at_image+distance, scan_stamp))
        if not stations:
            return
        if len(stations) > 1:
            self.sightings.clear()
            return
        station, scan_stamp = stations[0]
        if scan_stamp <= self.last_face_scan:
            return
        if self.sightings and abs(station-median(self.sightings)) > .35:
            self.sightings.clear()
        self.last_face_scan, self.last_face_frame = scan_stamp, stamp
        self.sightings.append(station)
        if len(self.sightings) >= 3:
            self.event_station = median(self.sightings)
            self.range_wait = False
            self.range_misses = 0
            self.sightings.clear()

    def _clearance_fault(self):
        if self.lidar_mode == 'stop-range':
            return ''  # scan freshness is still required by health()
        threshold = .35 + abs(self.speed)*.5 + self.speed**2/(2*.35)
        if self.scan_obstacle is not None and 0 <= self.scan_obstacle <= threshold + self.obstacle_blind_margin:
            return 'OBSTACLE_IN_STOPPING_SPACE'
        if self.near_obstacle_station is not None and self.near_obstacle_station-self.travel <= threshold:
            return 'OBSTACLE_IN_STOPPING_SPACE'
        if self.wait_lane_recovery and self.scan_without_path and self.clearance is None:
            return ''
        if self.clearance is None or not math.isfinite(self.clearance):
            return 'UNCONFIRMED_FORWARD_SPACE'
        if self.clearance <= threshold:
            return 'OBSTACLE_IN_STOPPING_SPACE'
        return ''

    def health(self, now):
        clearance_fault = self._clearance_fault()
        if clearance_fault:
            return clearance_fault
        for name, stamp in (('ODOMETRY', self.odom_stamp), ('SCAN', self.scan_stamp),
                            ('OBJECTS', self.objects_stamp),
                            ('LANE', self.lane.stamp if self.lane else -math.inf)):
            if not -.05 <= now-stamp <= MAX_AGE:
                return 'STALE_'+name
        if self.zero_pending_since is not None and now-self.zero_pending_since>MAX_AGE:
            return 'INCOMPLETE_ZERO_LANE_FRAME'
        return ''

    def cache_speed_limit(self, now):
        if self.last_measured_lane is None:
            return 0.
        # Shed the final 0.1 m/s over the last second of supported motion.
        remaining = max(0., 3. - (now-self.last_measured_lane))
        return min(.1, .1*remaining)

    def wait_output(self):
        # At a confirmed line the traffic event owns the hold. Fresh lane and
        # STOP inputs are still required before the normal RESUME transition.
        if self.event_station is not None:
            remaining = self.event_station-self.travel-self.front-.5-self.sign_to_line
            if remaining <= .015:
                self.state = 'STOP_HOLD'
                if abs(self.speed)<.05:
                    if self.still_since is None:
                        self.still_since=self.odom_stamp
                    self.hold_duration=self.odom_stamp-self.still_since
                    if abs(self.speed)<=self.zero_speed_tolerance:
                        self.stop_zero_speed=abs(self.speed)
                self.stops=self.resumes+1
        return 0., 0.

    def expire_recovery(self):
        self.armed = False
        self.reauth_required = True
        self.state, self.reason = 'WAIT_REAUTHORIZE', 'RECOVERY_WINDOW_EXPIRED'
        self.out_speed = self.out_steer = 0.
        self.handoff = False
        self.zero_pending = self.zero_pending_since = None
        return 0., 0.

    def arm(self, now):
        if self.armed:
            return True, 'ALREADY_ENABLED'
        if self.used and not self.reauth_required:
            return False, 'RESTART_TRIAL_REQUIRED'
        fault = self.health(now)
        if self.range_wait:
            return False, 'STOP_RANGE_REQUIRED'
        if fault or abs(self.speed) >= .05:
            return False, fault or 'VEHICLE_MOVING'
        err = self.lane.error()
        if err and (self.reauth_required or err != 'NO_START_PATH'):
            return False, err
        if self.reauth_required and self.lane.mode=='predicted_cached_path':
            return False, 'WAIT_FOR_CURRENT_LANE'
        self.reauth_required = False
        self.recovery_started = None
        self.wait_lane_recovery = False
        self.recovery_count = 0
        self.recovery_epoch = self.lane.epoch
        self.last_measured_lane = self.lane.stamp
        self.armed = self.used = True
        self.origin = self.pose
        self.lane_count = 0
        self.last_tick = now
        self.state, self.reason = 'WAIT_LANE', 'OPERATOR_ENABLED'
        return True, self.reason

    @staticmethod
    def approach(remaining):
        return 0. if remaining <= .015 else min(.2, max(.025, remaining*.8))

    def tick(self, now):
        if not self.armed:
            return 0., 0.
        dt = now-self.last_tick
        if dt == 0:
            return self.out_speed, self.out_steer
        self.last_tick = now
        fault = self.health(now)
        stop_detector_late = self.recover_lane and fault == 'STALE_OBJECTS'
        if stop_detector_late:
            # The STOP detector does not own the twenty-second lane-evidence clock.
            fault = ''
            if self.lane is None or not -.05 <= now-self.lane.stamp <= MAX_AGE:
                fault = 'STALE_LANE'
            elif self.zero_pending_since is not None and now-self.zero_pending_since > MAX_AGE:
                fault = 'INCOMPLETE_ZERO_LANE_FRAME'
        if (0 < dt <= MAX_AGE and self.recover_lane and
                fault in ('STALE_LANE', 'INCOMPLETE_ZERO_LANE_FRAME')):
            self.begin_lane_wait(fault)
            if now - self.recovery_started >= 20.:
                return self.expire_recovery()
            return self.wait_output()
        if not 0 < dt <= MAX_AGE or fault:
            self.stop(fault or 'CONTROL_CLOCK_DISCONTINUITY')
            return 0., 0.
        if not self.handoff and self.lane_count >= 3:
            self.handoff = True
            self.recovery_epoch = self.lane.epoch
        if self.recovery_started is not None and now-self.recovery_started >= 20.:
            return self.expire_recovery()
        if self.wait_lane_recovery:
            clear_for_new_path = (self.recovery_first is not None and self.scan_path_stamp is not None
                                  and self.scan_path_stamp >= self.recovery_first and not self.scan_without_path
                                  and self.clearance is not None and not self._clearance_fault())
            if self.recovery_count < 3 or self.zero_pending is not None or (self.lidar_mode == 'clearance' and not clear_for_new_path):
                self.state,self.reason = 'WAIT_LANE_RECOVERY', ('WAIT_PATH_AND_FRESH_CLEARANCE' if self.lidar_mode == 'clearance' else 'WAIT_CURRENT_OBSERVATION')
                if not self.lane.error() and self.lane.epoch != self.recovery_epoch:
                    self.reason = 'LANE_IDENTITY_RECONFIRM_REQUIRED'
                return self.wait_output()
            self.wait_lane_recovery = False
            self.recovery_started = None
            self.last_measured_lane = self.lane.stamp
        if stop_detector_late:
            self.state,self.reason = 'WAIT_STOP_DETECTOR','STALE_OBJECTS'
            self.out_speed=self.out_steer=0.
            if self.smoother:
                self.smoother.reset()
            return self.wait_output()
        if self.range_wait:
            self.state, self.reason = 'WAIT_STOP_RANGE', 'STOP_RANGE_REQUIRED'
            self.out_speed = self.out_steer = 0.
            if self.smoother:
                self.smoother.reset()
            return 0., 0.
        lane = self.lane
        self.reason = ''
        if self.handoff:
            if lane.error():
                self.stop(lane.error())
                return 0., 0.
            self.state = 'CACHED_PATH' if lane.mode == 'predicted_cached_path' else 'LANE_TRACK'
            target_speed, target_steer = min(self.max_speed, self.terminal_limit, lane.speed), lane.steer
        elif self.mode == 'debug_straight':
            self.state = 'DEBUG_STRAIGHT'
            remaining = self.budget-self.travel
            if remaining <= .015:
                self.stop('DEBUG_DISTANCE_LIMIT')
                return 0., 0.
            x, y, yaw = self.pose
            ox, oy, heading = self.origin
            cross = -math.sin(heading)*(x-ox) + math.cos(heading)*(y-oy)
            if abs(cross) > .4 or abs(wrap(heading-yaw)) > .3:
                self.stop('DEBUG_HEADING_DEVIATION')
                return 0., 0.
            target_steer = max(-.22, min(.22, 1.5*wrap(heading-yaw)-.45*cross))
            target_speed = self.approach(remaining)
        else:
            self.state = 'WAIT_LANE'
            target_speed = target_steer = 0.

        if self.range_misses > 0 and self.event_station is None and self.lidar_mode == 'stop-range':
            target_speed = min(target_speed, .1)
        if self.event_station is not None:
            remaining = self.event_station-self.travel-self.front-.5-self.sign_to_line
            self.state = 'STOP_APPROACH'
            # Approach conservatively while the smoother sheds cruise speed.
            # Near the goal, the proportional tail converges without stiction.
            cap = self.approach(remaining)
            if self.smoother:
                if remaining > 1.:
                    cap = min(self.max_speed, math.sqrt(.2**2+2*.14*(remaining-1.)))
                elif remaining > .015:
                    cap = min(.2, max(.025,.34*(remaining-.08)))
            target_speed = min(target_speed, cap)
            if remaining <= .015:
                self.state = 'STOP_HOLD'
                if abs(self.speed) < .05 and self.out_speed==0.:
                    if self.still_since is None:
                        self.still_since = self.odom_stamp
                    self.hold_duration=self.odom_stamp-self.still_since
                    if abs(self.speed)<=self.zero_speed_tolerance:
                        self.stop_zero_speed=abs(self.speed)
                    if self.hold_duration>=2. and self.stop_zero_speed is not None and self.handoff and lane.speed > 0 and lane.mode != 'predicted_cached_path':
                        self.state = 'RESUME'
                        self.served_station, self.event_station = self.event_station, None
                        self.still_since = None
                        self.resumes += 1
                else:
                    self.still_since = None
                    self.stop_zero_speed=None
                    self.hold_duration=0.
                self.stops = self.resumes + (self.event_station is not None)
        if self.smoother:
            if dt > .2:
                self.stop('CONTROL_TIME_DISCONTINUITY')
                return 0., 0.
            previous_speed=self.out_speed
            previous_accel=self.smoother.acceleration
            self.out_speed,self.acceleration,self.jerk = self.smoother.step(target_speed,dt)
            # The M3 smoother approaches zero asymptotically. Finish its very
            # small tail only when an exact zero command meets its jerk limit.
            if target_speed==0. and self.state=='STOP_HOLD':
                stop_accel=-previous_speed/dt
                if -.25<=stop_accel<=0. and abs(stop_accel-previous_accel)<=.3*dt:
                    self.out_speed=0.
                    self.acceleration=stop_accel
                    self.jerk=(stop_accel-previous_accel)/dt
                    self.smoother.reset()
        else:
            ds = max(-.35*dt, min(.2*dt, target_speed-self.out_speed))
            self.out_speed = 0. if target_speed == 0. else self.out_speed+ds
        if lane.mode == 'predicted_cached_path' and self.handoff:
            limit = self.cache_speed_limit(now)
            if self.out_speed > limit:
                before = previous_speed if self.smoother else self.out_speed
                self.out_speed = limit
                if self.smoother:
                    self.smoother.reset(limit)
                    self.acceleration = (limit-before)/dt
                    self.jerk = (self.acceleration-previous_accel)/dt
        self.out_steer += max(-.6*dt, min(.6*dt, target_steer-self.out_steer))
        return self.out_speed, self.out_steer
