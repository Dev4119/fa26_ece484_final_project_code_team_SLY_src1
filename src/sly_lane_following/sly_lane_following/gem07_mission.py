"""Independent lane authority and keyboard selection for the modular GEM07 stack."""
from dataclasses import dataclass
import json
import math

from .lane_reidentification import measured_segment, same_near_path
from .m4_mission import HighbayMission, Lane, LaneStartWindow, MAX_AGE


@dataclass
class ObservedLane(Lane):
    measured_near_path: tuple = ()
    current_paint: bool = False
    stamp_ns: int = 0
    image_frame: str = ''
    outer_stamp_ns: int = 0
    turn_verified: bool = False
    reference_stamp_ns: int = 0


def decode_auto_frame(payload, max_speed, max_steering):
    """Decode one atomic pursuit result. No diagnostics or companion topic is needed."""
    data = json.loads(payload)
    if not isinstance(data, dict) or data.get('frame_id') != 'sly_rear_axle_ground':
        raise ValueError('AUTO_FRAME_COORDINATES')
    stamp = data['stamp_ns']
    if type(stamp) is not int or stamp < 0 or type(data['valid']) is not bool:
        raise ValueError('AUTO_FRAME_HEADER')
    if any(not isinstance(data.get(k), str) for k in ('vision', 'metric', 'mode')):
        raise ValueError('AUTO_FRAME_STATUS')
    if data.get('epoch') is not None and not isinstance(data['epoch'], str):
        raise ValueError('AUTO_FRAME_EPOCH')
    path = data['path']
    if not isinstance(path, list) or any(not isinstance(p, list) or len(p) != 2 for p in path):
        raise ValueError('AUTO_FRAME_PATH')
    speed, steer = data['speed'], data['steering_angle']
    numbers = (speed, steer, *(v for p in path for v in p))
    if not all(type(v) in (int, float) and math.isfinite(v) for v in numbers):
        raise ValueError('NONFINITE_AUTO_FRAME')
    if not 0 <= speed <= max_speed+1e-6 or abs(steer) > max_steering+1e-6:
        raise ValueError('AUTO_COMMAND_LIMIT')
    if stamp == 0:
        if not data['valid'] and speed == 0. and steer == 0. and not path:
            return None  # no acquisition yet; never advance the path freshness clock
        raise ValueError('AUTO_FRAME_HEADER')
    lane = ObservedLane(stamp*1e-9, speed, steer, data['vision'], data['metric'],
                data['mode'], tuple(map(tuple, path)), data['epoch'])
    if data['valid'] != (speed > 0 and not lane.error()):
        raise ValueError('INCONSISTENT_AUTO_FRAME')
    lane.stamp_ns = stamp
    lane.image_frame = data.get('image_frame','')
    spans = data.get('observed_paint_x_m')
    lane.current_paint = bool(data.get('source') == 'current' and isinstance(spans, dict)
                              and lane.mode in ('single_left', 'single_right') and spans.get(lane.mode[7:]))
    if lane.mode=='field_turn_reference':
        origin=data.get('reference_stamp_ns')
        if (type(origin) is not int or not 0<origin<stamp or data.get('source')!='registered_reference'
                or lane.speed>.100001):
            raise ValueError('INVALID_TURN_REFERENCE')
        lane.reference_stamp_ns=origin
    evidence = data.get('handoff_evidence')
    if evidence is not None:
        if not isinstance(evidence, dict):
            raise ValueError('INVALID_TURN_EVIDENCE')
        outer = evidence.get('opposite_observation_ns')
        if outer is not None:
            if (type(outer) is not int or not 0 < outer < stamp or not lane.current_paint
                    or evidence.get('current_side') != lane.mode[7:]):
                raise ValueError('INVALID_TURN_EVIDENCE')
            lane.outer_stamp_ns = outer
    lane.measured_near_path = measured_segment(data)
    return lane


class Gem07Mission(HighbayMission):
    """Reuse traffic/recovery algorithms; the operator lease is independent of vision."""
    def __init__(self, *args, stop_sign=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.stop_sign = stop_sign
        self.start_window = LaneStartWindow()
        self.auto_reauth = False
        self.turn = None
        self.identity_anchor = None
        self.identity_input_gap = False
        self.reset_identity_candidate()

    def reset_identity_candidate(self, reason=None):
        self.identity_window = LaneStartWindow()
        self.identity_previous = ()
        self.identity_reason = reason
        self.identity_moving = False

    def observe_lane(self, lane, receipt, *, motion=None, operator_free=False, paint=None):
        if self.lane is not None and lane.stamp <= self.lane.stamp:
            return
        if self.turn and not operator_free:
            self.turn.clear()
        if (self.handoff and self.armed and self.lane is not None
                and lane.stamp-self.lane.stamp > MAX_AGE):
            self.identity_input_gap = True
        if (self.identity_moving and self.lane is not None
                and self.identity_window.last_stamp != self.lane.stamp):
            self.reset_identity_candidate()
        previous_reference=bool(self.lane and getattr(self.lane,'reference_stamp_ns',0))
        if (previous_reference and not lane.error() and self.handoff and lane.epoch!=self.recovery_epoch
                and not self.wait_lane_recovery):
            self.begin_lane_wait('LANE_IDENTITY_RECONFIRM_REQUIRED')
        self.start_window.observe(lane, receipt)
        if lane.error() or not lane.aligned() or lane.epoch is None:
            self.start_window.frames = 0
        if not self.handoff:
            self.lane = lane
        else:
            last_seen=self.last_measured_lane
            super().observe_lane(lane)
            if getattr(lane,'reference_stamp_ns',0):
                self.last_measured_lane=last_seen
        if self.recovery_started is not None and lane.epoch != self.recovery_epoch:
            self.observe_new_identity(lane, receipt, motion, operator_free, paint)
        else:
            if self.identity_reason is not None:
                self.reset_identity_candidate()
            if (self.armed and self.handoff and not self.wait_lane_recovery and not lane.error()
                    and lane.epoch is not None and lane.epoch == self.recovery_epoch):
                self.identity_input_gap = False
                path = getattr(lane, 'measured_near_path', ())
                self.identity_anchor = (lane.stamp, path, lane.epoch) if path else None

        if paint is not None and self.turn and self.armed and self.handoff and not self.wait_lane_recovery:
            if not lane.error() and lane.epoch == self.recovery_epoch and operator_free:
                self.turn.remember(lane, paint)

    def late_turn_paint(self, lane, now, paint, motion, operator_free):
        if not self.turn or not self.armed or not self.handoff or not operator_free:
            return
        if self.recovery_started is not None and lane.epoch != self.recovery_epoch:
            if not self.identity_input_gap:
                self.observe_new_identity(lane,now,motion,operator_free,paint)
        elif not self.wait_lane_recovery and not lane.error() and lane.epoch == self.recovery_epoch:
            self.turn.remember(lane,paint)

    def rolling_handback(self, now, operator_free):
        return (self.turn is not None and operator_free and self.armed and self.handoff
                and self.wait_lane_recovery and not self.auto_reauth and not self.identity_input_gap
                and self.recovery_started is not None and 0 <= now-self.recovery_started < 20.
                and not self.health(now) and self.zero_pending is None and self.event_station is None
                and not self.range_wait and self.range_misses == 0)

    def stationary_handback(self, now, operator_free):
        return (operator_free and self.armed and self.handoff and self.wait_lane_recovery
                and self.identity_input_gap and not self.auto_reauth
                and abs(self.speed) < .05 and -.05 <= now-self.odom_stamp <= MAX_AGE
                and self.recovery_started is not None and 0 <= now-self.recovery_started < 20.)

    def observe_new_identity(self, lane, now, motion, operator_free, paint=None):
        if self.rolling_handback(now,operator_free):
            if self.identity_window.frames and not self.identity_moving:
                self.reset_identity_candidate()
            old = (self.recovery_epoch or '').rpartition(':')[0]
            if (not old or (lane.epoch or '').rpartition(':')[0] != old
                    or lane.error() or motion is None):
                self.reset_identity_candidate('TURN_CURRENT_IDENTITY_REQUIRED')
                return
            if paint is None:
                # The mask and request use independent ROS subscriptions. A late
                # mask can complete this exact frame; absence cannot authorize it.
                self.identity_reason = 'TURN_WAIT_CURRENT_PAINT'
                return
            try:
                curve = self.turn.match(lane,paint,motion,self.recovery_epoch,self.recovery_started)
                if self.identity_moving and self.identity_window.epoch == lane.epoch:
                    from .turn_handback import agrees_in_corridor
                    if (lane.stamp-self.identity_window.last_stamp > .15 or
                            not agrees_in_corridor(curve,self.identity_previous,self.turn.width,consecutive=True)):
                        self.reset_identity_candidate()
            except ValueError as exc:
                self.reset_identity_candidate(str(exc))
                return
            self.identity_previous = curve
            self.identity_moving = True
            self.identity_reason = 'CONFIRMING_OBSERVED_TURN'
            self.identity_window.observe(lane,now)
            return
        if self.identity_moving:
            self.reset_identity_candidate()
        if not self.stationary_handback(now, operator_free):
            self.reset_identity_candidate('WAIT_STATIONARY_KEY_RELEASE')
            return
        anchor = self.identity_anchor
        path = getattr(lane, 'measured_near_path', ())
        if (not anchor or not path or lane.error() or not lane.aligned() or not lane.epoch
                or anchor[2] != self.recovery_epoch
                or not anchor[2].rpartition(':')[0]
                or anchor[2].rpartition(':')[0] != lane.epoch.rpartition(':')[0]
                or abs(anchor[0]-self.recovery_started) > MAX_AGE):
            self.reset_identity_candidate('IDENTITY_PAINT_OR_REFERENCE_MISSING')
            return
        try:
            if motion is None:
                raise ValueError('IDENTITY_MOTION_MISSING')
            reference = motion.align_identity(anchor, lane.stamp)
        except ValueError as exc:
            self.reset_identity_candidate(str(exc))
            return
        if (not same_near_path(path, reference)
                or (not motion.cfg.get('verified_cache_motion_bounds')
                    and not same_near_path(path, anchor[1]))):
            self.reset_identity_candidate('IDENTITY_NEAR_GEOMETRY_CONFLICT')
            return
        if (self.identity_previous and self.identity_window.epoch == lane.epoch
                and not same_near_path(path, self.identity_previous)):
            self.reset_identity_candidate()
        self.identity_previous = path
        self.identity_window.observe(lane, now)
        self.identity_reason = 'CONFIRMING_MEASURED_LANE'

    def confirm_identity(self, now, operator_free):
        window = self.identity_window
        if not window.frames:
            return False
        eligible = self.rolling_handback if self.identity_moving else self.stationary_handback
        if not eligible(now, operator_free):
            self.reset_identity_candidate()
            return False
        lane = self.lane
        if (lane is None or lane.epoch == self.recovery_epoch or not lane.epoch
                or window.epoch != lane.epoch or window.last_stamp != lane.stamp
                or window.blocker(now, min_duration=.15)):
            return False
        self.recovery_epoch = lane.epoch
        self.recovery_first = window.first_stamp
        self.recovery_count = window.frames
        self.recovery_previous = lane
        self.reset_identity_candidate()
        return True

    def reject_lane(self, reason):
        self.begin_lane_wait(reason)

    def invalidate_input(self, reason):
        # A corrupt frame must not make the previous command appear current.
        self.lane = None
        if self.turn:
            self.turn.clear()
        self.reset_identity_candidate()
        self.start_window = LaneStartWindow()
        if self.armed:
            if self.handoff and self.recovery_started is None:
                self.recovery_started = self.last_measured_lane
            self.handoff = self.wait_lane_recovery = False
            if not self.auto_reauth and self.event_station is None:
                self.state, self.reason = 'WAIT_LANE', reason
            self.out_speed = self.out_steer = 0.

    def manual_blocker(self, now):
        fault = self.health(now)
        if fault and fault != 'STALE_LANE':
            return fault
        if self.lidar_mode == 'clearance' and (self.lane is None or self.lane.error()
                                               or now-self.lane.stamp > MAX_AGE):
            return 'UNCONFIRMED_FORWARD_SPACE'
        return ''

    def range_available(self, now):
        return -.05 <= now - self.scan_stamp <= MAX_AGE

    def objects(self, stamp, signs, travel_at_image, *, near_sign_unranged=False):
        if not self.stop_sign:
            self.objects_stamp = max(stamp, self.objects_stamp)
            return
        # A delayed observation played alone must not create a stop without the
        # scanner. Independent matched scans still confirm each new sighting.
        if not -.15 <= stamp-self.scan_stamp <= MAX_AGE:
            signs = ()
        super().objects(stamp, signs, travel_at_image, near_sign_unranged=False)

    def health(self, now):
        if not -.05 <= now - self.odom_stamp <= MAX_AGE:
            return 'STALE_ODOMETRY'
        if self.lidar_mode == 'clearance':
            if not self.range_available(now):
                return 'STALE_SCAN'
            fault = self._clearance_fault()
            if fault:
                return fault
        if self.stop_sign and self.range_available(now) and not -.05 <= now-self.objects_stamp <= MAX_AGE:
            return 'STALE_OBJECTS'
        if self.lane is None or not -.05 <= now - self.lane.stamp <= MAX_AGE:
            return 'STALE_LANE'
        return ''

    def arm(self, now):
        if self.armed:
            return True, 'ALREADY_ENABLED'
        if not -.05 <= now - self.odom_stamp <= MAX_AGE:
            return False, 'STALE_ODOMETRY'
        if abs(self.speed) >= .05:
            return False, 'VEHICLE_MOVING'
        self.identity_anchor = None
        self.identity_input_gap = False
        self.reset_identity_candidate()
        if self.turn:
            self.turn.clear()
        self.armed = self.used = True
        self.still_since = self.stop_zero_speed = None
        self.hold_duration = 0.
        self.handoff = self.wait_lane_recovery = self.auto_reauth = False
        self.recovery_started = self.recovery_reason = self.recovery_epoch = None
        self.recovery_count = 0
        self.recovery_first = self.recovery_previous = None
        self.out_speed = self.out_steer = 0.
        self.last_tick = now
        self.state, self.reason = 'WAIT_LANE', 'OPERATOR_ENABLED'
        return True, self.reason

    def expire_recovery(self):
        self.auto_reauth = True
        self.handoff = self.wait_lane_recovery = False
        self.start_window = LaneStartWindow()
        self.state, self.reason = 'WAIT_REAUTHORIZE', 'RECOVERY_WINDOW_EXPIRED'
        return self.wait_output()

    def resume(self, now):
        if not self.armed or abs(self.speed) >= .05 or not -.05 <= now-self.odom_stamp <= MAX_AGE:
            return False
        self.auto_reauth = False
        self.recovery_started = None
        return True

    def tick(self, now):
        if self.armed and not self.handoff:
            if now < self.last_tick or now - self.last_tick > MAX_AGE:
                self.stop('CONTROL_CLOCK_DISCONTINUITY')
                return 0., 0.
            if self.recovery_started is not None and now-self.recovery_started >= 20.:
                self.recovery_started = None
                return self.expire_recovery()
            if (self.auto_reauth or self.start_window.blocker(now)
                    or (self.recovery_started is not None and self.lane and self.lane.epoch != self.recovery_epoch)):
                self.last_tick = now
                self.state = 'WAIT_REAUTHORIZE' if self.auto_reauth else 'WAIT_LANE'
                self.reason = ('RECOVERY_WINDOW_EXPIRED' if self.auto_reauth else
                               self.start_window.blocker(now) or 'LANE_IDENTITY_RECONFIRM_REQUIRED')
                return self.wait_output()
            self.handoff = True
            self.recovery_epoch = self.lane.epoch
            self.recovery_started = None
            self.last_measured_lane = self.lane.stamp
        last_seen=self.last_measured_lane
        command=super().tick(now)
        if getattr(self.lane,'reference_stamp_ns',0):
            self.last_measured_lane=last_seen
        return command


class CommandSelection:
    """Select axes at the sole actuator outlet. Steering rate applies across handback."""
    def __init__(self, max_speed, max_steer, steering_rate):
        self.max_speed = max_speed
        self.max_steer = max_steer
        self.steering_rate = steering_rate
        self.last_steer = self.last_speed = 0.
        self.stamp = None
        self.source = 'DISARMED'
        self.handback = False

    def select(self, now, mission, auto, keys, braked, *, traffic_blocked=False):
        dt = max(0., min(.1, now-self.stamp)) if self.stamp is not None else 0.
        self.stamp = now
        if not mission.armed or braked or traffic_blocked:
            self.last_speed = 0.
            self.source = ('DISARMED' if not mission.armed else
                           'OPERATOR_BRAKE' if braked else 'TRAFFIC_WAIT')
            self.handback = mission.armed
            return 0., 0.
        speed, steer = auto
        lane = mission.lane
        current = bool(lane and not lane.error() and -.05 <= now-lane.stamp <= MAX_AGE
                       and lane.aligned() and mission.handoff and not mission.wait_lane_recovery)
        if set(keys) & {'W', 'A', 'D'}:
            self.handback = True
            if 'W' in keys:
                desired = min(self.max_speed, mission.terminal_limit)
                if mission.event_station is not None:
                    desired = min(desired, speed)
                speed = min(desired, self.last_speed+.2*dt)
                if not current:
                    steer = 0.
            if set(keys) & {'A', 'D'}:
                steer = (int('A' in keys)-int('D' in keys))*self.max_steer
                if 'W' not in keys and abs(mission.speed) < .01 and self.last_speed == 0.:
                    speed = 0.
            self.source = 'KEYBOARD' if 'W' in keys else 'KEYBOARD_STEERING'
        elif self.handback and not current:
            speed = steer = 0.
            self.source = 'WAIT_HANDBACK_PATH'
        else:
            self.handback = False
            self.source = 'AUTO' if speed > 0 else 'WAIT_AUTO'
        self.last_speed = min(self.max_speed, max(0., speed))
        if not self.last_speed:
            # PACMod sends no steering command when stopped. Retain the last
            # positive-speed angle as the origin of the next handback slew.
            return 0., 0.
        step = self.steering_rate*dt
        self.last_steer += max(-step, min(step, steer-self.last_steer))
        return self.last_speed, self.last_steer
