"""Control-relevant fields travel as a single message keyed by camera exposure."""
import math

import numpy as np

from .geometry import VisualPurePursuit

GROUND_FRAME = 'sly_rear_axle_ground'


def current_paint_spans(candidates, roles, projector, camera, mask, step):
    """Rear-frame x intervals between adjacent accepted knots on current mask pixels."""
    spans = {}
    height, width = mask.shape
    for candidate in candidates:
        side = roles.get(candidate['id'])
        if side is None:
            continue
        points = np.asarray(candidate.get('knots', []), dtype=float)
        if len(points) < 2:
            continue
        xy = np.rint(points).astype(int)
        x, y = xy.T
        inside = (x >= 0) & (y >= 0) & (x < width) & (y < height)
        support = np.zeros(len(x), dtype=bool)
        support[inside] = mask[y[inside], x[inside]] != 0
        ground, valid = projector.project(points, camera)
        axis = 0 if candidate.get('scan_axis') == 'column' else 1
        support &= valid
        adjacent = support[:-1] & support[1:] & (abs(np.diff(points[:,axis])) <= step+1e-3)
        samples = np.flatnonzero(adjacent)
        intervals = []
        for run in np.split(samples, np.flatnonzero(np.diff(samples)>1)+1):
            if len(run):
                observed_x = ground[run[0]:run[-1]+2, 0]
                intervals.append([float(min(observed_x)), float(max(observed_x))])
        if intervals:
            spans[side] = intervals
    return spans


def path_frame(stamp_ns, image_frame, result, epoch):
    control = result.get('control', {})
    metric = control.get('metric_reason', result['reason'])
    valid = bool(control.get('metric_valid', False))
    points = control['metric_path'] if valid else []
    forward = [point[0] for point in points]
    mode = control.get('observation_mode', 'invalid')
    source = 'cached' if mode == 'predicted_cached_path' else 'current' if valid else 'none'
    return dict(stamp_ns=stamp_ns, frame_id=GROUND_FRAME, image_frame=image_frame,
                valid=valid, path=points, state='PATH' if valid else 'NO_PATH',
                source=source, path_extent_x_m=[min(forward),max(forward)] if forward else [],
                observed_paint_x_m=result.get('observed_paint_x_m', {}) if source == 'current' else {},
                reliable_forward_end_m=control.get('reliable_forward_end_m') if source == 'current' else None,
                vision=result['reason'], metric=metric,
                mode=mode, epoch=epoch)


class PathFollower:
    """Independent state for steering smoothing, reset on source/clock discontinuity."""
    def __init__(self, config):
        self.servo = VisualPurePursuit(dict(config, allow_single_boundary=False))
        self.last_epoch = None

    def follow(self, frame, now_ns, timeout_s=.5):
        stamp = frame['stamp_ns']
        if type(stamp) is not int or type(frame['valid']) is not bool:
            raise ValueError('INVALID_PATH_FRAME')
        age = (now_ns - stamp) * 1e-9
        reason = frame['metric']
        if frame['epoch'] != self.last_epoch:
            self.servo.reset()
            self.last_epoch = frame['epoch']
        if frame['frame_id'] != GROUND_FRAME:
            reason = 'PATH_FRAME_MISMATCH'
        elif not -.05 <= age <= timeout_s:
            reason = 'STALE_IMAGE_HEADER'
        valid = frame['valid'] and reason == 'MODEL_GROUND_PROJECTION'
        path = dict(valid=valid, metric_valid=valid, reason=reason, metric_reason=reason,
                    metric_path=frame['path'] if valid else [], observation_mode=frame['mode'])
        control = self.servo.track_metric(path, stamp)
        speed = control['speed']
        if frame['mode'] in ('predicted_cached_path','field_turn_reference'):
            speed = min(speed, .1)
        if not math.isfinite(speed) or not math.isfinite(control['steering_angle']):
            raise ValueError('INVALID_LANE_COMMAND')
        return dict(frame, valid=control['valid'], metric=control['metric_reason'],
                    state='TRACKING' if control['valid'] else 'WAIT_LANE',
                    speed=float(speed), steering_angle=control['steering_angle'],
                    target_rear_m=control.get('target_rear_m'), path=control['metric_path'])
