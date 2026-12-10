"""Compare only measured, continuous near portions of two rear-axle paths."""
import math

import numpy as np


def measured_segment(frame):
    if not frame.get('valid') or frame.get('source') != 'current':
        return ()
    mode = frame.get('mode')
    sides = {'dual': ('left', 'right'), 'single_left': ('left',), 'single_right': ('right',)}.get(mode)
    if not sides:
        return ()
    spans = frame.get('observed_paint_x_m')
    if not isinstance(spans, dict):
        return ()
    path = np.asarray(frame['path'], dtype=float)
    if len(path) < 2 or not np.all(np.diff(path[:, 0]) > 0):
        return ()
    # Intersect paint intervals, so an unobserved gap cannot contribute length.
    intervals = [(max(0., path[0, 0]), min(7., path[-1, 0]))]
    for side in sides:
        side_spans = spans.get(side, [])
        if not isinstance(side_spans, list):
            return ()
        observed = []
        for pair in side_spans:
            if (not isinstance(pair, list) or len(pair) != 2 or
                    not all(type(v) in (float, int) and math.isfinite(v) for v in pair)):
                return ()
            for lo, hi in intervals:
                a, b = max(lo, pair[0]), min(hi, pair[1])
                if b-a >= .5:
                    observed.append((a, b))
        intervals = observed
    if not intervals:
        return ()
    lo, hi = min(intervals)
    xs = np.linspace(lo, hi, 1+math.ceil((hi-lo)/.1))
    return tuple(zip(xs, np.interp(xs, path[:, 0], path[:, 1])))


def same_near_path(candidate, reference):
    """Check position and local direction throughout shared paint-supported road."""
    a, b = np.asarray(candidate), np.asarray(reference)
    if len(a) < 2 or len(b) < 2 or not np.all(np.diff(b[:, 0]) > 0):
        return False
    lo, hi = max(a[0, 0], b[0, 0]), min(a[-1, 0], b[-1, 0])
    if hi - lo < .5:
        return False
    xs = np.linspace(lo, hi, 1+math.floor((hi-lo)/.25))
    ya, yb = [np.interp(xs, p[:, 0], p[:, 1]) for p in (a, b)]
    headings = [np.arctan(np.diff(y)/np.diff(xs)) for y in (ya, yb)]
    return bool(np.max(np.abs(ya-yb)) <= .25 and
                np.max(np.abs(headings[0]-headings[1])) <= math.radians(10.))
