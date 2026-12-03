"""Passive, image-supported lateral margins in the GEM07 rear-axle frame.

Margins refer to the nominal body envelope and painted boundary center. A front
margin requires a current same-side observation at the bumper's x station.
The 7 m preview compares a centered, straight-ahead body cross-section with
current paint. It is not a wheel position or the future path of the vehicle.
"""

import numpy as np

# E4 manufacturer overall width; nominal, not a survey of GEM07 accessories.
# https://cdn.polarisportal.com/servicemanagement-public/OwnerManuals/9939951/Specifications-D1CA1977.html
BODY_HALF_M = 1.41 / 2
FRONT_X_M = 1.835 + 1.2904  # GEM07 profile, bumper from base + base from rear axle.
PREVIEW_X_M = 7.0


def _margin(ground, adjacent, station, sign):
    """Intersect only adjacent observed segments; reject multiple different y's."""
    starts, ends = ground[:-1], ground[1:]
    dx = ends[:, 0] - starts[:, 0]
    spans = (np.minimum(starts[:, 0], ends[:, 0]) <= station) & (
        np.maximum(starts[:, 0], ends[:, 0]) >= station)
    good = adjacent & spans & (np.abs(dx) > 1e-6)
    if not good.any() or np.any(adjacent & spans & (np.abs(dx) <= 1e-6)):
        return None
    a, b = starts[good], ends[good]
    ys = a[:, 1] + (b[:, 1] - a[:, 1]) * (station - a[:, 0]) / dx[good]
    if np.ptp(ys) > 1e-5:
        return None
    return float(sign * np.mean(ys) - BODY_HALF_M)


def _combine(sides, name):
    margins = [s[name] for s in sides.values() if s[name] is not None]
    if margins and min(margins) <= 0.:
        return 'CROSSING', min(margins)
    if len(margins) == 2:
        return 'INSIDE', min(margins)
    return 'UNKNOWN', None


def footprint_observation(result, projector, camera, role_ids):
    """Measure signed lateral distances without changing input or tracker state."""
    control = result.get('control', {})
    mode = control.get('observation_mode')
    ids = {}
    if control.get('valid'):
        if mode and mode.startswith('single_'):
            ids = {mode[7:]: control.get('observed_id')}
        elif mode == 'mixed_near_confirmed':
            if control.get('resolved_pair'):
                ids = dict(zip(('left', 'right'), control['resolved_pair']))
            else:
                ids = {k: v for k, v in role_ids.items() if v == control.get('observed_id')}
        elif mode in ('dual', 'mixed_near_left', 'mixed_near_right'):
            ids = dict(role_ids)  # accepted metric pair may differ from pixel selection
    current = {c['id']:c for c in result.get('candidates', [])}
    sides = {}
    for role, sign in (('left', 1.), ('right', -1.)):
        identity = ids.get(role)
        side = dict(id=identity, support_x_m=None, front_margin_m=None, preview_margin_m=None)
        sides[role] = side
        candidate = current.get(identity, {})
        knots = candidate.get('knots', [])
        if len(knots) < 2:
            continue
        pixels = np.asarray(knots, dtype=float)
        ground, valid = projector.project(pixels, camera)
        valid &= ((pixels[:, 0] >= 0) & (pixels[:, 0] < camera['width']) &
                  (pixels[:, 1] >= 0) & (pixels[:, 1] < camera['height']))
        # The e4 point extractor scans at six-pixel intervals. A missed row or
        # column creates a break even if the tracker's fitted curve crosses it.
        axis = 0 if candidate.get('scan_axis') == 'column' else 1
        adjacent = valid[:-1] & valid[1:] & (np.abs(np.diff(pixels[:, axis])) <= 6.001)
        if adjacent.any():
            supported = np.r_[adjacent, False] | np.r_[False, adjacent]
            x = ground[supported, 0]
            side['support_x_m'] = [float(x.min()), float(x.max())]
            side['front_margin_m'] = _margin(ground, adjacent, FRONT_X_M, sign)
            side['preview_margin_m'] = _margin(ground, adjacent, PREVIEW_X_M, sign)
    front, front_margin = _combine(sides, 'front_margin_m')
    preview, preview_margin = _combine(sides, 'preview_margin_m')
    return dict(front_x_m=FRONT_X_M, front_status=front, front_margin_m=front_margin,
                preview_x_m=PREVIEW_X_M, preview_status=preview, preview_margin_m=preview_margin,
                nominal_body_half_width_m=BODY_HALF_M, wheel_status='UNKNOWN', sides=sides)
