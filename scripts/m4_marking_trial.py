"""Test-scene paint edits and independent odometry scoring; never imported by driving nodes."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET
import numpy as np


def pose_at(track, station):
    s = station % track.total
    i = min(np.searchsorted(track.s, s, side='right')-1, len(track.center)-1)
    u = (s-track.s[i])/track.length[i]
    xy = track.center[i]+u*track.delta[i]
    return float(xy[0]), float(xy[1]), math.atan2(track.delta[i,1], track.delta[i,0])


def make_section(world_path, track, shape, length):
    model_dir = Path('/workspace/gem_simulator/gem_gazebo/models/highbay_track')
    source = model_dir/'meshes/highbay_track.dae'
    mesh = ET.parse(source)
    ns = mesh.getroot().tag.split('}')[0][1:]
    ET.register_namespace('', ns)
    entry = 8.5 if shape=='curve' else (116.5 if shape=='stop' else 130.0)
    # A bend can place the rear axle slightly inside the reference arc. Include
    # a measured exit margin and score the actual odometry distance independently.
    end = entry+length+0.20
    # Carry the worn paint into the lookahead beyond the scored axle window.
    paint_end = end+4.5
    start_x,start_y,start_yaw = pose_at(track,entry)
    stop_origin = np.array([start_x,start_y])
    stop_tangent = np.array([math.cos(start_yaw),math.sin(start_yaw)])
    gaps = [(entry+.65, entry+.80), (end-.85, end-.70),(paint_end-.8,paint_end-.65)]
    for role in ('Left', 'Right'):
        geo = mesh.find(f'.//{{*}}geometry[@id="Lane_{role}-mesh"]')
        src = geo.find('.//{*}source')
        arr = src.find('{*}float_array')
        quads = np.fromstring(arr.text, sep=' ').reshape(-1,4,3)
        node = mesh.find(f'.//{{*}}node[@id="Lane_{role}"]')
        matrix = np.fromstring(node.find('{*}matrix').text, sep=' ').reshape(4,4)
        intervals = [(entry,paint_end)] if role=='Left' or shape=='blind' else gaps
        holes = [(lo+shift,hi+shift) for lo,hi in intervals for shift in (-track.total,0.,track.total)]
        if shape == 'field':
            # Inner stripe gaps on the long right bend and where it opens onto
            # the return straight. The opposite physical stripe remains intact.
            # The long bend turns right; the exit turns left. The mesh
            # stripe on the inside therefore changes at the inflection.
            holes = [(7., 16.)] if role == 'Left' else [(34., 39.)]
        kept = []
        for i, quad in enumerate(quads):
            # Convert the ends of this stripe segment into route station about
            # its own indexed cross section (a nearby parallel lane can be closer).
            ends = (np.array([quad[:2].mean(axis=0),quad[2:].mean(axis=0)]) @ matrix[:3,:3].T
                    + matrix[:3,3])[:,:2]
            tangent = track.delta[i]/track.length[i]
            a,b = track.s[i] + (ends-track.center[i]) @ tangent
            if shape=='stop':
                # The sign is on a straight shared by two mesh strips at the
                # same physical position. Cut both copies of the paint there.
                lateral=(ends-stop_origin) @ np.array([-stop_tangent[1],stop_tangent[0]])
                if np.max(np.abs(lateral)) <= 2.1:
                    a,b = entry + (ends-stop_origin) @ stop_tangent
                    if b<a:
                        a,b=b,a
                        quad=quad[[2,3,0,1]]
            if b <= a or all(b<=lo or a>=hi for lo,hi in holes):
                kept.append(quad)
                continue
            edges = sorted({a,b,*[v for span in holes for v in span if a<v<b]})
            for lo,hi in zip(edges, edges[1:]):
                if any(left <= (lo+hi)/2 <= right for left,right in holes):
                    continue
                u,v = (lo-a)/(b-a),(hi-a)/(b-a)
                start,finish = quad[:2],quad[[3,2]]
                kept.append(np.vstack((start+u*(finish-start),(start+v*(finish-start))[::-1])))
        points = np.array(kept).reshape(-1,3)
        arr.text = ' '.join(format(v,'.9g') for v in points.flat)
        arr.set('count',str(points.size))
        src.find('.//{*}accessor').set('count',str(len(points)))
        triangles = geo.find('.//{*}triangles')
        triangles.set('count',str(2*len(kept)))
        triangles.find('{*}p').text = ' '.join(f'{4*i+j} 0' for i in range(len(kept)) for j in (1,3,0,1,2,3))
    for texture in mesh.findall('.//{*}image/{*}init_from'):
        if texture.text and '://' not in texture.text:
            texture.text = (source.parent/texture.text).resolve().as_uri()
    visual = world_path.parent/'worn_track.dae'
    mesh.write(visual, encoding='utf-8', xml_declaration=True)
    tree = ET.parse(world_path)
    world = tree.getroot().find('world')
    include = next(n for n in world.findall('include') if n.findtext('uri')=='model://highbay_track')
    model = ET.parse(model_dir/'model.sdf').getroot().find('model')
    ET.SubElement(model,'pose').text = include.findtext('pose')
    model.find('link/visual/geometry/mesh/uri').text = visual.as_uri()
    world.remove(include)
    world.append(model)
    if shape == 'field':
        from m4_highbay_world import box
        # Paved neighboring exit; build an actual second corridor alongside
        # the target lane, opening out from the bend. Scene coordinates never
        # reach the perception node.
        def point(station, offset):
            x,y,yaw=pose_at(track,station)
            return np.array([x-offset*math.sin(yaw), y+offset*math.cos(yaw)])
        for i, station in enumerate(np.arange(37., 48., .5)):
            width = 3.3 * min(1., (station-36.)/5.)
            for paint in (False, True):
                offset = 1.65 + width * (1. if paint else .5)
                a, b = point(station, offset), point(station+.5, offset)
                angle = math.atan2(*(b-a)[::-1])
                mid = (a+b)/2
                z = .225 if paint else .205
                name = ('adjacent_exit_paint_' if paint else 'adjacent_exit_road_') + str(i)
                box(world, name, (*mid,z), (np.linalg.norm(b-a)+.02, .085 if paint else width+.12, .004),
                    '.92 .9 .25 1' if paint else '.16 .16 .16 1')
                world.findall('model')[-1].find('pose').text = f'{mid[0]} {mid[1]} {z} 0 0 {angle}'
    if shape=='neighbor':
        from m4_highbay_world import box
        x,y,_=pose_at(track,entry+2.)
        for i, offset in enumerate((2.8,5.9)):
            box(world,'neighbor_marking_'+str(i),(x,y+offset,.225),(14.,.09,.007),'.92 .90 .25 1')
    tree.write(world_path, encoding='utf-8', xml_declaration=True)
    return entry, end


def score(rows, track, entry, end, traffic=False):
    first = last = before = after = None
    distance = 0.
    modes = {}
    exit_captures = set()
    exit_modes = set()
    minimum = math.inf
    issues = set()
    resume_at = None
    for row in rows:
        if row['state']=='RESUME':
            resume_at = row['odom_stamp']
        elif resume_at is not None and row['measured']>.01:
            resume_at = None
        xy = row['x'], row['y']
        raw, _, heading, _ = track.project(*xy)
        station = entry+math.remainder(raw-entry,track.total)
        if before and first is None and before[0] < entry <= station:
            first = entry
        if first is not None and before and last is None:
            d = station-before[0]
            if d < -.01 or d > 1.0:
                issues.add('DISCONTINUOUS_PROGRESS')
            if d > 0:
                fraction = max(0., min(end,station)-max(entry,before[0]))/d
                distance += math.dist(xy,before[1])*fraction
            if entry <= station <= end:
                mode = row.get('path_source','unknown')
                modes[mode] = modes.get(mode,0)+1
                minimum = min(minimum, row['measured'])
                if abs(math.remainder(row['yaw']-heading,2*math.pi))>.45:
                    issues.add('WRONG_HEADING')
                expected_traffic = traffic and (row['state'] in ('STOP_APPROACH','STOP_HOLD','RESUME') or
                        (resume_at is not None and row['odom_stamp']-resume_at < 2.))
                if not expected_traffic and (row['state'] not in ('LANE_TRACK','CACHED_PATH') or row['measured']<=.01):
                    issues.add('INTERRUPTED')
            if station>=end:
                last = station
        # A marked bend can normally have only one measured side. Recovery
        # needs fresh current-image paths and a target audit against track truth.
        if last is not None and station>=end+4.7 and row['state']=='LANE_TRACK':
            mode = row.get('path_source','')
            if (mode=='dual' or mode.startswith(('single','mixed'))) and float(row['observation_age_s'])<=.5:
                exit_modes.add(mode)
                exit_captures.add(row['lane_stamp'])
                if len(exit_captures)>=3:
                    after = station
        before = station, xy
    if not any(name.startswith(('single','mixed')) or name=='predicted_cached_path' for name in modes):
        issues.add('NO_SINGLE_OR_CACHE_IN_SCORED_WINDOW')
    if first is None or last is None or after is None:
        issues.add('INCOMPLETE_OR_NO_RECOVERY')
    return dict(path_source_samples=modes,exit_current_modes=sorted(exit_modes),exit_distinct_captures=len(exit_captures),entry_station_m=entry,exit_station_m=end,section_length_m=end-entry,
                odom_in_section_m=distance,minimum_speed_mps=None if minimum==math.inf else minimum,
                recovered_current_path=after is not None,issues=sorted(issues))
