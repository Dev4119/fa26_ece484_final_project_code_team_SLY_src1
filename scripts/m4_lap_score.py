"""Independent Highbay scores from observation timestamps and collision geometry."""
import math

import numpy as np


def stop_events(rows, body, stop_line_x):
    events = []
    first = None
    for i, row in enumerate(rows):
        state = row['state']
        if state == 'STOP_APPROACH' and first is None:
            first = i
        if state != 'RESUME' or first is None:
            continue
        segment = rows[first:i+1]
        holding = [r for r in segment if r['state'] == 'STOP_HOLD']
        slow_since = None
        last_stamp = None
        for item in segment:
            stamp = item['odom_stamp']
            if last_stamp is not None and stamp - last_stamp > .25:
                slow_since = None
            if abs(item['measured']) < .05:
                if slow_since is None:
                    slow_since = stamp
            else:
                slow_since = None
            last_stamp = stamp
        still = 0 if slow_since is None else row['odom_stamp'] - slow_since
        yaw = row['yaw']
        nose_x = row['x'] + max(body[:,0]*math.cos(yaw)-body[:,1]*math.sin(yaw))
        gap = float(stop_line_x - nose_x)
        minimum = min([abs(r['measured']) for r in holding+[row]])
        events.append(dict(approach_s=rows[first]['stamp'], resume_s=row['stamp'],
                           resume_x=row['x'], resume_y=row['y'], bumper_gap_m=gap,
                           stationary_s=still, minimum_abs_speed_m_s=minimum,
                           zero_speed_tolerance_m_s=1e-6,
                           observed_literal_zero=any(r["measured"]==0. for r in holding+[row]),
                           passed=bool(holding and still >= 2.-1e-6 and minimum<=1e-6
                                       and .3<=gap<=.7 and abs(row['y'])<1.5
                                       and abs(yaw)<math.radians(15))))
        first = None
    return events


class CourseScore:
    def __init__(self, track, spawn_x, case, start):
        self.track = track
        track.previous_s = track.project(spawn_x,0)[0]
        track.unwrapped_progress = 0.
        self.case = case
        self.start = start
        self.distance = {'two_laps': 2*track.total, 'repeat': track.total,
                         'bend': 30., 'intrusion': 11.}[case]
        self.finishes = []
        self.checkpoints = []
        self.minimum_margin = math.inf
        self.departures = []
        self.departure_start = None
        self.last_progress = 0.
        self.done = None
        self.violations = set()

    def measure(self, row):
        metric = self.track.metrics(row)
        progress = metric['progress_m']
        self.minimum_margin = min(self.minimum_margin, metric['footprint_margin_m'])
        if metric['footprint_margin_m'] < -.001:
            if self.departure_start is None:
                self.departure_start = row['odom_stamp']
        elif self.departure_start is not None:
            self.departures.append([self.departure_start,row['odom_stamp']])
            self.departure_start = None
        if abs(progress-self.last_progress)>1.:
            self.violations.add('PROGRESS_JUMP')
        self.last_progress = progress
        milestone = len(self.checkpoints)+1
        if progress >= milestone*self.track.total/4:
            if abs(metric['heading_error_rad']) >= math.pi/2:
                self.violations.add('WRONG_WAY_CHECKPOINT')
            self.checkpoints.append(dict(index=milestone,t=row['odom_stamp']))
        if self.case == 'two_laps' and len(self.finishes)<2:
            lap = len(self.finishes)+1
            if progress >= lap*self.track.total and row['measured']>0:
                if math.hypot(row['x']+8,row['y'])<.5 and abs(metric['heading_error_rad'])<math.radians(15):
                    self.finishes.append(row['odom_stamp'])
                elif progress - lap*self.track.total > .6:
                    self.violations.add('MISSED_FINISH_GATE')
        if self.case == 'two_laps':
            crossed = len(self.finishes) == 2
        else:
            crossed = progress >= self.distance
        if crossed and self.done is None:
            self.done = row['odom_stamp']
        return metric

    def report(self, rows, stop_line_x, reason):
        events = stop_events(rows, self.track.body, stop_line_x)
        report = dict(route_length_m=float(self.track.total),progress_m=self.last_progress,
                      minimum_body_tire_margin_m=self.minimum_margin, timed_stops=events,
                      finish_crossings_s=self.finishes, checkpoints=self.checkpoints,
                      lap_times_s=np.diff([self.start,*self.finishes]).tolist(),
                      elapsed_with_stops_s=rows[-1]['odom_stamp']-self.start,
                      final_measured_speed_m_s=rows[-1]['measured'],
                      control_states=list(dict.fromkeys(r['state'] for r in rows)))
        excursions = self.departures.copy()
        if self.departure_start is not None:
            excursions.append([self.departure_start,rows[-1]['odom_stamp']])
        report['footprint_excursions'] = dict(intervals_s=excursions,
            max_outside_m=max(0.,-self.minimum_margin),outside_s=sum(b-a for a,b in excursions),
            all_ended_inside=self.departure_start is None)
        issues = set(self.violations)
        expected = 2 if self.case in ('repeat','two_laps') else 0
        challenge = getattr(self,'marking_challenge',None)
        if challenge=='stop':
            expected=1
        if len(events)!=expected or sum(r['state']=='STOP_HOLD' and rows[i-1]['state']!='STOP_HOLD'
                for i,r in enumerate(rows) if i)>expected or any(not e['passed'] for e in events):
            issues.add('TRAFFIC_STOPS')
        if self.case == 'two_laps':
            if len(self.finishes)!=2 or len(self.checkpoints)!=8:
                issues.add('LAP_COUNT')
            elif [sum(lo<e['resume_s']<hi for e in events)
                  for lo,hi in zip([self.start,self.finishes[0]],self.finishes)] != [1,1]:
                issues.add('STOP_COUNT_PER_LAP')
        if self.case == 'intrusion':
            if reason!='OBSTACLE_RESPONSE' or rows[-1]['x']+1.442002 >= -31.8-.15:
                issues.add('OBSTACLE_PROTECTION')
        elif challenge=='blind':
            if reason!='UNSUPPORTED_STATIONARY':
                issues.add('UNSUPPORTED_HOLD_MISSING')
        elif reason!='FINISHED_STATIONARY' or self.done is None:
            issues.add('INCOMPLETE_ROUTE')
        if abs(rows[-1]['measured'])>(1e-6 if self.case=='two_laps' else .01):
            issues.add('END_NOT_STATIONARY')
        return dict(**report, driving_passed=not issues, driving_issues=sorted(issues))
