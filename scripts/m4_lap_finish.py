"""End an acceptance run from measured odometry and mission events. No map or sign pose input."""
import math


class OdomFinish:
    def __init__(self, case, origin, short_distance=34.):
        self.case = case
        self.x0,self.y0,self.heading,_ = origin
        self.short_distance = short_distance
        self.last_xy = origin[:2]
        self.travel = 0.
        self.previous_along = 0.
        self.left_gate = False
        self.crossings = []
        self.second_resume_distance = None
        self.done = None

    def update(self, row):
        x,y,yaw,v = (row[k] for k in ('x','y','yaw','measured'))
        self.travel += math.hypot(x-self.last_xy[0],y-self.last_xy[1])
        self.last_xy = (x,y)
        dx,dy = x-self.x0,y-self.y0
        along = dx*math.cos(self.heading)+dy*math.sin(self.heading)
        side = -dx*math.sin(self.heading)+dy*math.cos(self.heading)
        facing = math.cos(yaw-self.heading)>math.cos(math.radians(20))
        near = abs(side)<1. and facing
        if math.hypot(dx,dy)>8.:
            self.left_gate = True
        if self.left_gate and near and self.previous_along<0.<=along and v>0:
            self.crossings.append(row['odom_stamp'])
            self.left_gate = False
        self.previous_along = along
        remaining = math.inf
        if self.case=='two_laps':
            if len(self.crossings)>=2:
                remaining = 0.
            elif len(self.crossings)==1 and self.left_gate and near and -5.<along<0.:
                remaining = -along
        elif self.case=='repeat':
            if int(row['resume_count'])>=2:
                if self.second_resume_distance is None:
                    self.second_resume_distance = self.travel
                remaining = self.second_resume_distance+4.-self.travel
        else:
            remaining = self.short_distance-self.travel
        if remaining<=0 and self.done is None:
            self.done = row['odom_stamp']
        if self.done is not None:
            return 0.
        return min(1.,max(.04,remaining/4.))
