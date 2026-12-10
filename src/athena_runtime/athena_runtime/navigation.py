"""Inflated lab floor plan, live scan obstacles, four-connected A* and heading control."""
import heapq
import math

from .common import angle, clip


class Navigator:
    resolution = .10
    radius = .28

    def __init__(self, lab):
        self.stations = lab['stations']
        self.static = set()
        self.dynamic = set()
        self.path = []
        self.goal = None
        for x,y,z,a,b,c in lab['boxes']:
            self.inflate(self.static, x-a/2, y-b/2, x+a/2, y+b/2)

    def inflate(self, cells, xmin, ymin, xmax, ymax):
        r, h = self.radius, self.resolution
        for i in range(math.ceil((xmin-r)/h), math.floor((xmax+r)/h)+1):
            for j in range(math.ceil((ymin-r)/h), math.floor((ymax+r)/h)+1):
                if math.hypot(max(xmin-i*h, i*h-xmax, 0), max(ymin-j*h, j*h-ymax, 0)) <= r:
                    cells.add((i,j))

    def scan(self, scan, pose):
        x,y,yaw = pose
        ox,oy = x+.135*math.cos(yaw), y+.135*math.sin(yaw)
        self.dynamic = set()
        for i,dist in enumerate(scan.ranges):
            if not math.isfinite(dist) or not max(.34,scan.range_min)<dist<min(3.,scan.range_max):
                continue
            a = yaw+scan.angle_min+i*scan.angle_increment
            px,py = ox+dist*math.cos(a), oy+dist*math.sin(a)
            self.inflate(self.dynamic,px,py,px,py)

    def plan(self, pose, goal):
        h = self.resolution
        start,end = [tuple(round(v/h) for v in p[:2]) for p in (pose,goal)]
        blocked = self.static | self.dynamic
        if start in blocked or end in blocked:
            return []
        frontier = [(0,start)]
        parents,cost = {start:None},{start:0}
        while frontier:
            _,current = heapq.heappop(frontier)
            if current == end:
                path = []
                while current != start:
                    path.append((current[0]*h,current[1]*h))
                    current = parents[current]
                return path[::-1] or [goal[:2]]
            x,y = current
            for n in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                if abs(n[0])>=50 or abs(n[1])>=45 or n in blocked:
                    continue
                g = cost[current]+1
                if g < cost.get(n, math.inf):
                    parents[n],cost[n] = current,g
                    heapq.heappush(frontier,(g+abs(n[0]-end[0])+abs(n[1]-end[1]),n))
        return []

    def velocity(self, pose, goal):
        x,y,yaw = pose
        dist = math.hypot(goal[0]-x,goal[1]-y)
        self.path = self.plan(pose,goal)
        if not self.path:
            return 0.,0.,False
        if dist < .065:
            err = angle(goal[2]-yaw)
            return 0.,clip(err,-.094,.094) if abs(err)>.075 else 0.,abs(err)<=.075
        target = next((p for p in self.path if math.hypot(p[0]-x,p[1]-y)>.09),goal)
        err = angle(math.atan2(target[1]-y,target[0]-x)-yaw)
        speed = min(.043,max(.009,(dist-.05)*.45)) if abs(err)<.30 else 0.
        return speed, clip(.6*err,-.094,.094),False
