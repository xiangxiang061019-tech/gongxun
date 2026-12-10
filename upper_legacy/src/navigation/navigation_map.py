# -*- coding: utf-8 -*-
"""Nominal competition map and footprint-aware forward/turn route planning.

Map axes: origin bottom left, X right, Y up, heading 0 along +X.
Map regions and orientation use the logistics-car reference without rotation.
Station approaches reserve clearance for this 300 mm square chassis.
"""
import heapq
import itertools
import math
from navigation.navigation_service import reference_map, reference_pose_path, MAP_FRAME

FIELD_W = FIELD_H = 2400.0
GRID_MM = 25.0
ROBOT_HALF_MM = 150.0
SAFETY_MM = 20.0
SHORT_LATERAL_MM = 100.0
CONNECT_MM = 150.0
TURN_COST_MM = 180.0
# Native logistics-car reference coordinates: lower-left origin, X right, Y up.
REFERENCE_MAP = reference_map()
def _rect_tuple(rect):
    return (rect.x_min_mm,rect.y_min_mm,rect.x_max_mm,rect.y_max_mm)
START_ZONE_2 = _rect_tuple(REFERENCE_MAP.station_regions["启停区2"])
START_ZONE_1 = _rect_tuple(REFERENCE_MAP.station_regions["启停区1"])
START_ZONES = [START_ZONE_1,START_ZONE_2]
ROUGH_STRIP = _rect_tuple(REFERENCE_MAP.station_regions["粗加工区"])
STORAGE_STRIP = _rect_tuple(REFERENCE_MAP.station_regions["暂存区"])
QR_BOARD = _rect_tuple(REFERENCE_MAP.station_regions["二维码区"])
raw = REFERENCE_MAP.semicircle_regions["原料区"]
RAW_DISK = (*raw.center_mm,raw.radius_mm)
YELLOW_BLOCKS = [_rect_tuple(r) for r in REFERENCE_MAP.forbidden_rects[:4]]
ZONES = {name:_rect_tuple(rect) for name,rect in REFERENCE_MAP.station_regions.items()}
LANES_GREY = [(0.,1850.,2400.,2400.),(0.,0.,2400.,550.),
              (0.,0.,550.,2400.),(1850.,0.,2400.,2400.),
              (0.,1000.,2400.,1400.),(1000.,0.,1400.,2400.)]
LANES = LANES_GREY
# Same reference station approach positions, with the rough-stage clearance
# increased by 40 mm for our 300 mm chassis (reference chassis is 270 mm long).
STATIONS = {
    "二维码": (1150.,375.,0.), "原料区": (2090.,1155.,90.),
    "粗加工1": (325.,1050.,-90.), "粗加工2": (325.,1200.,-90.),
    "粗加工3": (325.,1350.,-90.), "暂存1": (1040.,2020.,180.),
    "暂存2": (1190.,2070.,180.), "暂存3": (1340.,2020.,180.),
}
INFLATE={name:ROBOT_HALF_MM+SAFETY_MM for name in ("yellow","rough","storage","qr","raw")}
INFLATE["edge"]=ROBOT_HALF_MM
START_DOCK={2:(150.,150.,0.),1:(2250.,150.,-180.)}
CLOSURES=[]

def toggle_blockage(x,y):
    for i,closure in enumerate(CLOSURES):
        if math.dist((x,y),closure.center_mm)<=150:
            del CLOSURES[i]
            return "已移除通道封闭"
    plan_map=reference_map(CLOSURES)
    closure=plan_map.add_channel_closure((x,y))
    if closure is None:
        return "该位置不能放置封路障碍"
    CLOSURES.append(closure)
    return "已封闭该通道，请重新规划并上传"

def blocking_rects():
    return YELLOW_BLOCKS+[ROUGH_STRIP,STORAGE_STRIP,QR_BOARD]+[_rect_tuple(c.barrier) for c in CLOSURES]

HEADINGS = (0.0, 90.0, 180.0, -90.0)
DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))


def wrap_angle(a):
    return (float(a) + 180.0) % 360.0 - 180.0


def in_grey_lane(x, y, margin=0.0):
    return any(r[0] - margin <= x <= r[2] + margin and
               r[1] - margin <= y <= r[3] + margin
               for r in LANES_GREY + START_ZONES)


def _expand(rect, margin):
    return (rect[0]-margin, rect[1]-margin, rect[2]+margin, rect[3]+margin)


def _polygon(x, y, yaw):
    a = math.radians(yaw)
    co, si = math.cos(a), math.sin(a)
    h = ROBOT_HALF_MM
    return [(x + co*dx - si*dy, y + si*dx + co*dy)
            for dx, dy in ((h,h), (-h,h), (-h,-h), (h,-h))]


def _intersects_rect(poly, rect):
    other = [(rect[0],rect[1]), (rect[2],rect[1]),
             (rect[2],rect[3]), (rect[0],rect[3])]
    axes = [(1.,0.), (0.,1.)]
    for i in (0,1):
        dx = poly[i+1][0]-poly[i][0]
        dy = poly[i+1][1]-poly[i][1]
        axes.append((-dy,dx))
    for ax, ay in axes:
        p = [ax*x+ay*y for x,y in poly]
        q = [ax*x+ay*y for x,y in other]
        if max(p) < min(q)-1e-7 or max(q) < min(p)-1e-7:
            return False
    return True


def _distance_rect(x, y, rect):
    return math.hypot(max(rect[0]-x, 0., x-rect[2]),
                      max(rect[1]-y, 0., y-rect[3]))


class FieldPlanner:
    """A* state includes heading; travel uses forward/reverse axial moves.

    Small lateral connectors are limited to 100 mm at start/end. They allow
    leaving a 300 mm square start zone without rotating a 300 mm square car
    against the field boundary. Long travel never uses lateral grid moves.
    """
    def __init__(self, grid=GRID_MM):
        self.grid = float(grid)
        self.cols = int(FIELD_W/self.grid)
        self.rows = int(FIELD_H/self.grid)
        self._pose_cache = {}
        self._turn_cache = {}
        self.last_error = ""

    def can_place_robot(self, x, y, yaw=0.0):
        if not all(math.isfinite(v) for v in (x,y,yaw)):
            return False
        key = (round(x,5), round(y,5), round(wrap_angle(yaw),5))
        if key in self._pose_cache:
            return self._pose_cache[key]
        poly = _polygon(x,y,yaw)
        clear = not any(px < -1e-6 or py < -1e-6 or
                        px > FIELD_W+1e-6 or py > FIELD_H+1e-6 or
                        not in_grey_lane(px,py,margin=1e-6) for px,py in poly)
        if clear:
            for rect in blocking_rects():
                if _intersects_rect(poly,_expand(rect,SAFETY_MM)):
                    clear = False
                    break
        if clear:
            a = math.radians(yaw)
            dx,dy = RAW_DISK[0]-x,RAW_DISK[1]-y
            bx = dx*math.cos(a)+dy*math.sin(a)
            by = -dx*math.sin(a)+dy*math.cos(a)
            clear = math.hypot(max(abs(bx)-ROBOT_HALF_MM,0.),
                               max(abs(by)-ROBOT_HALF_MM,0.)) > RAW_DISK[2]+SAFETY_MM
        self._pose_cache[key] = clear
        return clear

    def is_blocked(self,x,y,allow_goal=False):
        return not self.can_place_robot(x,y,0.0)

    def can_rotate_robot(self,x,y):
        key = (round(x,5),round(y,5))
        if key in self._turn_cache:
            return self._turn_cache[key]
        radius = math.sqrt(2.)*ROBOT_HALF_MM+SAFETY_MM
        clear = (radius <= x <= FIELD_W-radius and radius <= y <= FIELD_H-radius)
        if clear:
            clear = all(_distance_rect(x,y,r) > radius for r in
                        blocking_rects())
        if clear:
            clear = math.hypot(x-RAW_DISK[0],y-RAW_DISK[1]) > radius+RAW_DISK[2]
        self._turn_cache[key] = clear
        return clear

    def segment_clear(self,a,b,yaw):
        distance = math.hypot(b[0]-a[0],b[1]-a[1])
        count = max(1,math.ceil(distance/12.5))
        return all(self.can_place_robot(a[0]+(b[0]-a[0])*i/count,
                                        a[1]+(b[1]-a[1])*i/count,yaw)
                   for i in range(count+1))

    def _segment_clear(self,a,b,step_mm=20.0):
        yaw = math.degrees(math.atan2(b[1]-a[1],b[0]-a[0]))
        return self.segment_clear(a,b,yaw)

    def _cell_of(self,x,y):
        return (round(x/self.grid),round(y/self.grid))

    def _center_of(self,cell):
        return (cell[0]*self.grid,cell[1]*self.grid)

    def _suffix(self,pose,goal):
        dx,dy = goal[0]-pose[0],goal[1]-pose[1]
        distance = math.hypot(dx,dy)
        if distance > CONNECT_MM+1e-6:
            return None
        choices = []
        for travel_yaw,turn_before in ((goal[2],True),(pose[2],False)):
            angle = math.radians(travel_yaw)
            lateral = abs(-math.sin(angle)*dx+math.cos(angle)*dy)
            if lateral > SHORT_LATERAL_MM+1e-6:
                continue
            differs = abs(wrap_angle(goal[2]-pose[2])) > 1e-5
            turn_xy = pose[:2] if turn_before else goal[:2]
            if differs and not self.can_rotate_robot(*turn_xy):
                continue
            if not self.segment_clear(pose,goal,travel_yaw):
                continue
            suffix = []
            if turn_before and differs:
                suffix.append((pose[0],pose[1],goal[2]))
            if distance > 1e-6:
                suffix.append((goal[0],goal[1],travel_yaw))
            if not turn_before and differs:
                suffix.append(goal)
            cost = distance+6*lateral+(TURN_COST_MM if differs else 0.)
            choices.append((cost,suffix))
        return min(choices,key=lambda item:item[0]) if choices else None

    def plan_poses(self,start,goal):
        start = tuple(float(v) for v in start[:3])
        goal = (float(goal[0]),float(goal[1]),wrap_angle(goal[2]))
        if not self.can_place_robot(*start):
            self.last_error = "起点无法完整容纳300×300车体，或车头方向不符"
            return None
        if not self.can_place_robot(*goal):
            self.last_error = "目标外廓越界或侵入禁行/工位区域"
            return None
        candidate = reference_pose_path(self,start,goal,CLOSURES)
        if candidate is not None:
            self.last_backend = "reference_xy_astar"
            return simplify_poses(candidate)
        # The reference XY search has no chassis heading state. Keep a
        # constrained fallback where its nominal corner cannot fit our car.
        self.last_backend = "reference_map_heading_astar"
        counter = itertools.count()
        queue, came, cost, prefixes = [], {}, {}, {}
        sx,sy = self._cell_of(*start[:2])
        ring = math.ceil(CONNECT_MM/self.grid)
        for ix in range(sx-ring,sx+ring+1):
            for iy in range(sy-ring,sy+ring+1):
                x,y = self._center_of((ix,iy))
                dx,dy = x-start[0],y-start[1]
                distance = math.hypot(dx,dy)
                lateral = abs(-math.sin(math.radians(start[2]))*dx+
                              math.cos(math.radians(start[2]))*dy)
                if distance > CONNECT_MM+1e-6 or lateral > SHORT_LATERAL_MM+1e-6:
                    continue
                if not self.segment_clear(start,(x,y),start[2]):
                    continue
                for hi,heading in enumerate(HEADINGS):
                    diff = abs(wrap_angle(heading-start[2]))
                    if diff > 1e-5 and not self.can_rotate_robot(x,y):
                        continue
                    node = (ix,iy,hi)
                    initial_cost = distance+6*lateral+TURN_COST_MM*diff/90.
                    prefix = [start]
                    if distance > 1e-6:
                        prefix.append((x,y,start[2]))
                    if diff > 1e-5:
                        prefix.append((x,y,heading))
                    cost[node],came[node],prefixes[node] = initial_cost,None,prefix
                    h = abs(x-goal[0])+abs(y-goal[1])
                    heapq.heappush(queue,(initial_cost+h,next(counter),initial_cost,node))
        best = None
        while queue:
            estimate,_,g,node = heapq.heappop(queue)
            if g != cost.get(node):
                continue
            if best is not None and estimate >= best[0]-1e-6:
                break
            ix,iy,hi = node
            x,y = self._center_of((ix,iy))
            pose = (x,y,HEADINGS[hi])
            suffix = self._suffix(pose,goal)
            if suffix and (best is None or g+suffix[0] < best[0]):
                best = (g+suffix[0],node,suffix[1])
            transitions = []
            dx,dy = DIRECTIONS[hi]
            for sign in (1,-1):
                nxt = (ix+sign*dx,iy+sign*dy,hi)
                nx,ny = self._center_of(nxt[:2])
                if (0 <= nxt[0] <= self.cols and 0 <= nxt[1] <= self.rows
                        and self.segment_clear((x,y),(nx,ny),HEADINGS[hi])):
                    transitions.append((nxt,self.grid*(1.0 if sign>0 else 1.15)))
            if self.can_rotate_robot(x,y):
                transitions.extend([((ix,iy,(hi+1)%4),TURN_COST_MM),
                                    ((ix,iy,(hi-1)%4),TURN_COST_MM)])
            for nxt,step in transitions:
                new_cost = g+step
                if new_cost >= cost.get(nxt,float('inf')):
                    continue
                cost[nxt],came[nxt] = new_cost,node
                nx,ny = self._center_of(nxt[:2])
                h = abs(nx-goal[0])+abs(ny-goal[1])
                heapq.heappush(queue,(new_cost+h,next(counter),new_cost,nxt))
        if best is None:
            self.last_error = "找不到同时满足车体外廓和转向空间的路线"
            return None
        nodes = []
        node = best[1]
        while came[node] is not None:
            x,y = self._center_of(node[:2])
            nodes.append((x,y,HEADINGS[node[2]]))
            node = came[node]
        poses = prefixes[node]+list(reversed(nodes))+best[2]
        return simplify_poses(poses)

    def plan(self,start_xy,goal_xy):
        poses = self.plan_poses((*start_xy[:2],0.),(*goal_xy[:2],0.))
        return [p[:2] for p in poses] if poses else None


def simplify_poses(poses):
    out = []
    for pose in poses:
        pose = (float(pose[0]),float(pose[1]),wrap_angle(pose[2]))
        if out and math.hypot(pose[0]-out[-1][0],pose[1]-out[-1][1]) < 1e-7 and abs(wrap_angle(pose[2]-out[-1][2])) < 1e-7:
            continue
        while len(out) >= 2 and abs(wrap_angle(out[-2][2]-pose[2])) < 1e-7 and abs(wrap_angle(out[-1][2]-pose[2])) < 1e-7:
            a,b = out[-2],out[-1]
            u,v = (b[0]-a[0],b[1]-a[1]),(pose[0]-b[0],pose[1]-b[1])
            if abs(u[0]*v[1]-u[1]*v[0]) > 1e-5 or u[0]*v[0]+u[1]*v[1] <= 0:
                break
            out.pop()
        out.append(pose)
    return out


def plan_waypoints(table_points,current_pose=None,max_points=64):
    if not table_points:
        return [],""
    if current_pose is None or len(current_pose) < 3:
        return None,"规划需要已标定的场地起点X/Y和车头方向"
    planner = FieldPlanner()
    previous = tuple(current_pose[:3])
    waypoints = []
    for x,y,yaw,flags,timeout_s,acceptance in table_points:
        path = planner.plan_poses(previous,(x,y,yaw))
        if path is None:
            return None,"目标(%.0f,%.0f)：%s" % (x,y,planner.last_error)
        emitted = path[1:] or [path[-1]]
        for index,(px,py,heading) in enumerate(emitted):
            point_flags = (flags | 0x01) if index == len(emitted)-1 else 0x01
            waypoints.append((px,py,heading,point_flags,timeout_s,acceptance))
        previous = (float(x),float(y),wrap_angle(yaw))
    if len(waypoints)>max_points:
        return None,"规划出%d点，超过%d点上限" % (len(waypoints),max_points)
    return waypoints,""


MISSION_STAGES = [
    ("二维码",*STATIONS["二维码"],False),
    ("第一批原料",*STATIONS["原料区"],True),
    ("第一批粗加工",*STATIONS["粗加工2"],True),
    ("第一批暂存",*STATIONS["暂存2"],True),
    ("第二批原料",*STATIONS["原料区"],True),
    ("第二批粗加工",*STATIONS["粗加工2"],True),
    ("第二批暂存",*STATIONS["暂存2"],True),
    ("返回启停区",None,None,None,True),
]


def build_mission_targets(start_zone=2):
    dock = START_DOCK.get(int(start_zone))
    if dock is None:
        raise ValueError("起点只能是1或2")
    targets = []
    for name,x,y,yaw,tight in MISSION_STAGES:
        if x is None:
            x,y,yaw = dock
        targets.append((float(x),float(y),float(yaw),0x01 | (0x02 if tight else 0),120.,4.,name))
    return targets


def plan_mission(start_zone=2,max_points=64,current_pose=None):
    dock = START_DOCK[int(start_zone)]
    targets = build_mission_targets(start_zone)
    table = [t[:6] for t in targets]
    waypoints,error = plan_waypoints(table,current_pose or dock,max_points)
    return (None,error) if waypoints is None else (waypoints,targets)


def prepare_taught_route(points,current_pose,max_points=64):
    """OPS teaching: split long legs into turn, axial travel, final heading.

    No field map is inferred from arbitrary OPS coordinates. The recorded
    turn locations still require sufficient physical clearance on site.
    """
    previous=tuple(float(v) for v in current_pose[:3])
    out=[]
    for x,y,yaw,flags,timeout_s,acceptance in points:
        target=(float(x),float(y),wrap_angle(yaw))
        dx,dy=target[0]-previous[0],target[1]-previous[1]
        distance=math.hypot(dx,dy)
        travel=previous[2]
        if distance>SHORT_LATERAL_MM:
            travel=wrap_angle(math.degrees(math.atan2(dy,dx))+90.)
            if abs(wrap_angle(travel-previous[2]))>90.:
                travel=wrap_angle(travel+180.)
        if abs(wrap_angle(travel-previous[2]))>1e-5:
            out.append((previous[0],previous[1],travel,1,timeout_s,acceptance))
        if distance>1e-5:
            out.append((target[0],target[1],travel,1,timeout_s,acceptance))
        if not out or abs(wrap_angle(target[2]-travel))>1e-5:
            out.append((*target,flags|1,timeout_s,acceptance))
        else:
            out[-1]=(*out[-1][:3],flags|1,timeout_s,acceptance)
        previous=target
    if len(out)>max_points:
        raise ValueError("示教路线分解后超过%d点" % max_points)
    return out
