"""Offline static-grid validation, not search or permission to execute.

Closed-cell SAT and inflated interval bounds conservatively cover the specified
linear-position/shortest-yaw interpolation, not arbitrary controller motion.
Unknown cells and the outside of the map are blocked.
"""
from dataclasses import dataclass
import hashlib
import json
import math
import time


def finite(value):
    return type(value) in (int,float) and math.isfinite(value)


def identity(value):
    return isinstance(value,str) and 1<=len(value)<=128


def digest(document):
    return hashlib.sha256(json.dumps(document,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


@dataclass(frozen=True)
class Grid:
    map_id: str
    revision: str
    resolution: float
    origin: tuple
    cells: tuple
    sha256: str

    @classmethod
    def parse(cls, value):
        try:
            if (set(value)!={'schema_version','map_id','revision','frame_id','resolution_m','origin_xy_m','cells'}
                    or value['schema_version']!='p2-grid-0.1' or value['frame_id']!='world'
                    or not identity(value['map_id']) or not identity(value['revision'])
                    or not finite(value['resolution_m']) or not 0<value['resolution_m']<=1000):
                raise ValueError()
            origin=value['origin_xy_m'];cells=value['cells']
            if (not isinstance(origin,list) or len(origin)!=2 or any(not finite(x) or abs(x)>1e6 for x in origin)
                    or not isinstance(cells,list) or not cells or len(cells)>2048
                    or not isinstance(cells[0],list) or not 1<=len(cells[0])<=2048
                    or len(cells)*len(cells[0])>262144):
                raise ValueError()
            width=len(cells[0])
            if any(not isinstance(row,list) or len(row)!=width or any(type(c) is not int or c not in (-1,0,1) for c in row) for row in cells):
                raise ValueError()
            return cls(value['map_id'],value['revision'],value['resolution_m'],tuple(origin),
                       tuple(tuple(row) for row in cells),digest(value))
        except (KeyError,TypeError,ValueError):
            raise ValueError('INVALID_GRID') from None


@dataclass(frozen=True)
class Vehicle:
    profile_id: str
    revision: str
    front: float
    rear: float
    half_width: float
    margin: float
    min_radius: float
    source: str
    sha256: str

    @classmethod
    def parse(cls,value):
        try:
            keys={'schema_version','profile_id','revision','frame_id','reference_point','front_m','rear_m',
                  'half_width_m','tracking_margin_m','minimum_turning_radius_m','source'}
            positive=('front_m','rear_m','half_width_m','minimum_turning_radius_m')
            if (set(value)!=keys or value['schema_version']!='p2-vehicle-geometry-0.1'
                    or value['frame_id']!='world' or value['reference_point']!='rear_axle'
                    or not identity(value['profile_id']) or not identity(value['revision'])
                    or not isinstance(value['source'],str) or not 1<=len(value['source'])<=512
                    or any(not finite(value[k]) or not 0<value[k]<=1000 for k in positive)
                    or not finite(value['tracking_margin_m']) or not 0<=value['tracking_margin_m']<=100):
                raise ValueError()
            return cls(value['profile_id'],value['revision'],value['front_m'],value['rear_m'],value['half_width_m'],
                       value['tracking_margin_m'],value['minimum_turning_radius_m'],value['source'],digest(value))
        except (KeyError,TypeError,ValueError):
            raise ValueError('INVALID_VEHICLE_GEOMETRY') from None

    def polygon(self,pose,extra=0.):
        x,y,yaw=pose;c,s=math.cos(yaw),math.sin(yaw);margin=self.margin+extra
        return tuple((x+u*c-v*s,y+u*s+v*c) for u,v in (
            (-self.rear-margin,-self.half_width-margin),(self.front+margin,-self.half_width-margin),
            (self.front+margin,self.half_width+margin),(-self.rear-margin,self.half_width+margin)))


def overlaps(polygon, xmin,ymin,size):
    square=((xmin,ymin),(xmin+size,ymin),(xmin+size,ymin+size),(xmin,ymin+size))
    axes=[(1.,0.),(0.,1.)]
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        axes.append((-(b[1]-a[1]),b[0]-a[0]))
    for ax,ay in axes:
        first=[x*ax+y*ay for x,y in polygon];second=[x*ax+y*ay for x,y in square]
        if max(first)<min(second)-1e-10 or max(second)<min(first)-1e-10:
            return False
    return True


class ValidationBudget:
    def __init__(self,seconds=2.,samples=20000,cell_checks=2000000):
        if (not finite(seconds) or not 0<seconds<=10 or type(samples) is not int or not 1<=samples<=100000
                or type(cell_checks) is not int or not 1<=cell_checks<=10000000):
            raise ValueError('INVALID_VALIDATION_BUDGET')
        self.deadline=time.monotonic()+seconds
        self.max_samples,self.max_checks=samples,cell_checks
        self.samples=self.cell_checks=0

    def check(self):
        if time.monotonic()>self.deadline or self.samples>self.max_samples or self.cell_checks>self.max_checks:
            raise ValueError('VALIDATION_BUDGET_EXCEEDED')


def collision(grid,vehicle,pose,budget,extra=0.):
    budget.samples+=1;budget.check()
    polygon=vehicle.polygon(pose,extra)
    xmin=min(p[0] for p in polygon);xmax=max(p[0] for p in polygon)
    ymin=min(p[1] for p in polygon);ymax=max(p[1] for p in polygon)
    ox,oy=grid.origin;r=grid.resolution;width=len(grid.cells[0]);height=len(grid.cells)
    if xmin<=ox or ymin<=oy or xmax>=ox+width*r or ymax>=oy+height*r:
        return 'OUTSIDE_MAP'
    # Include touching neighbour cells on both sides of a grid boundary.
    left=max(0,math.floor((xmin-ox)/r-1e-10));right=min(width-1,math.floor((xmax-ox)/r+1e-10))
    bottom=max(0,math.floor((ymin-oy)/r-1e-10));top=min(height-1,math.floor((ymax-oy)/r+1e-10))
    for j in range(bottom,top+1):
        for i in range(left,right+1):
            budget.cell_checks+=1
            if budget.cell_checks%64==0:budget.check()
            cell=grid.cells[j][i]
            if cell!=0 and overlaps(polygon,ox+i*r,oy+j*r,r):
                return 'UNKNOWN_SPACE' if cell==-1 else 'COLLISION'
    budget.check()
    return None


def pose(value):
    if not isinstance(value,list) or len(value)!=3 or any(not finite(v) or abs(v)>1e6 for v in value):
        raise ValueError('INVALID_POSE')
    return tuple(float(v) for v in value)


def validate_candidate(document,*,budget=None):
    if not isinstance(document,dict) or set(document)!={'schema_version','map','vehicle','start_pose','goal_xy_m','poses'} or document['schema_version']!='p2-path-check-0.1':
        raise ValueError('INVALID_PATH_CHECK_DOCUMENT')
    grid=Grid.parse(document['map']);vehicle=Vehicle.parse(document['vehicle'])
    start=pose(document['start_pose']);goal=document['goal_xy_m'];raw=document['poses']
    if not isinstance(goal,list) or len(goal)!=2 or any(not finite(v) or abs(v)>1e6 for v in goal):
        raise ValueError('INVALID_GOAL')
    if not isinstance(raw,list) or not 2<=len(raw)<=2048:
        raise ValueError('INVALID_CANDIDATE')
    poses=[pose(p) for p in raw];budget=budget or ValidationBudget()
    reason=None;segment=None
    if math.dist(poses[0][:2],start[:2])>1e-6 or abs(math.remainder(poses[0][2]-start[2],2*math.pi))>1e-6:
        reason='START_MISMATCH'
    elif math.dist(poses[-1][:2],goal)>1e-6:
        reason='GOAL_MISMATCH'
    radius=math.hypot(max(vehicle.front,vehicle.rear)+vehicle.margin,vehicle.half_width+vehicle.margin)
    spacing=min(.05,grid.resolution/4)
    try:
        if reason is None:
            for segment,(a,b) in enumerate(zip(poses,poses[1:])):
                length=math.dist(a[:2],b[:2]);turn=math.remainder(b[2]-a[2],2*math.pi)
                if length<=1e-9:
                    reason='ZERO_LENGTH_SEGMENT';break
                # Arc length implied by the chord and the shortest yaw change.
                arc=length if abs(turn)<1e-8 else length*abs(turn)/(2*math.sin(abs(turn)/2))
                if abs(turn)/arc>1/vehicle.min_radius+1e-9:
                    reason='CURVATURE_LIMIT';break
                if abs(turn)>.1+1e-9:
                    reason='ANGULAR_SAMPLING_TOO_COARSE';break
                heading=math.atan2(b[1]-a[1],b[0]-a[0])
                if abs(math.remainder(heading-(a[2]+turn/2),2*math.pi))>.05:
                    reason='NON_FORWARD_SEGMENT';break
                travel_bound=length+radius*abs(turn)
                count=max(1,math.ceil(travel_bound/spacing))
                if count>budget.max_samples-budget.samples:
                    reason='VALIDATION_BUDGET_EXCEEDED';break
                # Expanded rectangle at each interval's left pose covers every
                # footprint point's displacement over that interpolation interval.
                for k in range(count):
                    t=k/count
                    sample=(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+turn*t)
                    reason=collision(grid,vehicle,sample,budget,travel_bound/count)
                    if reason:break
                if reason:break
            if reason is None:reason=collision(grid,vehicle,poses[-1],budget)
    except ValueError as error:
        if str(error)!='VALIDATION_BUDGET_EXCEEDED':raise
        reason=str(error)
    return dict(schema_version='p2-path-check-result-0.1',status='rejected' if reason else 'valid',
                reason=reason or 'GEOMETRY_CHECK_PASSED',segment_index=segment,
                map_id=grid.map_id,map_revision=grid.revision,map_sha256=grid.sha256,
                vehicle_profile_id=vehicle.profile_id,vehicle_revision=vehicle.revision,vehicle_sha256=vehicle.sha256,
                samples_checked=budget.samples,cell_checks=budget.cell_checks,execution_authorized=False,
                scope='offline geometry only; specified interpolation; not P1 tracking or route search')
