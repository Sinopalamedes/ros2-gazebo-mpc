"""Finite lane-boundary raster preview. Never authorizes motion in a different world."""
import math

from .geometry import digest
from .navigation import plan


def inside(point, polygon):
    x,y=point; odd=False
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        if min(a[1],b[1])<=y<=max(a[1],b[1]) and abs((x-a[0])*(b[1]-a[1])-(y-a[1])*(b[0]-a[0]))<1e-8:
            if min(a[0],b[0])-1e-8<=x<=max(a[0],b[0])+1e-8:return True
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:odd=not odd
    return odd


def local_preview(network, global_plan, vehicle, yaw, selection, *, horizon_m=12.):
    if global_plan['status']!='found' or len(global_plan['poses'])<2:
        return dict(status='not_found',reason='NO_GLOBAL_ROUTE',execution_authorized=False)
    prefix=[global_plan['poses'][0]];distance=0.
    for a,b in zip(global_plan['poses'],global_plan['poses'][1:]):
        length=math.dist(a,b)
        if distance+length>=horizon_m:
            f=(horizon_m-distance)/length if length else 0.
            prefix.append([a[k]+f*(b[k]-a[k]) for k in (0,1)]);break
        prefix.append(b);distance+=length
    goal=prefix[-1];start=prefix[0]+[yaw];res=.25
    origin=[math.floor((min(p[k] for p in prefix)-3)/res)*res for k in (0,1)]
    width,height=[math.ceil((max(p[k] for p in prefix)+3-origin[k])/res) for k in (0,1)]
    if width*height>12000:return dict(status='not_found',reason='PREVIEW_GRID_LIMIT',execution_authorized=False)
    selected=set(global_plan['edges']);polygons=[]
    for lane in network['lanes']:
        if lane['id'] in selected:
            polygon=lane['left']+list(reversed(lane['right']))
            if (max(p[0] for p in polygon)>=origin[0] and min(p[0] for p in polygon)<=origin[0]+width*res
                    and max(p[1] for p in polygon)>=origin[1] and min(p[1] for p in polygon)<=origin[1]+height*res):
                polygons.append(polygon)
    cells=[]
    for y in range(height):
        row=[]
        for x in range(width):
            corners=[(origin[0]+(x+dx)*res,origin[1]+(y+dy)*res) for dx,dy in ((0,0),(1,0),(0,1),(1,1),(.5,.5))]
            row.append(0 if all(any(inside(p,poly) for poly in polygons) for p in corners) else 1)
        cells.append(row)
    grid=dict(schema_version='p2-grid-0.1',map_id='lanelet-offline-preview',revision=digest(network),
              frame_id='world',resolution_m=res,origin_xy_m=origin,cells=cells)
    result=plan(grid,vehicle,start,goal,selection)
    result.update(execution_authorized=False,horizon_m=horizon_m,local_goal_xy_m=goal,
                  coordinate_note='offline map_local numbers; world alias is only for geometry checker, no P1 alignment',
                  scope='offline_lanelet_corridor_preview',rasterization='cell corners/center inside selected lane polygon union; approximate')
    return result
