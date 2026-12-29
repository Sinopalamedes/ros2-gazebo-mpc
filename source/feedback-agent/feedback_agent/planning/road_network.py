"""Bounded directed topology routing. OSM road topology is not an HD driving map."""
import heapq
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from .geometry import digest, finite


def lanelet_network(path):
    """Preview adapter for explicit one-way road lanelets; not a traffic-rule engine."""
    path=Path(path)
    if path.stat().st_size>2_000_000:raise ValueError('MAP_SIZE_LIMIT')
    raw=path.read_bytes()
    if b'<!DOCTYPE' in raw or b'<!ENTITY' in raw:raise ValueError('MAP_XML_DECLARATION_FORBIDDEN')
    root=ET.fromstring(raw); raw_nodes=root.findall('node')
    if root.tag!='osm' or not raw_nodes or len(root)>30000:raise ValueError('INVALID_LANELET_MAP')
    lat0,lon0=float(raw_nodes[0].get('lat')),float(raw_nodes[0].get('lon'))
    points={n.get('id'):[6371000*math.radians(float(n.get('lon'))-lon0)*math.cos(math.radians(lat0)),
                         6371000*math.radians(float(n.get('lat'))-lat0)] for n in raw_nodes}
    ways={w.get('id'):[n.get('ref') for n in w.findall('nd')] for w in root.findall('way')}
    nodes={};edges=[];lanes=[]

    def sample(refs,t):
        p=[points[n] for n in refs];distances=[math.dist(a,b) for a,b in zip(p,p[1:])];s=t*sum(distances)
        for i,d in enumerate(distances):
            if s<=d or i==len(distances)-1:
                f=s/d if d>1e-12 else 0.
                return [p[i][k]+f*(p[i+1][k]-p[i][k]) for k in (0,1)]
            s-=d
        return p[-1]

    for relation in root.findall('relation'):
        tags={t.get('k'):t.get('v') for t in relation.findall('tag')}
        if tags.get('type')!='lanelet' or tags.get('subtype')!='road' or tags.get('one_way')!='yes':continue
        members={m.get('role'):m.get('ref') for m in relation.findall('member') if m.get('type')=='way'}
        left,right=ways.get(members.get('left'),[]),ways.get(members.get('right'),[])
        if min(len(left),len(right))<2 or any(n not in points for n in left+right):continue
        if math.dist(points[left[0]],points[right[-1]])<math.dist(points[left[0]],points[right[0]]):right=list(reversed(right))
        length=max(sum(math.dist(points[a],points[b]) for a,b in zip(ref,ref[1:])) for ref in (left,right))
        count=max(2,math.ceil(length));geometry=[]
        for i in range(count+1):
            a,b=sample(left,i/count),sample(right,i/count);geometry.append([(a[k]+b[k])/2 for k in (0,1)])
        u='lane-end:'+':'.join(sorted((left[0],right[0])));v='lane-end:'+':'.join(sorted((left[-1],right[-1])))
        nodes[u]=geometry[0];nodes[v]=geometry[-1];identifier='lanelet-'+relation.get('id')
        edges.append(dict(id=identifier,u=u,v=v,cost_m=sum(math.dist(a,b) for a,b in zip(geometry,geometry[1:])),geometry=geometry))
        lanes.append(dict(id=identifier,left=[points[n] for n in left],right=[points[n] for n in right]))
    if not edges:raise ValueError('NO_SUPPORTED_ONEWAY_LANELETS')
    return dict(schema_version='p2-road-graph-1',nodes=nodes,edges=edges,lanes=lanes,frame_id='map_local',
                projection=dict(kind='local-equirectangular',origin_lon_lat=[lon0,lat0]),execution_authorized=False,
                limitations=['preview adapter, not Lanelet2 traffic-rules engine','explicit one-way road lanelets only',
                             'no lane changes, regulatory elements or dynamic objects','world alignment not validated'])


def osm_network(path, bbox):
    path = Path(path)
    if path.stat().st_size > 20_000_000:
        raise ValueError('MAP_SIZE_LIMIT')
    raw = path.read_bytes()
    if b'<!DOCTYPE' in raw or b'<!ENTITY' in raw:
        raise ValueError('MAP_XML_DECLARATION_FORBIDDEN')
    root = ET.fromstring(raw)
    if root.tag != 'osm' or len(root) > 150000:
        raise ValueError('INVALID_OSM')
    west, south, east, north = bbox
    lon0, lat0 = (west+east)/2, (south+north)/2
    points = {}
    for node in root.findall('node'):
        lat, lon = float(node.get('lat')), float(node.get('lon'))
        points[node.get('id')] = [6371000*math.radians(lon-lon0)*math.cos(math.radians(lat0)),
                                 6371000*math.radians(lat-lat0)]
    xmax=6371000*math.radians(east-lon0)*math.cos(math.radians(lat0))
    ymax=6371000*math.radians(north-lat0)

    def clipped(a,b):
        low,high=0.,1.;dx,dy=b[0]-a[0],b[1]-a[1]
        for p,q in ((-dx,a[0]+xmax),(dx,xmax-a[0]),(-dy,a[1]+ymax),(dy,ymax-a[1])):
            if abs(p)<1e-12:
                if q<0:return None
            elif p<0:low=max(low,q/p)
            else:high=min(high,q/p)
        if low>=high:return None
        return low,high
    roads = {'motorway','trunk','primary','secondary','tertiary','unclassified',
             'residential','living_street','service', 'motorway_link','trunk_link',
             'primary_link','secondary_link','tertiary_link'}
    edges = []
    for way in root.findall('way'):
        tags = {t.get('k'): t.get('v') for t in way.findall('tag')}
        access = next((tags[k] for k in ('motorcar','motor_vehicle','vehicle','access') if k in tags), 'yes')
        if tags.get('highway') not in roads or access in ('no','private') or tags.get('area') == 'yes':
            continue
        direction = tags.get('oneway', 'yes' if tags.get('junction') == 'roundabout' else 'no')
        if direction not in ('yes','1','true','-1','no','0','false'):
            continue  # conditional/unknown direction is not silently made bidirectional
        refs = [n.get('ref') for n in way.findall('nd')]
        for index,(a,b) in enumerate(zip(refs, refs[1:])):
            if a not in points or b not in points or a == b:
                continue
            pa,pb=points[a],points[b]; interval=clipped(pa,pb)
            if interval is None:continue
            low,high=interval
            if low>1e-12:
                a=f"clip-{way.get('id')}-{index}-in"
                points[a]=[pa[k]+low*(pb[k]-pa[k]) for k in (0,1)]
            if high<1-1e-12:
                b=f"clip-{way.get('id')}-{index}-out"
                points[b]=[pa[k]+high*(pb[k]-pa[k]) for k in (0,1)]
            length = math.dist(points[a], points[b])
            if length < 1e-6:
                continue
            pair = [(b,a)] if direction == '-1' else [(a,b)]
            if direction in ('no','0','false'):
                pair.append((b,a))
            for u,v in pair:
                edges.append(dict(id=f"osm-{way.get('id')}-{u}-{v}", u=u, v=v, cost_m=length,
                                  way_id=way.get('id'), name=tags.get('name',''), highway=tags['highway']))
    used = {e[k] for e in edges for k in ('u','v')}
    nodes = {k:v for k,v in points.items() if k in used}
    if not nodes or len(nodes)>20000 or len(edges)>60000:
        raise ValueError('EMPTY_OR_OVERSIZED_ROAD_GRAPH')
    restrictions = sum(any(t.get('k')=='type' and t.get('v')=='restriction' for t in r.findall('tag'))
                       for r in root.findall('relation'))
    return dict(schema_version='p2-road-graph-1', nodes=nodes, edges=edges,
                frame_id='map_local', projection=dict(kind='local-equirectangular', origin_lon_lat=[lon0,lat0]),
                limitations=['road centerline only','not lane-level geometry','no live obstacle data',
                             'turn restrictions and conditional rules not interpreted'],
                unhandled_turn_restrictions=restrictions, execution_authorized=False)


def project_polyline(point, geometry):
    best=None;station=0.
    for a,b in zip(geometry,geometry[1:]):
        length=math.dist(a,b)
        if length<1e-9:continue
        t=max(0.,min(1.,sum((point[k]-a[k])*(b[k]-a[k]) for k in (0,1))/length**2))
        projected=[a[k]+t*(b[k]-a[k]) for k in (0,1)]
        candidate=(math.dist(point,projected),station+t*length,projected)
        if best is None or candidate[0]<best[0]:best=candidate
        station+=length
    return best,station


def split_endpoints(graph,start,goal):
    nodes=dict(graph['nodes']);edges=[]; projections=[]
    for point in (start,goal):
        choices=[project_polyline(point,e.get('geometry',[nodes[e['u']],nodes[e['v']]]))[0] for e in graph['edges']]
        choices=[c for c in choices if c is not None]
        if not choices:raise ValueError('NO_ROAD_SEGMENTS')
        projections.append(min(choices,key=lambda x:x[0]))
    names=['__query_start__','__query_goal__']
    if any(n in nodes for n in names):raise ValueError('RESERVED_GRAPH_NODE')
    if math.dist(projections[0][2],projections[1][2])<1e-8:names[1]=names[0]
    for name,p in zip(names,projections):nodes[name]=p[2]
    aliases={}
    for e in graph['edges']:
        geometry=e.get('geometry',[nodes[e['u']],nodes[e['v']]])
        total=sum(math.dist(a,b) for a,b in zip(geometry,geometry[1:]));cuts=[(0.,e['u']), (total,e['v'])]
        for name,p in zip(names,projections):
            match,_=project_polyline(p[2],geometry)
            if match is not None and match[0]<1e-6:
                if match[1]<1e-8:aliases[name]=e['u']
                elif total-match[1]<1e-8:aliases[name]=e['v']
                else:cuts.append((match[1],name))
        cuts=sorted(set(cuts))
        for index,((lo,u),(hi,v)) in enumerate(zip(cuts,cuts[1:])):
            if hi-lo<1e-8:continue
            part=[];station=0.
            for a,b in zip(geometry,geometry[1:]):
                length=math.dist(a,b)
                if length>1e-9 and station+length>=lo and station<=hi:
                    first=max(0.,(lo-station)/length);last=min(1.,(hi-station)/length)
                    if last>=first:
                        if not part:part.append([a[k]+first*(b[k]-a[k]) for k in (0,1)])
                        part.append([a[k]+last*(b[k]-a[k]) for k in (0,1)])
                station+=length
            edges.append(dict(e,id=e['id']+'@'+str(index),source_id=e['id'],u=u,v=v,
                              cost_m=e['cost_m']*(hi-lo)/total,geometry=part))
    for e in edges:
        e['u']=aliases.get(e['u'],e['u']);e['v']=aliases.get(e['v'],e['v'])
    return dict(graph,nodes=nodes,edges=edges),[aliases.get(n,n) for n in names],[p[0] for p in projections]


def route(graph, start, goal, *, algorithm='astar', blocked=(), seconds=2., max_expansions=30000,
          snap_limit_m=30., edge_snap=False):
    if algorithm not in ('astar','dijkstra'):
        raise ValueError('UNKNOWN_GLOBAL_ALGORITHM')
    if any(not isinstance(p,(list,tuple)) or len(p)!=2 or any(not finite(v) for v in p) for p in (start,goal)):
        raise ValueError('INVALID_ROUTE_ENDPOINT')
    original_hash=digest(graph)
    if edge_snap:graph,query_nodes,query_snap=split_endpoints(graph,start,goal)
    nodes, edges = graph['nodes'], graph['edges']
    if not nodes or len(nodes)>20000 or len(edges)>160000:
        raise ValueError('INVALID_GRAPH_SIZE')
    neighbors = {n:[] for n in nodes}; forbidden = set(blocked)
    for e in edges:
        if e['u'] not in nodes or e['v'] not in nodes or not finite(e['cost_m']) or e['cost_m'] < math.dist(nodes[e['u']],nodes[e['v']])-1e-7:
            raise ValueError('INVALID_GRAPH_EDGE_COST')
        if e['id'] not in forbidden and e.get('source_id') not in forbidden:
            neighbors[e['u']].append(e)
    source,target=query_nodes if edge_snap else (min(nodes,key=lambda n: math.dist(start,nodes[n])),min(nodes,key=lambda n: math.dist(goal,nodes[n])))
    snap = query_snap if edge_snap else [math.dist(start,nodes[source]),math.dist(goal,nodes[target])]
    began=time.monotonic(); deadline=began+seconds
    result=dict(algorithm=algorithm, map_sha256=original_hash, status='not_found',reason='ROUTE_NOT_FOUND',
                expanded=0, poses=[],edges=[],length_m=None,snapped_start=nodes[source],snapped_goal=nodes[target],
                snap_distance_m=snap,execution_authorized=False)
    if max(snap)>snap_limit_m:
        return dict(result,reason='ENDPOINT_TOO_FAR_FROM_ROAD',elapsed_s=time.monotonic()-began)
    heuristic=lambda n: math.dist(nodes[n],nodes[target]) if algorithm=='astar' else 0.
    queue=[(heuristic(source),0.,source)]; best={source:0.}; parent={}
    while queue:
        if time.monotonic()>deadline or result['expanded']>=max_expansions:
            result['reason']='GLOBAL_SEARCH_BUDGET';break
        _,cost,node=heapq.heappop(queue)
        if cost>best[node]+1e-9:continue
        result['expanded']+=1
        if node==target:
            path=[node]; selected=[];geometries=[]
            while node!=source:
                edge=parent[node];selected.append(edge.get('source_id',edge['id']));geometries.append(edge.get('geometry',[nodes[edge['u']],nodes[edge['v']]]));node=edge['u'];path.append(node)
            poses=[]
            for geometry in reversed(geometries):poses.extend(geometry if not poses else geometry[1:])
            result.update(status='found',reason='TOPOLOGY_ROUTE_FOUND',poses=poses or [nodes[target]],
                          edges=list(reversed(selected)),length_m=cost)
            break
        for edge in neighbors[node]:
            n=edge['v'];candidate=cost+edge['cost_m']
            if candidate<best.get(n,math.inf)-1e-9:
                best[n]=candidate;parent[n]=edge;heapq.heappush(queue,(candidate+heuristic(n),candidate,n))
    return dict(result,elapsed_s=time.monotonic()-began)


def grid_network(grid):
    """8-connected cell graph; no diagonal corner cutting. A guide, never a vehicle path."""
    cells=grid['cells']; res=grid['resolution_m']; ox,oy=grid['origin_xy_m']
    nodes={f'{x}:{y}':[ox+(x+.5)*res,oy+(y+.5)*res]
           for y,row in enumerate(cells) for x,c in enumerate(row) if c==0}
    if len(nodes)>20000:raise ValueError('GRID_GRAPH_LIMIT')
    edges=[]
    for key in nodes:
        x,y=map(int,key.split(':'))
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            other=f'{x+dx}:{y+dy}'
            if other not in nodes:continue
            if dx and dy and (f'{x+dx}:{y}' not in nodes or f'{x}:{y+dy}' not in nodes):continue
            edges.append(dict(id=key+'>'+other,u=key,v=other,cost_m=res*math.hypot(dx,dy)))
    return dict(schema_version='p2-road-graph-1',nodes=nodes,edges=edges,frame_id='world',
                source='known occupancy grid; not urban road semantics')
