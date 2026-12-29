"""Generate the Gazebo world only; vehicle is maintained separately in URDF."""
from pathlib import Path
import argparse
import json
import hashlib
import math
import xml.etree.ElementTree as ET



def element(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if text is not None:
        node.text = str(text)
    return node


def geometry(parent, shape, value):
    geo = element(parent, "geometry")
    node = element(geo, shape)
    if shape == "box":
        element(node, "size", value)
    else:
        element(node, "radius", "0.2")
        element(node, "length", "0.1")


def link(model, name, pose, mass, shape=None, size=None):
    node = element(model, "link", name=name)
    element(node, "pose", pose)
    inertia = element(node, "inertial")
    element(inertia, "mass", mass)
    tensor = element(inertia, "inertia")
    for axis in ("ixx", "iyy", "izz"):
        element(tensor, axis, "0.1")
    if shape:
        for kind in ("collision", "visual"):
            geometry(element(node, kind, name=kind), shape, size)
    return node


def load_road_scene(path):
    path=Path(path)
    if path.stat().st_size>8_000_000:raise ValueError('ROAD_SCENE_SIZE_LIMIT')
    document=json.loads(path.read_text(encoding='utf-8'))
    checked=dict(document);signature=checked.pop('scene_sha256',None)
    actual=hashlib.sha256(json.dumps(checked,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
    if document.get('schema_version')!='p2-road-scene-0.1' or signature!=actual:
        raise ValueError('ROAD_SCENE_HASH_MISMATCH')
    def numbers(value,count,limit=1000):
        return isinstance(value,list) and len(value)==count and all(type(v) in (int,float) and math.isfinite(v) and abs(v)<=limit for v in value)
    start=document.get('start_pose');lanes=document.get('route_lanes');boxes=document.get('obstacles')
    if (not numbers(start,3) or start[:2]!=[0.,0.] or abs(start[2])>math.pi
            or document.get('network',{}).get('frame_id')!='world'
            or not isinstance(lanes,list) or not 1<=len(lanes)<=100
            or not isinstance(boxes,list) or len(boxes)>100):raise ValueError('INVALID_ROAD_SCENE')
    for lane in lanes:
        for side in ('left','right'):
            points=lane.get(side)
            if not isinstance(points,list) or not 2<=len(points)<=1000 or any(not numbers(p,2) for p in points):
                raise ValueError('INVALID_ROAD_BOUNDARY')
    for box in boxes:
        if (not numbers(box.get('center_xy_m'),2) or not numbers(box.get('size_xyz_m'),3,100)
                or any(v<=0 for v in box['size_xyz_m'])):raise ValueError('INVALID_ROAD_OBSTACLE')
    return document


def road_geometry(document):
    """Bounded numeric geometry only; lane markings are visual, obstacles collide."""
    for i,lane in enumerate(document['route_lanes']):
        for side in ('left','right'):
            for j,(a,b) in enumerate(zip(lane[side],lane[side][1:])):
                length=math.dist(a,b)
                if length>1e-6:
                    yield f'road_boundary_{i}_{side}_{j}',[(a[0]+b[0])/2,(a[1]+b[1])/2,.015,0,0,math.atan2(b[1]-a[1],b[0]-a[0])],[length,.06,.02],False
    for i,box in enumerate(document['obstacles']):
        x,y=box['center_xy_m'];size=box['size_xyz_m']
        yield f'road_obstacle_{i}',[x,y,size[2]/2,0,0,0],size,True


def build(blocked=False, step_size=0.001, route_obstacle=False, road_scene=None, lidar=False):
    if road_scene is not None and (blocked or route_obstacle):raise ValueError('WORLD_LAYOUT_CONFLICT')
    sdf = ET.Element("sdf", version="1.9")
    world = element(sdf, "world", name="vehicle_execution")
    physics = element(world, "physics", name="physics", type="ignored")
    element(physics, "max_step_size", step_size)
    element(physics, "real_time_factor", "1")
    for filename, name in (("physics", "Physics"), ("user-commands", "UserCommands"), ("scene-broadcaster", "SceneBroadcaster")):
        element(world, "plugin", filename=f"gz-sim-{filename}-system", name=f"gz::sim::systems::{name}")
    if lidar:
        sensors=element(world,'plugin',filename='gz-sim-sensors-system',name='gz::sim::systems::Sensors')
        element(sensors,'render_engine','ogre2')
    ground = element(world, "model", name="ground")
    element(ground, "static", "true")
    ground_link=link(ground, "ground", "0 0 -0.1 0 0 0", 1, "box", "100 100 0.2")
    material=element(ground_link.find('visual'), 'material')
    element(material, 'ambient', '0.45 0.48 0.5 1')
    element(material, 'diffuse', '0.55 0.58 0.6 1')
    if road_scene is not None:
        for name,pose,size,collision in road_geometry(road_scene):
            model=element(world,'model',name=name);element(model,'static','true')
            body=element(model,'link',name='body');element(body,'pose',' '.join(map(str,pose)))
            visual=element(body,'visual',name='visual');geometry(visual,'box',' '.join(map(str,size)))
            material=element(visual,'material')
            color='.9 .9 .7 1' if not collision else '.85 .3 .1 1'
            element(material,'ambient',color);element(material,'diffuse',color)
            if collision:geometry(element(body,'collision',name='collision'),'box',' '.join(map(str,size)))
    if blocked:
        obstacle = element(world, "model", name="barrier")
        element(obstacle, "static", "true")
        link(obstacle, "wall", "2.5 0 0.5 0 0 0", 100, "box", "0.3 5 1")
    if route_obstacle:
        document = json.loads((Path(__file__).resolve().parents[2] / 'scenarios/route-obstacle.json').read_text())
        x, y = document['center_xy_m']; sizes = document['size_xyz_m']
        obstacle = element(world, 'model', name=document['name'])
        element(obstacle, 'static', 'true')
        link(obstacle, 'box', f'{x} {y} {sizes[2]/2} 0 0 0', 100, 'box', ' '.join(map(str, sizes)))
    scene = element(world, "scene")
    element(scene, "ambient", "0.5 0.5 0.5 1")
    element(scene, "background", "0.75 0.8 0.85 1")
    light = element(world, "light", name="sun", type="directional")
    element(light, "direction", "-0.5 0.2 -1")
    element(light, "diffuse", "0.9 0.9 0.9 1")
    element(light, "specular", "0.2 0.2 0.2 1")
    ET.indent(sdf)
    return ET.tostring(sdf, encoding="unicode", xml_declaration=True)


def validate_spawn_pose(value):
    if (not isinstance(value,(list,tuple)) or len(value)!=3
            or any(type(v) not in (int,float) or not math.isfinite(v) for v in value)
            or any(abs(v)>40 for v in value[:2]) or abs(value[2])>math.pi):
        raise ValueError('INVALID_SPAWN_POSE')
    return list(value)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--blocked", action="store_true")
    parser.add_argument('--route-obstacle', action='store_true')
    parser.add_argument('--road-scene',type=Path)
    parser.add_argument('--lidar',action='store_true')
    parser.add_argument('--spawn-pose',type=float,nargs=3,metavar=('X','Y','YAW'))
    parser.add_argument("--step-size", type=float, default=0.001)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not 0 < args.step_size <= 0.01:
        parser.error("step size must be in (0, 0.01]")
    destination = args.output or Path(__file__).resolve().parents[1] / "simulation" / "world.sdf"
    destination.parent.mkdir(exist_ok=True, parents=True)
    if sum((args.blocked,args.route_obstacle,args.road_scene is not None))>1: parser.error('world layouts are mutually exclusive')
    document=load_road_scene(args.road_scene) if args.road_scene else None
    spawn=validate_spawn_pose(args.spawn_pose if args.spawn_pose is not None else
                              [0.,0.,0. if document is None else document['start_pose'][2]])
    destination.write_text(build(args.blocked, args.step_size, args.route_obstacle,document,args.lidar), encoding="utf-8")
    yaw=spawn[2]
    (destination.parent/'spawn-position.txt').write_text(f'x: {spawn[0]}, y: {spawn[1]}',encoding='utf-8')
    (destination.parent/'spawn-pose.json').write_text(json.dumps(spawn),encoding='utf-8')
    (destination.parent/'spawn-orientation.txt').write_text(f'orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}',encoding='utf-8')
    print(destination)
