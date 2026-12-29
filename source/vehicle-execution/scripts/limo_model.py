"""LIMO mesh and physical model adaptation to the owned Harmonic actuator tree."""
from pathlib import Path
import xml.etree.ElementTree as ET

PARAMETERS = dict(wheelbase='0.2', track='0.14', wheel_radius='0.045', wheel_width='0.045',
                  body_mass='2.7', wheel_mass='0.5', knuckle_mass='0.05', max_steer='0.463647609',
                  max_speed='1.0', max_accel='1.0')


def configure_limo(robot, meshes):
    meshes = Path(meshes).resolve()
    for name in ('limo_base.dae', 'limo_wheel.dae'):
        if not (meshes / name).is_file():
            raise FileNotFoundError(meshes / name)
    robot.set('name', 'limo')
    body = robot.find("link[@name='chassis']")
    body.find('collision/geometry/box').set('size', '0.322 0.18 0.14')
    body.find('collision/origin').set('xyz', '0.1 0 0.085')
    body.find('inertial/origin').set('xyz', '0.1 0 0.085')
    for link in robot.findall('link'):
        name = link.get('name')
        if name == 'chassis':
            mass = 2.7
            lx, ly, lz = .322, .18, .14
            diagonal = [mass * (ly*ly + lz*lz)/12, mass * (lx*lx + lz*lz)/12, mass * (lx*lx + ly*ly)/12]
        elif name.endswith('knuckle'):
            mass, diagonal = .05, [1e-5, 1e-5, 1e-5]
        else:
            mass, radius, length = .5, .045, .045
            transverse = mass * (3*radius*radius + length*length)/12
            diagonal = [transverse, mass*radius*radius/2, transverse]
        link.find('inertial/mass').set('value', str(mass))
        tensor = link.find('inertial/inertia')
        for axis, value in zip(('ixx', 'iyy', 'izz'), diagonal):
            tensor.set(axis, str(value))
        visual = link.find('visual')
        if visual is None:
            continue
        geometry = visual.find('geometry')
        geometry.clear()
        ET.SubElement(geometry, 'mesh', filename=str(meshes / ('limo_base.dae' if name == 'chassis' else 'limo_wheel.dae')))
        origin = visual.find('origin')
        origin.set('xyz', '0.1 0 -0.045' if name == 'chassis' else '0 -0.0225 0')
        origin.set('rpy', '0 0 1.5707963267948966' if name == 'chassis' else '0 0 0')
        material = visual.find('material')
        if material is not None:
            visual.remove(material)
    sensor=ET.fromstring('''<gazebo reference="chassis">
      <sensor name="obstacle_lidar" type="gpu_lidar">
        <pose>0.1 0 0.3 0 0 0</pose><always_on>true</always_on><update_rate>2</update_rate>
        <topic>/vehicle/scan</topic><gz_frame_id>limo_lidar</gz_frame_id><visualize>false</visualize>
        <lidar><scan><horizontal><samples>360</samples><resolution>1</resolution>
          <min_angle>-3.141592653589793</min_angle><max_angle>3.141592653589793</max_angle>
        </horizontal></scan><range><min>0.05</min><max>8.0</max><resolution>0.01</resolution></range></lidar>
      </sensor></gazebo>''')
    robot.append(sensor)
