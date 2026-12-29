"""Deterministic synthetic OpenDRIVE courses, not real-city map imports.

One wide driving lane; course geometry and simulator road share this artifact.
Rounded diamond is open, avoiding start==goal immediate completion.
"""
import hashlib
import math
from xml.etree import ElementTree as ET


def course_matches(map_name,opendrive,expected_sha256):
    return bool('OpenDriveMap' in map_name and hashlib.sha256(opendrive.encode('utf-8')).hexdigest()==expected_sha256)


def build_course(name):
    if name=='s_bend':segments=[(5.,0.),(12.,1/12),(12.,-1/12),(5.,0.)];heading=0.
    elif name=='diamond':
        segments=[(5.,0.),(4*math.pi,1/8),(5.,0.),(4*math.pi,1/8),(5.,0.),(4*math.pi,1/8),(5.,0.)]
        heading=math.pi/4
    elif name=='straight':segments=[(35.,0.)];heading=0.
    else:raise ValueError('UNKNOWN_CARLA_COURSE')
    root=ET.Element('OpenDRIVE')
    ET.SubElement(root,'header',revMajor='1',revMinor='4',name=name,version='1.0',date='2026-11-09',north='100',south='-100',east='100',west='-100',vendor='P2 synthetic test')
    road=ET.SubElement(root,'road',name=name,length=str(sum(l for l,_ in segments)),id='1',junction='-1')
    ET.SubElement(road,'link');typ=ET.SubElement(road,'type',s='0',type='town')
    ET.SubElement(typ,'speed',max='3',unit='m/s')
    plan=ET.SubElement(road,'planView');x=y=station=0.;yaw=heading;points=[]
    for length,curvature in segments:
        geo=ET.SubElement(plan,'geometry',s=str(station),x=str(x),y=str(y),hdg=str(yaw),length=str(length))
        if curvature:ET.SubElement(geo,'arc',curvature=str(curvature))
        else:ET.SubElement(geo,'line')
        def at(distance):
            if curvature:
                angle=yaw+curvature*distance
                return x+(math.sin(angle)-math.sin(yaw))/curvature,y-(math.cos(angle)-math.cos(yaw))/curvature,angle
            return x+distance*math.cos(yaw),y+distance*math.sin(yaw),yaw
        count=math.ceil(length/.25)
        for i in range(count):
            px,py,angle=at(length*i/count)
            # Right lane centre: t=-4; OpenDRIVE XY are the source frame.
            points.append([px+4*math.sin(angle),py-4*math.cos(angle)])
        x,y,yaw=at(length);station+=length
    points.append([x+4*math.sin(yaw),y-4*math.cos(yaw)])
    ET.SubElement(road,'elevationProfile')
    lanes=ET.SubElement(road,'lanes');section=ET.SubElement(lanes,'laneSection',s='0')
    center=ET.SubElement(section,'center');ET.SubElement(center,'lane',id='0',type='none',level='false')
    right=ET.SubElement(section,'right');lane=ET.SubElement(right,'lane',id='-1',type='driving',level='false')
    ET.SubElement(lane,'link');ET.SubElement(lane,'width',sOffset='0',a='8',b='0',c='0',d='0')
    ET.SubElement(lane,'roadMark',sOffset='0',type='solid',weight='standard',color='white',width='.12',laneChange='none')
    xml=ET.tostring(root,encoding='unicode')
    return dict(name=name,opendrive=xml,map_opendrive_sha256=hashlib.sha256(xml.encode()).hexdigest(),
                segments=segments,centerline=points,lane_width_m=8.,length_m=station,
                source='synthetic OpenDRIVE; not urban survey or perception')
