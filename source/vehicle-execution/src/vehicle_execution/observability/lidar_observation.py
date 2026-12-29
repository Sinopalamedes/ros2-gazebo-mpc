"""Finite range summaries from the actual simulated LaserScan."""
import math


def summarize_scan(ranges,angle_min,angle_increment,range_min,range_max):
    if (not ranges or len(ranges)>4096 or not all(math.isfinite(value) for value in
            [angle_min,angle_increment,range_min,range_max]) or angle_increment<=0 or not 0<range_min<range_max):
        raise ValueError('INVALID_LASER_SCAN')
    hits=[]
    front=[]
    for index,distance in enumerate(ranges):
        if math.isfinite(distance) and range_min<=distance<range_max:
            hits.append(float(distance))
            angle=math.remainder(angle_min+index*angle_increment,2*math.pi)
            if abs(angle)<=math.pi/2:
                front.append(float(distance))
    return dict(beams=len(ranges),valid_returns=len(hits),nearest_m=min(hits) if hits else None,
                front_min_m=min(front) if front else None)
