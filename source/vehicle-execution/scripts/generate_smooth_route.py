"""Test-only externally supplied geometry with continuous signed curvature.

Integrate k(s)=sign*kmax*sin²(pi*u) on each 8m bend using midpoint steps.
The paired S bend reverses sign after returning to zero curvature. No route
generation is added to the runtime source package.
"""
import math


def generate(desired_speed=.8,sign=1,s_bend=False,spacing=.05):
    if sign not in (-1,1) or not .01<=spacing<=.2:
        raise ValueError('invalid test geometry')
    points=[[0.,0.]]
    theta=0.
    station=0.
    sections=[(4.,0),(8.,sign)]+([(8.,-sign)] if s_bend else [])+[(4.,0)]
    for length,direction in sections:
        count=math.ceil(length/spacing);ds=length/count
        for i in range(count):
            curvature=direction/3*math.sin(math.pi*(i+.5)/count)**2
            middle=theta+curvature*ds/2
            x,y=points[-1]
            points.append([x+ds*math.cos(middle),y+ds*math.sin(middle)])
            theta+=curvature*ds;station+=ds
    return dict(frame_id='world',routes={'T':points},desired_speeds_mps={'T':desired_speed},
                generator='test-only continuous sin-squared curvature',length_m=station)
