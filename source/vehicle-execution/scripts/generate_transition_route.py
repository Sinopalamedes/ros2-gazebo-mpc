"""Test-only tangent-continuous straight/quarter-circle/straight reference."""
import argparse
import json
import math
from pathlib import Path


def generate(spacing=.1,desired_speed=.5,sign=1):
    points=[[0.,0.]]
    for i in range(1,round(4/spacing)+1):points.append([i*spacing,0.])
    count=math.ceil(3*math.pi/2/spacing)
    for i in range(1,count+1):
        angle=i*math.pi/2/count
        points.append([4+3*math.sin(angle),sign*3*(1-math.cos(angle))])
    for i in range(1,round(4/spacing)+1):points.append([7.,sign*(3+i*spacing)])
    return dict(frame_id='world',routes={'T':points},desired_speeds_mps={'T':desired_speed},
        generator='test-only tangent straight/arc/straight',
        test_stations_m=dict(entry=4.,exit=4+3*math.pi/2))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',required=True)
    parser.add_argument('--speed',type=float,default=.5)
    args=parser.parse_args()
    path=Path(args.output)
    if path.exists():raise SystemExit('refuse overwrite')
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(generate(desired_speed=args.speed),indent=2))


if __name__=='__main__':main()
