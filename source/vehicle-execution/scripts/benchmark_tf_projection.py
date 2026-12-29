"""Prototype equivalent batch point projection against the existing tf2 reference."""
import json
import argparse
import math
from pathlib import Path
import random
import statistics
import time
from geometry_msgs.msg import TransformStamped,PointStamped
from tf2_geometry_msgs import do_transform_point


def project(points,translation,quaternion,deadline=None,clock=time.monotonic):
    tx,ty,tz=translation;x,y,z,w=quaternion
    if not all(math.isfinite(v) for v in (*translation,*quaternion)):
        raise ValueError('TF_INVALID_TRANSFORM')
    norm=math.sqrt(x*x+y*y+z*z+w*w)
    if norm<1e-12:raise ValueError('TF_INVALID_TRANSFORM')
    x,y,z,w=x/norm,y/norm,z/norm,w/norm
    r00,r01=1-2*(y*y+z*z),2*(x*y-z*w)
    r10,r11=2*(x*y+z*w),1-2*(x*x+z*z)
    output=[]
    for px,py in points:
        if deadline is not None and clock()>=deadline:raise ValueError('MPC_COMPUTE_DEADLINE')
        output.append((r00*px+r01*py+tx,r10*px+r11*py+ty))
    return output


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--label',required=True);args=parser.parse_args()
    rng=random.Random(1826);maximum=0.;old_times=[];new_times=[]
    for index in range(120):
        transform=TransformStamped();t=transform.transform.translation;q=transform.transform.rotation
        t.x,t.y,t.z=[rng.uniform(-3,3) for _ in range(3)]
        q.x,q.y,q.z,q.w=[rng.uniform(-1,1) for _ in range(4)]
        points=[(rng.uniform(-10,10),rng.uniform(-10,10)) for _ in range(49)]
        started=time.perf_counter();reference=[]
        for x,y in points:
            point=PointStamped();point.point.x,point.point.y=x,y
            result=do_transform_point(point,transform).point;reference.append((result.x,result.y))
        old_times.append(time.perf_counter()-started)
        started=time.perf_counter();candidate=project(points,(t.x,t.y,t.z),(q.x,q.y,q.z,q.w));new_times.append(time.perf_counter()-started)
        maximum=max(maximum,max(abs(a-b) for pa,pb in zip(reference,candidate) for a,b in zip(pa,pb)))
    result=dict(passed=bool(maximum<1e-10),transforms=120,points_per_transform=49,max_coordinate_delta_m=float(maximum),
        old_median_ms=statistics.median(old_times)*1000,batch_median_ms=statistics.median(new_times)*1000,
        interpretation='Prototype only; equivalence to local tf2_geometry_msgs, not proof of timeout root cause')
    out=Path(__file__).resolve().parents[1]/'reports'/args.label;out.mkdir(exist_ok=False)
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    raise SystemExit(0 if result['passed'] else 1)


if __name__=='__main__':main()
