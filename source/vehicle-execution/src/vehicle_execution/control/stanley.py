"""Stanley lateral feedback with the existing FCS longitudinal module.

State and reference are rear-axle world coordinates. Reference front-axle
geometry is derived from segment tangents, not confused with rear centreline.
This is a low-speed engineering comparator, not a full Stanley vehicle stack.
"""
import math
from .metrics import project_path


class Stanley:
    def __init__(self,longitudinal):
        self.longitudinal=longitudinal
        self.requires_measured_steer=getattr(longitudinal,'requires_measured_steer',False)

    def __call__(self,state,path,previous_steer,cfg,**kwargs):
        accel,_,diagnostic=self.longitudinal(state,path,previous_steer,cfg,**kwargs)
        front=[]
        for index,point in enumerate(path):
            a,b=(path[index],path[index+1]) if index<len(path)-1 else (path[-2],path[-1])
            heading=math.atan2(b[1]-a[1],b[0]-a[0])
            front.append([point[0]+cfg.wheelbase*math.cos(heading),point[1]+cfg.wheelbase*math.sin(heading)])
        x=state.x_m+cfg.wheelbase*math.cos(state.yaw_rad)
        y=state.y_m+cfg.wheelbase*math.sin(state.yaw_rad)
        station,gap,tangent=project_path(x,y,front)
        # Recover nearest projected reference from station.
        progress=0.;nearest=front[-1]
        for a,b in zip(front,front[1:]):
            length=math.dist(a,b)
            if length and progress+length>=station:
                ratio=(station-progress)/length
                nearest=[a[j]+ratio*(b[j]-a[j]) for j in (0,1)];break
            progress+=length
        error=-(x-nearest[0])*math.sin(tangent)+(y-nearest[1])*math.cos(tangent)
        heading_error=math.remainder(tangent-state.yaw_rad,2*math.pi)
        requested=heading_error-math.atan2(1.0*error,.5+max(0.,state.speed_mps))
        steer=max(-cfg.max_steer,min(cfg.max_steer,requested))
        rate=cfg.steer_rate*cfg.dt
        steer=max(previous_steer-rate,min(previous_steer+rate,steer))
        diagnostic.update(lateral_controller='stanley',longitudinal_controller='fcs_mpc',
                          stanley_front_cross_track_m=error,stanley_heading_error_rad=heading_error)
        return accel,steer,diagnostic
