"""有限候选 MPC：预测、评价和选择控制量，不依赖 ROS。"""
import math
import time
import bisect
from .model import advance, distance, advance_steering_lag
from .metrics import project_path
from .speed_reference import curve_speed_limit


def arc_references(state, path, target_speed, cfg):
    """Sample the supplied geometry by reachable arc progress, not point index.

    This is local tracking-reference interpolation, not route planning. The
    speed objective, weights and constant-control candidates remain unchanged.
    """
    stations = [0.0]
    for start, end in zip(path, path[1:]):
        stations.append(stations[-1]+math.dist(start, end))
    if stations[-1] <= 0:
        raise ValueError('INVALID_ARGUMENT: nonzero path required')
    station = project_path(state.x_m, state.y_m, path)[0]
    speed = state.speed_mps
    references = []
    for _ in range(cfg.horizon):
        next_speed = max(speed-cfg.max_accel*cfg.dt,
                         min(speed+cfg.max_accel*cfg.dt, target_speed))
        station = min(stations[-1], station+(speed+next_speed)*cfg.dt/2)
        index = min(len(path)-2, bisect.bisect_right(stations, station)-1)
        # bisect_right skips repeated interior stations; the endpoint may repeat.
        while index > 0 and stations[index+1] == stations[index]:
            index -= 1
        span = stations[index+1]-stations[index]
        ratio = (station-stations[index])/span
        references.append([path[index][j]+ratio*(path[index+1][j]-path[index][j]) for j in (0, 1)])
        speed = next_speed
    return references


def control(state, path, previous_steer, cfg, *, reference_mode='legacy_index',
            curve_heading_budget_rad=None, steering_response_s=None, desired_speed_mps=None,
            acceleration_profile='constant',steering_prediction='instant',measured_steer=None,
            curve_speed_profile='window',heading_weight=0.,goal_margin_m=.08,steering_samples=5,
            heading_profile='constant', goal_speed_approach=False):
    """Enumerate constant controls over a finite horizon; apply first input.

    This is finite-control-set MPC, not an OSQP/nonlinear solver. The plant
    and prediction share a model, so these tests cannot validate physics.
    """
    started = time.perf_counter()
    if type(goal_speed_approach) is not bool or (goal_speed_approach and (
            reference_mode != 'arc_length' or acceleration_profile != 'target_hold')):
        raise ValueError('INVALID_ARGUMENT: goal speed approach requires arc_length target_hold')
    if heading_profile not in ('constant', 'terminal_taper') or (
            heading_profile == 'terminal_taper' and reference_mode != 'arc_length'):
        raise ValueError('INVALID_ARGUMENT: heading profile requires arc_length')
    if type(steering_samples) is not int or steering_samples not in (5,9,17):
        raise ValueError('INVALID_ARGUMENT: steering samples')
    if isinstance(goal_margin_m,bool) or not isinstance(goal_margin_m,(int,float)) or not math.isfinite(goal_margin_m) or not 0<=goal_margin_m<=.08:
        raise ValueError('INVALID_ARGUMENT: goal margin')
    if (isinstance(heading_weight,bool) or not isinstance(heading_weight,(int,float))
            or not math.isfinite(heading_weight) or not 0<=heading_weight<=10
            or (heading_weight and reference_mode!='arc_length')):
        raise ValueError('INVALID_ARGUMENT: heading objective requires arc_length and weight in [0,10]')
    if curve_speed_profile not in ('window','braking_envelope') or (curve_speed_profile!='window' and curve_heading_budget_rad is None):
        raise ValueError('INVALID_ARGUMENT: curve speed profile requires curve settings')
    if reference_mode not in ('legacy_index', 'arc_length'):
        raise ValueError('INVALID_ARGUMENT: baseline reference_mode')
    if acceleration_profile not in ('constant','target_hold') or (acceleration_profile=='target_hold' and reference_mode!='arc_length'):
        raise ValueError('INVALID_ARGUMENT: acceleration_profile requires arc_length')
    if steering_prediction not in ('instant','first_order'):
        raise ValueError('INVALID_ARGUMENT: steering_prediction')
    if steering_prediction=='first_order':
        if steering_response_s is None or steering_response_s<=0:
            raise ValueError('INVALID_STEERING_RESPONSE')
        if (measured_steer is None or isinstance(measured_steer,bool) or not math.isfinite(measured_steer)
                or abs(measured_steer)>.7):
            raise ValueError('MISSING_OR_INVALID_STEERING_FEEDBACK')
    # 越接近终点，目标速度越低；根号项来自制动距离关系 v² = 2as。
    nearest = min(range(len(path)), key=lambda i: distance(state, path[i]))
    remaining = distance(state, path[-1])
    if reference_mode == 'arc_length':
        # Lateral error must not turn into extra forward braking distance.
        # The clamped station also prevents re-acceleration beyond the endpoint.
        station = project_path(state.x_m,state.y_m,path)[0]
        length = sum(math.dist(a,b) for a,b in zip(path,path[1:]))
        remaining = max(0.,length-station)
    # Legacy index tracking retains radial braking for compatibility.
    delay_margin = state.speed_mps*cfg.dt if reference_mode=='arc_length' else 0.
    braking_speed = math.sqrt(2 * cfg.max_accel * max(0, remaining - goal_margin_m-delay_margin))
    requested = cfg.max_speed
    if desired_speed_mps is not None:
        from vehicle_execution.control_contract import validate_desired_speed
        requested = validate_desired_speed(desired_speed_mps)
    limits = [('global_limit',cfg.max_speed),('goal_braking',braking_speed)]
    if desired_speed_mps is not None:
        limits.append(('desired_speed',requested))
    target_speed = min(cfg.max_speed,braking_speed,requested)
    speed_diagnostic = {}
    if curve_heading_budget_rad is not None or steering_response_s is not None:
        if reference_mode != 'arc_length' or curve_heading_budget_rad is None or steering_response_s is None:
            raise ValueError('INVALID_ARGUMENT: curve profile requires arc_length and paired settings')
        speed_limit, speed_diagnostic = curve_speed_limit(state,path,cfg,curve_heading_budget_rad,steering_response_s,curve_speed_profile)
        target_speed = min(target_speed,speed_limit)
        limits.append(('curve_response',speed_limit))
    active_limits = [name for name,value in limits if abs(value-target_speed)<=1e-8]
    references = arc_references(state, path, target_speed, cfg) if reference_mode == 'arc_length' else None
    # Near the endpoint, position convergence takes priority over path-tangent
    # alignment. Keep the established objective outside one wheelbase.
    effective_heading_weight = heading_weight
    if heading_profile == 'terminal_taper':
        effective_heading_weight *= min(1., remaining/cfg.wheelbase)**2
    reference_headings = [project_path(p[0],p[1],path)[2] for p in references] if heading_weight else None
    limit = cfg.steer_rate * cfg.dt
    # 默认5个转角×3个加速度；曲线/显式速度模式额外允许低速接近候选。
    half=steering_samples//2
    steering = sorted({max(-cfg.max_steer, min(cfg.max_steer, previous_steer + limit*i/half)) for i in range(-half,half+1)})
    best = None
    candidates = []
    accelerations = (-cfg.max_accel, 0.0, cfg.max_accel)
    if (curve_heading_budget_rad is not None or desired_speed_mps is not None
            or (goal_speed_approach and target_speed < cfg.max_speed)):
        # A low curve or terminal target can make full-acceleration predictions worse
        # than standing still. Add a bounded constant candidate that reaches
        # the target over the horizon; preserve the historical candidates.
        approach = max(-cfg.max_accel,min(cfg.max_accel,
            (target_speed-state.speed_mps)/(cfg.horizon*cfg.dt)))
        accelerations = sorted(set(accelerations+(approach,)))
    for steer in steering:
        for accel in accelerations:
            predicted = state
            predicted_steer=measured_steer
            first_accel = accel
            approaching = accel*(target_speed-state.speed_mps)>0
            target_reached_step = None
            cost = 0.0
            position_cost = speed_cost = heading_cost = 0.0
            for step in range(cfg.horizon):
                # 默认保持常量；新模式允许接近目标后保持速度，避免虚构持续超调。
                # predicted 仅用于比较候选方案，不作为 Gazebo 的实际车辆状态。
                predicted_accel = accel
                if acceleration_profile=='target_hold' and approaching:
                    needed=(target_speed-predicted.speed_mps)/cfg.dt
                    predicted_accel=max(0.,min(accel,needed)) if accel>0 else min(0.,max(accel,needed))
                    if abs(predicted_accel)<abs(accel) and target_reached_step is None:
                        target_reached_step=step
                if step==0:first_accel=predicted_accel
                if steering_prediction=='first_order':
                    predicted,predicted_steer=advance_steering_lag(predicted,predicted_accel,steer,predicted_steer,cfg,steering_response_s)
                else:
                    predicted = advance(predicted, predicted_accel, steer, cfg)
                index = min(len(path)-1, nearest + max(1, round((step+1)*max(state.speed_mps, 0.3)*cfg.dt/0.1)))
                reference = references[step] if references is not None else path[index]
                position_cost += 5 * distance(predicted, reference)**2
                speed_cost += (predicted.speed_mps-target_speed)**2
                cost += 5 * distance(predicted, reference)**2 + (predicted.speed_mps-target_speed)**2
                if reference_headings is not None:
                    term=effective_heading_weight*math.remainder(predicted.yaw_rad-reference_headings[step],2*math.pi)**2
                    heading_cost+=term;cost+=term
            cost += 0.05 * steer**2
            candidate = (cost, first_accel, steer)
            candidates.append(dict(acceleration_mps2=first_accel, candidate_acceleration_mps2=accel,steer_rad=steer,
                                   target_reached_step=target_reached_step,
                                   position_cost=position_cost, speed_cost=speed_cost, heading_cost=heading_cost,total_cost=cost))
            if best is None or candidate < best:
                best = candidate
    # 返回最优候选的 a、δ；闭环只执行当前周期，然后用新实测状态重新计算。
    return best[1], best[2], {"solver_status": "finite_candidates_optimal", "cost": best[0],
                            "target_speed_mps": target_speed, "reference_mode": reference_mode,
                            "braking_remaining_m":remaining,
                            "goal_margin_m":goal_margin_m,
                            "steering_samples":steering_samples,
                            "braking_delay_margin_m":delay_margin,
                            "braking_distance_source":'remaining_arc' if reference_mode=='arc_length' else 'radial_goal',
                            "heading_weight":heading_weight,
                            "heading_profile":heading_profile,
                            "effective_heading_weight":effective_heading_weight,
                            "acceleration_profile":acceleration_profile,
                            "steering_prediction":steering_prediction,
                            "prediction_initial_steer_rad":measured_steer if steering_prediction=='first_order' else previous_steer,
                            "desired_speed_mps": requested, "global_speed_limit_mps":cfg.max_speed,
                            "desired_speed_source":'task' if desired_speed_mps is not None else 'legacy_max_speed',
                            "speed_limit_reasons":active_limits,
                            "algorithm_acceleration_mps2": best[1], "candidate_costs": candidates,
                            **speed_diagnostic,
                            "solve_duration_s": time.perf_counter()-started}
