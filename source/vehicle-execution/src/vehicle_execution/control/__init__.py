"""不依赖 ROS 的车辆模型与控制算法。"""
from .model import Config, State, advance, distance
from .mpc import control


def create_controller(name='baseline', settings=None):
    """显式选择控制器；可选QP依赖仅在选择时加载，无静默失败回退。"""
    if name == 'stanley':
        from .stanley import Stanley
        return Stanley(create_controller('baseline',settings))
    if name == 'baseline':
        if settings:
            settings=dict(settings)
            profile=settings.pop('acceleration_profile',None)
            steering=settings.pop('steering_prediction',None)
            curve_profile=settings.pop('curve_speed_profile',None)
            heading=settings.pop('heading_weight',None)
            heading_profile=settings.pop('heading_profile',None)
            goal_approach=settings.pop('goal_speed_approach',False)
            if type(goal_approach) is not bool or (goal_approach and (
                    settings.get('reference_mode')!='arc_length' or profile!='target_hold')):
                raise ValueError('INVALID_ARGUMENT: baseline goal speed approach')
            if heading_profile is not None and (
                    heading_profile not in ('constant','terminal_taper') or
                    (heading_profile=='terminal_taper' and settings.get('reference_mode')!='arc_length')):
                raise ValueError('INVALID_ARGUMENT: baseline heading profile')
            margin=settings.pop('goal_margin_m',None)
            samples=settings.pop('steering_samples',None)
            if samples is not None and (type(samples) is not int or samples not in (5,9,17)):
                raise ValueError('INVALID_ARGUMENT: steering samples')
            if margin is not None:
                import math
                if isinstance(margin,bool) or not isinstance(margin,(int,float)) or not math.isfinite(margin) or not 0<=margin<=.08 or settings.get('reference_mode')!='arc_length':
                    raise ValueError('INVALID_ARGUMENT: goal margin')
            if heading is not None:
                import math
                if (isinstance(heading,bool) or not isinstance(heading,(int,float)) or not math.isfinite(heading)
                        or not 0<=heading<=10 or settings.get('reference_mode')!='arc_length'):
                    raise ValueError('INVALID_ARGUMENT: baseline heading objective')
            allowed = {'reference_mode','curve_heading_budget_rad','steering_response_s'}
            if (set(settings) not in ({'reference_mode'},allowed)
                    or settings['reference_mode'] not in ('legacy_index', 'arc_length')):
                raise ValueError('INVALID_ARGUMENT: baseline reference settings')
            if profile is not None and (profile not in ('constant','target_hold')
                    or (profile=='target_hold' and settings['reference_mode']!='arc_length')):
                raise ValueError('INVALID_ARGUMENT: baseline acceleration profile')
            if steering is not None and (steering not in ('instant','first_order')
                    or (steering=='first_order' and (settings['reference_mode']!='arc_length' or 'steering_response_s' not in settings))):
                raise ValueError('INVALID_ARGUMENT: baseline steering prediction')
            if len(settings)>1:
                import math
                if settings['reference_mode']!='arc_length' or any(
                    isinstance(settings[key],bool) or not isinstance(settings[key],(int,float))
                    or not math.isfinite(settings[key]) or settings[key]<=0
                    for key in ('curve_heading_budget_rad','steering_response_s')) or settings['curve_heading_budget_rad']>=math.pi/2:
                    raise ValueError('INVALID_ARGUMENT: curve speed settings')
            if curve_profile is not None and (curve_profile not in ('window','braking_envelope')
                    or 'curve_heading_budget_rad' not in settings):
                raise ValueError('INVALID_ARGUMENT: curve speed profile requires curve settings')
            from functools import partial
            if profile is not None:settings['acceleration_profile']=profile
            if steering is not None:settings['steering_prediction']=steering
            if curve_profile is not None:settings['curve_speed_profile']=curve_profile
            if heading is not None:settings['heading_weight']=heading
            if heading_profile is not None:settings['heading_profile']=heading_profile
            if goal_approach:settings['goal_speed_approach']=True
            if margin is not None:settings['goal_margin_m']=margin
            if samples is not None:settings['steering_samples']=samples
            controller=partial(control, **settings)
            controller.requires_measured_steer=steering=='first_order'
            return controller
        return control
    if name == 'qp':
        from .qp_mpc import QpMpc, QpSettings
        settings = dict(settings or {})
        # Old manifests/custom weight files describe fixed weights. Do not
        # silently reinterpret them as a newly scheduled controller.
        if any(key in settings for key in ('position_weight', 'heading_weight')):
            settings.setdefault('speed_scheduling', 0)
        return QpMpc(QpSettings(**settings))
    raise ValueError('INVALID_ARGUMENT: unknown controller ' + str(name))
