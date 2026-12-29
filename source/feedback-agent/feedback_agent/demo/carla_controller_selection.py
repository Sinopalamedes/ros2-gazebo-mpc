"""Named CARLA experiment settings consumed by the runtime and worker."""
from copy import deepcopy


CONTROLLERS = ('baseline', 'stanley', 'baseline_terminal')


def controller_profile(profile, selection):
    if selection not in CONTROLLERS:
        raise ValueError('UNKNOWN_CONTROLLER')
    result = deepcopy(profile)
    result['controller_selection'] = selection
    result['controller'] = 'baseline' if selection == 'baseline_terminal' else selection
    if selection == 'baseline_terminal':
        result['controller_settings'].update(
            heading_profile='terminal_taper', goal_speed_approach=True)
    return result
