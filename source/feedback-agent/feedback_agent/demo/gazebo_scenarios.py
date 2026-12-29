"""Fixed Gazebo inputs and conservative offline regression gates; no motion I/O."""
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import xml.etree.ElementTree as ET

from .joint import scenario


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


def open_transports(url, identity, factory):
    """Initialize all three owned channels before permitting any task dispatch.

    In particular, lazy cleanup worker startup must not first occur at stopping.
    A readiness error never sends motion and closes every already-created worker.
    """
    clients = []
    try:
        for _ in range(3):
            client = factory(url, timeout_s=2.)
            clients.append(client)
            initialize = getattr(client, 'initialize', None)
            if initialize is not None: initialize(startup_timeout_s=10.)
            health = client.health()
            if any(health.get(k) != identity.get(k) for k in ('run_id', 'episode_id', 'backend', 'contract_version')):
                raise ValueError('CHANNEL_IDENTITY_MISMATCH')
        return clients
    except BaseException:
        for client in clients: client.close()
        raise


def load_suite(path):
    document = json.loads(Path(path).read_text(encoding='utf-8'))
    if document.get('schema_version') != 'p2-gazebo-suite-1':
        raise ValueError('INVALID_SUITE_SCHEMA')
    cases = document['cases']
    if not isinstance(cases, list) or not 1 <= len(cases) <= 20:
        raise ValueError('INVALID_SUITE_SIZE')
    names = set()
    for case in cases:
        name = case['id']
        if not isinstance(name, str) or not re.fullmatch('[a-z][a-z0-9-]{0,39}', name) or name in names:
            raise ValueError('INVALID_CASE_ID')
        names.add(name)
        goal = case['goal_xy_m']
        if (not isinstance(goal, list) or len(goal) != 2 or
                any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 10 for v in goal) or
                goal == [0, 0]):
            raise ValueError('INVALID_CASE_GOAL')
        if case['world'] not in ('empty', 'barrier', 'route-obstacle') or case['expected'] not in ('completed', 'not_started'):
            raise ValueError('INVALID_CASE_WORLD_OR_OUTCOME')
        if type(case['step_size_s']) not in (int, float) or not .0005 <= case['step_size_s'] <= .002:
            raise ValueError('INVALID_CASE_STEP')
        if 'desired_speed_mps' in case:
            value=case['desired_speed_mps']
            if type(value) not in (int,float) or not math.isfinite(value) or not 0<value<=1.:
                raise ValueError('INVALID_CASE_SPEED')
        if 'navigation_selection' in case:
            from ..planning.navigation import options
            options(case['navigation_selection'])
        for key in ('tracking_rms_m', 'tracking_max_m', 'goal_distance_m', 'repeat_goal_spread_m'):
            v = case['limits'][key]
            if type(v) not in (int, float) or not math.isfinite(v) or not 0 < v <= .25:
                raise ValueError('INVALID_QUALITY_LIMIT')
    return cases


def world_map(path, case):
    """Only the reviewed generated ground/barrier geometry is supported.

    Occupied cells overlap the real barrier box conservatively. No sensor-map claim.
    Unknown geometry fails closed instead of pretending an empty map.
    """
    world = ET.parse(path).getroot().find('world')
    if world is None or world.get('name') != 'vehicle_execution' or world.findall('include') or world.findall('actor'):
        raise ValueError('UNREVIEWED_RUNTIME_WORLD')
    if float(world.findtext('physics/max_step_size')) != case['step_size_s']:
        raise ValueError('WORLD_STEP_MISMATCH')
    expected = {'ground': ('0 0 -0.1 0 0 0', '100 100 0.2')}
    if case['world'] == 'barrier':
        expected['barrier'] = ('2.5 0 0.5 0 0 0', '0.3 5 1')
    document = None
    if case['world'] == 'route-obstacle':
        document = json.loads((Path(__file__).resolve().parents[3] / 'scenarios/route-obstacle.json').read_text())
        x, y = document['center_xy_m']; sizes = document['size_xyz_m']
        expected[document['name']] = (f'{x} {y} {sizes[2]/2} 0 0 0', ' '.join(map(str, sizes)))
    models = world.findall('model')
    if len(models) != len(expected) or {m.get('name') for m in models} != set(expected):
        raise ValueError('UNREVIEWED_RUNTIME_WORLD')
    for model in models:
        pose, size = expected[model.get('name')]
        links = model.findall('link')
        if (model.findtext('static') != 'true' or model.find('pose') is not None or
                model.findall('model') or len(links) != 1 or links[0].findtext('pose') != pose or
                len(links[0].findall('collision')) != 1 or
                links[0].findtext('collision/geometry/box/size') != size):
            raise ValueError('UNREVIEWED_RUNTIME_WORLD')
    return static_grid(case['world'],hashlib.sha256(Path(path).read_bytes()).hexdigest())


def static_grid(world, revision='draft-preflight'):
    """Shared known geometry for preflight and independently verified worlds."""
    if world not in ('empty','barrier','route-obstacle'):raise ValueError('UNKNOWN_STATIC_WORLD')
    document=None
    if world=='route-obstacle':
        document=json.loads((Path(__file__).resolve().parents[3]/'scenarios/route-obstacle.json').read_text())
    grid = scenario('curve')
    grid['map_id'] = 'reviewed-runtime-' + world
    grid['revision'] = revision
    if world in ('barrier', 'route-obstacle'):
        bounds = (2.35, 2.65, -2.5, 2.5) if document is None else (
            document['center_xy_m'][0]-document['size_xyz_m'][0]/2,
            document['center_xy_m'][0]+document['size_xyz_m'][0]/2,
            document['center_xy_m'][1]-document['size_xyz_m'][1]/2,
            document['center_xy_m'][1]+document['size_xyz_m'][1]/2)
        for j, row in enumerate(grid['cells']):
            for i in range(len(row)):
                x, y = -3 + i * .25, -5 + j * .25
                if x <= bounds[1] and x + .25 >= bounds[0] and y <= bounds[3] and y + .25 >= bounds[2]:
                    row[i] = 1
    return grid


def assess(output, case):
    output = Path(output)
    read = lambda name: json.loads((output / name).read_text(encoding='utf-8'))
    result = read('result.json')
    errors = []
    if result['state'] != case['expected']: errors.append('OUTCOME_MISMATCH')
    if result.get('stop_verified') is not True: errors.append('STOP_UNVERIFIED')
    if result.get('owned_cleanup', {}).get('remaining_pids') != []: errors.append('CLEANUP_UNVERIFIED')
    if any(w.get('worker_alive') for w in result.get('io_workers_after_close', [])):
        errors.append('IO_WORKER_ALIVE')
    monitor = result.get('collector_after_close')
    if monitor and monitor.get('collector', {}).get('worker_alive'): errors.append('COLLECTOR_ALIVE')
    values = {}
    if case['expected'] == 'completed' and result['state'] != 'not_started':
        report, profile = read('p1-report.json'), read('profile.json')
        final = report['final_state']
        values = dict(tracking_rms_m=report['lateral_rms_m'], tracking_max_m=report['max_cross_track_error_m'],
                      goal_distance_m=math.dist([final['x_m'], final['y_m']], case['goal_xy_m']))
        for key, value in values.items():
            if type(value) not in (int, float) or not math.isfinite(value) or value > case['limits'][key]:
                errors.append('QUALITY_' + key.upper())
        if abs(final['speed_mps']) > profile['config']['stop_speed']: errors.append('FINAL_SPEED')
        if read('metrics.json').get('footprint_replay') != 'clear': errors.append('FOOTPRINT_REPLAY')
        values['final_xy_m'] = [final['x_m'], final['y_m']]
    else:
        if result.get('motion_submitted') is not False: errors.append('MOTION_SUBMITTED')
        profile = read('profile.json')
        events = output / 'p1-runs' / profile['run_id'] / 'events.jsonl'
        if not events.exists(): errors.append('MISSING_PROVIDER_EVENTS')
        elif any(json.loads(line).get('type') == 'accepted' for line in events.read_text().splitlines() if line):
            errors.append('PROVIDER_ACCEPTED_MOTION')
    return dict(passed=not errors, errors=errors, metrics=values,
                observed_state=result['state'],observed_reason=result.get('reason'),
                metric_scope='P1 active-action tracking report; final position distance; sampled footprint replay')


def position_spread(positions):
    """Largest pairwise final XY distance; radial goal error cannot measure this."""
    if len(positions)<2 or any(not isinstance(p,list) or len(p)!=2 or
            any(type(v) not in (int,float) or not math.isfinite(v) for v in p) for p in positions):
        return None
    return max(math.dist(a,b) for i,a in enumerate(positions) for b in positions[i+1:])


def run_suite(output, cases, repeats, runner):
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    # Immutable inputs exist before the first launch; previous outputs are never overwritten.
    save(output / 'suite-snapshot.json', dict(cases=cases, repeats=repeats))
    rows = []
    for case in cases:
        for index in range(repeats):
            destination = output / f"{case['id']}-{index + 1:02d}"
            runner(destination, case)
            try:
                assessment = json.loads((destination / 'assessment.json').read_text())
            except (OSError, ValueError):
                assessment = dict(passed=False, errors=['MISSING_ASSESSMENT'], metrics={})
            rows.append(dict(case=case['id'], repeat=index + 1, **assessment))
            save(output / 'progress.json', rows)
    comparisons = []
    for case in cases:
        selected = [r for r in rows if r['case'] == case['id']]
        positions = [r.get('metrics', {}).get('final_xy_m') for r in selected]
        spread = position_spread(positions) if len(positions) == repeats else None
        repeatable = (repeats >= 2 and all(r['passed'] for r in selected) and
                      (case['expected'] == 'not_started' or spread is not None and spread <= case['limits']['repeat_goal_spread_m']))
        comparisons.append(dict(case=case['id'], repeats=repeats, all_runs_passed=all(r['passed'] for r in selected),
                                repeatability_verified=repeatable, final_position_spread_m=spread,
                                spread_definition='maximum pairwise Euclidean final XY distance'))
    summary = dict(passed=all(r['passed'] for r in rows) and
                   (repeats == 1 or all(c['repeatability_verified'] for c in comparisons)),
                   runs=rows, comparisons=comparisons, bitwise_determinism_claimed=False)
    save(output / 'summary.json', summary)
    return summary
