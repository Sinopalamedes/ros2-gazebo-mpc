"""Offline geometry contracts; synthetic inputs, not P1 tracking acceptance."""
from copy import deepcopy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from feedback_agent.planning.geometry import Grid,Vehicle,ValidationBudget,collision,validate_candidate


def request():
    return dict(schema_version='p2-path-check-0.1',
                map=dict(schema_version='p2-grid-0.1',map_id='synthetic',revision='one',frame_id='world',
                         resolution_m=1.,origin_xy_m=[0.,0.],cells=[[0]*12 for _ in range(12)]),
                vehicle=dict(schema_version='p2-vehicle-geometry-0.1',profile_id='fixture',revision='one',
                             frame_id='world',reference_point='rear_axle',front_m=.6,rear_m=.3,half_width_m=.25,
                             tracking_margin_m=.1,minimum_turning_radius_m=2.,source='synthetic test fixture'),
                start_pose=[3.,3.,0.],goal_xy_m=[7.,3.],poses=[[3.,3.,0.],[7.,3.,0.]])


class GeometryTests(unittest.TestCase):
    def test_free_straight_candidate_and_bound_metadata(self):
        document=request();result=validate_candidate(document)
        self.assertEqual(result['status'],'valid',result)
        self.assertFalse(result['execution_authorized'])
        self.assertGreater(result['samples_checked'],2)
        altered=deepcopy(document);altered['map']['revision']='two'
        self.assertNotEqual(result['map_sha256'],validate_candidate(altered)['map_sha256'])

    def test_sparse_endpoints_do_not_skip_obstacle(self):
        document=request();document['map']['cells'][3][5]=1
        result=validate_candidate(document)
        self.assertEqual(result['reason'],'COLLISION')

    def test_unknown_cells_block(self):
        document=request();document['map']['cells'][3][5]=-1
        self.assertEqual(validate_candidate(document)['reason'],'UNKNOWN_SPACE')

    def test_footprint_hits_obstacle_outside_centerline(self):
        document=request();document['map']['cells'][2][5]=1
        self.assertEqual(validate_candidate(document)['reason'],'COLLISION')

    def test_closed_cell_contact_is_collision(self):
        document=request();document['map']['cells'][3][2]=1
        grid=Grid.parse(document['map']);vehicle=Vehicle.parse(document['vehicle'])
        # Rear edge exactly on the obstacle's right boundary x=3.
        self.assertEqual(collision(grid,vehicle,(3.4,3.5,0),ValidationBudget()),'COLLISION')

    def test_outside_and_map_boundary_contact_reject(self):
        document=request();document['start_pose']=[.4,3.,0.];document['poses'][0]=[.4,3.,0.]
        self.assertEqual(validate_candidate(document)['reason'],'OUTSIDE_MAP')

    def test_start_and_goal_mismatch(self):
        for key,value,reason in (('start_pose',[4.,3.,0.],'START_MISMATCH'),('goal_xy_m',[8.,3.],'GOAL_MISMATCH')):
            document=request();document[key]=value
            self.assertEqual(validate_candidate(document)['reason'],reason)

    def test_reverse_and_lateral_motion_reject(self):
        for end in ([2.,3.,0.],[3.,4.,0.]):
            document=request();document['poses'][-1]=end;document['goal_xy_m']=end[:2]
            self.assertEqual(validate_candidate(document)['reason'],'NON_FORWARD_SEGMENT')

    def test_curvature_and_coarse_yaw_reject(self):
        document=request();document['poses'][-1]=[3.01,3.001,.2];document['goal_xy_m']=[3.01,3.001]
        self.assertEqual(validate_candidate(document)['reason'],'CURVATURE_LIMIT')
        document['poses'][-1]=[7.,4.,.2];document['goal_xy_m']=[7.,4.]
        self.assertEqual(validate_candidate(document)['reason'],'ANGULAR_SAMPLING_TOO_COARSE')

    def test_smooth_forward_arc(self):
        document=request();radius=3.
        document['poses']=[[3.+radius*math.sin(i*.02),6.-radius*math.cos(i*.02),i*.02] for i in range(31)]
        document['goal_xy_m']=document['poses'][-1][:2]
        self.assertEqual(validate_candidate(document)['status'],'valid')

    def test_yaw_wrap_uses_shortest_rotation(self):
        document=request()
        document['start_pose']=[7.,3.,math.pi-.01]
        document['poses']=[[7.,3.,math.pi-.01],[3.,3.,-math.pi+.01]]
        document['goal_xy_m']=[3.,3.]
        self.assertEqual(validate_candidate(document)['status'],'valid')

    def test_invalid_map_shapes_frames_cells_and_rotation_reject(self):
        for change in ({'frame_id':'map'},{'cells':[[0],[0,1]]},{'cells':[[True]]},{'cells':[[100]]},
                       {'resolution_m':float('nan')},{'origin_yaw_rad':.5}):
            with self.subTest(change=change),self.assertRaisesRegex(ValueError,'INVALID_GRID'):
                Grid.parse(dict(request()['map'],**change))

    def test_invalid_geometry_requires_explicit_source_and_reference(self):
        for change in ({'source':''},{'reference_point':'chassis'},{'minimum_turning_radius_m':0},
                       {'tracking_margin_m':-1},{'front_m':True}):
            with self.subTest(change=change),self.assertRaisesRegex(ValueError,'INVALID_VEHICLE_GEOMETRY'):
                Vehicle.parse(dict(request()['vehicle'],**change))

    def test_parse_copies_input_and_preserves_bottom_row_convention(self):
        data=request()['map'];data['cells'][0][4]=-1
        grid=Grid.parse(data);data['cells'][0][4]=0
        self.assertEqual(grid.cells[0][4],-1)
        self.assertEqual(grid.origin,(0.,0.))

    def test_zero_length_and_nonfinite_pose_reject(self):
        document=request();document['poses']=[[3.,3.,0.],[3.,3.,0.]];document['goal_xy_m']=[3.,3.]
        self.assertEqual(validate_candidate(document)['reason'],'ZERO_LENGTH_SEGMENT')
        document['poses'][0][0]=float('inf')
        with self.assertRaisesRegex(ValueError,'INVALID_POSE'):validate_candidate(document)

    def test_sample_and_cell_budgets_fail_closed(self):
        for budget in (ValidationBudget(samples=2),ValidationBudget(cell_checks=1)):
            self.assertEqual(validate_candidate(request(),budget=budget)['reason'],'VALIDATION_BUDGET_EXCEEDED')

    def test_origin_translation(self):
        document=request();document['map']['origin_xy_m']=[100.,200.]
        document['start_pose']=[103.,203.,0.];document['goal_xy_m']=[107.,203.]
        document['poses']=[[103.,203.,0.],[107.,203.,0.]]
        self.assertEqual(validate_candidate(document)['status'],'valid')


class GeometryCliTests(unittest.TestCase):
    def test_exit_codes_and_output_not_overwritten(self):
        with tempfile.TemporaryDirectory() as folder:
            source=Path(folder)/'input.json';target=Path(folder)/'result.json'
            source.write_text(json.dumps(request()),encoding='utf-8')
            command=[sys.executable,'-m','feedback_agent.planning.check','--input',str(source),'--output',str(target)]
            done=subprocess.run(command,capture_output=True,text=True)
            self.assertEqual(done.returncode,0,done.stderr)
            before=target.read_bytes()
            self.assertEqual(subprocess.run(command,capture_output=True).returncode,2)
            self.assertEqual(target.read_bytes(),before)
            bad=request();bad['map']['cells'][3][5]=1;source.write_text(json.dumps(bad),encoding='utf-8')
            failed=subprocess.run(command[:-2],capture_output=True,text=True)
            self.assertEqual(failed.returncode,1,failed.stderr)
            self.assertEqual(json.loads(failed.stdout)['reason'],'COLLISION')
