import copy
import hashlib
import json
import unittest
from vehicle_execution.execution.carla_planning_contract import planned_path


class PlanningContractTests(unittest.TestCase):
    def setUp(self):
        self.path=[[0.,0.],[1.,0.]];self.map='a'*64
        self.identity=hashlib.sha256(json.dumps(dict(map=self.map,points=self.path),sort_keys=True,separators=(',',':')).encode()).hexdigest()
        self.plan=dict(map_identity=self.map,global_route_sha256=self.identity,global_plan=dict(poses=self.path),
            execution_ready=True,local_plan=dict(poses=[[0.,0.,0.],[1.,0.,0.]],
            global_route_sha256=self.identity,validation=dict(status='valid')))

    def test_accepts_bound_path(self):
        self.assertEqual(planned_path(self.plan,self.path,dict(x_m=0.,y_m=0.),self.map),self.path)

    def test_rejects_wrong_identity_validation_and_goal(self):
        for change in ('binding','validation','goal','map'):
            plan=copy.deepcopy(self.plan)
            if change=='binding':plan['local_plan']['global_route_sha256']='wrong'
            if change=='validation':plan['local_plan']['validation']['status']='rejected'
            if change=='goal':plan['local_plan']['poses'][-1][0]=2.
            if change=='map':plan['map_identity']=None
            with self.assertRaises(ValueError):planned_path(plan,self.path,dict(x_m=0.,y_m=0.),self.map)
        with self.assertRaises(ValueError):planned_path(self.plan,self.path,dict(x_m=0.,y_m=0.),None)
