import importlib.util
import math
import random
import unittest
from vehicle_execution.ros.transforms import transform_path


class BatchTransformTests(unittest.TestCase):
    def test_orientation_translation_and_deadline(self):
        path=transform_path([[1,0],[0,1]],(2,3,4),(0,0,math.sin(math.pi/4),math.cos(math.pi/4)))
        self.assertAlmostEqual(path[0][0],2);self.assertAlmostEqual(path[0][1],4)
        self.assertAlmostEqual(path[1][0],1);self.assertAlmostEqual(path[1][1],3)
        with self.assertRaisesRegex(ValueError,'MPC_COMPUTE_DEADLINE'):
            transform_path([[0,0]],(0,0,0),(0,0,0,1),deadline=1,clock=lambda:1)
        for quaternion in [(0,0,0,0),(0,0,0,float('nan'))]:
            with self.assertRaisesRegex(ValueError,'TF_INVALID_TRANSFORM'):transform_path([[0,0]],(0,0,0),quaternion)

    @unittest.skipUnless(importlib.util.find_spec('tf2_geometry_msgs'),'Requires ROS tf2 oracle')
    def test_full_rotation_matches_existing_tf2_reference(self):
        from geometry_msgs.msg import TransformStamped,PointStamped
        from tf2_geometry_msgs import do_transform_point
        rng=random.Random(1826)
        for _ in range(30):
            transform=TransformStamped();t=transform.transform.translation;q=transform.transform.rotation
            t.x,t.y,t.z=[rng.uniform(-3,3) for _ in range(3)]
            q.x,q.y,q.z,q.w=[rng.uniform(-1,1) for _ in range(4)]
            points=[[rng.uniform(-10,10),rng.uniform(-10,10)] for _ in range(12)]
            result=transform_path(points,(t.x,t.y,t.z),(q.x,q.y,q.z,q.w))
            for xy,actual in zip(points,result):
                point=PointStamped();point.point.x,point.point.y=xy
                reference=do_transform_point(point,transform).point
                self.assertAlmostEqual(actual[0],reference.x,places=10)
                self.assertAlmostEqual(actual[1],reference.y,places=10)
