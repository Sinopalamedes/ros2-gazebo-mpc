import unittest
from types import SimpleNamespace as NS
from vehicle_execution.execution.carla_tracking import collision_evidence


class CollisionEvidenceTests(unittest.TestCase):
    def test_records_actor_and_impulse_instead_of_guessing_collider(self):
        event=NS(frame=12,other_actor=NS(id=3,type_id='static.prop.box01'),normal_impulse=NS(x=1.,y=2.,z=0.))
        self.assertEqual(collision_evidence(event),dict(frame=12,other_actor_id=3,
            other_actor_type='static.prop.box01',normal_impulse=[1.,2.,0.]))
