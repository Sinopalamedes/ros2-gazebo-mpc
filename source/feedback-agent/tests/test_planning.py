import unittest
from feedback_agent.domain.tasks import parse_task
from feedback_agent.planning.mission import decompose
from feedback_agent.planning.reference import ReferenceCatalog, validate_reference
from feedback_agent.core import JsonModel, run
from feedback_agent.execution.script import ScriptEnvironment


class PlanningTests(unittest.TestCase):
    def test_model_cannot_skip_dependencies_or_leave_task(self):
        for text in ("前往A", "前往A然后B"):
            env = ScriptEnvironment()
            policy = JsonModel(lambda c, t: '{"tool":"navigate_to","arguments":{"point_id":"B"}}')
            result = run(parse_task(text), env, policy)
            self.assertEqual(result["reason"], "INVALID_DECISION")
            self.assertEqual(env.actions, {})

    def test_mission_dependencies_and_completion(self):
        plan = decompose(parse_task("前往A然后B"))
        self.assertEqual([s.point_id for s in plan], ["A", "B"])
        self.assertEqual(plan[0].depends_on, ())
        self.assertEqual(plan[1].depends_on, ("visit-1",))
        self.assertEqual(plan[1].completion, "execution_succeeded_and_checkpoint_verified")

    def test_invalid_references(self):
        for points in ([], [[0, 0]], [[0, 0], [0, 0]], [[0, 0], [True, 0]],
                       [[0, 0], [float("nan"), 0]], [[0, 0], [1e7, 0]]):
            with self.subTest(points=points), self.assertRaises(ValueError):
                validate_reference(points)
        with self.assertRaises(ValueError):
            validate_reference([[0, 0], [1, 0]], "map")

    def test_reference_requires_pose_alignment(self):
        catalog = ReferenceCatalog({"A": [[0, 0], [.1, 0], [1, 0]]})
        observation = dict(validity="valid", frame_id="world", vehicle_state=dict(x_m=0, y_m=0, yaw_rad=0))
        result = catalog.reference("A", observation)
        result[0][0] = 999
        self.assertEqual(catalog.reference("A", observation)[0], [0, 0])
        observation["vehicle_state"]["x_m"] = 1
        with self.assertRaisesRegex(ValueError, "REFERENCE_START_MISMATCH"):
            catalog.reference("A", observation)
        observation["vehicle_state"].update(x_m=0, yaw_rad=1)
        with self.assertRaisesRegex(ValueError, "REFERENCE_HEADING_MISMATCH"):
            catalog.reference("A", observation)
