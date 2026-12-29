import math
import unittest
from feedback_agent.planning.carla_courses import build_course,course_matches


class CourseTests(unittest.TestCase):
    def test_reuse_requires_matching_content_and_generated_map(self):
        course=build_course('s_bend')
        self.assertTrue(course_matches('Carla/Maps/OpenDriveMap',course['opendrive'],course['map_opendrive_sha256']))
        self.assertFalse(course_matches('Town01',course['opendrive'],course['map_opendrive_sha256']))
        self.assertFalse(course_matches('Carla/Maps/OpenDriveMap',course['opendrive']+' ',course['map_opendrive_sha256']))
    def test_deterministic_same_source_s_bend(self):
        a=build_course('s_bend');b=build_course('s_bend')
        self.assertEqual(a,b)
        self.assertIn('<OpenDRIVE>',a['opendrive'])
        self.assertTrue(any(k>0 for _,k in a['segments']))
        self.assertTrue(any(k<0 for _,k in a['segments']))

    def test_diamond_is_rounded_and_open(self):
        course=build_course('diamond')
        self.assertEqual(sum(k!=0 for _,k in course['segments']),3)
        self.assertGreater(math.dist(course['centerline'][0],course['centerline'][-1]),5)
        self.assertLessEqual(max(abs(k) for _,k in course['segments']),.125)

    def test_unknown_course_rejected(self):
        with self.assertRaises(ValueError):build_course('arbitrary')
