import importlib.util
import math
from pathlib import Path
import unittest

spec=importlib.util.spec_from_file_location('smooth_route',Path(__file__).resolve().parents[1]/'scripts/generate_smooth_route.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class SmoothRouteTests(unittest.TestCase):
    def test_mirror_length_sampling_and_s_heading(self):
        for paired in (False,True):
            left=module.generate(s_bend=paired);right=module.generate(sign=-1,s_bend=paired)
            a=left['routes']['T'];b=right['routes']['T']
            self.assertAlmostEqual(left['length_m'],24 if paired else 16)
            for p,q in zip(a,b):
                self.assertEqual(p[0],q[0]);self.assertEqual(p[1],-q[1])
            self.assertTrue(all(0<math.dist(p,q)<=.0500001 for p,q in zip(a,a[1:])))
            if paired:self.assertAlmostEqual(a[-1][1],a[-2][1])
