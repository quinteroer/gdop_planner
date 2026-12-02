import json
import math
import unittest
from drone_optimizer import optimize, gdop


class SearchTraceTests(unittest.TestCase):
    def test_trace_uses_actual_geometry_and_does_not_change_result(self):
        points = [(x,y,0) for y in range(0,41,10) for x in range(0,61,10)]
        options = dict(width=60,height=40,gcp_count=4,max_gcp_distance=60,
                       improvement_passes=0,max_route_evaluations=12)
        frames = []
        traced = optimize(points,on_progress=frames.append,**options)
        plain = optimize(points,**options)
        self.assertEqual(traced,plain)
        json.dumps(frames,allow_nan=False)
        self.assertTrue(any(f['stage']=='trial' for f in frames))
        feasible = [f for f in frames if f['stage']=='feasible']
        self.assertTrue(feasible)
        for frame in feasible:
            self.assertAlmostEqual(frame['gdop'],gdop(frame['target'],frame['cameras']))
            self.assertAlmostEqual(frame['distance_m'],sum(math.dist(a,b) for a,b in zip(frame['path'],frame['path'][1:])))
            self.assertEqual(len(frame['candidates']),len(points))
            self.assertAlmostEqual(sum(frame['matrix'][i][i] for i in range(3)),len(frame['cameras']))


if __name__ == '__main__':
    unittest.main()
