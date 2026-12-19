import json
import unittest
from drone_optimizer import optimize_joint, optimize_arcgis

POINTS = [(x,y,0) for x in range(0,61,10) for y in range(0,41,10)]
OPTIONS = dict(width=60,height=40,gcp_count=5,max_gcp_distance=35)


class JointTest(unittest.TestCase):
    def test_parity(self):
        result = optimize_joint(POINTS,**OPTIONS)
        json.dumps(result,allow_nan=False)
        rows = result['matrix']['rows']
        self.assertEqual(len(set((r['flight'],r['method']) for r in rows)),36)
        winner = min(rows,key=lambda r:r.get('rank',99))
        single = optimize_arcgis(POINTS,**OPTIONS)
        self.assertNotIn('matrix',single)
        plan = single['plan']
        self.assertNotIn('comparison',plan)
        flight = result['matrix']['flights'][winner['flight']]
        self.assertEqual(plan['path'],flight['path'])
        self.assertEqual(plan['gcp_indices'],flight['comparison']['methods'][winner['method']]['indices'])
        self.assertEqual(plan['metrics'],winner['metrics'])
        self.assertEqual(plan['gcps'],[POINTS[i] for i in plan['gcp_indices']])

    def test_rejections(self):
        for extra in [dict(max_time_s=1),dict(max_gcp_distance=.01),
                      dict(gcp_allowed=lambda p:False),dict(max_photos=5)]:
            result = optimize_joint(POINTS,**{**OPTIONS,**extra})
            self.assertIsNone(result['plan'])
            self.assertEqual(len(result['matrix']['rows']),36)
            self.assertTrue(all('reason' in row for row in result['matrix']['rows']))

    def test_range(self):
        result = optimize_joint(POINTS,**{**OPTIONS,'gcp_count':(3,6)},oblique_pass=True)
        self.assertTrue(3 <= result['plan']['gcp_count'] <= 6)
        json.dumps(result,allow_nan=False)
