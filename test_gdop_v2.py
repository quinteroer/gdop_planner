"""Regression checks for shared visibility, six network methods and exports."""
import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from drone_optimizer import compare_gcps, export_gcp_comparison, raster_surface
from planner_request import plan_request
import test_planner_request


class ComparisonTests(unittest.TestCase):
    def setUp(self):
        self.points = [(x,y,0.) for y in range(0,101,10) for x in range(0,101,10)]
        self.cameras = [(x,y,30.) for y in range(0,101,5) for x in range(0,101,5)]

    def test_shared_constraints_ranking_and_research(self):
        allowed = [x!=50 for x,_,_ in self.points]
        data = compare_gcps(self.points,self.cameras,allowed=allowed,monte_carlo=True,
                            refine=True,sensitivity=True)
        self.assertEqual(data['settings']['count'],12)
        self.assertEqual(len(data['ranking']),6)
        self.assertEqual(data['ranking'][0],data['winner'])
        for rank,method in enumerate(data['ranking'],1):
            entry = data['methods'][method]
            self.assertEqual(entry['rank'],rank)
            indices = entry['indices']
            self.assertEqual(len(set(indices)),12)
            for i,index in enumerate(indices):
                self.assertTrue(allowed[index])
                for other in indices[:i]:
                    self.assertGreaterEqual(math.dist(self.points[index],self.points[other]),16)
            self.assertEqual(len(entry['maps']['vertical_sigma_m']),len(self.points))
            self.assertEqual(entry['metrics']['monte_carlo']['trials_per_cell'],100)
            self.assertGreater(entry['sensitivity']['2.0']['horizontal_p95_m'],
                               entry['sensitivity']['0.5']['horizontal_p95_m'])
        json.dumps(data,allow_nan=False)

    def test_narrow_ridge_and_no_data(self):
        # A one-cell ridge blocks observations even with a coarse ray step.
        points = [(0.,10.,0.)]
        camera = [(20.,10.,30.)]
        grid = [0.] * 63
        for row in range(3):
            grid[row*21+7] = 18.
        ridge = raster_surface(grid,21,3,20,20)
        clear = raster_surface([0.]*63,21,3,20,20)
        self.assertTrue(ridge.ray_blocked(points[0],camera[0],.05))
        self.assertFalse(clear.ray_blocked(points[0],camera[0],.05))
        settings = dict(camera={'focal_length_mm':1.},count=1,ray_step=50,max_incidence=80)
        blocked = compare_gcps(points,camera,surface_at=ridge,**settings)['cells'][0]
        visible = compare_gcps(points,camera,surface_at=clear,**settings)['cells'][0]
        self.assertEqual(blocked['occluded_views'],1)
        self.assertEqual(blocked['visible_views'],0)
        self.assertEqual(visible['visible_views'],1)
        self.assertFalse(visible['observable'])
        for row in range(3):
            grid[row*21+7] = None
        self.assertTrue(ridge.ray_blocked(points[0],camera[0],.05))

    def test_pinhole_uncertainty_scales_with_pixel_noise(self):
        nominal = compare_gcps(self.points,self.cameras)
        noisier = compare_gcps(self.points,self.cameras,image_noise=1.)
        i = len(self.points)//2
        a,b = nominal['cells'][i],noisier['cells'][i]
        self.assertEqual(a['weighted_gdop'],b['weighted_gdop'])
        self.assertEqual(a['gsd_m'],b['gsd_m'])
        for nominal_var,noisier_var in zip(a['local_variance_m2'],b['local_variance_m2']):
            self.assertAlmostEqual(4*nominal_var,noisier_var)

    def test_insufficient_candidates_are_explicit(self):
        data = compare_gcps(self.points,self.cameras,allowed=[False]*len(self.points))
        self.assertIsNone(data['winner'])
        self.assertEqual(len(data['methods']),6)
        self.assertTrue(all(v['status']=='infeasible' for v in data['methods'].values()))

    def test_observability_objective_respects_route_budget(self):
        request_test = test_planner_request.RequestTests()
        request_test.setUp()
        request = request_test.request
        request.update(comparison={}, searchBudget=40)
        original = plan_request(request)
        request['limits']['priority'] = 'observability'
        result = plan_request(request)
        diagnostics = result['diagnostics']
        flight = diagnostics['flight_geometry']
        self.assertGreater(flight['screened_candidates'],1)
        self.assertLessEqual(diagnostics['evaluated_routes'],44)
        self.assertLessEqual(result['plan']['distance_m'],flight['distance_limit_m'])
        baseline = flight['finalists'][0]
        self.assertEqual(baseline['strategy'],'baseline')
        self.assertEqual(baseline['distance_m'],original['plan']['distance_m'])
        self.assertGreaterEqual(result['plan']['comparison']['observable_fraction'],
                                baseline['observable_fraction'])
        self.assertEqual(result['plan']['comparison']['unobservable_reasons'],{})
        json.dumps(result,allow_nan=False)

    def test_request_export_and_legacy_contract(self):
        request_test = test_planner_request.RequestTests()
        request_test.setUp()
        request = request_test.request
        legacy = plan_request(request)
        result = plan_request({**request,'comparison':{}})
        data = result['plan'].pop('comparison')
        self.assertEqual(legacy,result)
        self.assertEqual(len(data['ranking']),6)
        result['plan']['comparison'] = data
        with TemporaryDirectory() as folder:
            export_gcp_comparison(result,folder,origin=(500,1000),crs='test WKT',raster=True)
            root = Path(folder)
            payload = json.loads((root/'gcp-comparison.json').read_text())
            self.assertEqual(payload['comparison']['ranking'],data['ranking'])
            with (root/'gcp-comparison-cells.csv').open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows),6*len(result['points']))
            self.assertEqual(float(rows[0]['x_m']),500)
            self.assertIn('YLLCENTER 1000', (root/'weighted_gdop.asc').read_text())
            self.assertEqual((root/'weighted_gdop.prj').read_text(),'test WKT')


if __name__ == '__main__':
    unittest.main()
