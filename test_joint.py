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

    def test_missing_corners(self):
        from drone_optimizer import raster_surface
        grid = [0.] * 35
        for i in (0,6,28,34):
            grid[i] = None
        surface = raster_surface(grid,7,5,60,40)
        r = optimize_joint(POINTS,**OPTIONS,surface_at=surface)
        self.assertIsNotNone(r['plan'])
        self.assertGreater(r['diagnostics']['rejections']['surface_nodata'],0)
        self.assertEqual(len(r['points']),35)
        for flight in r['matrix']['flights'].values():
            for a,b in zip(flight['path'],flight['path'][1:]):
                self.assertFalse(surface.ray_blocked(a,b,-15))

    def test_nodata_is_not_clearance(self):
        for height,reason in [(None,'surface_nodata'),(30,'surface_clearance')]:
            result = optimize_joint(POINTS,**OPTIONS,surface_at=lambda x,y:height)
            self.assertIsNone(result['plan'])
            self.assertGreater(result['diagnostics']['rejections'][reason],0)

    def test_thin_unknown_strip(self):
        from drone_optimizer import raster_surface
        surface = raster_surface(([0.]*60+[None]+[0.]*60)*2,121,2,60,40)
        result = optimize_joint(POINTS,**OPTIONS,surface_at=surface,
                                start=(0,0),end=(60,40),path_step=7)
        self.assertIsNone(result['plan'])

    def test_spike_and_exposure_schedule(self):
        from drone_optimizer import _capture_shortcuts, _motion
        path = [(0,0,40),(3,4,40),(6,0,40),(16,0,40)]
        seed = _motion(dict(path=path,cams=[path[0],path[2],path[3]],
                            speed_m_s=2,capture_spacing_m=10,distance_m=20))
        result = _capture_shortcuts(seed,lambda a,b:True,2,5)
        self.assertEqual(result['cams'],seed['cams'])
        self.assertAlmostEqual(result['distance_m'],16)
        self.assertEqual(result['capture_distances_m'],[0,6,16])
        self.assertLessEqual(result['time_s'],seed['time_s'])
        times = result['capture_times_s']
        self.assertTrue(all(b-a>=5-1e-8 for a,b in zip(times,times[1:])))
        self.assertEqual(times[-1],result['time_s'])
        blocked = _capture_shortcuts(seed,lambda a,b:a[1]!=0 or b[1]!=0 or a[0]>=6,2,5)
        self.assertEqual(blocked,seed)

    def test_counts_and_frontier(self):
        result = optimize_joint(POINTS,**{**OPTIONS,'gcp_count':(3,6)},surface_at=lambda x,y:0)
        rows = result['matrix']['rows']
        for flight in result['matrix']['flights'].values():
            data = flight['comparison']
            self.assertEqual(data['surface_known_count'],len(POINTS))
            for entry in data['methods'].values():
                self.assertEqual([e['count'] for e in entry['counts']],[3,4,5,6])
                if entry.get('qualified'):
                    self.assertEqual(entry['metrics']['target_fraction'],max(
                        e['metrics']['target_fraction'] for e in entry['counts'] if not e.get('reason')))
        self.assertTrue(any(r.get('pareto') for r in rows))
        for row in rows:
            if row.get('pareto'):
                self.assertFalse(any(r.get('rank') and r['time_s']<row['time_s'] and
                    r['metrics']['target_fraction']>=row['metrics']['target_fraction'] for r in rows))

    def test_motion_and_rounding(self):
        from drone_optimizer import _motion, _polish_trials, _shortcuts
        nodes = [(0,0),(10,0),(10,10)]
        seed = _motion(dict(path=nodes,waypoints=nodes,speed_m_s=2,distance_m=20,
                            elevation_m=40,capture_spacing_m=5))
        self.assertGreater(seed['time_s'],10)
        self.assertEqual(_shortcuts([(0,0),(1,1),(0,0),(2,0)],lambda a,b:True,1),
                         [(0,0),(2,0)])
        candidates = list(_polish_trials(seed,lambda a,b:True,2,1,
            lambda cams:[dict(gdop=1,views=len(cams))]))
        self.assertTrue(any(c['rounded_turns'] for c in candidates))
        self.assertFalse(list(_polish_trials(seed,lambda a,b:True,2,1,lambda cams:None)))

    def test_efficiency_modes_and_maps(self):
        for mode in ('balanced','time','accuracy','flight_efficiency','mission_efficiency'):
            with self.subTest(mode=mode):
                result = optimize_joint(POINTS,width=60,height=40,gcp_count=(3,6),
                    max_gcp_distance=35,objective=mode,setup_minutes=3,walking_minutes=4)
                plan = result['plan']
                self.assertIsNotNone(plan)
                metrics = plan['metrics']
                entry = plan['comparison']['methods'][plan['gcp_method']]
                expected = sum(100/(1+(h/.05)**2+(v/.1)**2) for h,v in zip(
                    entry['maps']['horizontal_sigma_m'],entry['maps']['vertical_sigma_m'])
                    if h is not None)
                self.assertAlmostEqual(metrics['quality_area_m2'],expected)
                self.assertAlmostEqual(metrics['flight_efficiency'],expected*60/plan['time_s'])
                self.assertAlmostEqual(metrics['mission_efficiency'],
                    expected/(plan['time_s']/60+plan['gcp_count']*3+4))
                choices = [(e['metrics'],f['time_s']) for f in result['matrix']['flights'].values()
                           for method in f['comparison']['methods'].values()
                           for e in method['counts'] if not e.get('reason')]
                if mode=='time':
                    self.assertEqual(plan['time_s'],min(t for _,t in choices))
                else:
                    if mode=='balanced':
                        floor = .99*max(m['target_fraction'] for m,_ in choices)
                        self.assertGreaterEqual(metrics['target_fraction'],floor)
                        choices = [(m,t) for m,t in choices if m['target_fraction']>=floor]
                    key = dict(balanced='flight_efficiency',accuracy='quality_area_m2').get(mode,mode)
                    self.assertEqual(metrics[key],max(m[key] for m,_ in choices))

    def test_quality_frontier(self):
        from drone_optimizer import _frontier
        rows = [dict(time_s=t,metrics=dict(quality_area_m2=a))
                for t,a in [(60,100),(60,90),(90,100),(120,140),(120,140)]]
        _frontier(rows)
        self.assertEqual([r['quality_pareto'] for r in rows],[True,False,False,True,True])
        self.assertEqual(rows[-1]['marginal_m2_min'],40)

    def test_invalid_efficiency_assumptions(self):
        for opts in (dict(setup_minutes=-1),dict(walking_minutes=float('nan')),
                     dict(retention=1.01),dict(sample_area_m2=0)):
            with self.assertRaises(ValueError):
                optimize_joint(POINTS,**OPTIONS,**opts)
