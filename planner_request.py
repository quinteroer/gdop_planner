"""Map the visualizer's JSON settings onto the callable Python optimizer."""
import math
from drone_optimizer import optimize, optimize_joint, raster_surface


def plan_request(payload, on_progress=None):
    state, limits = payload['state'], payload['limits']
    points = payload['points']
    minimum, maximum = limits['minAltitude'], limits['maxAltitude']
    if not 10 <= minimum <= maximum <= 200:
        raise ValueError('Check limit ranges: minimum height must not exceed maximum height (10–200 m).')
    altitudes = list(range(math.ceil(minimum),math.floor(maximum)+1,5))
    altitudes = sorted(set([minimum,maximum]+altitudes))
    mode = payload.get('gcpMode','optimize')
    if mode not in ('fixed','optimize'):
        raise ValueError('Choose fixed or optimized GCP count.')
    counts = state['numGcps'] if mode == 'fixed' else (payload['minGcps'],state['numGcps'])
    max_distance = payload.get('maxGcpDistance')
    if max_distance is None and mode == 'fixed':
        max_distance = math.hypot(state['width'],state['height'])
    camera = {'image_width_px':8064,'interval_s':5.0}
    if state['cameraProfile'] == 'mini12':
        camera.update(image_width_px=4032,interval_s=2.0)
    elif state['cameraProfile'] != 'mini48':
        raise ValueError('Choose a supported camera profile.')
    grid = payload.get('terrainGrid')
    terrain_at = (raster_surface(grid['elevations'], grid['gridSize'], grid['gridSize'],
                                 state['width'], state['height']) if grid else
                  lambda x,y: 0 if 0<=x<=state['width'] and 0<=y<=state['height'] else None)
    placement=payload.get('placementGrid')
    gcp_allowed=None
    surface_at=None
    if payload.get('avoidRaisedCover',True) and placement:
        n=placement['gridSize'];mask=placement['allowed']
        if n<2 or len(mask)!=n*n or any(type(v) is not bool for v in mask):
            raise ValueError('Invalid GCP placement mask.')
        def gcp_allowed(p):
            col=math.floor(p[0]/state['width']*(n-1)+.5)
            row=math.floor(p[1]/state['height']*(n-1)+.5)
            return mask[row*n+col]
    surface=payload.get('surfaceGrid')
    if surface:
        size=surface['gridSize']
        recovery=surface.get('gapFill',{})
        surface_at=raster_surface(surface['elevations'],size,size,state['width'],state['height'],
                                  source=recovery.get('source'))
    comparison=payload.get('comparison')
    if comparison is not None:
        comparison={**comparison,'terrain_at':terrain_at}
        comparison.setdefault('max_distance',max_distance or
                              math.hypot(state['width'],state['height'])/3)
    search = optimize_joint if payload.get("jointSearch") else optimize
    joint_options = ({'required_fraction':payload.get('requiredPercent',0)/100,
                      'setup_minutes':payload.get('setupMinutes',2),
                      'walking_minutes':payload.get('walkingMinutes',0),
                      'retention':payload.get('retentionPercent',99)/100,
                      'sample_area_m2':payload.get('sampleArea')}
                     if search is optimize_joint else {})
    return search(points,**joint_options,width=state['width'],height=state['height'],
        ground=payload['ground'],altitudes=altitudes,gcp_count=counts,
        max_gcp_distance=max_distance,min_gcp_spacing=state['minSpacing'],
        camera=camera,forward_overlap=limits['minForward']/100,
        side_overlap=limits['minSide']/100,max_gsd=limits['maxGsd'],
        min_clearance=limits['minClearance'],max_speed=limits['maxSpeed'],
        min_speed=limits['minSpeed'],max_photos=limits['maxPhotos'],
        exposure_s=limits['exposure'],blur_pixels=limits['blurPixels'],
        max_gdop=limits['maxGdop'],boundary=state.get('boundary'),
        exclusions=payload.get('exclusions',()),terrain_at=terrain_at if payload.get('checkTerrain') else None,
        turn_radius=payload.get('turnRadius',5),
        max_route_evaluations=payload.get('searchBudget',120),
        objective=limits.get('priority','balanced' if joint_options else 'distance'),on_progress=on_progress,
        oblique_pass=payload.get('obliquePass',False),
        oblique_tilt=payload.get('obliqueTilt',25.),
        oblique_distance_factor=payload.get('obliqueDistanceFactor',1.6),
        gcp_allowed=gcp_allowed,surface_at=surface_at,use_sample_bounds=True,comparison=comparison)
