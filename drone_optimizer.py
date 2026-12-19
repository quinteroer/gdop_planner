"""Drone flight and GCP planning using standard-library Python only.

Example function call (synthetic flat site)::

    from drone_optimizer import optimize
    points = [(x, y, 0) for y in range(0, 41, 10)
              for x in range(0, 61, 10)]
    result = optimize(points, width=60, height=40, gcp_count=(3, 8),
                      max_gcp_distance=35, altitudes=(30, 35, 40))
    plan = result['plan']
    if plan is not None:
        route = plan['path']
        gcps = plan['gcps']

Call optimize(points, width=..., height=...). Points are local [x, y, z]
metres with a common vertical datum. Import this file as drone_optimizer.

The GDOP formula and fixed-count ranking implement Sharma et al.,
IGRASS2026.pdf II-A/II-B. Count selection, midpoint routing, 2-opt and
rounded turns are project extensions. Distance and GDOP are planning metrics.
The shortest accepted candidate is reported, without a global-optimum claim.
"""
from bisect import bisect_right
from collections import Counter
from functools import lru_cache
from itertools import combinations, groupby, islice
import heapq
import math
import random
from time import perf_counter


def gdop(point, cameras):
    """sqrt(trace((A.T A)^-1)), using unit camera-to-point directions."""
    matrix = [[0.0] * 3 for _ in range(3)]
    for camera in cameras:
        delta = [point[i] - camera[i] for i in range(3)]
        length = math.sqrt(sum(value * value for value in delta))
        if length <= 1e-12:
            continue
        unit = [value / length for value in delta]
        for i in range(3):
            for j in range(3):
                matrix[i][j] += unit[i] * unit[j]
    a, b, c = matrix[0]
    _, e, f = matrix[1]
    _, _, i = matrix[2]
    determinant = a * (e * i - f * f) - b * (b * i - f * c) + c * (b * f - e * c)
    scale = max(a, e, i, 1.0)
    if determinant <= 1e-12 * scale ** 3:
        return math.inf
    trace = ((e * i - f * f) + (a * i - c * c) + (a * e - b * b)) / determinant
    return math.sqrt(trace) if trace > 0 else math.inf


def _inside(point, polygon):
    if polygon is None:
        return True
    x, y = point[:2]
    hit = False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        cross = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
        if abs(cross) <= 1e-8 and min(a[0], b[0]) - 1e-8 <= x <= max(a[0], b[0]) + 1e-8 and min(a[1], b[1]) - 1e-8 <= y <= max(a[1], b[1]) + 1e-8:
            return True
        if (a[1] > y) != (b[1] > y) and x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]:
            hit = not hit
    return hit


def _distance(a, b):
    return math.dist(a[:2], b[:2])


def _densify(path, step):
    result = [path[0]]
    for a, b in zip(path, path[1:]):
        count = max(1, math.ceil(_distance(a, b) / step))
        result.extend(tuple(a[j] + (b[j] - a[j]) * k / count for j in range(2)) for k in range(1, count + 1))
    return result


def _round(path, radius, step):
    if radius == 0 or len(path) < 3:
        return _densify(path, step)
    result = [path[0]]
    for a, b, c in zip(path, path[1:], path[2:]):
        before, after = _distance(a, b), _distance(b, c)
        if min(before, after) < 1e-9:
            continue
        trim = min(radius, before / 3, after / 3)
        entry = tuple(b[j] + (a[j] - b[j]) * trim / before for j in range(2))
        exit_point = tuple(b[j] + (c[j] - b[j]) * trim / after for j in range(2))
        result.extend(_densify([result[-1], entry], step)[1:])
        steps = max(8, math.ceil(2 * trim / step))
        for k in range(1, steps + 1):
            t = k / steps
            result.append(tuple((1-t)**2 * entry[j] + 2*(1-t)*t*b[j] + t*t*exit_point[j] for j in range(2)))
    result.extend(_densify([result[-1], path[-1]], step)[1:])
    return result


def _photos(path, spacing):
    """Uniform arc-length capture spacing, with no short final interval."""
    photos = [path[0]]
    remaining = spacing
    for a, b in zip(path, path[1:]):
        length = _distance(a, b)
        while length >= remaining and length > 1e-12:
            fraction = remaining / length
            a = tuple(a[j] + fraction * (b[j] - a[j]) for j in range(2))
            photos.append(a)
            length = _distance(a, b)
            remaining = spacing
        remaining -= length
    return photos


@lru_cache(maxsize=128)
def _camera_axes(heading, tilt):
    """Heading clockwise from north and tilt from nadir, in degrees."""
    yaw, pitch = math.radians(heading), math.radians(tilt)
    sine, cosine = math.sin(yaw), math.cos(yaw)
    sp, cp = math.sin(pitch), math.cos(pitch)
    return ((cosine,-sine,0.), (sine*cp,cosine*cp,sp), (sine*sp,cosine*sp,-cp))


def _projection(point, pose, default_heading):
    axes = _camera_axes(*(pose[3:] if len(pose)==5 else (default_heading,0.)))
    delta = tuple(point[i]-pose[i] for i in range(3))
    return tuple(sum(a*b for a,b in zip(delta,axis)) for axis in axes),axes


def _analyze(points, cameras, camera, terrain_at, ray_step, requirements=None,
             occlusion_tolerance=.05, include_geometry=False, cell_geometry=False):
    width_per_height = camera['sensor_width_mm'] / camera['focal_length_mm']
    height_per_height = camera['sensor_height_mm'] / camera['focal_length_mm']
    radians = math.radians(camera['heading_deg'])
    cosine, sine = math.cos(radians), math.sin(radians)
    # Spatial bins avoid testing every camera against every terrain sample.
    max_height = max((c[2] for c in cameras),default=0)-min(p[2] for p in points)
    half_width = max_height*width_per_height/2
    half_height = max_height*height_per_height/2
    radius_x = abs(cosine)*half_width+abs(sine)*half_height
    radius_y = abs(sine)*half_width+abs(cosine)*half_height
    if any(len(pose)==5 for pose in cameras):
        tilt = max((pose[4] if len(pose)==5 else 0.) for pose in cameras)
        cone = math.radians(tilt)+math.atan(math.hypot(width_per_height,height_per_height)/2)
        # Use a conservative radial footprint for tilted poses. For a
        # horizon-crossing cone, include the full horizontal survey extent.
        if cone < math.pi/2-.001:
            radius_x = radius_y = max_height*math.tan(cone)
        else:
            radius_x,radius_y = (max(max(p[i] for p in points)-min(c[i] for c in cameras),
                                     max(c[i] for c in cameras)-min(p[i] for p in points))
                                 for i in (0,1))
    cell = max(radius_x,radius_y,1.0)
    bins = {}
    for position in cameras:
        if terrain_at is not None:
            surface=terrain_at(position[0],position[1])
            if surface is None or not math.isfinite(surface) or position[2]<=surface+occlusion_tolerance:
                continue
        key = (math.floor(position[0]/cell),math.floor(position[1]/cell))
        bins.setdefault(key,[]).append(position)
    records = []
    for point in points:
        target_status = None
        if terrain_at is not None:
            surface=terrain_at(point[0],point[1])
            # A height field models cover as opaque above the ground target.
            # Such a target contributes no camera observation rows to A.
            if surface is None or not math.isfinite(surface):
                target_status = 'surface_no_data'
            elif surface > point[2]+occlusion_tolerance:
                target_status = 'ground_under_surface'
            if target_status and not cell_geometry:
                records.append({'gdop':math.inf,'views':0,'view_spread_deg':0.0})
                if requirements is not None:
                    return None
                continue
        nearby = []
        for x in range(math.floor((point[0]-radius_x)/cell),math.floor((point[0]+radius_x)/cell)+1):
            for y in range(math.floor((point[1]-radius_y)/cell),math.floor((point[1]+radius_y)/cell)+1):
                nearby.extend(bins.get((x,y),()))
        visible = []
        occluded = 0
        for position in nearby:
            height = position[2] - point[2]
            dx, dy = point[0] - position[0], point[1] - position[1]
            across, along = dx*cosine - dy*sine, dx*sine + dy*cosine
            depth = height
            if len(position)==5:
                (across,along,depth),_ = _projection(point,position,camera['heading_deg'])
            if depth <= 0 or abs(across) > depth*width_per_height/2 + 1e-8 or abs(along) > depth*height_per_height/2 + 1e-8:
                continue
            if target_status:
                occluded += 1
                continue
            if terrain_at is not None and cell_geometry and hasattr(terrain_at, 'ray_blocked'):
                if terrain_at.ray_blocked(point,position[:3],occlusion_tolerance):
                    occluded += 1
                    continue
            elif terrain_at is not None:
                steps = max(2, math.ceil(_distance(point, position) / ray_step))
                blocked = False
                for k in range(1, steps):
                    t = k / steps
                    z = terrain_at(point[0] + t*(position[0]-point[0]), point[1] + t*(position[1]-point[1]))
                    if z is None or not math.isfinite(z) or z > point[2] + t*height + occlusion_tolerance:
                        blocked = True
                        break
                if blocked:
                    occluded += 1
                    continue
            visible.append(position)
        directions = []
        for position in visible:
            delta = [position[j] - point[j] for j in range(3)]
            norm = math.sqrt(sum(value*value for value in delta))
            directions.append([value/norm for value in delta])
        # A witnessed angle above the limit suffices during search. Recompute
        # the exact maximum spread once for the final accepted flight below.
        min_dot = 1.0
        threshold = math.cos(math.radians(requirements[1])) if requirements else -2.0
        for a,b in (() if cell_geometry else combinations(directions,2)):
            min_dot = min(min_dot,a[0]*b[0]+a[1]*b[1]+a[2]*b[2])
            if min_dot <= threshold:
                break
        records.append({'gdop': gdop(point, visible), 'views': len(visible),
                        'view_spread_deg': math.degrees(math.acos(max(-1, min(1, min_dot))))})
        if cell_geometry:
            records[-1].update(cameras=visible, occluded=occluded, target_status=target_status)
        if include_geometry:
            records[-1]['cameras'] = visible
            records[-1]['matrix'] = [[sum(u[i]*u[j] for u in directions) for j in range(3)] for i in range(3)]
        if requirements is not None:
            views, spread, limit = requirements
            record = records[-1]
            if record['views']<views or record['view_spread_deg']<spread or record['gdop']>limit:
                return None
    return records


def _select_gcps(points, analysis, count, spacing, exclusions, allowed=None):
    ranked = sorted(range(len(points)), key=lambda i: (analysis[i]['gdop'], i))
    chosen = []
    for i in ranked:
        if (allowed is not None and not allowed[i]) or not math.isfinite(analysis[i]['gdop']):
            continue
        if any(_distance(points[i], (e['x'], e['y'])) < e['radius'] for e in exclusions):
            continue
        if all(_distance(points[i], points[j]) + 1e-9 >= spacing for j in chosen):
            chosen.append(i)
        if len(chosen) == count:
            return chosen
    return []


def _spread_order(count):
    """Visit the middle, quarters, eighths, etc. before adjacent positions."""
    pending=[(0,count-1)]
    order=[]
    for low,high in pending:
        if low>high:
            continue
        middle=(low+high)//2
        order.append(middle)
        pending.extend(((low,middle-1),(middle+1,high)))
    return order


def _survey_sweeps(points, gap, valid, segment, adaptive):
    """Use sampled XY positions as a graph. Keep all demand points in scoring."""
    usable = {p[:2]:p[2] for p in points if valid(p[:2])}
    if len(usable)<2:
        return []
    # Spatial buckets also work for nonrectangular and irregular samples.
    xs,ys = zip(*usable)
    step = max(gap/8, math.sqrt((max(xs)-min(xs))*(max(ys)-min(ys))/len(xs))*1.6)
    buckets = {}
    for p in usable:
        buckets.setdefault((math.floor(p[0]/step),math.floor(p[1]/step)),[]).append(p)

    @lru_cache(None)
    def adjacent(p):
        i,j = math.floor(p[0]/step),math.floor(p[1]/step)
        nearest = {}
        for x in range(i-1,i+2):
            for y in range(j-1,j+2):
                for q in buckets.get((x,y),()):
                    if q==p:
                        continue
                    sector = round(math.atan2(q[1]-p[1],q[0]-p[0])*4/math.pi)%8
                    nearest[sector] = min(nearest.get(sector,(math.inf,None)),(_distance(p,q),q))
        return [q for _,q in nearest.values() if segment(p,q)]

    unseen = set(usable)
    largest = []
    for root in usable:
        if root not in unseen:
            continue
        component = [root]
        unseen.remove(root)
        for p in component:
            for q in adjacent(p):
                if q in unseen:
                    unseen.remove(q)
                    component.append(q)
        if len(component)>len(largest):
            largest = component
    if len(largest)<2:
        return []

    def link(a,b):
        if segment(a,b):
            return [b]
        queue = [(_distance(a,b),0,a)]
        parent,cost = {a:None},{a:0}
        while queue:
            _,distance,p = heapq.heappop(queue)
            if distance>cost[p]:
                continue
            if p==b:
                chain = []
                while p!=a:
                    chain.append(p)
                    p = parent[p]
                result = []
                while chain:
                    k = next(k for k,q in enumerate(chain) if segment(p,q))
                    p = chain[k]
                    result.append(p)
                    del chain[k:]
                return result
            for q in adjacent(p):
                trial = distance+_distance(p,q)
                if trial<cost.get(q,math.inf):
                    cost[q],parent[q] = trial,p
                    heapq.heappush(queue,(trial+_distance(q,b),trial,q))
        return []

    # Major axis of the survey, plus its perpendicular and world axes.
    mx,my = (sum(p[k] for p in points)/len(points) for k in (0,1))
    centered = [(x-mx,y-my) for x,y,z in points]
    angle = .5*math.atan2(2*sum(x*y for x,y in centered),sum(x*x-y*y for x,y in centered))
    def oriented(heading,variable=False):
        c,s = math.cos(heading),math.sin(heading)
        rows = sorted((y*c-x*s,x*c+y*s,(x,y)) for x,y in largest)
        def sweep(variable):
            nodes = []
            i = 0
            reverse = False
            while i<len(rows):
                distance = gap
                if variable:
                    distance *= (adaptive[0]-usable[rows[i][2]])/(adaptive[0]-adaptive[1])
                j = i+1
                while j<len(rows) and rows[j][0]<rows[i][0]+distance:
                    j+=1
                group = rows[i:j]
                ends = [f(group,key=lambda r:r[1])[2] for f in (min,max)]
                for q in ends[::-1] if reverse else ends:
                    if not nodes:
                        nodes.append(q)
                    elif nodes[-1]!=q:
                        path = link(nodes[-1],q)
                        if not path:
                            return []
                        nodes.extend(path)
                reverse = not reverse
                i = j
            return nodes
        return sweep(variable)

    delta = .06
    routes = [oriented(h) for h in (angle,angle+math.pi/2,math.pi/2,0,angle-delta,angle+delta)]
    variable = oriented(angle,True)
    # Fit one local quadratic to connected strip lengths, then check the
    # interpolated heading with the same flight constraints as every seed.
    if routes[0] and routes[4] and routes[5]:
        left,center,right = (sum(map(_distance,r,r[1:])) for r in (routes[4],routes[0],routes[5]))
        curvature = left+right-2*center
        if curvature > 1e-8:
            offset = delta*(left-right)/(2*curvature)
            if 1e-5 < abs(offset) < delta:
                routes.append(oriented(angle+offset))
    cross = []
    if routes[0] and routes[1]:
        last = routes[0][-1]
        for line in sorted((routes[1],routes[1][::-1]),key=lambda v:_distance(last,v[0])):
            bridge = link(last,line[0])
            if bridge:
                cross = routes[0]+bridge+line[1:]
                break
    return routes[:4]+[variable,cross]+routes[4:]


def optimize(points, *, width, height, ground=None, altitudes=(35.0,),
             gcp_count=(3, 12), max_gcp_distance=None, min_gcp_spacing=16.0,
             camera=None, forward_overlap=.8, side_overlap=.8,
             max_gsd=.01, min_clearance=15.0, min_views=4,
             min_view_spread=10.0, max_gdop=10.0, max_photos=3000,
             max_speed=5.0, min_speed=.3, exposure_s=.001, blur_pixels=.5,
             boundary=None, flight_boundary=None, terrain_at=None,
             exclusions=(), start=None, end=None, turn_radius=5.0,
             path_step=2.0, improvement_passes=2, objective="distance",
             max_route_evaluations=None, on_progress=None,
             gcp_allowed=None, surface_at=None, use_sample_bounds=False,
             comparison=None, quality_distance_factor=1.6,
             oblique_pass=False, oblique_tilt=25., oblique_distance_factor=1.6, _joint=None):
    """Return {'plan': dict or None, 'points': list, 'diagnostics': dict}.

    All coordinates and distances are local metres. Camera defaults model the
    Mini 4 Pro 48 MP ideal footprint (82.1 degree diagonal FOV, 4:3 image,
    8064 pixels wide, 5 second minimum photo interval). Override camera with
    sensor_width_mm, sensor_height_mm, focal_length_mm, image_width_px,
    interval_s and heading_deg. Yaw stays fixed independent of travel direction.

    gcp_count is a fixed integer or inclusive (minimum, maximum) range.
    The default objective is total route distance including supplied start/end.
    Set objective="gcp_count" to prioritize fewest accepted GCPs, then distance.
    Set objective="observability" to screen grid and crosshatch alternatives
    by surface-aware camera geometry, subject to quality_distance_factor times
    the shortest accepted route distance. At most four supplemental flight
    trials per altitude are run beyond the ordinary route-search budget.
    max_gcp_distance defaults to survey diagonal / 3. Boundary clips the imaging
    area. flight_boundary is a separate simple polygon that confines aircraft.
    No-fly holes are unsupported. terrain_at(x,y) returns elevation or None for
    unknown terrain. Without it clearance uses the highest supplied elevation.

    gcp_allowed(point) is a hard placement filter. surface_at(x,y) optionally
    checks GCP observation rays against a canopy/building surface model.
    Surface checks allow 0.5 m for DSM/DTM ground-model disagreement.

    Set use_sample_bounds=True to seed routes within the bounding extent of
    supplied terrain samples. Otherwise width and height define the seed extent.
    Refinement is distributed across feasible candidates and across each route.
    Routes compare coverage grids against midpoint-based tours, reorder using
    nearest-neighbour and 2-opt, and remove waypoints only after full revalidation.
    max_route_evaluations optionally bounds refinement work per altitude.
    on_progress accepts a callback receiving evaluated-route and altitude data.
    Rounded quadratic turns are sampled and checked. turn_radius controls corner
    trimming distance, not a certified aircraft minimum turn radius.
    start/end, if supplied, are [x,y] transit endpoints at the survey elevation.
    Set comparison={} to attach the six-method comparison to the accepted
    flight, or pass compare_gcps keyword settings in that mapping. Existing
    flight/GCP output fields retain their route-search meaning. Enable
    oblique_pass to test inward-looking strips, scored on fixed-control
    uncertainty reduction per additional flight second.
    The result has no launch, landing, battery or wind model.
    """
    if objective not in ('distance', 'gcp_count', 'time', 'height', 'observability'):
        raise ValueError('Unknown flight objective')
    if not math.isfinite(quality_distance_factor) or quality_distance_factor < 1:
        raise ValueError('quality_distance_factor must be at least one')
    if not math.isfinite(oblique_tilt) or not 0<oblique_tilt<=45:
        raise ValueError('Oblique tilt must be greater than zero and at most 45 degrees')
    if not math.isfinite(oblique_distance_factor) or oblique_distance_factor<1:
        raise ValueError('Oblique distance factor must be at least one')
    oblique_report = None
    joint = _joint is not None
    flights = dict.fromkeys(('lawnmower','sweep','terrain','cross','information','hybrid'))
    quality_search = not joint and objective == 'observability'
    quality_candidates = []
    quality_report = None
    def rank(plan):
        primary = {'distance':plan['distance_m'], 'gcp_count':plan['gcp_count'],
                   'time':plan['time_s'], 'height':plan['altitude_m'],
                   'observability':plan['distance_m']}[objective]
        return (primary, plan['distance_m'], plan['gcp_count'])
    points = [tuple(float(v) for v in p) for p in points]
    if not points or any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in points):
        raise ValueError('points must contain finite [x, y, elevation] triples')
    positive = (width, height, max_gsd, min_clearance, max_speed, min_speed,
                exposure_s, blur_pixels, path_step, max_gdop)
    if any(not math.isfinite(v) or v <= 0 for v in positive) or min_speed > max_speed:
        raise ValueError('Dimensions and limits must be finite and positive')
    if not 0 < forward_overlap < 1 or not 0 < side_overlap < 1:
        raise ValueError('Overlaps must be fractions between 0 and 1')
    if not math.isfinite(min_gcp_spacing) or min_gcp_spacing < 0 or not math.isfinite(turn_radius) or turn_radius < 0:
        raise ValueError('Spacing and corner trimming must be finite and nonnegative')
    if not isinstance(min_views, int) or min_views < 3 or not isinstance(max_photos, int) or max_photos < min_views:
        raise ValueError('Provide valid image count limits')
    if not math.isfinite(min_view_spread) or not 0 <= min_view_spread <= 180:
        raise ValueError('View spread must be between 0 and 180 degrees')
    if max_route_evaluations is not None and (not isinstance(max_route_evaluations,int) or max_route_evaluations<1):
        raise ValueError('max_route_evaluations must be a positive integer or None')
    if not isinstance(improvement_passes, int) or improvement_passes < 0:
        raise ValueError('improvement_passes must be a nonnegative integer')
    def polygon(value):
        if value is None:
            return None
        vertices = [tuple(float(v) for v in p) for p in value]
        if len(vertices) < 3 or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in vertices):
            raise ValueError('Provide a simple polygon with finite [x,y] vertices')
        area = sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(vertices,vertices[1:]+vertices[:1]))
        if abs(area) < 1e-8:
            raise ValueError('Polygon must have nonzero area')
        def orient(a, b, c):
            return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        edges = list(zip(vertices, vertices[1:]+vertices[:1]))
        if any(_distance(a,b)<1e-9 for a,b in edges):
            raise ValueError('Polygon has duplicate adjacent vertices')
        for i,(a,b) in enumerate(edges):
            for j,(c,d) in enumerate(edges[i+1:],i+1):
                if j == i+1 or (i == 0 and j == len(edges)-1):
                    continue
                overlaps = (max(min(a[0],b[0]),min(c[0],d[0])) <= min(max(a[0],b[0]),max(c[0],d[0])) and
                            max(min(a[1],b[1]),min(c[1],d[1])) <= min(max(a[1],b[1]),max(c[1],d[1])))
                if overlaps and orient(a,b,c)*orient(a,b,d)<=0 and orient(c,d,a)*orient(c,d,b)<=0:
                    raise ValueError('Polygon must not intersect itself')
        return vertices
    boundary, flight_boundary = polygon(boundary), polygon(flight_boundary)
    if any(not (0 <= p[0] <= width and 0 <= p[1] <= height) for p in points):
        raise ValueError('Terrain samples must lie within the site dimensions')
    terrain_points = points
    points = [p for p in points if _inside(p, boundary)]
    if not points:
        raise ValueError('No terrain samples inside the imaging boundary')
    survey_bounds=(min(p[0] for p in points),min(p[1] for p in points),
                   max(p[0] for p in points),max(p[1] for p in points)) if use_sample_bounds else (0,0,width,height)
    placement_allowed=[bool(gcp_allowed(p)) if gcp_allowed else True for p in points]
    for endpoint in (start, end):
        if endpoint is not None and (len(endpoint) != 2 or not all(math.isfinite(v) for v in endpoint) or not _inside(endpoint, flight_boundary)):
            raise ValueError('Start and end must be finite [x,y] locations inside the flight boundary')
    for exclusion in exclusions:
        if not all(math.isfinite(exclusion[k]) for k in ('x','y','radius')) or exclusion['radius'] < 0:
            raise ValueError('Invalid GCP exclusion')
    placement_allowed=[allowed and not any(_distance(p,(e['x'],e['y']))<e['radius'] for e in exclusions) for p,allowed in zip(points,placement_allowed)]
    count_range = (gcp_count, gcp_count) if isinstance(gcp_count, int) else tuple(gcp_count)
    if len(count_range) != 2 or any(not isinstance(n, int) or isinstance(n, bool) for n in count_range) or not 1 <= count_range[0] <= count_range[1]:
        raise ValueError('gcp_count must be a positive integer or inclusive range')
    count_min, count_max = count_range
    max_gcp_distance = math.hypot(width, height)/3 if max_gcp_distance is None else max_gcp_distance
    if not math.isfinite(max_gcp_distance) or max_gcp_distance <= 0:
        raise ValueError('max_gcp_distance must be finite and positive')
    altitudes = tuple(altitudes)
    if not altitudes or any(not math.isfinite(v) or v <= 0 for v in altitudes):
        raise ValueError('Supply positive flight altitudes')
    ground = min(p[2] for p in points) if ground is None else ground
    if not math.isfinite(ground):
        raise ValueError('ground must be finite')
    cam = dict(sensor_width_mm=4.0, sensor_height_mm=3.0,
               focal_length_mm=2.5/math.tan(math.radians(82.1/2)),
               image_width_px=8064, interval_s=5.0, heading_deg=0.0)
    cam.update(camera or {})
    if any(not math.isfinite(v) for v in cam.values()) or any(cam[k] <= 0 for k in cam if k != 'heading_deg'):
        raise ValueError('Camera parameters must be finite and positive')
    failures = Counter()
    evaluated = 0
    best = None
    seed_distances = []
    midpoint_trials = 0
    refinement_checks = []

    def segment_valid(a, b):
        # Include all boundary crossing parameters, not just regular samples.
        cuts = [0.0, 1.0]
        if flight_boundary is not None:
            dx, dy = b[0]-a[0], b[1]-a[1]
            for c, d in zip(flight_boundary, flight_boundary[1:]+flight_boundary[:1]):
                ex, ey = d[0]-c[0], d[1]-c[1]
                determinant = dx*ey-dy*ex
                if abs(determinant) > 1e-12:
                    t = ((c[0]-a[0])*ey-(c[1]-a[1])*ex)/determinant
                    u = ((c[0]-a[0])*dy-(c[1]-a[1])*dx)/determinant
                    if 0 <= t <= 1 and 0 <= u <= 1:
                        cuts.append(t)
        cuts.sort()
        return all(_inside((a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])), flight_boundary)
                   for t in cuts + [(x+y)/2 for x,y in zip(cuts,cuts[1:])])

    @lru_cache(maxsize=10000)
    def connection(a, b):
        if segment_valid(a, b):
            return (a, b)
        vertices = [a, b] + list(flight_boundary or [])
        heap, seen = [(0.0, 0, (0,))], set()
        while heap:
            distance, i, route = heapq.heappop(heap)
            if i in seen:
                continue
            if i == 1:
                return tuple(vertices[j] for j in route)
            seen.add(i)
            for j, point in enumerate(vertices):
                if j not in seen and segment_valid(vertices[i], point):
                    heapq.heappush(heap, (distance+_distance(vertices[i],point),j,route+(j,)))
        return ()

    def travel(a, b):
        path = connection(tuple(a), tuple(b))
        return sum(_distance(x,y) for x,y in zip(path,path[1:])) if path else math.inf

    def order_route(nodes):
        nodes = list(dict.fromkeys(nodes))
        if start is not None:
            nodes = [p for p in nodes if p != tuple(start)]
        if end is not None:
            nodes = [p for p in nodes if p != tuple(end)]
        routes = []
        for first in nodes[:3]:
            remaining = set(nodes)
            ordered = [tuple(start)] if start is not None else [first]
            remaining.discard(ordered[0])
            while remaining:
                point = min(remaining, key=lambda p: (travel(ordered[-1],p),p))
                remaining.remove(point)
                ordered.append(point)
            if end is not None:
                ordered.append(tuple(end))
            # Open-route 2-opt also considers free endpoint changes.
            for _ in range(8):
                changed = False
                for i in range(1 if start is not None else 0,len(ordered)-1):
                    for j in range(i+1,len(ordered)-(1 if end is not None else 0)):
                        old = (travel(ordered[i-1],ordered[i]) if i else 0) + (travel(ordered[j],ordered[j+1]) if j+1<len(ordered) else 0)
                        new = (travel(ordered[i-1],ordered[j]) if i else 0) + (travel(ordered[i],ordered[j+1]) if j+1<len(ordered) else 0)
                        if new < old-1e-8:
                            ordered[i:j+1] = reversed(ordered[i:j+1])
                            changed = True
                if not changed:
                    break
            routes.append(ordered)
        return min(routes,key=lambda r:sum(travel(a,b) for a,b in zip(r,r[1:]))) if routes else []

    for altitude in altitudes:
        if sum(placement_allowed)<count_min:
            failures['insufficient_open_ground']=1
            break
        altitude_evaluations = 0
        candidate_limit = None
        elevation = ground + altitude
        highest, lowest = max(p[2] for p in points), min(p[2] for p in points)
        if elevation-highest < min_clearance:
            failures['clearance'] += 1
            continue
        footprint_width = (elevation-highest)*cam['sensor_width_mm']/cam['focal_length_mm']
        footprint_height = (elevation-highest)*cam['sensor_height_mm']/cam['focal_length_mm']
        worst_gsd = (elevation-lowest)*cam['sensor_width_mm']/cam['focal_length_mm']/cam['image_width_px']
        if worst_gsd > max_gsd:
            failures['gsd'] += 1
            continue
        spacing = min(footprint_width*(1-side_overlap),footprint_height*(1-forward_overlap))
        speed = min(max_speed, spacing/cam['interval_s'],
                    blur_pixels*footprint_width/cam['image_width_px']/exposure_s)
        if speed < min_speed:
            failures['speed'] += 1
            continue

        @lru_cache(maxsize=32768)
        def clearance_issue(a,b):
            for label,model in (('surface',surface_at),('terrain',terrain_at)):
                if model is None:
                    continue
                if hasattr(model,'crossing_heights'):
                    heights = (model(*a),model(*b),*(v for _,_,v in
                        model.crossing_heights((*a,elevation),(*b,elevation))))
                else:
                    heights = (model(*q) for q in _densify([a,b],path_step))
                for h in heights:
                    if h is None or not math.isfinite(h):
                        return label+'_nodata'
                    if elevation-h < min_clearance:
                        return label+'_clearance'
            return None

        def evaluate(nodes, radius, *, supplemental=False):
            nonlocal evaluated, altitude_evaluations
            if not supplemental and (
                    (max_route_evaluations is not None and altitude_evaluations >= max_route_evaluations) or
                    (candidate_limit is not None and altitude_evaluations >= candidate_limit)):
                return None
            evaluated += 1
            altitude_evaluations += not supplemental
            if on_progress is not None:
                on_progress({'evaluated_routes':evaluated, 'altitude_m':altitude,
                             'best_distance_m':best['distance_m'] if best else None,
                             'stage':'trial', 'path':[(x,y,elevation) for x,y in nodes]})
            expanded = [nodes[0]] if nodes else []
            for a,b in zip(nodes,nodes[1:]):
                link = connection(tuple(a),tuple(b))
                if not link:
                    failures['flight_boundary'] += 1
                    return None
                expanded.extend(link[1:])
            if len(expanded) < 2:
                return None
            path = _round(expanded,radius,path_step)
            if any(not segment_valid(a,b) for a,b in zip(path,path[1:])):
                failures['rounded_boundary'] += 1
                return None
            if joint:
                for a,b in zip(path,path[1:]):
                    issue = clearance_issue(a,b)
                    if issue:
                        failures[issue] += 1
                        return None
            elif terrain_at is not None:
                for x,y in path:
                    z = terrain_at(x,y)
                    if z is None or not math.isfinite(z) or elevation-z < min_clearance:
                        failures['terrain_clearance'] += 1
                        return None
            photos = [(x,y,elevation) for x,y in _photos(path,spacing)]
            if len(photos)>max_photos:
                failures['photo_budget'] += 1
                return None
            analysis = _analyze(points,photos,cam,terrain_at,path_step,
                                (min_views,min_view_spread,max_gdop))
            if analysis is None:
                failures['coverage_or_gdop'] += 1
                return None
            gcp_analysis=analysis
            eligible=placement_allowed[:]
            if surface_at is not None and not joint:
                gcp_analysis=_analyze(points,photos,cam,surface_at,path_step,occlusion_tolerance=.5)
                eligible=[allowed and r['views']>=min_views and r['view_spread_deg']>=min_view_spread and r['gdop']<=max_gdop
                          for allowed,r in zip(placement_allowed,gcp_analysis)]
            for count in ([1] if joint else range(count_min,min(count_max,len(points))+1)):
                indices = _select_gcps(points,gcp_analysis,count,min_gcp_spacing,exclusions,eligible)
                if not indices:
                    continue
                distances = [min(_distance(p,points[i]) for i in indices) for p in points]
                if not joint and max(distances) > max_gcp_distance:
                    continue
                distance = sum(_distance(a,b) for a,b in zip(path,path[1:]))
                if on_progress is not None and not joint:
                    target = points[indices[0]]
                    geometry = _analyze([target],photos,cam,surface_at or terrain_at,path_step,
                                        occlusion_tolerance=.5 if surface_at else .05,
                                        include_geometry=True)[0]
                    on_progress({'evaluated_routes':evaluated, 'altitude_m':altitude,
                                 'stage':'feasible', 'path':[(x,y,elevation) for x,y in path],
                                 'gcps':[points[i] for i in indices],
                                 'candidates':[{'point':p,'gdop':r['gdop'] if math.isfinite(r['gdop']) else None,
                                                'eligible':ok} for p,r,ok in zip(points,gcp_analysis,eligible)],
                                 'target':target, 'cameras':geometry.get('cameras',[]),
                                 'matrix':geometry.get('matrix'), 'gdop':geometry['gdop'] if math.isfinite(geometry['gdop']) else None,
                                 'distance_m':distance})
                return dict(path=[(x,y,elevation) for x,y in path],cams=photos,
                            gcps=[points[i] for i in indices],gcp_indices=indices,
                            gcp_count=count,mean_gdop=sum(gcp_analysis[i]['gdop'] for i in indices)/count,
                            gcp_values=[gcp_analysis[i]['gdop'] for i in indices],
                            gcp_view_counts=[gcp_analysis[i]['views'] for i in indices],
                            placement_allowed=placement_allowed,
                            gdop_heatmap=[r['gdop'] if math.isfinite(r['gdop']) else None for r in gcp_analysis],
                            gdop_view_counts=[r['views'] for r in gcp_analysis],
                            max_gcp_distance=max(distances),analysis=analysis,
                            distance_m=distance,time_s=distance/speed,speed_m_s=speed,
                            altitude_m=altitude,elevation_m=elevation,
                            photo_interval_s=spacing/speed,capture_spacing_m=spacing,
                            gsd_m=worst_gsd,clearance_m=elevation-highest,
                            camera_heading_deg=cam['heading_deg'],
                            rounded_turns=radius>0,waypoints=list(nodes))
            failures['gcp_constraints'] += 1
            return None

        grids = []
        # Conservative world-aligned grids also support fixed rotated camera yaw.
        gap_x = footprint_width*(1-side_overlap)
        gap_y = footprint_height*(1-forward_overlap)
        yaw = math.radians(cam['heading_deg'])
        if abs(math.cos(yaw))<1e-8:
            gap_x,gap_y = gap_y,gap_x
        elif abs(math.sin(yaw))>1e-8:
            gap_x = gap_y = min(gap_x,gap_y)/math.sqrt(2)
        west,south,east,north=survey_bounds
        survey_width,survey_height=east-west,north-south
        nx, ny = max(1,math.ceil(survey_width/gap_x)),max(1,math.ceil(survey_height/gap_y))
        if min(nx,ny)*2>max_photos:
            failures['seed_budget'] += 1
            continue
        for swap in (False,True):
            across,along = (ny,nx) if swap else (nx,ny)
            nodes = []
            for i in range(across+1):
                for j in ((0,along) if i%2==0 else (along,0)):
                    point = (west+j*survey_width/nx,south+i*survey_height/ny) if swap else (west+i*survey_width/nx,south+j*survey_height/ny)
                    if _inside(point,flight_boundary):
                        nodes.append(point)
            if start is not None:
                nodes.insert(0,tuple(start))
            if end is not None:
                nodes.append(tuple(end))
            grids.append(nodes)
        if joint:
            # A seed only needs camera feasibility. GCP feasibility is evaluated
            # independently for every method, never gated by greedy placement.
            cache = {}
            def check(nodes, radius=0):
                key = (tuple(nodes), radius)
                if key not in cache:
                    cache[key] = evaluate(nodes, radius)
                return cache[key]

            def keep(name, trial):
                if trial and (not flights[name] or rank(trial) < rank(flights[name])):
                    flights[name] = trial

            def wrap(lines):
                return ([tuple(start)] if start is not None else []) + lines + (
                    [tuple(end)] if end is not None else [])

            lines = [g[int(start is not None):len(g)-int(end is not None)] for g in grids]
            seeds = [check(g) for g in grids]
            keep('lawnmower', seeds[0])
            for seed in seeds:
                if seed:
                    seed_distances.append(seed['distance_m'])
                    keep('sweep',seed)
            # Vary line spacing using the highest terrain in each local swath.
            adaptive = []
            x = west
            while True:
                ends = [(x,y) for y in (south,north) if _inside((x,y),flight_boundary)]
                adaptive.extend(ends[::-1] if len(adaptive)%4 else ends)
                if x >= east:
                    break
                reach = gap_x*(elevation-lowest)/(elevation-highest)
                peak = max((p[2] for p in points if abs(p[0]-x)<=reach), default=highest)
                x = min(east,x+gap_x*(elevation-peak)/(elevation-highest))
            keep('terrain',check(wrap(adaptive),turn_radius))
            if all(lines):
                for primary,secondary in (lines,lines[::-1]):
                    extra = min((secondary,secondary[::-1]),key=lambda a:travel(primary[-1],a[0]))
                    keep('cross',check(wrap(primary+extra),turn_radius))
            for line in lines:
                keep('sweep',check(wrap(line),turn_radius))
                keep('sweep',check(wrap(line[::-1]),turn_radius))
            if (surface_at or terrain_at or boundary or flight_boundary or
                    len(points)<len({p[0] for p in points})*len({p[1] for p in points})):

                @lru_cache(maxsize=32768)
                def supported(a,b):
                    return segment_valid(a,b) and not clearance_issue(a,b)
                sweeps = _survey_sweeps(points,spacing,
                    lambda a:_inside(a,flight_boundary) and not clearance_issue(a,a),
                    supported,(elevation,highest))
                if sweeps:
                    for k,line in enumerate(sweeps[:5]):
                        if len(line)<2:
                            continue
                        options = [check(wrap(line)),check(wrap(line[::-1]))]
                        if turn_radius:
                            options.append(check(wrap(line),turn_radius))
                        for trial in options:
                            if trial:
                                keep('terrain' if k==4 else 'sweep',trial)
                                if k==2:
                                    keep('lawnmower',trial)
                                seeds.append(trial)
                                lines.append(trial['waypoints'][int(start is not None):len(trial['waypoints'])-int(end is not None)])
                                seed_distances.append(trial['distance_m'])
                    for variant in sweeps[6:]:
                        if len(variant)>1:
                            keep('sweep',check(wrap(variant),turn_radius))
                    if sweeps[5]:
                        keep('cross',check(wrap(sweeps[5])))
                        if not any(seeds):
                            # A second pass changes the phase of capture positions.
                            repeated = sweeps[5]+sweeps[5][-2::-1]
                            keep('cross',check(wrap(repeated)))
            valid = [r for r in seeds if r]
            if not valid:
                continue
            base = min(valid,key=rank)
            # Target the weakest GDOP samples with a perpendicular strip.
            # Score the actual reduction in mean squared GDOP per added second.
            def loss(route):
                return sum(a['gdop']**2 for a in route['analysis'])/len(points)
            weak = sorted(range(len(points)),key=lambda i:-base['analysis'][i]['gdop'])
            primary = lines[seeds.index(base)]
            axis = int(base is seeds[0])
            chosen = set()
            info = base
            gain = 0.
            for i in weak:
                level = points[i][axis]
                if any(abs(level-v)<spacing for v in chosen):
                    continue
                chosen.add(level)
                strip = ([(west,level),(east,level)] if axis else [(level,south),(level,north)])
                if all(_inside(v,flight_boundary) for v in strip):
                    strip.sort(key=lambda v:travel(primary[-1],v))
                    trial = check(wrap(primary+strip),turn_radius)
                    if trial:
                        delta = (loss(base)-loss(trial))/max(.01,trial['time_s']-base['time_s'])
                        if delta>gain:
                            gain,info = delta,trial
                if len(chosen)>=4:
                    break
            if flights['information'] is None or loss(info)<loss(flights['information']):
                flights['information'] = info
            # Prune waypoint detours while preserving camera checks and
            # the worst GDOP of the information-enhanced seed.
            hybrid = info
            ceiling = max(a['gdop'] for a in info['analysis'])
            for _ in range(improvement_passes):
                nodes = hybrid['waypoints']
                choices = sorted(range(1,len(nodes)-1),key=lambda k:
                    travel(nodes[k-1],nodes[k+1])-travel(nodes[k-1],nodes[k])-travel(nodes[k],nodes[k+1]))
                for k in choices:
                    if max_route_evaluations and altitude_evaluations>=max_route_evaluations:
                        break
                    if not segment_valid(nodes[k-1],nodes[k+1]) or clearance_issue(nodes[k-1],nodes[k+1]):
                        continue
                    trial = check(nodes[:k]+nodes[k+1:],turn_radius)
                    if trial and rank(trial)<rank(hybrid) and max(a['gdop'] for a in trial['analysis'])<=ceiling:
                        hybrid = trial
                        break
                else:
                    break
            keep('hybrid',hybrid)
            continue
        candidates = []
        for nodes in grids:
            seed = evaluate(nodes,0)
            if seed is not None:
                candidates.append((nodes,seed,[]))
                seed_distances.append(seed['distance_m'])
                midpoint_nodes = list(dict.fromkeys(tuple((a[k]+b[k])/2 for k in range(2))
                    for a,b in combinations(seed['gcps'],2)))
                midpoint_nodes = [p for p in midpoint_nodes if _inside(p,flight_boundary)]
                # Try just midpoints first, then supplement with coverage waypoints.
                for targets in (midpoint_nodes,midpoint_nodes+nodes):
                    midpoint_trials += 1
                    tour = order_route(targets)
                    if len(tour)>=2:
                        trial = evaluate(tour,0)
                        if trial is not None:
                            candidates.append((tour,trial,midpoint_nodes))
        candidates.sort(key=lambda candidate:rank(candidate[1]))
        for candidate_index,(nodes,seed,midpoint_nodes) in enumerate(candidates):
            # Reserve work for every feasible alternative instead of letting the
            # first grid consume the entire altitude's refinement budget.
            if max_route_evaluations is not None:
                remaining=max_route_evaluations-altitude_evaluations
                share=max(0,remaining//(len(candidates)-candidate_index))
                candidate_limit=altitude_evaluations+share
            candidate_start=altitude_evaluations
            current = seed
            for radius in dict.fromkeys((turn_radius,0)):
                trial = evaluate(nodes,radius)
                if trial and rank(trial) < rank(current):
                    current = trial
            # Full geometry and coverage revalidation on every accepted deletion.
            for _ in range(improvement_passes):
                improved = False
                free=list(range(1 if start is not None else 0,
                                len(nodes)-(1 if end is not None else 0)))
                spread={free[i]:position for position,i in enumerate(_spread_order(len(free)))}
                def removal_gain(i):
                    before=travel(nodes[i-1],nodes[i]) if i else 0
                    after=travel(nodes[i],nodes[i+1]) if i+1<len(nodes) else 0
                    shortcut=travel(nodes[i-1],nodes[i+1]) if i and i+1<len(nodes) else 0
                    return before+after-shortcut
                targets=[nodes[i] for i in sorted(free,key=lambda i:(-round(removal_gain(i),6),spread[i]))]
                for target in targets:
                    if ((max_route_evaluations is not None and altitude_evaluations>=max_route_evaluations) or
                            (candidate_limit is not None and altitude_evaluations>=candidate_limit)):
                        break
                    i=nodes.index(target)
                    if (i==0 and start is not None) or (i==len(nodes)-1 and end is not None) or len(nodes)<=2:
                        continue
                    reduced=nodes[:i]+nodes[i+1:]
                    trials=[evaluate(reduced,r) for r in dict.fromkeys((turn_radius,0))]
                    valid=[r for r in trials if r is not None]
                    trial=min(valid,key=rank) if valid else None
                    if trial and rank(trial)<rank(current) and trial['distance_m']<current['distance_m']-1e-8:
                        nodes,current,improved=reduced,trial,True
                if not improved:
                    break
            # Try moving a nearby free waypoint onto a midpoint of the GCPs
            # selected for this route. Every move must improve the objective
            # and pass the same final-flight geometry checks.
            current_midpoints = list(dict.fromkeys(tuple((a[k]+b[k])/2 for k in range(2))
                for a,b in combinations(current['gcps'],2)))
            free_indices = range(1 if start is not None else 0,
                                 len(nodes)-(1 if end is not None else 0))
            for midpoint in current_midpoints:
                if not _inside(midpoint,flight_boundary) or not free_indices:
                    continue
                nearest = min(free_indices,key=lambda i:_distance(nodes[i],midpoint))
                moved = nodes[:]
                moved[nearest] = midpoint
                for radius in dict.fromkeys((turn_radius,0)):
                    trial = evaluate(moved,radius)
                    if trial and rank(trial) < rank(current):
                        nodes,current = moved,trial
            midpoint_nodes = list(dict.fromkeys(midpoint_nodes+current_midpoints))
            refinement_checks.append({'altitude_m':altitude,'candidate':candidate_index,
                                      'checks':altitude_evaluations-candidate_start})
            current['midpoints_considered'] = midpoint_nodes
            # Report passage relative to the returned GCP set, since ranking can
            # change after camera locations change during route refinement.
            final_midpoints = list(dict.fromkeys(tuple((a[k]+b[k])/2 for k in range(2))
                for a,b in combinations(current['gcps'],2)))
            current['gcp_pair_midpoints'] = final_midpoints
            current['midpoint_passage'] = [
                {'point':point, 'nearest_path_sample_m':min(_distance(point,p) for p in current['path'])}
                for point in final_midpoints]

            current['midpoints_retained_as_waypoints'] = [p for p in midpoint_nodes if p in current['waypoints']]
            if best is None or rank(current) < rank(best):
                best = current
        if quality_search:
            quality_candidates.extend(('single_grid',plan) for _,plan,midpoints in candidates if not midpoints)
            # Supplement the primary grid with a complete or sparse set of
            # perpendicular strips. Preserve transit endpoints and use the
            # existing flight and capture checks for every resulting route.
            first,second = (grid[int(start is not None):len(grid)-int(end is not None)] for grid in grids)
            if first and second:
                cross = [p for i,p in enumerate(second) if (i//2)%2==0]
                for name,primary,supplement in (('crosshatch',first,second),
                                                 ('crosshatch',second,first),
                                                 ('sparse_crosshatch',first,cross),
                                                 ('sparse_crosshatch',second,
                                                  [p for i,p in enumerate(first) if (i//2)%2==0])):
                    supplement = min((supplement,supplement[::-1]),
                                     key=lambda line:travel(primary[-1],line[0]))
                    nodes = ([tuple(start)] if start is not None else []) + primary + supplement + ([tuple(end)] if end is not None else [])
                    alternative = evaluate(nodes,turn_radius,supplemental=True)
                    if alternative is not None:
                        quality_candidates.append((name,alternative))
    if joint:
        settings = dict(comparison or {})
        terrain = settings.pop('terrain_at',None) or terrain_at or _sample_surface(terrain_points)
        settings['max_distance'] = min(settings.get('max_distance') or max_gcp_distance,max_gcp_distance)
        settings['spacing'] = max(settings.get('spacing',0),min_gcp_spacing)
        settings['min_views'] = max(settings.get('min_views',6),min_views)
        settings.setdefault('ray_step',path_step)
        settings['oblique_max_gsd'] = max_gsd
        if _joint['area'] is None:
            steps = getattr(terrain,'sample_steps_m',None)
            _joint['area'] = math.prod(steps) if steps else width*height/len(terrain_points)
        def polish(route, anchored=False):
            nonlocal elevation
            elevation = route['elevation_m']
            clearance_issue.cache_clear()
            if anchored:
                return _capture_shortcuts(route,
                    lambda a,b:segment_valid(a,b) and not clearance_issue(a,b),
                    path_step,cam['interval_s'],turn_radius)
            return _polish_trials(route,
                lambda a,b:segment_valid(a,b) and not clearance_issue(a,b),
                turn_radius,path_step,lambda cams:_analyze(points,cams,cam,terrain_at,
                    path_step,(min_views,min_view_spread,max_gdop)))

        def supplement(route):
            if not oblique_pass:
                return route,None
            ids = _select_gcps(points,route['analysis'],count_min,min_gcp_spacing,
                               exclusions,placement_allowed)
            route = dict(route,gcp_indices=ids or route['gcp_indices'])
            return _supplement_oblique(route,points,cam,terrain,surface_at,path_step,survey_bounds,
                segment_valid,min_clearance,max_photos,max_gsd,oblique_tilt,oblique_distance_factor,settings,
                strict_surface=True)
        def progress(name,count):
            if on_progress:
                on_progress(dict(stage='counts',flight=name,count=count,maximum=count_max,
                                 evaluated_routes=evaluated))

        best, matrix = _compare_flights(flights,points,cam,boundary,terrain,surface_at,
            placement_allowed,count_min,count_max,settings,objective,supplement,_joint,polish,terrain_at,progress)
        if best:
            oblique_report = best.pop('oblique_report',None)
            if on_progress:
                i = best['gcp_indices'][0]
                geometry = _analyze([points[i]],best.get('capture_poses',best['cams']),cam,
                    surface_at or terrain,path_step,include_geometry=True)[0]
                on_progress(dict(evaluated_routes=evaluated,altitude_m=best['altitude_m'],
                    stage='feasible',path=best['path'],gcps=best['gcps'],target=points[i],
                    cameras=geometry.get('cameras',[]),matrix=geometry.get('matrix'),
                    gdop=geometry['gdop'] if math.isfinite(geometry['gdop']) else None,
                    distance_m=best['distance_m'],candidates=[
                        dict(point=p,gdop=v,eligible=a) for p,v,a in zip(
                            points,best['gdop_heatmap'],placement_allowed)]))
    if best is not None and quality_search:
        settings = comparison or {}
        quality_terrain = settings.get('terrain_at') or terrain_at or _sample_surface(terrain_points)
        best, quality_report = _rank_flight_geometry(
            best,quality_candidates,points,cam,quality_terrain,surface_at,path_step,
            settings,quality_distance_factor)
        if 'gcp_pair_midpoints' not in best:
            midpoints = [tuple((a[k]+b[k])/2 for k in range(2))
                         for a,b in combinations(best['gcps'],2)]
            best.update(gcp_pair_midpoints=midpoints, midpoints_considered=[],
                        midpoints_retained_as_waypoints=[], midpoint_passage=[
                            {'point':p,'nearest_path_sample_m':min(_distance(p,q) for q in best['path'])}
                            for p in midpoints])
    if best is not None and not joint:
        options = dict(comparison or {})
        options.setdefault('count',best['gcp_count'])
        options.setdefault('max_distance',max_gcp_distance)
        options.setdefault('reference_height',best['altitude_m'])
        comparison_terrain = options.pop('terrain_at',None) or terrain_at or _sample_surface(terrain_points)
        if oblique_pass:
            best,oblique_report = _supplement_oblique(
                best,points,cam,comparison_terrain,surface_at,path_step,survey_bounds,
                segment_valid,min_clearance,max_photos,max_gsd,oblique_tilt,
                oblique_distance_factor,options)
            options['oblique_max_gsd'] = max_gsd
        poses = best.get('capture_poses',best['cams'])
        best['analysis'] = _analyze(points,poses,cam,terrain_at,path_step)
        if comparison is not None:
            best['comparison'] = compare_gcps(
                points,poses,camera=cam,boundary=boundary,terrain_at=comparison_terrain,
                surface_at=surface_at,allowed=placement_allowed,spacing=min_gcp_spacing,**options)
    return {'plan':best, **({'matrix':matrix} if joint and _joint['full'] else {}),'points':points,'diagnostics':{'evaluated_routes':evaluated,'rejections':dict(failures),
            'optimality':('Bounded 6 x 6 search' if joint else 'Best scored finalist found by bounded flight geometry search' if quality_search
                          else 'Shortest accepted candidate found by bounded geometric search'),
            'objective':_joint['mode'] if joint else objective,
            **({'oblique_pass':oblique_report} if oblique_report is not None else {}),
            **({'flight_geometry':quality_report} if quality_report is not None else {}),
            'evaluation_budget_per_altitude':max_route_evaluations,
            **({'supplemental_budget_per_altitude':4} if quality_search else {}),
            'shortest_grid_seed_m':min(seed_distances) if seed_distances else None,
            'midpoint_routes_attempted':midpoint_trials,
            'terrain_check':'Sampled height callback' if terrain_at else 'Highest supplied terrain sample',
            'midpoint_rule':'Pairwise GCP midpoints are optional route candidates',
            'eligible_gcp_samples':sum(placement_allowed),
            'survey_bounds_m':survey_bounds,
            'refinement_order':'Largest shortcut first, spatially distributed tie breaks',
            'refinement_checks':refinement_checks,
            'gcp_surface_visibility':surface_at is not None,
            **({'surface_source':surface_at.source} if getattr(surface_at,'source',None) else {})}}


def _sample_surface(points):
    """Build a bilinear height callback from a rectilinear DEM sample grid."""
    from bisect import bisect_left, bisect_right

    xs, ys = (sorted({p[axis] for p in points}) for axis in (0, 1))
    if min(len(xs), len(ys)) < 2 or len(xs) * len(ys) != len(points):
        return None
    heights = {(x, y): z for x, y, z in points}

    def surface(x, y):
        if not (xs[0] <= x <= xs[-1] and ys[0] <= y <= ys[-1]):
            return None
        i = min(bisect_right(xs, x) - 1, len(xs) - 2)
        j = min(bisect_right(ys, y) - 1, len(ys) - 2)
        u = (x - xs[i]) / (xs[i + 1] - xs[i])
        v = (y - ys[j]) / (ys[j + 1] - ys[j])
        return sum(heights[xs[i+a], ys[j+b]] * wx * wy
                   for a, wx in enumerate((1-u, u))
                   for b, wy in enumerate((1-v, v)))

    def ray_blocked(point,camera,tolerance):
        cuts = [0.,1.]
        for first,last,axis in zip(point,camera,(xs,ys)):
            if first == last:
                continue
            low,high = sorted((first,last))
            cuts.extend((coordinate-first)/(last-first)
                        for coordinate in axis[bisect_right(axis,low):bisect_left(axis,high)])
        cuts.sort()
        x,y,z = point
        dx,dy,dz = (b-a for a,b in zip(point,camera))

        def clearance(t):
            elevation = surface(x+t*dx,y+t*dy)
            return z+t*dz-elevation if elevation is not None else -math.inf

        first = clearance(0.)
        for a,b in zip(cuts,cuts[1:]):
            middle,last = clearance((a+b)/2),clearance(b)
            if min(first,middle,last) < -tolerance:
                return True
            # Linear x/y and bilinear elevation produce a quadratic over
            # each cell interval. Test its interior minimum when convex.
            quadratic = 2*(first+last-2*middle)
            linear = last-first-quadratic
            if quadratic>0 and -2*quadratic<linear<0:
                if first-linear**2/(4*quadratic) < -tolerance:
                    return True
            first = last
        return False

    surface.ray_blocked = ray_blocked
    surface.sample_steps_m = tuple(min(b-a for a,b in zip(axis,axis[1:])) for axis in (xs,ys))
    surface.resolution_m = min(surface.sample_steps_m)
    return surface


def _cholesky(matrix, tolerance=1e-10):
    size = len(matrix)
    scale = max(matrix[i][i] for i in range(size))
    factor = [[0.] * size for _ in range(size)]
    for i in range(size):
        for j in range(i+1):
            value = matrix[i][j] - sum(factor[i][k]*factor[j][k] for k in range(j))
            if i == j:
                if value <= scale * tolerance:
                    return None
                factor[i][j] = math.sqrt(value)
            else:
                factor[i][j] = value / factor[j][j]
    return factor


def _covariance(information):
    """Invert a small positive definite information matrix by Cholesky solves."""
    factor = _cholesky(information)
    if factor is None:
        return None
    size = len(factor)
    inverse_factor = [[0.] * size for _ in range(size)]
    for i in range(size):
        inverse_factor[i][i] = 1/factor[i][i]
        for j in range(i):
            inverse_factor[i][j] = -sum(factor[i][k]*inverse_factor[k][j]
                                         for k in range(j,i)) / factor[i][i]
    return [[sum(inverse_factor[k][i]*inverse_factor[k][j] for k in range(max(i,j),size))
             for j in range(size)] for i in range(size)]


def _outer_add(matrix, row, weight=1.):
    for i, value in enumerate(row):
        for j in range(i+1):
            matrix[i][j] += weight * value * row[j]


def _cell_measurements(points, cameras, camera, terrain, surface, ray_step,
                       reference_height, image_noise, min_incidence, marker_size, oblique_max_gsd=math.inf, *, prior_cells=None, retain_information=False):
    if surface:
        resolution = getattr(surface, 'resolution_m', 2 * ray_step)
        ray_step = min(ray_step, resolution/2)
    def observations():
        for offset in range(0,len(points),256):
            yield from _analyze(points[offset:offset+256],cameras,camera,surface,ray_step,
                                cell_geometry=True,occlusion_tolerance=.5 if surface is not terrain else .05)

    yaw = math.radians(camera['heading_deg'])
    sine, cosine = math.sin(yaw), math.cos(yaw)
    fx = camera['focal_length_mm'] * camera['image_width_px'] / camera['sensor_width_mm']
    fy = camera['focal_length_mm'] * camera.get(
        'image_height_px', camera['image_width_px'] * camera['sensor_height_mm'] /
        camera['sensor_width_mm']) / camera['sensor_height_mm']
    sample_steps = getattr(terrain,'sample_steps_m',None)
    cell_area = math.prod(sample_steps) if sample_steps else None
    for index,(point,record) in enumerate(zip(points,observations())):
        x, y, z = point
        gradient = []
        for axis in (0,1):
            offset = [0.,0.]
            spacing = getattr(terrain,'sample_steps_m',(ray_step,ray_step))[axis]
            offset[axis] = spacing
            lower, upper = ((terrain(x+sign*offset[0],y+sign*offset[1]) if terrain else z)
                            for sign in (-1,1))
            lower_ok = lower is not None and math.isfinite(lower)
            upper_ok = upper is not None and math.isfinite(upper)
            difference = (upper if upper_ok else z) - (lower if lower_ok else z)
            gradient.append(difference / (2*spacing if lower_ok and upper_ok else spacing))
        slope = math.hypot(*gradient)
        normal_scale = math.hypot(1,slope)
        direction_info = [[0.] * 3 for _ in range(3)]
        image_info = [[0.] * 3 for _ in range(3)]
        views, marker_views, gsd = 0, 0, math.inf
        if prior_cells is not None:
            prior = prior_cells[index]
            direction_info = [row[:] for row in prior['direction_information']]
            image_info = [row[:] for row in prior['image_information']]
            views, marker_views = prior['visible_views'],prior['marker_views']
            gsd = prior['gsd_m'] if prior['gsd_m'] is not None else math.inf
        normal = (-gradient[0]/normal_scale, -gradient[1]/normal_scale, 1/normal_scale)
        for pose in record.get('cameras', ()):
            cx,cy,cz = pose[:3]
            dx, dy, height = x-cx, y-cy, cz-z
            distance = math.hypot(dx,dy,height)
            incidence = (height+gradient[0]*dx+gradient[1]*dy)/(normal_scale*distance)
            if incidence < min_incidence:
                continue
            if len(pose)==5:
                (u,v,depth),(right,up,forward) = _projection(point,pose,camera['heading_deg'])
                row_u = tuple(fx*(a-u/depth*b)/depth for a,b in zip(right,forward))
                row_v = tuple(fy*(a-v/depth*b)/depth for a,b in zip(up,forward))
            else:
                across, along = dx*cosine-dy*sine, dx*sine+dy*cosine
                row_u = (fx*cosine/height, -fx*sine/height, fx*across/height**2)
                row_v = (fy*sine/height, fy*cosine/height, fy*along/height**2)
            # Worst-direction scale of the pinhole Jacobian restricted to
            # the terrain tangent plane. The smaller singular value governs
            # whether a square marker is resolved in both directions.
            uu, vv = (sum(v*v for v in row)-sum(a*b for a,b in zip(row,normal))**2
                      for row in (row_u,row_v))
            uv = sum(a*b for a,b in zip(row_u,row_v))-(
                sum(a*b for a,b in zip(row_u,normal))*sum(a*b for a,b in zip(row_v,normal)))
            eigen = (uu*vv-uv*uv) / max(1e-30,(uu+vv+math.hypot(uu-vv,2*uv))/2)
            resolution = 1/math.sqrt(eigen) if eigen > 0 else math.inf
            if len(pose)==5 and pose[4]>0 and resolution>oblique_max_gsd:
                continue
            views += 1
            marker_views += marker_size >= 10 * resolution
            gsd = min(gsd,resolution)
            _outer_add(direction_info, (-dx/distance,-dy/distance,height/distance),
                       (reference_height*incidence/distance)**2)
            for row in (row_u,row_v):
                _outer_add(image_info,row,1/image_noise**2)
        weighted, local = _covariance(direction_info), _covariance(image_info)
        reason = record.get('target_status')
        if local is None and reason is None:
            if not record.get('cameras'):
                reason = 'blocked_sightlines' if record.get('occluded') else 'no_usable_footprint'
            elif views < 2:
                reason = 'too_few_usable_views'
            else:
                reason = 'weak_camera_geometry'
        yield {
            'unobservable_reason':reason,
            'weighted_gdop': math.sqrt(sum(weighted[i][i] for i in range(3))) if weighted else None,
            'visible_views': views, 'occluded_views': record.get('occluded',0),
            'marker_views': marker_views, 'gsd_m': gsd if math.isfinite(gsd) else None,
            'slope_deg': math.degrees(math.atan(slope)), 'surface_normal':normal,
            'observable':local is not None, 'cell_area_m2':cell_area,
            'local_variance_m2': [local[i][i] for i in range(3)] if local else None,
            'legacy_gdop': record['gdop'] if math.isfinite(record['gdop']) else None,
            **({'direction_information':direction_info,'image_information':image_info}
               if retain_information else {}),
        }


def _supplement_oblique(baseline, points, camera, terrain, surface, step, bounds,
                       segment_valid, clearance, max_photos, max_gsd, tilt,
                       distance_factor, settings, strict_surface=False):
    """Evaluate short inward-looking strips with the same controls and datum."""
    image_noise = settings.get('image_noise',.5)
    horizontal = settings.get('horizontal_target',.05)
    vertical = settings.get('vertical_target',.10)
    incidence = math.cos(math.radians(settings.get('max_incidence',60.)))
    marker = settings.get('marker_size',.25)
    survey_noise = settings.get('survey_noise',.02)
    scale_z = settings.get('elevation_weight',2.)
    west,south,east,north = bounds
    scale = max(1.,math.hypot(east-west,north-south))
    mean_z = sum(p[2] for p in points)/len(points)
    descriptors = [(1.,(x-(west+east)/2)/scale,(y-(south+north)/2)/scale,
                    scale_z*(z-mean_z)/scale) for x,y,z in points]
    max_distance = settings['max_distance']

    def observations(poses, prior=None):
        return list(_cell_measurements(points,poses,camera,terrain,surface or terrain,step,
                                       baseline['altitude_m'],image_noise,incidence,marker,max_gsd,
                                       prior_cells=prior,retain_information=prior is None))

    base_cells = observations(baseline['cams'])
    controls = [i for i in baseline['gcp_indices'] if base_cells[i]['observable']]
    base_metrics,base_maps = _network_evaluation(
        points,base_cells,controls,descriptors,max_distance,horizontal,vertical,survey_noise,0) if controls else (
        {'target_fraction':0.,'observable_coverage_fraction':0.},
        {'horizontal_sigma_m':[None]*len(points),'vertical_sigma_m':[None]*len(points)})
    common = [i for i,value in enumerate(base_maps['horizontal_sigma_m']) if value is not None]

    def summarize(maps,metrics,cells):
        def mean(key):
            return sum(maps[key][i] for i in common)/len(common) if common else None
        losses = [min(2.,max(h/horizontal,v/vertical)) if h is not None else 2.
                  for h,v in zip(maps['horizontal_sigma_m'],maps['vertical_sigma_m'])]
        return dict(accuracy_loss=sum(losses)/len(losses),
                    target_fraction=metrics['target_fraction'],
                    observable_fraction=sum(cell['observable'] for cell in cells)/len(points),
                    horizontal_mean_m=mean('horizontal_sigma_m'),
                    vertical_mean_m=mean('vertical_sigma_m'))

    base = summarize(base_maps,base_metrics,base_cells)
    base.update(distance_m=baseline['distance_m'],time_s=baseline['time_s'],
                photos=len(baseline['cams']))
    altitude = baseline['elevation_m']
    original_path = baseline['path']
    path_distances = [0.]
    for a,b in zip(original_path,original_path[1:]):
        path_distances.append(path_distances[-1]+_distance(a,b))
    anchor_step = max(1,math.ceil(len(original_path)/48))
    anchors = sorted(set(range(0,len(original_path),anchor_step)) | {len(original_path)-1})
    remaining_distance = baseline['distance_m']*(distance_factor-1.)
    spacing = baseline['capture_spacing_m']
    nadir_distances = [i*spacing for i in range(len(baseline['cams']))]

    @lru_cache(maxsize=8192)
    def safe(point):
        surfaces = [callback(*point) if callback else None for callback in (terrain,surface)]
        if strict_surface and surface and (surfaces[1] is None or not math.isfinite(surfaces[1])):
            return False
        if terrain and (surfaces[0] is None or not math.isfinite(surfaces[0])):
            return False
        return all(altitude-z>=clearance-1e-8 for z in surfaces
                   if z is not None and math.isfinite(z))

    trials = []
    chosen = None
    best_rate = 0.
    for side,heading in (('south',0.),('north',180.),('west',90.),('east',270.)):
        for fraction in (.15,.32):
            if side in ('south','north'):
                y = south+(fraction if side=='south' else 1-fraction)*(north-south)
                ends = [(west+.12*(east-west),y),(east-.12*(east-west),y)]
            else:
                x = west+(fraction if side=='west' else 1-fraction)*(east-west)
                ends = [(x,south+.12*(north-south)),(x,north-.12*(north-south))]
            entry = dict(side=side,offset_fraction=fraction,heading_deg=heading,
                         tilt_from_nadir_deg=tilt)
            trials.append(entry)
            # Split a strip at terrain gaps. Connect each verified section
            # to a point on the existing route and return to the same point.
            samples = _densify(ends,step)
            sections = [list(group) for valid,group in groupby(samples,safe) if valid]
            segments = [(group[0],group[-1]) for group in sections if len(group)>1]
            options = []
            for start,end in segments:
                length = _distance(start,end)
                for index in anchors:
                    anchor = tuple(original_path[index][:2])
                    for a,b in ((start,end),(end,start)):
                        inbound,outbound = _distance(anchor,a),_distance(b,anchor)
                        distance = inbound+length+outbound
                        if distance>remaining_distance+1e-8:
                            continue
                        options.append((-length/distance if distance else 0.,distance,
                                        index,anchor,a,b,inbound,length))
            strip = None
            for _,distance,index,anchor,start,end,inbound,length in sorted(options):
                legs = [(anchor,start),(start,end),(end,anchor)]
                if not all(segment_valid(a,b) for a,b in legs):
                    continue
                path = _densify([anchor,start,end,anchor],step)
                if not all(map(safe,path)):
                    continue
                if strict_surface and any(
                        model.ray_blocked((*a,altitude),(*b,altitude),-clearance)
                        for model in (terrain,surface) if hasattr(model,'crossing_heights')
                        for a,b in legs):
                    continue
                anchor_distance = path_distances[index]
                split = bisect_right(nadir_distances,anchor_distance+1e-8)
                distance_since = anchor_distance-nadir_distances[split-1] if split else spacing
                distance_until = (nadir_distances[split]-anchor_distance
                                  if split<len(nadir_distances) else spacing)
                offset = max(0.,spacing-distance_since-inbound)
                limit = min(length,distance+distance_until-spacing-inbound)
                if offset>limit:
                    continue
                captures = [offset+i*spacing for i in range(1+math.floor((limit-offset)/spacing))]
                if len(captures)+len(baseline['cams'])>max_photos:
                    continue
                strip = (distance,index,path,start,end,inbound,length,split,captures)
                break
            if strip is None:
                entry['status'] = 'no_verified_strip' if not options else 'no_feasible_connection_or_captures'
                continue
            distance,index,path,start,end,inbound,length,split,captures = strip
            entry.update(added_distance_m=distance,added_time_s=distance/baseline['speed_m_s'],
                         strip_length_m=length,attachment_distance_m=path_distances[index])
            if not controls:
                entry['status'] = 'no_observable_baseline_controls'
                continue
            poses = [(start[0]+t/length*(end[0]-start[0]),start[1]+t/length*(end[1]-start[1]),
                      altitude,heading,tilt) for t in captures]
            cells = observations(poses,base_cells)
            metrics,maps = _network_evaluation(points,cells,controls,descriptors,max_distance,
                                               horizontal,vertical,survey_noise,0)
            gains = summarize(maps,metrics,cells)
            rate = (base['accuracy_loss']-gains['accuracy_loss'])/entry['added_time_s']
            entry.update(gains,status='compared',added_photos=len(poses),accuracy_gain_per_s=rate,
                         target_percentage_points_per_s=100*(gains['target_fraction']-base['target_fraction'])/
                         entry['added_time_s'])
            if rate>best_rate+1e-12:
                best_rate = rate
                new_distance = baseline['distance_m']+distance
                strip_start = path_distances[index]+inbound
                positions = baseline['cams']
                chosen = (entry,dict(baseline,
                                     path=original_path[:index+1]+[(x,y,altitude) for x,y in path[1:]]+
                                          original_path[index+1:],
                                     cams=positions[:split]+[pose[:3] for pose in poses]+positions[split:],
                                     capture_poses=positions[:split]+poses+positions[split:],
                                     capture_distances_m=nadir_distances[:split]+
                                                         [strip_start+t for t in captures]+
                                                         [d+distance for d in nadir_distances[split:]],
                                     oblique_strip=dict(start_m=strip_start,end_m=strip_start+length,
                                                        heading_deg=heading,tilt_deg=tilt),
                                     distance_m=new_distance,time_s=new_distance/baseline['speed_m_s'],
                                     rounded_turns=False))
    return (chosen[1] if chosen else baseline,
            dict(baseline=base,candidates=trials,selected=chosen[0] if chosen else None,
                 common_observable_cells=len(common),control_count=len(controls),
                 distance_factor=distance_factor))


def _rank_flight_geometry(baseline, alternatives, points, camera, terrain, surface,
                          ray_step, settings, distance_factor):
    """Screen route candidates cheaply and verify finalists over every cell."""
    distance_limit = baseline['distance_m'] * distance_factor
    seen = {tuple(baseline['cams'])}
    candidates = [('baseline',baseline)]
    for name,plan in alternatives:
        key = tuple(plan['cams'])
        if plan['distance_m'] <= distance_limit and key not in seen:
            candidates.append((name,plan))
            seen.add(key)

    def measure(plan, samples):
        cells = _cell_measurements(samples,plan['cams'],camera,terrain,surface or terrain,ray_step,
                                   plan['altitude_m'],settings.get('image_noise',.5),
                                   math.cos(math.radians(settings.get('max_incidence',60.))),
                                   settings.get('marker_size',.25))
        count,pass_count = 0,0
        horizontal = settings.get('horizontal_target',.05)
        vertical = settings.get('vertical_target',.10)
        penalty = 0.
        for cell in cells:
            variance = cell['local_variance_m2']
            if variance is not None:
                ratio = max(math.sqrt(variance[0]+variance[1])/horizontal,
                            math.sqrt(variance[2])/vertical)
                count += 1
                pass_count += ratio <= 1
                penalty += min(ratio,10.)
        return {'observable_fraction':count/len(samples),'local_target_fraction':pass_count/len(samples),
                'mean_normalized_uncertainty':penalty/count if count else None,
                'distance_m':plan['distance_m'],'photos':len(plan['cams'])}

    def score(row):
        return (-row['observable_fraction'],-row['local_target_fraction'],
                row['mean_normalized_uncertainty'] if row['mean_normalized_uncertainty'] is not None else math.inf,
                row['distance_m'])

    stride = max(1,math.ceil(len(points)/384))
    samples = points[::stride]
    if stride > 1:
        ranked = sorted(candidates[1:],key=lambda entry:score(measure(entry[1],samples)))
        finalists = candidates[:1]+ranked[:4]
    else:
        finalists = candidates
    evaluated = [(name,plan,measure(plan,points)) for name,plan in finalists]
    winner,plan,_ = min(evaluated,key=lambda entry:score(entry[2]))
    return plan, {'selected_strategy':winner,'distance_limit_m':distance_limit,
                  'screened_candidates':len(candidates),
                  'finalists':[{'strategy':name,'altitude_m':p['altitude_m'],**row}
                               for name,p,row in evaluated]}


def _place_network(method, points, coords, candidates, edge_distance, count, spacing,
                   cells, bounds, alpha, beta, perimeter, refine):
    edge_method = method.startswith('edge_')
    base = method[5:] if edge_method else method
    scale = max(math.hypot(bounds[2]-bounds[0],bounds[3]-bounds[1]),1.)
    gdop_scale = sorted(cells[i]['weighted_gdop'] for i in candidates)[len(candidates)//2]
    quality = {i: cells[i]['weighted_gdop']/gdop_scale for i in candidates}
    # Reserve a perimeter quota within a band tied to nominal control spacing.
    band = scale / (4*math.sqrt(count))
    edges = {i for i in candidates if edge_distance[i] <= band}
    quota = round(count*perimeter) if edge_method else 0
    selected = []

    def feasible(i, chosen):
        return i not in chosen and all(points[i][:2] != points[j][:2] and
                                       _distance(points[i],points[j])+1e-9 >= spacing
                                       for j in chosen)

    if base == 'greedy':
        for i in sorted(candidates,key=lambda i:(cells[i]['legacy_gdop'],i)):
            if feasible(i,selected):
                selected.append(i)
            if len(selected) == count:
                break
    else:
        west,south,east,north = bounds
        columns = min(count,max(1,round(math.sqrt(count*max(1,east-west)/max(1,north-south)))))
        rows = math.ceil(count/columns)
        targets = []
        mean_z = sum(p[2] for p in coords)/len(coords)
        for row in range(rows):
            n = count//rows + (row < count%rows)
            targets.extend((west+(col+.5)*(east-west)/n,
                            south+(row+.5)*(north-south)/rows,mean_z) for col in range(n))
        if quota:
            perimeter_targets = ((west,south),(east,south),(east,north),(west,north))
            ring = []
            for k in range(quota):
                side,fraction = divmod(4*k/quota,1.)
                a,b = perimeter_targets[int(side)],perimeter_targets[(int(side)+1)%4]
                ring.append((a[0]+fraction*(b[0]-a[0]),a[1]+fraction*(b[1]-a[1]),mean_z))
            targets = ring+targets
        for k,target in enumerate(targets[:count]):
            available = (i for i in candidates if feasible(i,selected) and (k>=quota or i in edges))
            def seed_distance(i):
                if base == 'grid' or k<quota:
                    return _distance(points[i],target)
                return math.dist(coords[i],target)
            nearest = min(available,key=lambda i:(seed_distance(i),i),default=None)
            if nearest is None:
                break
            selected.append(nearest)
    if len(selected) != count or base in ('greedy','grid'):
        return selected

    # Lloyd-style cluster updates use O(cells + candidates) memory. For
    # large medoid clusters, shortlist by distance to their spatial median
    # surrogate (the centroid) before scoring actual candidate locations.
    nearest_groups = None
    if len(coords)*count >= 10000:
        try:
            import numpy as np
        except ImportError:
            pass
        else:
            coordinates = np.asarray(coords)
            block_size = max(1,65536//count)

            def nearest_groups(indices):
                centers = coordinates[indices]
                for offset in range(0,len(coords),block_size):
                    delta = coordinates[offset:offset+block_size,None,:]-centers
                    yield from np.argmin(np.einsum('nki,nki->nk',delta,delta),axis=1).tolist()

    for _ in range(16 if refine else 6):
        groups = [[] for _ in selected]
        pools = [[] for _ in selected]
        assignments = (nearest_groups(selected) if nearest_groups else
                       (min(range(count),key=lambda j:math.dist(point,coords[selected[j]]))
                        for point in coords))
        for i,j in enumerate(assignments):
            groups[j].append(i)
            if i in quality:
                pools[j].append(i)
        changed = False
        for j,group in enumerate(groups):
            if not group:
                continue
            previous = selected[j]
            others = selected[:j]+selected[j+1:]
            pool = [i for i in pools[j] if feasible(i,others) and (j>=quota or i in edges)]
            center = tuple(sum(coords[i][axis] for i in group)/len(group) for axis in range(3))
            def penalty(i):
                return beta * quality[i] + (alpha * edge_distance[i]/scale if j<quota else 0)
            if base == 'cvt':
                score = lambda i: (math.dist(coords[i],center)/scale)**2+penalty(i)
            else:
                pool = sorted(pool,key=lambda i:math.dist(coords[i],center)/scale+penalty(i))[:48]
                score = lambda i: (sum(math.dist(coords[i],coords[q]) for q in group) /
                                   (len(group)*scale)+penalty(i))
            selected[j] = min([previous]+pool,key=lambda i:(score(i),i))
            changed |= selected[j] != previous
        if not changed:
            break
    if refine and base == 'k_medoids':
        # Refine medoids against every cell using one-at-a-time swaps, with
        # a bounded shortlist and cached distances to the unaffected centers.
        for slot,old in enumerate(selected):
            others = selected[:slot]+selected[slot+1:]
            remaining = [min((math.dist(p,coords[i]) for i in others),default=math.inf)
                         for p in coords]
            nearby = sorted((i for i in candidates if feasible(i,others) and (slot>=quota or i in edges)),
                            key=lambda i:math.dist(coords[i],coords[old]))[:32]
            def cost(i):
                support = sum(min(d,math.dist(p,coords[i])) for d,p in zip(remaining,coords))
                return support/(len(coords)*scale) + beta*quality[i]/count + (
                    alpha*edge_distance[i]/(scale*count) if slot<quota else 0)
            selected[slot] = min([old]+nearby,key=lambda i:(cost(i),i))
    return selected


def _network_evaluation(points, cells, selected, descriptors, max_distance,
                        horizontal_target, vertical_target, survey_noise, trials):
    # Linearized spatial datum/deformation model. Control uncertainty and
    # local triangulation noise enter independently of placement cost.
    covariances = []
    for axis in range(3):
        information = [[float(i == j) for j in range(4)] for i in range(4)]
        for i in selected:
            variance = cells[i]['local_variance_m2'][axis]+survey_noise**2
            _outer_add(information,descriptors[i],1/variance)
        covariances.append(_covariance(information))
    maps = {key:[] for key in ('nearest_gcp_m','horizontal_sigma_m','vertical_sigma_m',
                                'within_targets','control_covered')}
    for point, cell, design in zip(points,cells,descriptors):
        nearest = min(_distance(point,points[i]) for i in selected)
        variance = cell['local_variance_m2']
        horizontal = vertical = None
        if variance:
            total = [v+sum(design[i]*design[j]*cov[i][j] for i in range(4) for j in range(4))
                     for v,cov in zip(variance,covariances)]
            horizontal, vertical = math.sqrt(total[0]+total[1]),math.sqrt(total[2])
        covered = nearest <= max_distance
        meets = covered and horizontal is not None and horizontal <= horizontal_target and vertical <= vertical_target
        for key,value in zip(maps,(nearest,horizontal,vertical,meets,covered)):
            maps[key].append(value)
    def percentile(values):
        # Include unobservable cells in the denominator and order them last.
        ordered = sorted(v for v in values if v is not None)
        position = math.ceil(.95*len(values))-1
        return ordered[position] if position < len(ordered) else None
    metrics = {
        'quality_sum': sum(1/(1+(h/horizontal_target)**2+(v/vertical_target)**2)
            for h,v,covered in zip(maps['horizontal_sigma_m'],maps['vertical_sigma_m'],
                                   maps['control_covered']) if covered and h is not None),
        'coverage_fraction': sum(maps['control_covered'])/len(points),
        'target_fraction': sum(maps['within_targets'])/len(points),
        'observable_coverage_fraction':sum(visible and cell['observable'] for visible,cell in
                                           zip(maps['control_covered'],cells))/len(points),
        'horizontal_p95_m': percentile(maps['horizontal_sigma_m']),
        'vertical_p95_m': percentile(maps['vertical_sigma_m']),
        'max_gcp_distance_m': max(maps['nearest_gcp_m']),
    }
    if trials:
        # Each trial draws one shared datum field plus independent local
        # triangulation errors on a deterministic, bounded set of cells.
        rng = random.Random(42)
        stride = max(1,math.ceil(len(points)/128))
        samples_at = [(descriptors[i],tuple(math.sqrt(v) for v in cells[i]['local_variance_m2']))
                      for i in range(0,len(points),stride) if cells[i]['observable']]
        factors = [_cholesky(cov,tolerance=0.) for cov in covariances]
        horizontal_sq = vertical_sq = 0.
        for _ in range(trials):
            fields = []
            for factor in factors:
                draws = [rng.gauss(0,1) for _ in range(4)]
                fields.append([sum(a*b for a,b in zip(row,draws)) for row in factor])
            for design,local in samples_at:
                x,y,z = (sum(a*b for a,b in zip(design,field))+rng.gauss(0,noise)
                         for field,noise in zip(fields,local))
                horizontal_sq += x*x+y*y
                vertical_sq += z*z
        samples = len(samples_at)*trials
        metrics['monte_carlo'] = {
            'trials_per_cell':trials, 'samples':samples,
            'horizontal_rms_m':math.sqrt(horizontal_sq/samples) if samples else None,
            'vertical_rms_m':math.sqrt(vertical_sq/samples) if samples else None,
        }
    return metrics,maps


def compare_gcps(points, cameras, *, camera=None, terrain_at=None, surface_at=None,
                 boundary=None, allowed=None, count=12, spacing=16., max_distance=None,
                 elevation_weight=2., alpha=2., beta=.3, perimeter=.33,
                 image_noise=.5, horizontal_target=.05, vertical_target=.10,
                 reference_height=None, ray_step=2., min_views=6, max_slope=15.,
                 max_incidence=60., marker_size=.25, survey_noise=.02,
                 monte_carlo=False, refine=False, sensitivity=False, oblique_max_gsd=math.inf, _cells=None, _fixed=None, _swap=False):
    """Compare six GCP networks for camera poses in local metric coordinates.

    Cameras use (x,y,z) for nadir or (x,y,z,heading_deg,tilt_from_nadir_deg).

    Supply a DEM/DSM callback with optional resolution_m and None for NoData.
    A complete rectilinear sample grid can serve as the DEM when omitted.
    Predictions use a linearized 4-term spatial datum model with a 1 m
    coefficient prior, independent surveyed control noise, and known camera
    poses for local triangulation. Each sample represents equal horizontal area.
    Returns JSON-safe metrics and maps with arrays in input point order.
    """
    points = [tuple(p) for p in points]
    cameras = [tuple(p) for p in cameras]
    if (not points or not cameras or
            any(len(p)!=3 or not all(map(math.isfinite,p)) for p in points) or
            any(len(p) not in (3,5) or not all(map(math.isfinite,p)) or
                (len(p)==5 and not 0<=p[4]<90) for p in cameras)):
        raise ValueError('Provide finite terrain points and valid camera poses')
    if not isinstance(count,int) or count<1 or len(points)!=len(set(points)):
        raise ValueError('Provide a positive count and unique terrain samples')
    positive = (image_noise,horizontal_target,vertical_target,ray_step,marker_size,
                survey_noise,elevation_weight)
    if (any(not math.isfinite(v) or v<=0 for v in positive) or
            any(not math.isfinite(v) or v<0 for v in (spacing,alpha,beta,perimeter)) or
            perimeter>1 or not 0<=max_slope<=90 or not 0<=max_incidence<90 or
            not isinstance(min_views,int) or min_views<2):
        raise ValueError('Invalid comparison settings')
    if allowed is not None and len(allowed)!=len(points):
        raise ValueError('Placement mask must match terrain samples')
    cam = dict(sensor_width_mm=4.,sensor_height_mm=3.,
               focal_length_mm=2.5/math.tan(math.radians(82.1/2)),
               image_width_px=8064,heading_deg=0.)
    cam.update(camera or {})
    if any(not math.isfinite(v) or (k!='heading_deg' and v<=0) for k,v in cam.items()):
        raise ValueError('Camera parameters must be finite and positive')
    terrain = terrain_at or _sample_surface(points)
    bounds = tuple(fn(p[axis] for p in points) for fn in (min,max) for axis in (0,1))
    west,south,east,north = bounds
    scale = max(1.,math.hypot(east-west,north-south))
    if max_distance is None:
        max_distance = scale/3
    if reference_height is None:
        reference_height = max(p[2] for p in cameras)-min(p[2] for p in points)
    if any(not math.isfinite(v) or v<=0 for v in (max_distance,reference_height)):
        raise ValueError('Control distance and reference height must be positive')
    if boundary is not None:
        boundary = list(boundary)
    start = perf_counter()
    cells = _cells or list(_cell_measurements(points,cameras,cam,terrain,surface_at or terrain,
                                    ray_step,reference_height,image_noise,
                                    math.cos(math.radians(max_incidence)),marker_size,oblique_max_gsd))
    candidates = []
    for i,(point,cell) in enumerate(zip(points,cells)):
        eligible = ((allowed is None or allowed[i]) and _inside(point,boundary) and
                    cell['slope_deg']<=max_slope and cell['marker_views']>=min_views and
                    all(cell[key] is not None for key in
                        ('weighted_gdop','legacy_gdop','local_variance_m2')))
        cell['eligible'] = bool(eligible)
        if eligible:
            candidates.append(i)
    geometry_seconds = perf_counter()-start
    coords = [(x,y,z*elevation_weight) for x,y,z in points]
    mean_z = sum(p[2] for p in points)/len(points)
    descriptors = [(1.,(x-(west+east)/2)/scale,(y-(south+north)/2)/scale,
                    elevation_weight*(z-mean_z)/scale) for x,y,z in points]
    border = boundary or [(west,south),(east,south),(east,north),(west,north)]
    def edge_distance(point):
        x,y = point[:2]
        best = math.inf
        for (ax,ay),(bx,by) in zip(border,border[1:]+border[:1]):
            dx,dy = bx-ax,by-ay
            t = max(0.,min(1.,((x-ax)*dx+(y-ay)*dy)/max(1e-30,dx*dx+dy*dy)))
            best = min(best,math.hypot(x-ax-t*dx,y-ay-t*dy))
        return best
    edge_distances = {i:edge_distance(points[i]) for i in candidates}
    methods = ('greedy','grid','k_medoids','cvt','edge_k_medoids','edge_cvt')
    results = {}
    trials = 100 if monte_carlo else 0
    for method in (_fixed or methods):
        started = perf_counter()
        selected = (_place_network(method,points,coords,candidates,edge_distances,
                                   count,spacing,cells,bounds,alpha,beta,perimeter,refine)
                    if not _fixed and len(candidates)>=count else [])
        if _fixed:
            selected = _fixed[method] if all(i in candidates for i in _fixed[method]) else []
        result = {'indices':selected, 'status':'infeasible','rank':None}
        if len(selected)==count:
            metrics,maps = _network_evaluation(points,cells,selected,descriptors,max_distance,
                                               horizontal_target,vertical_target,survey_noise,trials)
            if _fixed and _swap:
                # One local trial per control, keeping the perimeter quota.
                band = scale/(4*math.sqrt(count))
                baseline = selected
                key = _quality(metrics,maps)
                for k,i in enumerate(baseline):
                    others = baseline[:k]+baseline[k+1:]
                    pool = [j for j in candidates if j not in baseline and
                        (not method.startswith('edge_') or edge_distances[i]>band or edge_distances[j]<=band)
                        and _distance(points[j],points[i])<=max(5.,spacing)
                        and all(points[t][:2]!=points[j][:2] and _distance(points[t],points[j])>=spacing
                                for t in others)]
                    if not pool:
                        continue
                    replacement = min(pool,key=lambda j:sum(cells[j]['local_variance_m2']))
                    ids = baseline[:k]+[replacement]+baseline[k+1:]
                    met,mp = _network_evaluation(points,cells,ids,descriptors,max_distance,
                        horizontal_target,vertical_target,survey_noise,0)
                    score = _quality(met,mp)
                    if (score<key and met['coverage_fraction']==1 and
                            all(not a or b for a,b in zip(maps['within_targets'],mp['within_targets']))):
                        key,selected,metrics,maps = score,ids,met,mp
                if selected!=baseline:
                    result.update(indices=selected,swap_from=baseline)
                    if trials:
                        metrics,maps = _network_evaluation(points,cells,selected,descriptors,max_distance,
                            horizontal_target,vertical_target,survey_noise,trials)
            result.update(status='complete',metrics=metrics,maps=maps)
            if sensitivity:
                result['sensitivity'] = {
                    str(multiplier):_network_evaluation(
                        points,cells,selected,descriptors,max_distance,horizontal_target,
                        vertical_target,survey_noise*multiplier,0)[0]
                    for multiplier in (.5,2.)
                }
        else:
            result['reason'] = ('insufficient eligible cells' if len(candidates)<count
                                else 'could not satisfy spacing or perimeter quota')
        result['runtime_s'] = perf_counter()-started
        results[method] = result

    def rank(method):
        metrics = results[method]['metrics']
        h,v = metrics['horizontal_p95_m'],metrics['vertical_p95_m']
        return (-metrics['observable_coverage_fraction'], -metrics['coverage_fraction'],
                -metrics['target_fraction'],
                max(h/horizontal_target,v/vertical_target) if h is not None and v is not None else math.inf,
                metrics['max_gcp_distance_m'])

    ranking = sorted((m for m in results if results[m]['status']=='complete'),key=rank)
    for i,method in enumerate(ranking,1):
        results[method]['rank'] = i
    return {'schema_version':2,'cells':cells,'methods':results,'ranking':ranking,
            'winner':ranking[0] if ranking else None,'eligible_count':len(candidates),
            'geometry_runtime_s':geometry_seconds,
            'observable_fraction':sum(cell['observable'] for cell in cells)/len(cells),
            'unobservable_reasons':dict(Counter(cell['unobservable_reason'] for cell in cells
                                                if cell['unobservable_reason'])),
            'terrain_mode':'surface' if surface_at else 'terrain' if terrain else 'none',
            **({'surface_source':surface_at.source} if getattr(surface_at,'source',None) else {}),
            'ray_method':'cell traversal' if hasattr(surface_at or terrain,'ray_blocked')
                         else 'sampled height callback' if surface_at or terrain else 'none',
            'ray_step_m':min(ray_step,getattr(surface_at or terrain,'resolution_m',2*ray_step)/2),
            'settings':{'count':count,'spacing_m':spacing,'max_distance_m':max_distance,
                        'reference_height_m':reference_height,'min_views':min_views,
                        'max_slope_deg':max_slope,'max_incidence_deg':max_incidence,
                        'marker_size_m':marker_size,'survey_noise_m':survey_noise,
                        'elevation_weight':elevation_weight,'alpha':alpha,'beta':beta,
                        'perimeter':perimeter,'image_noise_px':image_noise,
                        'horizontal_target_m':horizontal_target,'vertical_target_m':vertical_target,
                        'monte_carlo_trials':trials,'refine':refine,'sensitivity':sensitivity}}


def raster_surface(elevations, columns, rows, width, height, *, origin=(0.,0.), source=None):
    """Nearest-cell lookup from south-to-north, west-to-east elevations.

    Width and height span the outer cell centers. Origin is the southwest
    cell center in the same local coordinates as points and camera poses.
    NoData uses None. Source is an optional provenance label.
    """
    west,south = origin
    if (min(columns,rows)<2 or len(elevations)!=rows*columns or min(width,height)<=0 or
            not all(math.isfinite(v) for v in (width,height,west,south))):
        raise ValueError('Invalid terrain grid')
    dx,dy = width/(columns-1),height/(rows-1)

    def surface(x,y):
        x,y = x-west,y-south
        if not (0<=x<=width and 0<=y<=height):
            return None
        return elevations[math.floor(y/dy+.5)*columns+math.floor(x/dx+.5)]

    def crossing_heights(point,camera):
        cuts = [0.,1.]
        for first,last,step,offset in zip(point,camera,(dx,dy),(west,south)):
            first,last = first-offset,last-offset
            if first == last:
                continue
            low,high = sorted((first,last))
            for k in range(math.floor(low/step+.5),math.floor(high/step+.5)):
                t = ((k+.5)*step-first)/(last-first)
                if 0<t<1:
                    cuts.append(t)
        cuts.sort()
        x,y,z = point
        ax,ay,az = camera
        for a,b in zip(cuts,cuts[1:]):
            # Coincident row and column crossings at a raster corner can
            # differ by a few floating-point operations after path splitting.
            if b-a <= 1e-13:
                continue
            t = (a+b)/2
            height_at_cell = surface(x+t*(ax-x),y+t*(ay-y))
            yield a,b,height_at_cell

    def ray_blocked(point,camera,tolerance):
        z,az = point[2],camera[2]
        for a,b,height_at_cell in crossing_heights(point,camera):
            if height_at_cell is None or not math.isfinite(height_at_cell):
                return True
            if height_at_cell > min(z+a*(az-z),z+b*(az-z))+tolerance:
                return True
        return False

    surface.crossing_heights = crossing_heights
    surface.sample_steps_m = (dx,dy)
    surface.source = source
    surface.resolution_m = min(dx,dy)
    surface.ray_blocked = ray_blocked
    return surface


def export_gcp_comparison(result, destination, *, origin=(0.,0.), crs=None,
                          vertical_datum=None, raster=False):
    """Write comparison JSON and cell CSV. Optionally write square-cell ASCII rasters.

    Destination is an existing directory. Supply the projected origin and
    ArcGIS WKT for georeferenced ASCII rasters. Missing and out-of-survey cells
    are encoded as -9999 in rasters and blank in CSV.
    """
    import csv
    import json
    from pathlib import Path

    points, comparison = result['points'], result['plan']['comparison']
    destination = Path(destination)
    x0,y0 = origin
    metadata = dict(origin_m=origin,crs=crs,vertical_datum=vertical_datum)
    with (destination/'gcp-comparison.json').open('w',encoding='utf-8') as stream:
        payload = dict(points=points,coordinates=metadata,comparison=comparison)
        if 'oblique_pass' in result['diagnostics']:
            payload['oblique_pass'] = result['diagnostics']['oblique_pass']
        json.dump(payload,stream,allow_nan=False)
    shared = ('weighted_gdop','visible_views','occluded_views','marker_views','gsd_m','slope_deg','eligible','observable','unobservable_reason')
    fields = ('nearest_gcp_m','horizontal_sigma_m','vertical_sigma_m','within_targets','control_covered')
    with (destination/'gcp-comparison-cells.csv').open('w',encoding='utf-8',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('method','x_m','y_m','z_m',*shared,'selected',*fields))
        for method,entry in comparison['methods'].items():
            indices = set(entry['indices'])
            maps = entry.get('maps')
            for i,((x,y,z),cell) in enumerate(zip(points,comparison['cells'])):
                writer.writerow((method,x+x0,y+y0,z,*(cell[key] for key in shared),
                                 i in indices,*(maps[key][i] if maps else None for key in fields)))
    if raster:
        xs,ys = (sorted({p[axis] for p in points}) for axis in (0,1))
        if not crs or min(len(xs),len(ys))<2:
            raise ValueError('Raster export requires projected CRS WKT and at least two rows and columns')
        step = min(b-a for axis in (xs,ys) for a,b in zip(axis,axis[1:]))
        if any(not math.isclose((v-axis[0])/step,round((v-axis[0])/step),abs_tol=1e-7)
               for axis in (xs,ys) for v in axis):
            raise ValueError('Raster maps require a regular square-cell grid')
        nx,ny = (round((axis[-1]-axis[0])/step)+1 for axis in (xs,ys))
        indexes = {(round((x-xs[0])/step),round((y-ys[0])/step)):i
                   for i,(x,y,_) in enumerate(points)}

        def write_raster(name,values):
            path = destination/(name+'.asc')
            with path.open('w',encoding='ascii') as stream:
                stream.write(f'NCOLS {nx}\nNROWS {ny}\nXLLCENTER {xs[0]+x0}\n'
                             f'YLLCENTER {ys[0]+y0}\nCELLSIZE {step}\nNODATA_VALUE -9999\n')
                for row in reversed(range(ny)):
                    data = (values[indexes[col,row]] if (col,row) in indexes else None for col in range(nx))
                    stream.write(' '.join(str(-9999 if v is None else int(v) if isinstance(v,bool) else v)
                                          for v in data)+'\n')
            path.with_suffix('.prj').write_text(crs,encoding='utf-8')

        for key in ('weighted_gdop','visible_views','occluded_views','gsd_m'):
            write_raster(key,[cell[key] for cell in comparison['cells']])
        for method,entry in comparison['methods'].items():
            for key,values in entry.get('maps',{}).items():
                write_raster(method+'_'+key,values)


def optimize_arcgis(points, **options):
    """Evaluate all pairings and return only the top feasible plan."""
    return optimize_joint(points, include_candidates=False, **options)


def _efficiency(metrics, count, seconds, policy):
    minutes = seconds/60
    mission = minutes + count*policy['setup'] + policy['walk']
    area = metrics['quality_sum']*policy['area']
    metrics.update(quality_area_m2=area, mission_minutes=mission,
                   flight_efficiency=area/minutes, mission_efficiency=area/mission)


def _value_score(metrics, count, seconds, mode, floor=0.):
    """Smaller tuples win. The relative floor is shared across all counts."""
    area = metrics['quality_area_m2']
    primary = {
        'balanced': (metrics['target_fraction']+1e-12 < floor, -metrics['flight_efficiency']),
        'accuracy': (-area,),
        'time': (seconds,),
        'flight_efficiency': (-metrics['flight_efficiency'],),
        'mission_efficiency': (-metrics['mission_efficiency'],),
    }[mode]
    return primary+(-metrics['target_fraction'],-area,metrics['tail_m'],seconds,count)


def _frontier(rows):
    """Compare unique time/quality points, including ties at identical coordinates."""
    peak = -1.
    previous = None
    for seconds,group in groupby(sorted(rows,key=lambda r:r['time_s']),key=lambda r:r['time_s']):
        same = list(group)
        best = max(r['metrics']['quality_area_m2'] for r in same)
        for row in same:
            row['quality_pareto'] = best>peak and row['metrics']['quality_area_m2']==best
            if row['quality_pareto'] and previous is not None:
                row['marginal_m2_min'] = (best-peak)*60/(seconds-previous)
        if best>peak:
            peak,previous = best,seconds


def optimize_joint(points, *, include_candidates=True, required_fraction=0.,
                   max_time_s=None, setup_minutes=2., walking_minutes=0.,
                   retention=.99, sample_area_m2=None, **options):
    """Search six flight families and six networks per flight.

    required_fraction is the minimum fraction of all cells satisfying both
    uncertainty targets and the control radius. Zero imposes no absolute floor.
    """
    if not 0 <= required_fraction <= 1 or (max_time_s is not None and
            (not math.isfinite(max_time_s) or max_time_s <= 0)):
        raise ValueError('Invalid required fraction or flight time limit')
    if (not 0<=retention<=1 or any(not math.isfinite(t) or t<0 for t in
            (setup_minutes,walking_minutes)) or (sample_area_m2 is not None and
            (not math.isfinite(sample_area_m2) or sample_area_m2<=0))):
        raise ValueError('Invalid retention, field time or sample area')
    mode = options.setdefault('objective','balanced')
    if mode in ('balanced','accuracy','flight_efficiency','mission_efficiency'):
        options['objective'] = 'time'  # inexpensive geometric seed search

    options.setdefault('max_route_evaluations',25)
    return optimize(points,_joint=dict(full=include_candidates,required=required_fraction,
                                       limit=max_time_s,mode=mode,retention=retention,
                                       setup=setup_minutes,walk=walking_minutes,area=sample_area_m2),**options)


def _capture_shortcuts(route, valid, step, interval, radius=0.):
    """Shortcut only between fixed exposures. Preserve blocked links verbatim."""
    if route.get('oblique_strip') or len(route['cams'])<2:
        return route
    old = route['path']
    lengths = [0.]
    for a,b in zip(old,old[1:]):
        lengths.append(lengths[-1]+_distance(a,b))
    path = [old[0]]
    indices = [0]
    distances = [0.]
    distance = 0.
    j = 1
    changes = bends = 0
    for i,b in enumerate(route['cams'][1:]+[old[-1]],1):
        capture = i<len(route['cams'])
        end = i*route['capture_spacing_m'] if capture else lengths[-1]
        a = path[-1]
        interior = []
        while j<len(old) and lengths[j]<end-1e-8:
            if _distance(a,old[j])>1e-8 or interior:
                interior.append(old[j])
            j += 1
        direct = _distance(a,b)
        if (direct>.01 and direct < end-(i-1)*route['capture_spacing_m']-.001
                and valid(a[:2],b[:2])):
            link = _densify([a[:2],b[:2]],step)
            interior = [(x,y,a[2]) for x,y in link[1:-1]]
            changes += 1
        elif radius and interior and direct < end-(i-1)*route['capture_spacing_m']-.001:
            # A direct cut may cross an obstacle. Try a smaller local fillet.
            link = _round([a[:2]]+[q[:2] for q in interior]+[b[:2]],radius,step)
            if (sum(map(_distance,link,link[1:])) < end-(i-1)*route['capture_spacing_m']-.001
                    and all(valid(u,v) for u,v in zip(link,link[1:]))):
                interior = [(x,y,a[2]) for x,y in link[1:-1]]
                bends += 1
        for q in interior+[b]:
            d = _distance(path[-1],q)
            if d>1e-10:
                distance += d
                path.append(q)
        if capture:
            indices.append(len(path)-1)
            distances.append(distance)
    if not (changes or bends) or distance>=route['distance_m']-.01:
        return route
    if any(not valid(a[:2],b[:2]) for a,b in zip(path,path[1:])):
        return route
    trial = _motion(dict(route,path=path,waypoints=[q[:2] for q in path],
        capture_distances_m=distances,distance_m=distance,shortcut_links=changes,
        rounded_turns=bool(bends),rounded_links=bends))
    # Stretch short capture intervals to respect the camera's minimum cycle.
    times = trial['path_times_s']
    delay = 0.
    for a,b in zip(indices,indices[1:]):
        if a==b:
            return route
        duration = times[b]-(times[a]-delay)
        extra = max(0.,interval-duration)
        for k in range(a+1,b+1):
            times[k] += delay+extra*(k-a)/(b-a)
        delay += extra
    for k in range(indices[-1]+1,len(times)):
        times[k] += delay
    trial['time_s'] = times[-1]
    trial['capture_times_s'] = [times[k] for k in indices]
    return trial if trial['time_s']<=route['time_s']+1e-7 else route


def _motion(route, acceleration=2.0):
    """Rest-to-rest estimate with curvature speed limits and two speed passes."""
    path = [route['path'][0]]
    for point in route['path'][1:]:
        if _distance(point,path[-1]) > 1e-10:
            path.append(point)
    lengths = [_distance(a,b) for a,b in zip(path,path[1:])]
    cruise = route['speed_m_s']
    speeds = [0.]
    for a,b,c,u,v in zip(path,path[1:],path[2:],lengths,lengths[1:]):
        cosine = sum((b[i]-a[i])*(c[i]-b[i]) for i in (0,1))/(u*v)
        # A sharp vertex requires a stop. Sampled curves use circumradius.
        if cosine < .5:
            speeds.append(0.)
        elif cosine >= 1-1e-10:
            speeds.append(cruise)
        else:
            radius = _distance(a,c)/(2*math.sqrt(1-cosine*cosine))
            speeds.append(min(cruise,math.sqrt(acceleration*radius)))
    speeds.append(0.)
    for i,d in enumerate(lengths):
        speeds[i+1] = min(speeds[i+1],math.sqrt(speeds[i]**2+2*acceleration*d))
    for i in reversed(range(len(lengths))):
        speeds[i] = min(speeds[i],math.sqrt(speeds[i+1]**2+2*acceleration*lengths[i]))
    times = [0.]
    for d,u,v in zip(lengths,speeds,speeds[1:]):
        peak = min(cruise,math.sqrt(acceleration*d+(u*u+v*v)/2))
        coast = max(0.,d-(2*peak**2-u*u-v*v)/(2*acceleration))
        times.append(times[-1]+(2*peak-u-v)/acceleration+coast/peak)
    return dict(route,path=path,path_times_s=times,time_s=times[-1],
                acceleration_m_s2=acceleration)


def _shortcuts(nodes, valid, fraction):
    """Pull corners toward their chord, including exact out-and-back spikes."""
    result = []
    for point in nodes:
        if result and point == result[-1]:
            continue
        result.append(point)
        while len(result)>=3:
            a,b,c = result[-3:]
            u,v = _distance(a,b),_distance(b,c)
            if u+v-_distance(a,c) < .01 or not valid(a,c):
                break
            if fraction < 1 and a!=c:
                mid = tuple((x*v+y*u)/(u+v) for x,y in zip(a,c))
                new = tuple(x+(y-x)*fraction for x,y in zip(b,mid))
                if valid(a,new) and valid(new,c):
                    result[-2] = new
                break
            result[-2:] = [] if a==c else [c]
    return result


def _polish_trials(seed, valid, radius, step, analyze):
    """Bounded, shortest-first search. Preserve both mission endpoints."""
    if seed.get('oblique_strip'):
        return
    original = seed['waypoints']
    trials = {}
    for fraction in (1.,.25,.075,0.):
        nodes = _shortcuts(original,valid,fraction) if fraction else original
        if len(nodes)<2:
            continue
        for trim in dict.fromkeys((radius,min(radius,1.),0.)):
            path = _round(nodes,trim,step)
            distance = sum(map(_distance,path,path[1:]))
            if (distance >= seed['distance_m']-.01 or distance < .001 or
                    any(not valid(a,b) for a,b in zip(path,path[1:]))):
                continue
            trials.setdefault(round(distance,6),(nodes,trim,path,distance))
    z = seed['elevation_m']
    for nodes,trim,path,distance in sorted(trials.values(),key=lambda v:v[-1]):
        cams = [(x,y,z) for x,y in _photos(path,seed['capture_spacing_m'])]
        analysis = analyze(cams)
        if analysis is None:
            continue
        trial = _motion(dict(seed,waypoints=nodes,path=[(x,y,z) for x,y in path],
            cams=cams,analysis=analysis,rounded_turns=trim>0,distance_m=distance,
            gdop_heatmap=[a['gdop'] for a in analysis],gdop_view_counts=[a['views'] for a in analysis]))
        if trial['time_s'] <= seed['time_s']:
            yield trial


def _quality(metrics,maps):
    errors = sorted((math.hypot(h,v) for h,v in zip(maps['horizontal_sigma_m'],
        maps['vertical_sigma_m']) if h is not None),reverse=True)
    n = max(1,math.ceil(len(errors)*.05))
    metrics['tail_m'] = sum(errors[:n])/n
    metrics['rms_m'] = math.sqrt(sum(v*v for v in errors)/max(1,len(errors)))
    return (-metrics['target_fraction'],-metrics['observable_coverage_fraction'],
            metrics['tail_m'],metrics['rms_m'])


def _surface_map(data, points, poses, camera, surface):
    settings = data['settings']
    known = []
    for i,(x,y,_) in enumerate(points):
        h = surface(x,y)
        data['cells'][i].update(surface_views=None,surface_gdop=None)
        if h is not None and math.isfinite(h):
            known.append((i,(x,y,h)))
    measured = _cell_measurements([p for _,p in known],poses,camera,surface,surface,
        data['ray_step_m'],settings['reference_height_m'],settings['image_noise_px'],
        math.cos(math.radians(settings['max_incidence_deg'])),settings['marker_size_m'])
    total = 0
    for (i,_),cell in zip(known,measured):
        data['cells'][i].update(surface_views=cell['visible_views'],surface_gdop=cell['weighted_gdop'])
        total += cell['observable']
    data.update(surface_observable_fraction=total/len(points),surface_known_count=len(known))


def _compare_flights(flights, points, camera, boundary, terrain, surface, allowed,
                     low, high, settings, objective, supplement, policy, polish, terrain_at_for_analysis, progress):
    rows, routes, cache = [], {}, {}
    methods = ('greedy','grid','k_medoids','cvt','edge_k_medoids','edge_cvt')
    if 'count' in settings:
        count = settings.pop('count')
        if not low <= count <= high:
            raise ValueError('Comparison count outside requested range')
        low = high = count
    for name, seed in flights.items():
        if seed is None:
            rows.extend(dict(flight=name,method=m,reason='No valid route within search budget')
                        for m in methods)
            continue
        key = (tuple(seed['cams']),tuple(seed['waypoints']),seed['rounded_turns'])
        if key not in cache:
            route, report = supplement(seed)
            route = dict(route, oblique_report=report)
            poses = route.get('capture_poses',route['cams'])
            if report:
                route['analysis'] = _analyze(points,poses,camera,terrain,settings['ray_step'])
            opts = dict(settings)
            opts.setdefault('reference_height',route['altitude_m'])
            original = _motion(route)
            route = polish(original,anchored=True)

            def score_for(current,entry):
                quality = _quality(entry['metrics'],entry['maps'])
                _efficiency(entry['metrics'],entry['count'],current['time_s'],policy)
                cost = dict(time=current['time_s'],distance=current['distance_m'],
                    height=current['altitude_m'],gcp_count=entry['count'],observability=quality[1])[objective]
                return ((cost,)+quality if policy['required'] else
                    quality[:2]+(cost,)+quality[2:])+(current['time_s'],entry['count'])

            def compare(current,count,cells=None,fixed=None,swap=False):
                return compare_gcps(points,current.get('capture_poses',current['cams']),
                    camera=camera,terrain_at=terrain,surface_at=surface,boundary=boundary,
                    allowed=allowed,count=count,_cells=cells,_fixed=fixed,_swap=swap,**opts)

            def sweep_counts(current,cells=None):
                chosen = {}
                summaries = {m:[] for m in methods}
                def order(entry):
                    return ('qualified' not in entry,'metrics' not in entry,entry.get('score'))

                for count in range(low,high+1):
                    progress(name,count)
                    data = compare(current,count,cells)
                    if cells is None:
                        cells = data['cells']
                    for m,entry in data['methods'].items():
                        entry['count'] = count
                        metrics = entry.get('metrics')
                        if metrics:
                            if metrics['coverage_fraction'] < 1:
                                entry['reason'] = 'Control radius exceeded'
                            elif metrics['target_fraction'] < policy['required']:
                                entry['reason'] = 'Accuracy coverage below minimum'
                            elif policy['limit'] and current['time_s'] > policy['limit']:
                                entry['reason'] = 'Time limit exceeded'
                            else:
                                entry['qualified'] = True
                            entry['score'] = score_for(current,entry)
                        if m not in chosen or order(entry)<order(chosen[m]):
                            chosen[m] = entry
                        summaries[m].append({k:v for k,v in entry.items() if k in
                                             ('count','metrics','reason','indices')})
                for m,entry in chosen.items():
                    entry['counts'] = summaries[m]
                data['methods'] = chosen
                data['settings'].update(count_range=[low,high])
                data['settings'].pop('count',None)
                return data

            data = sweep_counts(route)
            checks = 0
            feasible = [m for m in methods if data['methods'][m].get('qualified')]
            leader = min(feasible,key=lambda m:data['methods'][m]['score']) if feasible else None
            for trial in islice(polish(original),4):
                checks += 1
                trial = polish(trial,anchored=True)
                if trial['distance_m']>=route['distance_m'] or trial['time_s']>route['time_s']:
                    continue
                cells = None
                if leader:
                    old = data['methods'][leader]
                    probe = compare(trial,old['count'],fixed={leader:old['indices']})
                    cells = probe['cells']
                    fixed = probe['methods'][leader]
                    if ('metrics' not in fixed or any(a['observable'] and not b['observable']
                            for a,b in zip(data['cells'],cells)) or
                            any(a and not b for a,b in zip(old['maps']['within_targets'],
                                                           fixed['maps']['within_targets']))):
                        continue
                candidate = sweep_counts(trial,cells)
                winners = [e for e in candidate['methods'].values() if e.get('qualified')]
                if not winners:
                    continue
                new = min(winners,key=lambda e:e['score'])
                if leader and (new['score']>old['score'] or any(a and not b for a,b in
                        zip(old['maps']['within_targets'],new['maps']['within_targets']))):
                    continue
                route,data = trial,candidate
                break
            if not report:
                route['analysis'] = _analyze(points,route['cams'],camera,terrain_at_for_analysis,
                                              settings['ray_step'])
            route['cleanup'] = dict(before_m=original['distance_m'],before_s=original['time_s'],
                saved_m=original['distance_m']-route['distance_m'],checks=checks,
                oblique_locked=bool(original.get('oblique_strip')))
            for m,entry in data['methods'].items():
                if not entry.get('qualified'):
                    continue
                improved = compare(route,entry['count'],data['cells'],{m:entry['indices']},True)['methods'][m]
                if ('swap_from' in improved and
                        improved['metrics']['quality_sum']>=entry['metrics']['quality_sum']):
                    entry.update(improved)
                    entry['score'] = score_for(route,entry)
                    entry['counts'][entry['count']-low].update(indices=entry['indices'],metrics=entry['metrics'])
            if surface and policy['full']:
                _surface_map(data,points,route.get('capture_poses',route['cams']),camera,surface)
            # Strip temporary seed control values from the shared flight.
            for field in ('gcps','gcp_indices','gcp_values','gcp_view_counts','mean_gdop',
                          'max_gcp_distance','gcp_count'):
                route.pop(field,None)
            cache[key] = dict(route,comparison=data)
        routes[name] = cache[key]

    # Count summaries share geometry. Only rebuild maps if the global objective
    # selects a different count than the coverage-first route validation pass.
    mode = policy['mode']
    peak = max((e['metrics']['target_fraction'] for r in cache.values()
                for method in r['comparison']['methods'].values()
                for e in method['counts'] if not e.get('reason')),default=0.)
    floor = peak*policy['retention'] if mode=='balanced' else 0.
    for route in cache.values():
        data = route['comparison']
        data['settings'].update(objective=mode,setup_minutes=policy['setup'],
            walking_minutes=policy['walk'],sample_area_m2=policy['area'],coverage_floor=floor)
        if mode not in ('balanced','accuracy','time','flight_efficiency','mission_efficiency'):
            continue
        for m,entry in data['methods'].items():
            options = [e for e in entry['counts'] if not e.get('reason')]
            if not options:
                continue
            def value(e):
                return _value_score(e['metrics'],e['count'],route['time_s'],mode,floor)
            selected = min(options,key=value)
            if selected['count']!=entry['count']:
                opts = dict(settings)
                opts.setdefault('reference_height',route['altitude_m'])
                remap = compare_gcps(points,route.get('capture_poses',route['cams']),
                    camera=camera,terrain_at=terrain,surface_at=surface,boundary=boundary,
                    allowed=allowed,count=selected['count'],_cells=data['cells'],
                    _fixed={m:selected['indices']},**opts)['methods'][m]
                entry.pop('swap_from',None)
                entry.update(remap)
                entry.update(selected)
            entry['score'] = value(selected)
    for name,route in routes.items():
        for m, entry in route['comparison']['methods'].items():
            row = dict(flight=name,method=m,time_s=route['time_s'],distance_m=route['distance_m'],
                       photos=len(route['cams']),count=entry['count'],metrics=entry.get('metrics'))
            rows.append(row)
            if not entry.get('qualified'):
                row['reason'] = entry['reason']
                continue
            row['score'] = entry['score']
    ranked = sorted((row for row in rows if 'score' in row),key=lambda r:r['score'])
    for rank,row in enumerate(ranked,1):
        row['rank'] = rank
        row['retained'] = row['metrics']['target_fraction']+1e-12 >= floor
        t,q = row['time_s'],row['metrics']['target_fraction']
        row['pareto'] = not any(r['time_s']<=t and r['metrics']['target_fraction']>=q and
            (r['time_s']<t or r['metrics']['target_fraction']>q) for r in ranked)
    _frontier(ranked)
    for name, route in routes.items():
        data = route['comparison']
        order = [r['method'] for r in ranked if r['flight']==name]
        data.update(ranking=order,winner=order[0] if order else None)
        for m, entry in data['methods'].items():
            entry['rank'] = order.index(m)+1 if m in order else None
    matrix = dict(rows=rows,flights=routes,objective=mode,coverage_floor=floor,
                  peak_target_fraction=peak,unique_flights=len(cache),required_fraction=policy['required'])
    if not ranked:
        return None,matrix
    winner = ranked[0]
    name,m = winner['flight'],winner['method']
    route = dict(routes[name])
    data = route.pop('comparison')
    entry = data['methods'][m]
    ids = entry['indices']
    gcps = [points[i] for i in ids]
    values = [data['cells'][i]['weighted_gdop'] for i in ids]
    mids = list(dict.fromkeys(tuple((x+y)/2 for x,y in zip(a,b)) for a,b in combinations(gcps,2)))
    route.update(efficiency_settings=dict(objective=mode,coverage_floor=floor,
        peak_target_fraction=peak,setup_minutes=policy['setup'],walking_minutes=policy['walk'],
        sample_area_m2=policy['area']),flight_method=name,gcp_method=m,metrics=entry['metrics'],gcps=gcps,
        gcp_indices=ids,gcp_count=len(ids),gcp_values=values,mean_gdop=sum(values)/len(ids),
        gcp_view_counts=[data['cells'][i]['visible_views'] for i in ids],
        max_gcp_distance=entry['metrics']['max_gcp_distance_m'],gcp_pair_midpoints=mids,
        midpoint_passage=[dict(point=p,nearest_path_sample_m=min(_distance(p,q) for q in route['path']))
                          for p in mids],midpoints_considered=[],midpoints_retained_as_waypoints=[])
    if entry['metrics']['target_fraction']<1:
        route['coverage_warning'] = 'Predicted targets met on {:.1%} of survey samples.'.format(
            entry['metrics']['target_fraction'])
    if policy['full']:
        route['comparison'] = data
    if not policy['full']:
        route.pop('oblique_report',None)
    return route,matrix


def run_arcgis_tool():
    """ArcGIS Pro script tool with the five parameters in README."""
    import json
    import math
    from pathlib import Path
    from statistics import median

    import arcpy



    def read_heights(raster):
        rows = arcpy.RasterToNumPyArray(raster, nodata_to_value=-9999)[::-1]
        if rows.ndim != 2:
            raise ValueError("Use a single-band elevation raster")
        return rows


    def southwest_center(raster):
        return (raster.extent.XMin + raster.meanCellWidth / 2,
                raster.extent.YMin + raster.meanCellHeight / 2)


    def height_callback(raster, data, map_origin, source):
        rows, cols = data.shape
        west, south = southwest_center(raster)
        values = [float(z) if math.isfinite(z) and z != -9999 else None
                  for z in data.flat]
        return raster_surface(
            values, cols, rows, (cols - 1) * raster.meanCellWidth,
            (rows - 1) * raster.meanCellHeight,
            origin=(west - map_origin[0], south - map_origin[1]), source=source,
        )


    dtm = arcpy.Raster(arcpy.GetParameterAsText(0))
    dsm_path = arcpy.GetParameterAsText(1)
    folder = Path(arcpy.GetParameterAsText(2))
    oblique = bool(arcpy.GetParameter(3))
    map_origin = southwest_center(dtm)
    dtm_data = read_heights(dtm)
    rows, cols = dtm_data.shape
    dx, dy = dtm.meanCellWidth, dtm.meanCellHeight
    step_x, step_y = max(1, math.ceil(3 / dx)), max(1, math.ceil(3 / dy))
    sample_cols = sorted(set(range(0, cols, step_x)) | {cols - 1})
    sample_rows = sorted(set(range(0, rows, step_y)) | {rows - 1})
    terrain_at = height_callback(dtm, dtm_data, map_origin, dtm.name)
    points = [(i * dx, j * dy, z) for j in sample_rows for i in sample_cols
              if (z := terrain_at(i * dx, j * dy)) is not None]
    surface_at = None
    if dsm_path:
        dsm = arcpy.Raster(dsm_path)
        surface_at = height_callback(dsm, read_heights(dsm), map_origin, dsm.name)

    result = optimize_arcgis(
        points, width=(cols - 1) * dx, height=(rows - 1) * dy,
        ground=median(p[2] for p in points), altitudes=range(35, 66, 5),
        terrain_at=terrain_at, surface_at=surface_at,
        gcp_count=(3, 12), max_gsd=.015, max_route_evaluations=25,
        sample_area_m2=dx*step_x*dy*step_y,
        use_sample_bounds=True, comparison={}, oblique_pass=oblique,
    )
    crs_wkt = dtm.spatialReference.exportToString()
    plan_path = folder / "gdop-plan.json"
    with plan_path.open("w", encoding="utf-8") as stream:
        json.dump({"origin_m": map_origin, "crs_wkt": crs_wkt, **result},
                  stream, allow_nan=False)
    arcpy.SetParameterAsText(4, str(plan_path))
    if result["plan"] and result["plan"].get("coverage_warning"):
        arcpy.AddWarning(result["plan"]["coverage_warning"])
    if result["plan"] is None:
        arcpy.AddWarning(f"No route met the supplied limits. See {plan_path} for diagnostics.")


if __name__ == '__main__':
    run_arcgis_tool()
