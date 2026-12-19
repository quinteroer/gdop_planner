# Flight and GCP Planner

The browser calls `optimize_joint` in a Pyodide worker. The standalone
ArcGIS tool calls `optimize_arcgis` in the same file. Both evaluate the
same 6 × 6 search given identical inputs. ArcGIS writes only gdop-plan.json
with the winning route, control network, sampled points and diagnostics.
Point the five-parameter script tool directly at drone_optimizer.py.
The original optimize and compare_gcps APIs remain available for legacy callers.

## Joint search

The six flight rows use a fixed lawnmower, axis and direction search,
terrain-dependent line spacing at constant elevation, perpendicular grids,
a weak-area strip chosen by squared GDOP reduction per second, and a
hybrid that removes detours subject to coverage and peak GDOP checks.
Each row retains one bounded finalist across requested altitudes. Strategies
can coincide. Each flight tests greedy, grid, K-medoids, CVT and the two
edge-anchored methods. A range compares every requested count for each method, reusing camera
geometry across counts and identical seeds. The coverage-first count for
each method gets a bounded uncertainty refinement. One nearby replacement
per control is tested, preserving spacing, eligibility, edge quota, radius
and previously successful target cells. The method label identifies the seed.
An accepted replacement records the prior indices in swap_from. The counts
array gives the per-count results. Full cell maps are kept for the selected
count of each pairing.
Control radius, eligibility and spacing are mandatory. Optional max_time_s
caps flight time. The absolute minimum coverage setting (required_fraction
in Python) applies before any ranking.

### Efficiency objectives

The browser, optimize_joint and optimize_arcgis default to balanced. The
legacy optimize function retains its original objectives. The joint search
scores each count after validating flight geometry. It reuses cell geometry
when a different count needs a full map.

| objective | Ranking among feasible choices |
| --- | --- |
| balanced | Maximize weighted area per flight minute while retaining at least 99% of the highest qualifying target fraction across all counts and flights |
| accuracy | Maximize total quality-weighted ground area |
| time | Minimize turn-aware flight time |
| flight_efficiency | Maximize weighted area per flight minute without a relative coverage floor |
| mission_efficiency | Maximize weighted area per minute including setup and walking |

For each observable, control-covered cell, the contribution is
`sample_area_m2 / (1 + (horizontal_sigma / horizontal_target)^2 + (vertical_sigma / vertical_target)^2)`.
Other cells contribute zero. The sum is a planning proxy for measurement
quality. It is neither a measured accuracy nor a physical footprint.
Equal weights use the nominal survey grid spacing, including the ArcGIS
sampling stride. For irregular samples, supply sample_area_m2 explicitly.
Without a grid or an override, the estimate uses site rectangle area
divided by the original sample count.

Set retention (default 0.99), setup_minutes (default 2 per GCP) and
walking_minutes (default 0 for the entire site) as keyword arguments.
These assumptions are editable in Advanced settings. Walking time is a
fixed estimate, with no pathfinding. For instance, a best target fraction
of 34.57% yields a balanced floor of about 34.22%. Lower-coverage choices
remain inspectable below retained rows. Setting retention to zero removes
the relative floor. The per-count table reports both rates.

The chart connects nondominated flight-time and quality-area points
(quality_pareto). Marginal gain compares consecutive distinct frontier
points in weighted square meters per additional flight minute. The original
coverage-versus-time frontier (pareto) is reported separately.
DSM surface views and weighted GDOP use sampled surface elevations.
Surface observability and ground observability both use all survey samples
as the denominator. Missing surface samples stay unknown. Only ground
measurements contribute to the accuracy ranking.

### Final route checks

The sweep search samples nearby orientations and tries an interpolated
heading when the local length fit has an interior minimum. After flight
generation the planner tests shortcuts, fractional waypoint pulls and
quadratic corner trims. It checks boundary, modeled clearance, regenerated
photo geometry, and up to four qualifying trial routes per distinct seed
against the control network. With a feasible baseline, a changed exposure
layout must retain the leading network's eligible controls, observable cells
and successful accuracy cells. The rescored leader must retain the target
cells too. A separate pass shortcuts or rounds travel between fixed exposures.
It retains the endpoints, validates the new segments and preserves the camera
cycle. An inserted oblique strip locks the route. Review cleanup.before_m,
cleanup.saved_m and cleanup.before_s against distance_m and time_s.

Joint flight time estimates include rest-to-rest acceleration and braking
at an assumed 2 m/s², curvature-based speed limits and stops at sharp bends.
These are planning estimates. Check aircraft limits, obstacles, wind, takeoff,
landing, battery reserve and actual accuracy independently. Use path and
path_times_s for the timed route. When present, capture_distances_m overrides
uniform spacing. Camera positions remain in cams. Speed and interval fields
are nominal. Legacy optimize calls retain constant-speed timing.

The visualizer lists all 36 rows including rejection reasons. Use the pair
selector for computed maps and the full JSON download for all results.
Join rows to flights[flight].comparison.methods[method] and use indices
into points. Missing routes and impossible networks have no geometry to
display. A null plan means no qualifying pair. The search gives a bounded
recommendation, with no global optimality guarantee.

Run `python -m unittest test_joint` for focused regression tests.

## Open the visualizer

From this repository directory, run:

```sh
python -m http.server 8000
```

Open http://localhost:8000. Static hosting such as GitHub Pages also works. Opening index.html directly from disk cannot load the Python worker. The first search downloads the pinned Pyodide 0.29.3 runtime from jsDelivr, so internet access is required. Site coordinates and optimization run inside the browser.

1. Choose an attached site or enter custom rectangular dimensions.
2. Set the camera and maximum ground pixel size. Choose a fixed GCP count or a count range. The automatic maximum distance to control is one-third of the survey diagonal for count search.
3. Select **Find best plan**. The status shows route checks and altitude. **Cancel search** stops the worker.
4. Inspect the curved route, numbered GCPs, and optional midpoint markers. Download flight and GCP CSVs.

The map opens in **3D terrain** using **Original 3D mesh** for the supplied sites. This uses the original ArcGIS SLPK geometry and its texture atlases, converted into the planner's local UTM coordinates. It is a reduced-detail copy for browser performance, rather than an overhead image stretched over the ground grid. The source EGM96 elevations and vertex UVs are preserved. The original mesh is displayed at 1× true scale.

Choose **Ground elevations (DTM)** to inspect the bare-earth height samples as a shaded surface. This view deliberately uses no overhead image texture, so roof pixels cannot be mistaken for building geometry. The optional 2× and 5× vertical scales apply only to this ground view and affect display only. The three supplied sites use 51 × 51 DTM grids for optimization, with missing samples left as gaps. Custom dimension-only areas use flat ground at 0 m. The 2D map continues to use the orthomosaic.

Drag to orbit, scroll to zoom, and Shift-drag or right-drag to pan. Touch supports a two-finger pinch and pan. Arrow keys rotate, plus/minus zoom, and zero resets the camera. **Reset view** restores the initial viewpoint and fits the actual model and route to the canvas. The scene mesh uses WebGL depth testing. If WebGL or mesh loading is unavailable, a labelled ground view is shown.

Use **2D map** for boundary and exclusion editing. Choosing a drawing tool automatically switches to the top-down view. Returning to 3D retains accepted boundaries, exclusions, and optimization results. Ground targets and the airborne route share the same projected coordinate system. Labels and route lines overlay the mesh for visibility. Mesh display is separate from the existing DTM-based optimization.

Advanced settings control height range, clearance, minimum photo overlaps, shutter speed, speed, photo budget, corner rounding, and route checks per height. Increasing the search budget allows more refinement. The default objective is balanced efficiency. Additional ranking modes are available under Optimize for. Changing requirements invalidates downloads until a new plan passes.

An imaging polygon limits the surveyed samples and GCP candidates. It is not a flight fence. GCP exclusion circles affect target placement. Terrain line-of-sight checks reject hidden views, unknown terrain, and insufficient clearance along the sampled route. Unknown terrain can therefore make an otherwise plausible plan fail.

## Tree and building screening and GDOP heatmap

**Keep targets clear of trees and buildings** is on by default for the supplied sites. Full-resolution DSM minus DTM screening rejects raised cover over 1 m within 2.5 m of each candidate, along with unknown raster data. This is a conservative raised-cover screen for canopy, buildings and other objects. It is not a semantic tree classification. Manual exclusions remain available for missed vegetation, water, inaccessible areas and changed conditions. Custom areas without surface data explicitly show that automatic screening is unavailable.

GDOP is recomputed for every ground sample using only cameras with an unblocked observation ray through the DSM height field, with a 0.5 m allowance for surface/ground model disagreement. A ground target below the modelled opaque canopy or roof has no observation rows. Too few or singular observations produce infinite/undefined GDOP, which is displayed as no valid geometry. Cameras inside modelled cover also contribute no observations. This surface-aware calculation remains active when the optional placement buffer is turned off. Placement screening is an additional hard eligibility constraint before selection. Invisible or poorly observed candidates cannot be selected. The surface model checks GCP visibility. Flight clearance continues to use the existing terrain-clearance model, with optional terrain line of sight.

**Show placement screening** overlays rejected areas. **GDOP heatmap** overlays the current route's surface-aware ground-sample scores in 2D and 3D. Green means lower GDOP and red means higher GDOP, using a relative logarithmic scale with numeric limits in the legend. Gray marks blocked or unknown targets and singular observation geometry. Finite GDOP scores are shown independently of the extra placement buffer; Show placement screening displays those restrictions. The overlay is available after optimization and never changes the plan or export state. Scores and target eligibility are recomputed when planning requirements change.

Rebuild these fields with `python prepare_placement.py` after generating new site terrain data. The build script needs numpy and Pillow and reads the original DSM and DTM GeoTIFFs without modifying them.

## Call the Python function

No additional Python packages are needed.

```python
from drone_optimizer import optimize

points = [(x, y, 0) for y in range(0, 41, 10)
          for x in range(0, 61, 10)]
result = optimize(
    points,
    width=60,
    height=40,
    gcp_count=(3, 8),
    max_gcp_distance=35,
    altitudes=(30, 35, 40),
)
plan = result['plan']
if plan is not None:
    path = plan['path']
    photo_positions = plan['cams']
    control_points = plan['gcps']
```

All coordinates and distances are local metres. Direct Python callers can set `use_sample_bounds=True` to seed routes around their known terrain samples. Otherwise the supplied width and height retain their rectangular mission extent. The Python function also accepts `gcp_allowed(point)` for a hard placement filter and `surface_at(x,y)` for surface-aware GCP observation visibility. The Python docstring documents camera parameters, optional start/end transit positions, a separate simple flight boundary, terrain callbacks, progress callbacks, and the search budget. `plan` is null when the sampled search finds no accepted route. Python raises ValueError for invalid settings.

## GDOP Planner V2 legacy single-flight API

The flight search still produces its original route, photos, and GCP fields.
The comparison runs once on the accepted photos and uses the same candidates,
count, and measurement data for legacy greedy, regular grid, K-medoids,
constrained CVT, edge K-medoids, and edge CVT. The visualizer defaults to 12 fixed
GCPs. In count-search mode, all six methods use the accepted route's GCP count.

In **GCP network comparison**, select a network to view its coordinates, GCP
markers, and predicted coverage in 2D or 3D. The highest-ranked method opens by
default. The table shows coverage by distance to control, the fraction of all
cells meeting both uncertainty targets and the control-distance limit, P95
uncertainty, and network runtime. Heatmap layers use the calculated GDOP,
visibility, GSD, control distance, and uncertainty arrays. Download the comparison
JSON for ranks, settings, cell observations and method maps, or the cell CSV for
projected coordinates, map values and a selected-control flag. The flight CSV
and GCP CSV keep their existing columns. The GCP CSV uses the displayed network.

### Standalone Python and ArcGIS

Use `drone_optimizer.py` directly or call its run_arcgis_tool function. All
ArcPy calls are confined to that function. The optimizer takes local metric data and
can run in ordinary Python without ArcPy, a browser, a server, or additional
required packages. NumPy speeds up large clustering assignments when
available.

#### Optimizer inputs

Call `optimize(points, width=..., height=..., ...)`. Pass a projected
coordinate system in metres and a consistent vertical datum for the DTM,
DSM, GCPs and any boundaries. Subtract the same projected southwest origin
from every X and Y coordinate and keep Z in datum metres.

| Arguments | What to pass |
|---|---|
| `points`, `width`, `height` | Required. Finite `(x, y, z)` DTM samples in local metres and positive survey spans. Samples must lie inside the extents. Use a manageable planning grid for a large source raster. |
| `terrain_at`, `surface_at`, `gcp_allowed` | Optional callbacks. `terrain_at(x,y)` returns DTM elevation for flight clearance and route visibility. `surface_at(x,y)` returns DSM elevation for cover and comparison visibility. Return `None` for NoData. `gcp_allowed(point)` is an optional hard placement filter. |
| `ground`, `altitudes` | Reference elevation and iterable of candidate flight heights above it, in metres. Default reference is the lowest sample. Default height is 35 m. |
| `gcp_count`, `min_gcp_spacing`, `max_gcp_distance` | Fixed count or inclusive count range, minimum spacing in metres, and maximum distance from any evaluated point to its nearest GCP. Defaults are 3–12, 16 m, and one-third of the survey diagonal. |
| `camera`, `forward_overlap`, `side_overlap` | Camera overrides in a dictionary and overlap fractions. Camera keys are `sensor_width_mm`, `sensor_height_mm`, `focal_length_mm`, `image_width_px`, optional `image_height_px`, `interval_s`, and `heading_deg`. Both overlap defaults are 0.8. |
| `max_gsd`, `min_clearance`, `min_views`, `min_view_spread`, `max_gdop`, `max_photos` | Quality and capture limits. GSD is in metres per pixel, clearance in metres, and view spread in degrees. |
| `max_speed`, `min_speed`, `exposure_s`, `blur_pixels` | Speed in m/s, shutter exposure in seconds, and allowable image motion in pixels. |
| `boundary`, `flight_boundary`, `exclusions`, `start`, `end` | Local XY survey and flight polygons, GCP exclusion dictionaries with `x`, `y` and `radius`, and optional local XY transit endpoints. |
| `objective`, `max_route_evaluations`, `quality_distance_factor`, `use_sample_bounds` | Choose `distance`, `time`, `height`, `gcp_count`, or `observability`. Set a route-search budget per altitude. The observability objective defaults to a 1.6× distance cap. Sample bounds can seed routes around the known terrain. |
| `turn_radius`, `path_step`, `improvement_passes`, `on_progress` | Corner trim and path sample spacing in metres, refinement passes, and an optional progress callback that accepts a dictionary. |
| `comparison` | Leave as `None` for the original flight/GCP result. Pass `{}` to run the six-method comparison on the selected flight. Pass keyword overrides such as `horizontal_target=.05`, `vertical_target=.10`, `image_noise=.5`, or `monte_carlo=True` for research runs. |
| `oblique_pass`, `oblique_tilt`, `oblique_distance_factor` | Opt in to an added oblique strip. Tilt defaults to 25° from nadir and total distance is capped at 1.6× the baseline by default. |

`raster_surface(elevations, columns, rows, width, height, *, origin=(0,0), source=None)`
makes a callback from a flat array ordered south to north and west to east.
Width and height span the outer **cell centers**, and `origin` is the local
XY location of the southwest **cell center**. Set it independently for a DSM
whose extent or resolution differs from the DTM. `source` is an optional
provenance string copied into the result for a DSM.

#### ArcGIS Pro script-tool example

Create a script tool with these parameters in order: DTM (Raster Layer),
optional DSM (Raster Layer), output folder (Folder), enable oblique pass
(Boolean), and plan JSON (derived File output). Use single-band elevation
rasters, preproject them into the same metre-based CRS and vertical datum,
and retain enough raster coverage for the entire flight. The example uses
the existing ArcPy raster conversion and only samples the DTM points at
about 3 m intervals to keep route planning bounded. The callbacks still use
the source raster cells.

```python
from drone_optimizer import run_arcgis_tool
run_arcgis_tool()
```

For a Python toolbox (`.pyt`), use the tool's `Parameter` objects inside
`execute` instead of the script-tool input calls above.
[ArcPy script-tool parameters](https://pro.arcgis.com/en/pro-app/latest/arcpy/geoprocessing_and_python/setting-script-tool-parameters.htm)
[ArcPy RasterToNumPyArray](https://pro.arcgis.com/en/pro-app/latest/arcpy/functions/rastertonumpyarray-function.htm)

#### Outputs

| Field | Meaning |
|---|---|
| `result["points"]` | Evaluation samples in supplied order after survey-boundary clipping. Use these indices to join comparison arrays or GCP results. |
| `result["diagnostics"]` | Search counts, rejection reasons, optional surface-source label, and baseline/alternative oblique scores when requested. |
| `result["plan"]` | `None` when no route met the supplied constraints. Otherwise contains `path` (local XYZ route samples), `cams` (local XYZ capture positions), `gcps` and `gcp_indices` (flight-search baseline GCPs), distance, flight time, speed, and capture spacing. Add back the map origin to XY when creating ArcGIS features. |
| `plan["comparison"]` | With comparison enabled, contains per-cell geometry, ranks, winner, per-network predictions and maps. Find the winning control positions using `result["points"][i]` for each index in `plan["comparison"]["methods"][winner]["indices"]`. `winner` may be `None`. |
| `plan["capture_poses"]`, `plan["capture_distances_m"]` | Present when an oblique strip is selected. Each record is either nadir XYZ or oblique XYZ plus heading and tilt. Capture distances are cumulative metres along the route. |

The example writes the complete plan or rejection diagnostics to
`gdop-plan.json`, then writes `gcp-comparison.json` and
`gcp-comparison-cells.csv` for a successful plan. For square-cell planner
maps, `export_gcp_comparison(..., raster=True)` also writes ASCII rasters
with WKT sidecars. Use the CSV or JSON for rectangular planner grids.
For a flight you already have, pass the evaluation points and the camera
poses to `compare_gcps(points, cameras, terrain_at=..., surface_at=...)`
directly.

The comparison uses raster traversal on supplied grids, or sampled rays for
arbitrary height callbacks. A bare-earth DEM models terrain occlusion. A DSM
can include raised structures at the resolution of the supplied surface.
The known-camera pinhole model supplies GSD and local triangulation covariance
alongside weighted GDOP. GCP feasibility uses up to 15 degrees of slope,
at least six marker observations at up to 60 degrees incidence, marker width
of at least 10 pixels, plus the existing placement mask, exclusions and spacing.
The default marker is 25 cm wide and control survey noise is 2 cm per axis.
Rasters with incomplete data retain gaps, and coverage statistics are measured
over the supplied elevation cells.

The independent evaluator adds a regularized spatial datum/deformation model
to each cell's local triangulation covariance. Ranking favors coverage on
observable terrain, overall control coverage, target attainment, then the
worst target-normalized P95 and maximum distance to control. Predicted precision
depends on model assumptions about camera poses, control and image noise.
Validate achieved accuracy with independent field checkpoints.

Defaults are elevation weight 2, alpha 2, beta 0.3, perimeter allocation 33%,
image noise 0.5 px, and provisional horizontal and vertical 1-sigma targets of
5 cm and 10 cm. The visualizer defaults the comparison distance to one-third of
the survey diagonal unless a distance is entered. Optional research modes
increase placement refinement, run 100 Monte Carlo trials over sampled cells,
and test half and double the assumed control survey noise. They are available
under Advanced settings or as `refine=True`, `monte_carlo=True`, and
`sensitivity=True` in the Python comparison settings. Placement iterations and
swap shortlists are bounded. A method can report infeasible when its heuristic
cannot fill the requested budget under the placement constraints.

### Flight path optimization

**Improve observable terrain** compares the shortest accepted route with the
two single-grid orientations, full crosshatches, and sparse crosshatches. The
ordinary search keeps its budget. Up to four crosshatch trials per altitude
are evaluated in addition to that baseline search.
Candidates go through the existing flight, capture and placement checks. The
distance limit defaults to 1.6 times the shortest accepted route found in the
same search. Large surveys use a sample to shortlist routes, then evaluate the
baseline and the best four alternatives on every cell. The route comparison
prioritizes the observable fraction, then the fraction meeting both local
triangulation targets, then mean normalized uncertainty and route length.
The GCP comparison evaluates network uncertainty separately after flight
selection. The JSON cell output identifies missing surface data, covered ground,
blocked sightlines, insufficient views, and weak geometry.

For a terrain point q and a feasible camera pose c, the information contribution
is J(q,c)^T R^-1 J(q,c), where J is the pinhole projection Jacobian and R is the
image-noise covariance. Sum these contributions only for clear, in-frame views.
Rank-deficient sums indicate unobservable points. Where the sum is invertible,
its inverse estimates the local coordinate covariance. Perpendicular and
oblique views can improve this matrix by adding camera-to-target directions
different from those in the original pass.

A next step for flight optimization is to build a graph of feasible strip or
viewpoint segments and choose supplemental segments by marginal information
gain per added flight second. An example reward is the sum across terrain cells
of log det(I(q) + epsilon identity), where I is the cumulative camera
information matrix. A separate coverage term would prioritize cells that
transition from unobservable to observable. Recompute marginal gain after
adding each segment and enforce flight distance, photo count, clearance and
camera-angle constraints. Rejoining strips, terrain-following and changing
gimbal pitch require explicit path and camera-pose models.

Roberts et al. demonstrate budgeted, visibility-aware route optimization for
aerial reconstruction. Nesbit and Hugenholtz compare oblique and nadir capture
designs against terrestrial laser scanning in high-relief terrain. The grid and crosshatch objective uses fixed-nadir photos. Terrain-following
planning remains a research extension.
[Roberts et al.](https://graphics.stanford.edu/papers/aerial_scanning/)
[Nesbit and Hugenholtz](https://www.mdpi.com/2072-4292/11/3/239)

### Oblique supplemental pass

Enable **Evaluate an oblique photo pass** in Advanced settings, or call
`optimize(..., oblique_pass=True, oblique_tilt=25, oblique_distance_factor=1.6)`
from the existing standalone ArcGIS script. The options are independent of the
main route objective. A candidate keeps every original photo and adds an
inward-looking strip from a point on the baseline, including transit to the
strip and return to the same point before resuming the original route. The
search clips strips to contiguous sections with verified terrain clearance. It checks the existing flight
boundary, sampled DEM and known DSM clearance, distance and photo budgets, and
minimum capture spacing. The projection uses heading and tilt, and camera
observations outside the incidence and GSD limits contribute no information.
The supplemental time estimate uses traveled distance and planned flight speed,
with no aircraft turning or gimbal settling time added.

The comparison keeps the baseline GCP positions fixed across candidates.
For each cell with a prediction, loss is the larger of horizontal uncertainty
divided by its target and vertical uncertainty divided by its target, capped at
2. A cell without a prediction receives a loss of 2. The score is the reduction
in mean loss per added flight second. The report also gives target coverage and
mean horizontal and vertical uncertainty on cells observable in the baseline.
The highest positive scoring feasible strip is selected. A flight with no
positive candidate keeps its original route. The six-network comparison then
uses the selected flight poses.

The return object keeps XYZ arrays in `plan['cams']`. If a strip is selected,
`plan['capture_poses']` stores nadir XYZ and oblique XYZ/heading/tilt records,
and `plan['capture_distances_m']` stores actual capture positions along the
flight by arc length. Heading is clockwise from north and tilt is measured
from nadir. Flight CSV exports use the existing heading and tilt columns.
The JSON comparison includes the baseline, all strip trials, and selected
strip. Script tools can inspect `result['diagnostics']['oblique_pass']`
without enabling the six-network comparison.

### Spring Run surface recovery

The Spring Run survey offload includes uncompressed LAS tiles inside
`Spring_Run-Point_Cloud.zip`. With NumPy and Pillow available in the offline
asset-preparation environment:

```powershell
python repair_spring_run_surface.py "../Spring Run surface recovery" --visualizer-asset
```

The repair preserves existing DSM grid elevations. A NoData cell receives its
highest measured LAS elevation only when the original survey has points in
all four quadrants of that cell. The script checks the LAS coordinate system
and height datum against the planner and checks elevation alignment where the
two sources overlap. It writes a planner surface-grid JSON and an ArcGIS-ready
GeoTIFF. The visualizer loads a generated patch containing the 945 recovered
cells by default for Spring Run. Other sites, the original survey files,
the base `sites.js` data, and the GCP placement mask keep their original
values. There are still 343 missing DSM cells among the 1,212 evaluation cells.
Use the GeoTIFF as the ArcGIS script tool's optional DSM input. Omit
`--visualizer-asset` to generate only the GeoTIFF and JSON.

To reproduce the Spring Run comparison in the visualizer, choose the 48 MP
camera, a GCP count range of 3–12, 16 m spacing, 35–65 m flight heights,
1.5 cm/pixel maximum GSD, and the shortest-distance objective. Enable the
oblique pass and use a route-search budget of 25 per height. The original
full-resolution GCP placement mask is used with the repaired visibility grid.

In ArcGIS Pro, extract the LAS tiles, create a LAS dataset, and filter out
noise and withheld points. Use **LAS Dataset To Raster** with **Elevation**,
**Binning → Maximum**, and **Void Fill → None** to retain only point-supported
heights. Align the resulting grid horizontally and vertically to the original
DSM, check the overlap, and replace only original NoData where point support
is sufficient. Compare the project footprint with the [Virginia LiDAR
Download map](https://www.arcgis.com/home/item.html?id=9bb678dd241f4c4781d9774e0657a2c4)
to locate independent point-cloud tiles for any remaining gaps. Confirm
acquisition date, coverage, density, units and height datum before combining
surveys. A ground-only DEM cannot establish the height of canopy or buildings.
[Esri LAS Dataset To Raster documentation](https://pro.arcgis.com/en/pro-app/latest/tool-reference/conversion/las-dataset-to-raster.htm)

## Algorithm and limits

The pre-flight GDOP formula and fixed-count placement ranking follow Sharma et al., *GDOP-Based GCP Optimization for UAV Photogrammetry*, Section II-A equations 1–3 and II-B. Unit camera-to-point directions form A and the score is sqrt(trace(inverse(A transpose A))). The selector takes the lowest finite point scores, with the requested minimum spacing. Setting `min_gcp_spacing=0` gives the paper's unconstrained ranking on the supplied candidate set.

Count search, maximum distance to control, spacing, midpoint routing, 2-opt and rounded turns are project extensions. Midpoints are optional candidates, accepted when they improve the objective and preserve coverage. The shortest accepted candidate is reported with no global-optimum guarantee. The paper's post-flight and reconstruction experiments have not been reproduced here.

The camera is nadir with fixed yaw independent of travel direction. Its ideal footprint enforces the requested overlap conservatively along curved travel. Photos are spaced along the route, and speed respects camera interval and translation-blur limits. The capture budget applies to the actual photo locations. Corner rounding controls geometric trimming and does not certify an aircraft turn radius. Elevation is constant for each candidate mission.

Flight CSVs include both route samples and actual photo locations. `capture_photo=true` identifies photos, and joint elapsed times interpolate the turn-aware path schedule. GCP coordinates use EPSG:32618 and EGM96 heights for attached sites, or local metres for custom surveys. Targets are planning suggestions that require field surveying.

Distance to control and GDOP are planning metrics. Validate mapping accuracy with independent checkpoints. The sampled terrain model does not include trees, buildings, wind, launch/landing, acceleration, or battery stops.

## Record a model orbit

In 3D terrain, choose an orbit length (15, 30 or 60 seconds) and select **Record orbit · 1080p MP4**. The recording renders at 1920 × 1080 with a target of 30 fps and 12 Mbps, independently of the display size. It makes one full revolution at the current tilt and zoom, centers the model, and includes visible GCP, route and heatmap overlays. A preview appears over the map during recording; the original camera is preserved. Encoding and frame rate depend on the device.

Keep the tab visible until the MP4 downloads. **Cancel recording** discards the recording; hiding the tab also cancels it. Browsers without native MP4 encoding show an explanatory message rather than exporting a renamed WebM. No microphone or screen-capture permissions are required. Serve the app through localhost or HTTPS as usual.

Verification: `node orbit-recorder.test.cjs` checks lifecycle behavior with mocked browser APIs. `node verify-orbit.cjs` performs a real 15-second browser capture and cancellation test using the local Playwright setup; a local server on port 8033 is required.

## Files

- `drone_optimizer.py` is the standalone Python implementation.
- `planner_request.py` converts visualizer settings, placement masks, and surface grids to the function call.
- `gdop-heatmap.js` supplies the shared 2D/3D GDOP color scale.
- `prepare_placement.py` prepares DSM/DTM placement screening and surface-height grids.
- `python-worker.js` loads Pyodide and executes that same Python code.
- `python-planner.js` manages worker progress/cancellation and adapts results for drawing and CSV exports.
- `terrain-view.js` handles orbit controls, shaded ground terrain, and planning overlays.
- `mesh-surface.js` renders the original texture atlases and depth-tested scene geometry.
- `assets/meshes/` contains the reduced-detail mesh buffers, textures, and coordinate manifests.
- `prepare_meshes.py` rebuilds those assets from the original SLPK packages. It needs numpy, Pillow, and pyproj at build time, with no extra browser runtime libraries.
- `planner-ui.js`, `index.html`, and `planner.css` implement the visualizer.
- `sites.js` and `assets/` provide prepared terrain and map previews.
- The original JavaScript algorithm modules remain available for existing library callers and comparison tests. The visualizer uses the Python implementation.

## Verification

```sh
python verify_mesh_assets.py
python -m unittest -v
node optimizer.test.cjs
node network.test.cjs
node capture-planning.test.cjs
```

With Playwright and Chromium installed, `node verify-python.cjs` starts a temporary static server and checks the actual browser Python worker, count search, rounded route, capture exports, failure, cancellation/retry, and mobile layout. Set PLAYWRIGHT_MODULE and CHROMIUM_PATH when using bundled browser tools. The browser test needs internet access for Pyodide. `node verify-3d.cjs` checks original-mesh loading, ground-mode switching, real elevation ranges, mouse and touch controls, keyboard/reset, automatic 2D editing, the actual Python route overlay, and mobile layout. It uses the same browser environment variables. `node verify-placement.cjs` checks actual Spring Run targets against the prepared placement mask, surface-aware scores, heatmaps in both views, and settings invalidation. `node verify-route-extent.cjs` reproduces the Williams Island uneven-strip case and verifies the shortened route stays within the known terrain-sample bounds while preserving photo timing, screened GCPs, and the GDOP overlay. The older `verify.cjs` and `verify-capture.cjs` now expect the static server at port 8000, or GDOP_TEST_URL. Their existing bundled Playwright paths remain supported.

Adapted from https://github.com/quinteroer/gdop_planner.


## Search animation

Run **Find best plan** in 3D view to watch actual Python route trials. Orange dashed lines are waypoint routes before validation. Green lines are feasible candidates, not necessarily the winning route. Gold dots show selected GCPs; green/red dots show eligible/rejected ground candidates. Cyan rays connect the highlighted target to visible camera observations (at most 60 rays are drawn). The math panel shows the full observation matrix product, GDOP and route length for that candidate.

Use **Replay calculations**, **Pause replay**, the search-step slider, and 0.25/1/2/3-second step durations to review captured snapshots. Disable **Follow live search** to inspect a step while Python continues. Toggle **Show search geometry** off to inspect the final plan without trial overlays. Up to 240 recent snapshots are retained; intermediate trials are sampled and replay is not a trace of every arithmetic operation. Site or requirement changes clear playback.

Validation: `python -m unittest test_search_trace test_drone_optimizer test_planner_request`; `node verify-search.cjs` exercises live UI messages, math, scrub/replay, view switching and reset with a mocked worker result and offline asset routing. The Python trace test independently checks actual camera geometry and unchanged optimizer results.
