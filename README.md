# Flight and GCP Planner

The visualizer runs the callable Python geometric optimizer in a browser worker. It searches GCP-pair midpoints, reorders waypoints using nearest-neighbour and 2-opt, removes detours, and evaluates rounded turns. Visualizer route seeds cover the bounding extent of the supplied terrain samples rather than empty orthomosaic margins. Refinement evaluates the largest shortcuts first, distributes equal-gain attempts across the route, and reserves work for every feasible alternative. Every accepted route passes the sampled photo-coverage and GDOP checks.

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

Advanced settings control height range, clearance, minimum photo overlaps, shutter speed, speed, photo budget, corner rounding, and route checks per height. Increasing the search budget allows more refinement. The default objective is shortest distance. Fewest GCPs, flight time, and lowest height are also available. Changing requirements invalidates downloads until a new plan passes.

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

## GDOP Planner V2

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

Copy or import just `drone_optimizer.py` from the same ArcGIS script tool that
currently calls `optimize`. The standalone file needs neither a browser nor a
server. NumPy speeds up large clustering assignments when installed, with a
standard-library fallback. Existing callers can opt in by passing
`comparison={}`. Call `compare_gcps(points, cameras, ...)` directly to compare
networks on a flight that has already been planned.

```python
from drone_optimizer import optimize, raster_surface, export_gcp_comparison

# Reuse the script tool's projected DEM values in metres. Pass raster rows
# south to north and columns west to east, with None for NoData.
surface = raster_surface(dem_values, columns, rows, width_m, height_m)
result = optimize(points, width=width_m, height=height_m, terrain_at=surface,
                  gcp_count=12, comparison={})
if result["plan"]:
    export_gcp_comparison(result, output_folder, origin=(west_m, south_m),
                          crs=projected_wkt, vertical_datum=height_datum,
                          raster=True)
```

Width and height in the example span the outer **cell centers**, and the
origin is the southwest cell center. The ASCII raster export uses square cells
and writes WKT projection sidecars. Leave `raster=False` for rectangular grids
or scattered samples. Pass a `surface_at` callback or second raster to model
trees and structures when a DSM is available. The terrain and placement inputs
use the existing metric coordinate and mask contract. For direct comparison,
pass cells already clipped to the survey and use `boundary` to constrain
placements and define the perimeter.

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
python repair_spring_run_surface.py "../Spring Run surface recovery"
```

The repair preserves existing DSM grid elevations. A NoData cell receives its
highest measured LAS elevation only when the original survey has points in
all four quadrants of that cell. The script checks the LAS coordinate system
and height datum against the planner and checks elevation alignment where the
two sources overlap. It writes a planner surface-grid JSON and an ArcGIS-ready
GeoTIFF. The original rasters and the visualizer's shipped site are read-only
inputs. Use the repaired grid as a `surfaceGrid` override in the request
adapter or read the GeoTIFF into the existing ArcGIS tool surface input.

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

Flight CSVs include both route samples and actual photo locations. `capture_photo=true` identifies photos, and elapsed times use route arc length and constant speed. GCP coordinates use EPSG:32618 and EGM96 heights for attached sites, or local metres for custom surveys. Targets are planning suggestions that require field surveying.

Distance to control and GDOP are planning metrics. Validate mapping accuracy with independent checkpoints. The sampled terrain model does not include trees, buildings, wind, launch/landing, acceleration, or battery stops.

## Record a model orbit

In 3D terrain, choose an orbit length (15, 30 or 60 seconds) and select **Record orbit � 1080p MP4**. The recording renders at 1920 � 1080 with a target of 30 fps and 12 Mbps, independently of the display size. It makes one full revolution at the current tilt and zoom, centers the model, and includes visible GCP, route and heatmap overlays. A preview appears over the map during recording; the original camera is preserved. Encoding and frame rate depend on the device.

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
