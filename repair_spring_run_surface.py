"""Recover Spring Run planner DSM cells from the original ArcGIS survey LAS tiles.

Run with NumPy and Pillow in the offline asset preparation environment.
Original LAS and TIFF inputs are read-only. Never extrapolate across a void.
"""
import argparse
import json
from pathlib import Path
import struct
from zipfile import ZipFile

import numpy as np
from PIL import Image, TiffImagePlugin


ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parent / 'Site Scan Data and Model Photos' / 'Spring Run Presbyterian Church Site Scan Offload'


def tile_points(data):
    """Read the surveyed, uncompressed LAS 1.2 format 2 tiles with checked CRS."""
    if data[:4] != b'LASF' or data[24:26] != b'\x01\x02':
        raise ValueError('Expected a LAS 1.2 survey tile')
    header, offset, vlrs, fmt, stride, count = struct.unpack_from('<HIIBHI',data,94)
    if fmt != 2 or stride < 26 or offset+stride*count > len(data):
        raise ValueError('Expected uncompressed LAS point format 2')
    scales = struct.unpack_from('<3d',data,131)
    origin = struct.unpack_from('<3d',data,155)
    keys = {}
    for _ in range(vlrs):
        user,identifier,size = struct.unpack_from('<16sHH',data,header+2)
        if user.rstrip(b'\0') == b'LASF_Projection' and identifier == 34735:
            entries = struct.unpack_from(f'<{size//2}H',data,header+54)
            keys = {key:value for key,tag,quantity,value in zip(
                entries[4::4],entries[5::4],entries[6::4],entries[7::4]) if tag==0 and quantity==1}
        header += 54+size
    if (keys.get(3072),keys.get(4096),keys.get(3076),keys.get(4099)) != (32618,5773,9001,9001):
        raise ValueError('Expected UTM 18N and EGM96 elevations in metres')
    classification = np.ndarray((count,),dtype='u1',buffer=data,offset=offset+15,strides=(stride,))
    selected = np.isin(classification & 31,(1,2,3,4,5,6,9,17)) & ((classification & 128)==0)
    xyz = np.ndarray((count,3),dtype='<i4',buffer=data,offset=offset,strides=(stride,4))
    return xyz[selected]*scales+origin


def recover(site, archive, dsm_path):
    grid = site['surfaceGrid']
    size = grid['gridSize']
    west,south = site['west'],site['south']
    dx,dy = site['width']/(size-1),site['height']/(size-1)
    measured = np.full(size*size,-np.inf)
    quadrants = np.zeros(size*size,dtype='u1')
    with ZipFile(archive) as tiles:
        for file in tiles.namelist():
            if not file.lower().endswith('.las'):
                continue
            x,y,z = tile_points(tiles.read(file)).T
            x,y = (x-west)/dx,(y-south)/dy
            col,row = np.floor(x+.5).astype(int),np.floor(y+.5).astype(int)
            inside = (col>=0)&(row>=0)&(col<size)&(row<size)
            indices = row[inside]*size+col[inside]
            quadrant = (x[inside]>=col[inside]).astype('u1')+2*(y[inside]>=row[inside])
            np.maximum.at(measured,indices,z[inside])
            np.bitwise_or.at(quadrants,indices,np.left_shift(1,quadrant))
    original = np.array(grid['elevations'],dtype=float)
    # Require actual points in every quadrant of the planner cell. Leave
    # partially sampled flight edges and ditches unknown.
    support = quadrants==15
    patch = ~np.isfinite(original)&support
    overlap = np.isfinite(original)&support
    crosscheck = measured[overlap]-original[overlap]
    if not crosscheck.size or abs(np.median(crosscheck))>.5:
        raise ValueError('DSM/LAS overlap failed the elevation alignment check')
    repaired = np.where(patch,measured,original)
    n = site['gridSize']
    samples = np.array([round(i*(size-1)/(n-1)) for i in range(n)])
    evaluation = (samples[:,None]*size+samples).ravel()[np.isfinite(np.array(site['elevations'],dtype=float))]
    Image.MAX_IMAGE_PIXELS = None
    with Image.open(dsm_path) as image:
        raw = np.asarray(image)
        sx,sy,_ = image.tag_v2[33550]
        _,_,_,raw_west,raw_north,_ = image.tag_v2[33922]
        missing = float(image.tag_v2[42113])
        rows,cols = np.divmod(evaluation,size)
        ras_col = np.floor((west+cols*dx-raw_west)/sx).astype(int)
        ras_row = np.floor((raw_north-south-rows*dy)/sy).astype(int)
        centers = raw[ras_row,ras_col]
        raw_known = np.isfinite(centers)&(centers!=missing)
        previously_missing = ~np.isfinite(original[evaluation])
    report = dict(source=Path(archive).name,original_surface=Path(dsm_path).name,crs=site['crs'],
                  vertical_datum=site['verticalDatum'],support='LAS measurements in all four cell quadrants',
                  surface_grid_cells=original.size,surface_no_data_before=int(np.isnan(original).sum()),
                  surface_no_data_after=int(np.isnan(repaired).sum()),surface_cells_filled=int(patch.sum()),
                  ground_evaluation_cells=evaluation.size,ground_surface_no_data_before=int(previously_missing.sum()),
                  ground_surface_no_data_after=int(np.isnan(repaired[evaluation]).sum()),
                  ground_evaluation_cells_filled=int(patch[evaluation].sum()),
                  original_missing_evaluation_cells_with_valid_raw_dsm_center=int((previously_missing&raw_known).sum()),
                  overlap_cells=int(overlap.sum()),overlap_median_difference_m=float(np.median(crosscheck)),
                  overlap_abs_difference_p95_m=float(np.percentile(abs(crosscheck),95)),
                  original_known_cells_unchanged=bool(np.array_equal(repaired[np.isfinite(original)],
                                                                    original[np.isfinite(original)])))
    values = [round(float(z),4) if np.isfinite(z) else None for z in repaired]
    return {**grid,'elevations':values,'gapFill':report},report


def write_geotiff(path,site,grid):
    size = grid['gridSize']
    dx,dy = site['width']/(size-1),site['height']/(size-1)
    image = np.asarray(grid['elevations'],dtype=np.float32).reshape(size,size)[::-1]
    tags = TiffImagePlugin.ImageFileDirectory_v2()
    tags[33550] = (dx,dy,1.)
    tags[33922] = (0.,0.,0.,site['west']-dx/2,site['south']+site['height']+dy/2,0.)
    tags[34735] = (1,1,0,6,1024,0,1,1,1025,0,1,1,3072,0,1,32618,3076,0,1,9001,
                   4096,0,1,5773,4099,0,1,9001)
    tags[42113] = '-10000'
    Image.fromarray(np.where(np.isfinite(image),image,-10000)).save(path,tiffinfo=tags)


def write_visualizer_patch(path, site, grid):
    original = site['surfaceGrid']['elevations']
    patch = [[i,z] for i,z in enumerate(grid['elevations']) if z is not None and original[i] is None]
    bounds = [site[key] for key in ('west','south','width','height')]
    payload = dict(siteId=site['id'],gridSize=grid['gridSize'],bounds=bounds,
                   gapFill=grid['gapFill'],cells=patch)
    script = """/* Generated by repair_spring_run_surface.py. */
(() => {
  'use strict';
  const patch = PATCH_JSON;
  window.SURVEY_SITES = window.SURVEY_SITES.map(site => {
    const grid = site.surfaceGrid;
    if (site.id !== patch.siteId || grid?.gridSize !== patch.gridSize) return site;
    if ([site.west,site.south,site.width,site.height].some((value,i) => value !== patch.bounds[i])) return site;
    const elevations = grid.elevations.slice();
    for (const [index, elevation] of patch.cells) {
      if (elevations[index] === null) elevations[index] = elevation;
    }
    return {...site, surfaceGrid: {...grid, elevations, gapFill: patch.gapFill}};
  });
})();
"""
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(script.replace('PATCH_JSON',json.dumps(payload,separators=(',',':'))),encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--visualizer-asset',action='store_true')
    args = parser.parse_args()
    raw = (ROOT/'sites.js').read_text(encoding='utf-8')
    site = next(s for s in json.loads(raw.split('=',1)[1].strip().rstrip(';')) if s['id']=='spring-run')
    grid,report = recover(site,SOURCE/'Spring_Run-Point_Cloud.zip',SOURCE/'Spring_Run-DSM.tiff')
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'surface-grid.json').write_text(json.dumps(grid,allow_nan=False),encoding='utf-8')
    write_geotiff(args.output/'spring-run-repaired-dsm.tif',site,grid)
    if args.visualizer_asset:
        write_visualizer_patch(ROOT/'assets/surfaces/spring-run-recovery.js',site,grid)
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    main()
