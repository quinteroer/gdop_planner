/* Browser client and result adapter for the Python geometric optimizer. */
(function(root){
  'use strict';
  let worker=null,pending=null;
  function stop(message='Search canceled.') {
    worker?.terminate();worker=null;
    if(pending){pending.reject(Error(message));pending=null;}
  }
  function solve(request,onProgress){
    if(location.protocol==='file:')return Promise.reject(Error('Start the visualizer with python -m http.server 8000, then open http://localhost:8000.'));
    if(pending)return Promise.reject(Error('A search is already running.'));
    return new Promise((resolve,reject)=>{
      pending={resolve,reject,onProgress};
      try {worker??=new Worker('python-worker.js?v=efficiency-v4');}
      catch(error){pending=null;reject(error);return;}
      worker.onmessage=({data})=>{
        if(!pending)return;
        const message=typeof data==='string'?JSON.parse(data):data;
        if(message.type==='result'){const done=pending;pending=null;done.resolve(message.result);}
        else if(message.type==='error'){const done=pending;pending=null;done.reject(Error(message.message));}
        else pending.onProgress?.(message);
      };
      worker.onerror=()=>{stop('Python worker failed. Check internet access and reload the page.');};
      worker.postMessage(request);
    });
  }
  function adapt(result,state){
    const p=result.plan;if(!p)return null;
    let distance=0;
    const path=p.path.map((position,i)=>{
      if(i)distance+=Math.hypot(position[0]-p.path[i-1][0],position[1]-p.path[i-1][1]);
      return {position,capture:false,distance,elapsed:p.path_times_s?.[i]};
    });
    const strip=p.oblique_strip;
    if(strip)for(const point of path){
      if(point.distance>=strip.start_m-1e-7&&point.distance<=strip.end_m+1e-7){
        point.heading=strip.heading_deg;point.tilt=strip.tilt_deg;
      }
    }
    const samples=path.slice();
    p.cams.forEach((position,i)=>{
      const pose=p.capture_poses?.[i];
      path.push({position,capture:true,distance:p.capture_distances_m?.[i]??i*p.capture_spacing_m,
        heading:pose?.[3],tilt:pose?.[4]});
    });
    path.sort((a,b)=>a.distance-b.distance || Number(a.capture)-Number(b.capture));
    let segment=1;
    for(const point of path){
      if(!point.capture||!p.path_times_s)continue;
      while(segment<p.path.length-1&&samples[segment].distance<point.distance)segment++;
      const a=samples[segment-1],b=samples[segment];
      point.elapsed=a.elapsed+(b.elapsed-a.elapsed)*(point.distance-a.distance)/(b.distance-a.distance);
    }
    const merged=[];
    for(const point of path){
      if(merged.length&&Math.abs(merged.at(-1).distance-point.distance)<1e-7){
        if(point.capture)merged[merged.length-1]=point;
      }else merged.push(point);
    }
    return {state:{...state,altitude:p.altitude_m,numGcps:p.gcp_count},
      cams:p.cams,path:merged,points:result.points,
      gcps:{points:p.gcps,values:p.gcp_values??p.gcp_indices.map(i=>p.analysis[i].gdop),
        maxDistance:p.max_gcp_distance,meanGdop:p.mean_gdop,viewCounts:p.gcp_view_counts??p.gcp_indices.map(i=>p.analysis[i].views)},
      analysis:{values:p.analysis.map(v=>v.gdop),counts:p.analysis.map(v=>v.views),angles:p.analysis.map(v=>v.view_spread_deg)},
      comparison:p.comparison,clearance:p.clearance_m,heatmap:p.gdop_heatmap,placementAllowed:p.placement_allowed,
      route:{cleanup:p.cleanup,axis:p.camera_heading_deg,distance:p.distance_m,time:p.time_s,photos:p.cams.length,
        speed:p.speed_m_s,gsd:p.gsd_m,interval:p.photo_interval_s,rounded:p.rounded_turns},
      midpoints:p.gcp_pair_midpoints,midpointPassage:p.midpoint_passage,
      diagnostics:result.diagnostics};
  }
  root.PythonPlanner={solve,cancel:stop,adapt};
})(globalThis);
