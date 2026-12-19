/* Focused UI: one joint flight/GCP search, with optional map refinements. */
(() => {
  'use strict';
  const $=id=>document.getElementById(id),sites=window.SURVEY_SITES||[];
  const form=$('plannerForm'),canvas=$('mapCanvas'),ctx=canvas.getContext('2d');
  let viewMode='3d',orbitFrame=0;
  const terrainView=new TerrainView(canvas,()=>{
    if(!orbitFrame)orbitFrame=requestAnimationFrame(()=>{orbitFrame=0;draw();});
  });
  terrainView.setEnabled(true);
  new OrbitRecorder({view:terrainView,getScene:()=>viewMode==='3d'?terrainView.scene:null});
  const searchPlayback=new SearchPlayback(()=>draw());
  const defaults={minViews:4,minAngle:10,maxGeometry:10,blurPixels:.5,minSpeed:.3};
  let site=null,image=null,plan=null,boundary=null,exclusions=[],draft=[],transform=null,running=false,searchReport=null;
  const methodNames={legacy:'Flight-search baseline',greedy:'Legacy greedy',grid:'Regular grid',
    k_medoids:'K-medoids',cvt:'Constrained CVT',edge_k_medoids:'Edge K-medoids',edge_cvt:'Edge CVT'};
  let joint=null;
  const flightNames={lawnmower:'Lawnmower',sweep:'Aligned sweep',terrain:'Terrain spacing',
    cross:'Cross-grid',information:'Information strip',hybrid:'Hybrid'};
  const pairName=r=>flightNames[r.flight]+' / '+methodNames[r.method];
  function rejectionSummary(result){
    const labels={surface_nodata:'missing surface heights',terrain_nodata:'missing terrain heights',
      surface_clearance:'insufficient surface clearance',terrain_clearance:'insufficient terrain clearance',
      clearance:'height below clearance limit',gsd:'pixel size above limit',
      coverage_or_gdop:'insufficient views, spread or GDOP quality',photo_budget:'photo limit exceeded',
      flight_boundary:'outside flight boundary',rounded_boundary:'turn outside boundary',
      insufficient_open_ground:'too few open GCP locations',speed:'speed limits',seed_budget:'grid too large'};
    return Object.entries(result.diagnostics.rejections).sort((a,b)=>b[1]-a[1])
      .map(([key,count])=>count+' × '+(labels[key]||key)).join(' · ');
  }
  function plotEfficiency(rows){
    const svg=$('efficiencyPlot'),valid=rows.filter(r=>r.rank);
    svg.replaceChildren();
    svg.toggleAttribute('hidden',!valid.length);
    if(!valid.length)return;
    const times=valid.map(r=>r.time_s/60),areas=valid.map(r=>r.metrics.quality_area_m2);
    const xmin=Math.floor(Math.min(...times)),xmax=Math.max(xmin+1,Math.ceil(Math.max(...times)));
    const ymin=Math.floor(Math.min(...areas)),ymax=Math.max(ymin+1,Math.ceil(Math.max(...areas)));
    const x=r=>58+282*(r.time_s/60-xmin)/(xmax-xmin);
    const y=r=>178-145*(r.metrics.quality_area_m2-ymin)/(ymax-ymin);
    function add(tag,attrs,label,parent=svg){
      const node=document.createElementNS(svg.namespaceURI,tag);
      for(const [key,value] of Object.entries(attrs))node.setAttribute(key,value);
      if(label!=null)node.textContent=label;
      parent.append(node);return node;
    }
    add('text',{x:5,y:15},'Quality-weighted area (m²)');
    for(let i=0;i<=4;i++){
      const h=178-i*145/4;
      add('line',{x1:58,x2:340,y1:h,y2:h,stroke:'#d6e1ea'});
      add('text',{x:49,y:h+4,'text-anchor':'end'},Number((ymin+(ymax-ymin)*i/4).toPrecision(4)));
      add('text',{x:58+i*282/4,y:202,'text-anchor':'middle'},+(xmin+(xmax-xmin)*i/4).toFixed(2));
    }
    add('text',{x:199,y:223,'text-anchor':'middle'},'Flight time (min)');
    const front=valid.filter(r=>r.quality_pareto).sort((a,b)=>a.time_s-b.time_s);
    add('polyline',{points:front.map(r=>x(r)+','+y(r)).join(' '),fill:'none',stroke:'#07816e','stroke-width':2});
    for(const r of valid.slice().reverse()){
      const label='#'+r.rank+' '+pairName(r)+' · '+r.count+' GCPs · '+r.metrics.flight_efficiency.toFixed(1)+' m²/min';
      const circle=add('circle',{cx:x(r),cy:y(r),r:2+Math.sqrt(r.count)*1.5,
        'data-pair':r.flight+'/'+r.method,fill:r.quality_pareto?'#07816e':'#2366c6',
        'fill-opacity':.55,stroke:'white',role:'button',tabindex:0,'aria-label':label});
      add('title',{},label,circle);
      const select=()=>{$('jointSelect').value=circle.dataset.pair;inspectPair();};
      circle.addEventListener('click',select);
      circle.addEventListener('keydown',e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();select();}});
    }
  }
  function showMatrix(result,state){
    joint={result,state};
    const rows=result.matrix.rows.slice().sort((a,b)=>(a.rank??99)-(b.rank??99));
    $('jointPanel').hidden=false;
    $('jointWinner').textContent=rows[0].rank?
      'Best pair · '+pairName(rows[0])+' · '+rows.filter(r=>r.rank).length+' feasible.':
      'No qualifying pair. Expand the table to inspect rejection reasons.';
    if(result.matrix.unique_flights)$('jointWinner').textContent+=' '+result.matrix.unique_flights+' distinct flight paths.';
    plotEfficiency(rows);
    $('efficiencySummary').textContent='';
    if(result.matrix.objective==='balanced'&&rows[0].rank){
      $('jointWinner').textContent+=' Balanced minimum '+(100*result.matrix.coverage_floor).toFixed(2)+'% of all samples.';
    }
    const frontier=rows.filter(r=>r.pareto).sort((a,b)=>a.time_s-b.time_s);
    if(frontier.length){
      const options=[...new Set(frontier.map(r=>(r.time_s/60).toFixed(2)+' min at '+(100*r.metrics.target_fraction).toFixed(2)+'%'))];
      $('jointWinner').textContent+=' Best time and accuracy tradeoffs · '+options.join(' · ')+'.';
    }
    const summary=rejectionSummary(result);
    if(summary)$('jointWinner').textContent+=' Search rejections across routes and heights · '+summary;
    $('jointSelect').replaceChildren(...rows.filter(r=>r.metrics).map(r=>
      new Option((r.rank?'#'+r.rank:'Rejected')+' · '+pairName(r),r.flight+'/'+r.method)));
    $('jointSelect').disabled=!rows.some(r=>r.metrics);
    $('jointActive').textContent='';
    $('jointRows').replaceChildren(...rows.map(r=>{
      const tr=document.createElement('tr'),m=r.metrics;
      for(const v of [r.rank??'—',flightNames[r.flight],methodNames[r.method],r.count??"—",
        r.time_s?(r.time_s/60).toFixed(2):'—',r.photos??'—',
        m?(100*m.target_fraction).toFixed(1)+'%':'—',m?(100*m.coverage_fraction).toFixed(1)+'%':'—',
        m?m.flight_efficiency.toFixed(2):'—',m?m.mission_efficiency.toFixed(2):'—',
        m?.tail_m!=null?(100*m.tail_m).toFixed(2):'—',r.reason||(!r.retained?'Below balanced floor':r.quality_pareto?'Quality frontier':'Feasible')]){
        const td=document.createElement('td');td.textContent=v;tr.append(td);
      }
      return tr;
    }));
  }
  function inspectPair(){
    const [flight,method]=$('jointSelect').value.split('/');
    const {result,state}=joint,route=result.matrix.flights[flight];
    const ids=route.comparison.methods[method].indices;
    const p={...route,gcp_indices:ids,gcps:ids.map(i=>result.points[i]),gcp_count:ids.length};
    searchReport={...result.diagnostics,oblique_pass:p.oblique_report};
    plan=PythonPlanner.adapt({...result,plan:p,diagnostics:searchReport},state);
    plan.flight=flight;
    renderComparison(method);
  }
  $('jointSelect').addEventListener('change',inspectPair);
  $('jointSave').addEventListener('click',()=>download(JSON.stringify({coordinates:coordinates(),
    points:joint.result.points,...joint.result.matrix}),'survey-36.json','application/json'));
  const coordinates=()=>({origin_m:[site?.west??0,site?.south??0],crs:site?.crs??'local',
    vertical_datum:site?.verticalDatum??'local'});
  const number=id=>$(id).value.trim()===''?NaN:Number($(id).value);
  const dimensions=()=>({width:site?.width??number('siteWidth'),height:site?.height??number('siteHeight')});
  const ground=()=>site?.groundReference??0;
  const heading=axis=>typeof axis==='number'?axis:axis==='east-west'?90:0;
  function terrainAt(x,y){
    const {width,height}=dimensions();
    if(x<0||y<0||x>width||y>height)return null;
    if(!site)return 0;
    const n=site.gridSize,col=Math.round(x/width*(n-1)),row=Math.round(y/height*(n-1));
    return site.elevations[row*n+col];
  }
  function surfaceAt(x,y){
    const grid=site?.surfaceGrid;if(!grid)return terrainAt(x,y);
    const {width,height}=dimensions();if(x<0||y<0||x>width||y>height)return null;
    const n=grid.gridSize;return grid.elevations[Math.round(y/height*(n-1))*n+Math.round(x/width*(n-1))];
  }
  function placementAllowed(p){
    if(!site?.gcpPlacement)return true;
    const n=site.gridSize;return site.gcpPlacement.allowed[Math.round(p[1]/site.height*(n-1))*n+Math.round(p[0]/site.width*(n-1))];
  }
  function surfacePoints(){
    const {width,height}=dimensions(),n=site?.gridSize||26,points=[];
    for(let row=0;row<n;row++)for(let col=0;col<n;col++){
      const p=[col/(n-1)*width,row/(n-1)*height];
      const z=terrainAt(...p);if(z!==null&&CapturePlanning.inside(p,boundary))points.push([...p,z]);
    }
    return points;
  }
  function readSettings(){
    const state={...dimensions(),altitude:number('minAltitude'),fOverlap:number('minForward'),sOverlap:number('minSide'),
      sensorWidth:13.2,sensorHeight:8.8,focalLength:8.8,cameraProfile:$('cameraProfile').value,cameraOrientation:'shortAlong',
      numGcps:number('numGcps'),minSpacing:number('minSpacing'),boundary};
    const limits={minAltitude:number('minAltitude'),maxAltitude:number('maxAltitude'),minClearance:number('minClearance'),
      minForward:number('minForward'),maxForward:Math.min(90,number('minForward')+5),
      minSide:number('minSide'),maxSide:Math.min(85,number('minSide')+5),
      maxGdop:defaults.maxGeometry,maxPhotos:number('maxPhotos'),priority:$('priority').value,pathMode:'straight',
      searchHeadings:true,compareOrientations:false,acquisition:true,maxGsd:number('maxGsd')/100,
      maxSpeed:number('maxSpeed'),minSpeed:defaults.minSpeed,exposure:1/number('shutterDenominator'),blurPixels:defaults.blurPixels};
    return {state,limits};
  }
  function setStatus(text,error=false){$('optimizationStatus').textContent=text;$('optimizationStatus').classList.toggle('error',error);}
  function badge(text,kind=''){$('planBadge').textContent=text;$('planBadge').className='plan-badge '+kind;}
  function invalidate(message='Requirements changed. Find a new plan.'){
    searchPlayback.reset();
    joint=null;$('jointPanel').hidden=true;plan=null;searchReport=null;badge('Not optimized');setStatus(message);renderResults();draw();
  }
  function selectSite(){
    site=sites.find(s=>s.id===$('surveySelect').value)||null;boundary=null;exclusions=[];draft=[];image=null;
    $('mapTool').value='view';updateMapTool();$('mapToolStatus').textContent='';
    $('customDimensions').hidden=!!site;['siteWidth','siteHeight'].forEach(id=>$(id).disabled=!!site);
    $('mapTitle').textContent=site?.name||'Custom survey area';
    $('avoidTrees').disabled=!site?.gcpPlacement;
    $('placementHint').textContent=site?.gcpPlacement
      ?`DSM/DTM screening excludes raised cover over ${site.gcpPlacement.maxRaisedHeightM} m and keeps a ${site.gcpPlacement.bufferM} m buffer. GDOP always uses DSM visibility when surface data is available. Review targets in the field.`
      :'Automatic vegetation screening needs DSM and DTM data. Use manual exclusions for custom areas.';
    updateSiteInfo();invalidate('Ready when you are.');
    if(site){const next=new Image();image=next;next.onload=()=>{if(image===next)draw();};next.onerror=()=>{if(image===next){image=null;draw();}};next.src=site.image;}
  }
  function updateSiteInfo(){
    const {width,height}=dimensions();
    const elevations=site?site.elevations.filter(Number.isFinite):[0];
    $('terrainInfo').textContent=site
      ?`DTM ground elevations ${Math.min(...elevations).toFixed(1)} to ${Math.max(...elevations).toFixed(1)} m · ${site.verticalDatum} · ${site.gridSize} × ${site.gridSize} sampled grid. Gaps indicate missing terrain.`
      :'Custom area uses flat ground at 0 m.';
    const recovery=site?.surfaceGrid?.gapFill;
    if(recovery)$('terrainInfo').textContent+=` Spring Run DSM repair filled ${recovery.ground_evaluation_cells_filled} survey cells. ${recovery.ground_surface_no_data_after} still have missing surface data.`;
    $('surveyInfo').textContent=Number.isFinite(width)&&Number.isFinite(height)?`${width.toFixed(0)} × ${height.toFixed(0)} m${site?' · terrain loaded':''}`:'Enter the site dimensions.';
  }
  async function optimize(event){
    event.preventDefault();if(running)return;
    if(!form.checkValidity()){form.reportValidity();return;}
    if(draft.length){setStatus('Finish or cancel your boundary drawing before optimizing.',true);return;}
    const controls=[...form.querySelectorAll('input,select,button')],disabled=controls.map(c=>c.disabled);
    running=true;controls.forEach(c=>c.disabled=true);$('exportFlight').disabled=true;$('exportGcps').disabled=true;
    searchPlayback.reset();setViewMode('3d');$('mapEmpty').hidden=true;
    $('optimizeMission').firstElementChild.textContent='Finding your plan…';badge('Searching','busy');setStatus('Starting Python geometric route search…');$('cancelSearch').hidden=false;$('cancelSearch').disabled=false;
    const progress=$('searchProgress');progress.hidden=false;progress.removeAttribute('value');
    await new Promise(r=>setTimeout(r,30));
    try{
      const {state,limits}=readSettings(),points=surfacePoints();
      if(!points.length)throw Error('No usable terrain falls inside this boundary. Reset the boundary or choose a larger area.');
      const request={jointSearch:true,state,limits,points,ground:ground(),exclusions,
        gcpMode:$('gcpMode').value,minGcps:number('minGcps'),
        maxGcpDistance:$('gcpMode').value==='optimize'&&$('maxGcpDistance').value.trim()?number('maxGcpDistance'):null,
        setupMinutes:number('setupMinutes'),walkingMinutes:number('walkingMinutes'),
        retentionPercent:number('retentionPercent'),sampleArea:state.width*state.height/((site?.gridSize||26)-1)**2,
        requiredPercent:number('requiredPercent'),turnRadius:number('turnRadius'),searchBudget:number('searchBudget'),
        obliquePass:$('obliquePass').checked,
        comparison:{refine:$('comparisonRefine').checked,monte_carlo:$('comparisonMonteCarlo').checked,
          sensitivity:$('comparisonSensitivity').checked},
        checkTerrain:$('terrainSight').checked,
        avoidRaisedCover:$('avoidTrees').checked,
        placementGrid:site?.gcpPlacement?{gridSize:site.gridSize,allowed:site.gcpPlacement.allowed}:null,
        surfaceGrid:site?.surfaceGrid||null,
        terrainGrid:site?{gridSize:site.gridSize,elevations:site.elevations}:null};
      const result=await PythonPlanner.solve(request,message=>{
        if(message.stage==='counts'){
          setStatus('Checking '+flightNames[message.flight]+' · '+message.count+' GCPs across six methods…');
          return;
        }
        searchPlayback.add(message);
        if(message.type==='status')setStatus(message.message);
        else setStatus(`Checking geometric route ${message.evaluated_routes} at ${message.altitude_m} m…`);
      });
      if(!searchPlayback.frames.length)for(const frame of result.search_trace||[])searchPlayback.add(frame);
      if(!searchPlayback.frames.length)$('searchMath').textContent='No search snapshots received. Reload this page with Ctrl+Shift+R, then run Find best plan again. If this persists, check the search status for failed constraints.';
      showMatrix(result,state);
      plan=null;
      if(result.plan){
        inspectPair();
      }else{
        badge('No qualifying pair');
        const failed=[...new Set(result.matrix.rows.map(r=>r.reason).filter(Boolean))];
        setStatus('No qualifying pair. '+failed.join(' · ')+'. '+rejectionSummary(result),true);
      }
      renderResults();draw();
    }catch(error){setStatus(error.message,true);badge(plan?'Previous plan retained':'Check settings');}
    finally{
      running=false;controls.forEach((c,i)=>c.disabled=disabled[i]);progress.hidden=true;$('cancelSearch').hidden=true;
      $('optimizeMission').firstElementChild.textContent='Find best plan';$('exportFlight').disabled=!plan||!!plan.rejected;$('exportGcps').disabled=!plan||!!plan.rejected;
    }
  }
  function renderResults(){
    $('exportFlight').disabled=!plan||!!plan.rejected;$('exportGcps').disabled=!plan||!!plan.rejected;$('planDetails').hidden=!plan;
    $('mapEmpty').hidden=!!plan||draft.length>0||running;
    $('comparisonPanel').hidden=!plan?.comparison;
    if(!plan){
      ['resultTime','resultPhotos','resultHeight','resultGcps'].forEach(id=>$(id).textContent='—');
      $('resultPhotoDetail').textContent='Planned capture positions';$('resultGcpDetail').textContent='Selected by GDOP';
      $('planSummary').textContent='Set your requirements and select Find best plan to compare routes.';$('gcpRows').replaceChildren();$('planMetrics').replaceChildren();return;
    }
    if(plan.rejected)$('exportFlight').disabled=$('exportGcps').disabled=true;
    const r=plan.route,s=plan.state,g=plan.gcps;
    $('resultTime').innerHTML=`${(r.time/60).toFixed(1)} <em>min</em>`;$('resultPhotos').textContent=r.photos.toLocaleString();
    $('resultHeight').innerHTML=`${s.altitude.toFixed(0)} <em>m</em>`;$('resultGcps').textContent=g.points.length;
    $('resultPhotoDetail').textContent=`${(r.gsd*100).toFixed(2)} cm/pixel`;$('resultGcpDetail').textContent=`At least ${s.minSpacing} m apart`;
    $('planSummary').textContent=`${r.distance.toFixed(0)} m geometric route · ${r.rounded?'rounded turns':'angular turns'} · ${r.speed.toFixed(2)} m/s · fixed camera heading ${heading(r.axis)}°. Geometric coverage checked at ${plan.points.length} ground samples.`;
    if(r.cleanup){
      const a=r.cleanup;
      $('planSummary').textContent+=' '+(a.oblique_locked?'Oblique strip held fixed.':
        'Route cleanup · '+a.before_m.toFixed(1)+' → '+r.distance.toFixed(1)+' m · '+a.saved_m.toFixed(1)+' m saved.')+
        ' Time assumes 2 m/s² acceleration and braking, excluding takeoff and landing.';
    }
    const bounds=searchReport.survey_bounds_m;
    const metrics=[['Survey sample extent',`${(bounds[2]-bounds[0]).toFixed(0)} × ${(bounds[3]-bounds[1]).toFixed(0)} m`],['Route alternatives refined',searchReport.refinement_checks.filter(v=>v.checks>0).length],['Minimum terrain clearance',plan.clearance.toFixed(1)+' m'],['Maximum distance to a GCP',g.maxDistance.toFixed(1)+' m'],['Mean GCP GDOP',g.meanGdop.toFixed(3)],['GCP surface visibility',searchReport.gcp_surface_visibility?'DSM checked':'Ground geometry only'],['Minimum GCP photo views',Math.min(...g.viewCounts)],['Minimum usable views',Math.min(...plan.analysis.counts)],['Minimum viewing spread',Math.min(...plan.analysis.angles).toFixed(1)+'°'],['Geometric routes checked',searchReport.evaluated_routes],['Midpoint tours attempted',searchReport.midpoint_routes_attempted],['Initial grid distance',searchReport.shortest_grid_seed_m?.toFixed(0)+' m'],['Search limit',searchReport.evaluation_budget_per_altitude+' checks per height']];
    $('planMetrics').replaceChildren(...metrics.map(([key,value])=>{const d=document.createElement('div'),dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=key;dd.textContent=value;d.append(dt,dd);return d;}));
    $('coordinateInfo').textContent=site?`${site.crs} · ${site.verticalDatum} heights. Suggested locations; survey these coordinates in the field.`:'Local coordinates in metres from the southwest corner. Suggested locations, not surveyed control.';
    $('gcpRows').replaceChildren(...g.points.map((p,i)=>{const tr=document.createElement('tr');[i+1,p[0]+(site?.west||0),p[1]+(site?.south||0),p[2]].forEach((v,j)=>{const td=document.createElement('td');td.textContent=j===0?String(v):v.toFixed(3);tr.append(td);});return tr;}));
  }
  function renderComparison(method){
    const data=plan.comparison;if(!data)return;
    $('comparisonMethod').replaceChildren(...Object.keys(data.methods).filter(k=>data.methods[k].metrics).map(id=>new Option(methodNames[id],id)));
    $('comparisonMethod').value=method||data.winner;
    const {horizontal_target_m:h,vertical_target_m:v,max_distance_m:radius}=data.settings;
    const percent=value=>value==null?'—':`${(value*100).toFixed(1)}%`;
    const cm=value=>value==null?'—':`${(value*100).toFixed(1)} cm`;
    const winner=data.winner?`${methodNames[data.winner]} ranked first.`:'No method met the comparison placement constraints.';
    $('comparisonSummary').textContent=`${winner} ${data.eligible_count} eligible cells. ${percent(data.observable_fraction)} of cells have usable triangulation geometry. Control radius is ${radius.toFixed(1)} m. Predicted 1-sigma targets are ${cm(h)} horizontal and ${cm(v)} vertical. Shared analysis took ${data.geometry_runtime_s.toFixed(2)} s.`;
    const reasons={surface_no_data:'missing surface data',ground_under_surface:'ground below the modeled surface',
      blocked_sightlines:'blocked or unknown sightlines',no_usable_footprint:'outside usable photo footprints',
      too_few_usable_views:'too few usable views',weak_camera_geometry:'weak camera geometry'};
    const gaps=Object.entries(data.unobservable_reasons||{}).sort((a,b)=>b[1]-a[1]);
    const explanation=gaps.map(([reason,n])=>`${n.toLocaleString()} ${reasons[reason]}`).join(' · ');
    const estimates=data.observable_fraction<.95?' P95 is unavailable when fewer than 95% of cells have estimates.':'';
    $('observationSummary').textContent=explanation?`Observation gaps · ${explanation}.${estimates}`:'';
    const flight=searchReport.flight_geometry;
    $('flightGeometrySummary').hidden=!flight;
    if(flight){
      const strategy={baseline:'the baseline route',single_grid:'a single grid',crosshatch:'a crosshatch',
        sparse_crosshatch:'a sparse crosshatch'};
      const baseline=flight.finalists[0];
      $('flightGeometrySummary').textContent=`Flight search selected ${strategy[flight.selected_strategy]} from ${flight.screened_candidates} options. Observable cells changed from ${percent(baseline.observable_fraction)} to ${percent(data.observable_fraction)}.`;
    }
    const oblique=searchReport.oblique_pass,selected=oblique?.selected;
    const preciseCm=value=>value==null?'unavailable':`${(value*100).toFixed(2)} cm`;
    $('obliqueSummary').hidden=!oblique;
    if(oblique){
      $('obliqueSummary').textContent=selected
        ?`Oblique pass · ${selected.side} strip at ${selected.tilt_from_nadir_deg}° from nadir. Adds ${selected.added_time_s.toFixed(0)} s and ${selected.added_photos} photos. Fixed-control target coverage ${percent(oblique.baseline.target_fraction)} to ${percent(selected.target_fraction)}. Mean predicted vertical uncertainty on common observable cells ${preciseCm(oblique.baseline.vertical_mean_m)} to ${preciseCm(selected.vertical_mean_m)}. Accuracy gain ${selected.accuracy_gain_per_s.toExponential(2)} normalized loss per added second.`
        :oblique.candidates.some(candidate=>candidate.status==='compared')
          ?'Oblique pass · The original flight was retained. No scored strip improved predicted accuracy.'
          :'Oblique pass · The original flight was retained. No candidate satisfied the terrain, connection, and capture constraints.';
    }
    $('comparisonRows').replaceChildren(...[...data.ranking,...Object.keys(data.methods).filter(id=>!data.ranking.includes(id))].map(id=>{
      const entry=data.methods[id],m=entry.metrics||{},row=document.createElement('tr');
      for(const value of [entry.rank??'—',methodNames[id],m.coverage_fraction==null?entry.reason:percent(m.coverage_fraction),
        percent(data.observable_fraction),percent(m.target_fraction),cm(m.horizontal_p95_m),cm(m.vertical_p95_m),`${entry.runtime_s.toFixed(3)} s`]){
        const td=document.createElement('td');td.textContent=value;row.append(td);
      }
      return row;
    }));
    displayNetwork();
  }
  function displayNetwork(){
    if(!plan?.comparison)return;
    const entry=plan.comparison.methods[$('comparisonMethod').value];
    if(entry?.status==='complete'){
      $('jointSelect').value=plan.flight+'/'+$('comparisonMethod').value;
      $('jointActive').textContent=entry.reason?'Rejected · '+entry.reason:'Showing '+flightNames[plan.flight]+' · '+entry.count+' GCPs';
      if(entry.swap_from)$('jointActive').textContent+=' · Refined by one GCP swap';
      const metric=entry.metrics;
      const active=joint.result.matrix.rows.find(r=>r.flight===plan.flight&&r.method===$('comparisonMethod').value);
      $('efficiencySummary').textContent=metric.quality_area_m2.toFixed(1)+' weighted m² · '+metric.flight_efficiency.toFixed(1)+
        ' m²/flight min · '+metric.mission_efficiency.toFixed(1)+' m²/mission min · '+metric.mission_minutes.toFixed(2)+' min including field time.'+
        (active?.marginal_m2_min!=null?' Gain over the previous faster frontier point is '+active.marginal_m2_min.toFixed(1)+' weighted m² per extra flight minute.':'')+
        (active?.retained===false?' Below the balanced coverage minimum.':'');
      for(const dot of $('efficiencyPlot').querySelectorAll('circle'))dot.classList.toggle('selected',dot.dataset.pair===$('jointSelect').value);
      const surface=plan.comparison.surface_observable_fraction;
      if(surface!=null)$('jointActive').textContent+=' · Observable ground '+(100*plan.comparison.observable_fraction).toFixed(1)+'% · Observable DSM surface '+(100*surface).toFixed(1)+'% of all samples. Only ground counts toward accuracy.';
      $('countRows').replaceChildren(...(entry.counts||[]).map(e=>{
        const row=document.createElement('tr');
        for(const value of [e.count,e.metrics?(100*e.metrics.target_fraction).toFixed(2)+'%':'—',
          e.metrics?e.metrics.flight_efficiency.toFixed(2):'—',e.metrics?e.metrics.mission_efficiency.toFixed(2):'—',
          e.metrics?(100*e.metrics.tail_m).toFixed(2):'—',e.reason||(e.count===entry.count?'Selected':'Feasible')]){
          const td=document.createElement('td');td.textContent=value;row.append(td);
        }
        return row;
      }));
      plan.rejected=!!entry.reason;
      const partial=entry.metrics.target_fraction<1;
      badge(entry.reason?'Rejected':partial?'Partial coverage':'Plan ready',partial||entry.reason?'':'ready');
      setStatus((entry.reason?entry.reason+'. ':'')+pairName({flight:plan.flight,method:$('comparisonMethod').value})+
        ' · '+(100*entry.metrics.target_fraction).toFixed(1)+'% of survey samples meet predicted accuracy targets.'+
        (partial?' Review observation gaps before using this plan.':''),partial||!!entry.reason);
      plan.state.numGcps=entry.count;
      const points=entry.indices.map(i=>plan.points[i]);
      const values=entry.indices.map(i=>plan.comparison.cells[i].weighted_gdop);
      plan.gcps={points,values,meanGdop:values.reduce((a,b)=>a+b,0)/values.length,
        maxDistance:entry.metrics.max_gcp_distance_m,
        viewCounts:entry.indices.map(i=>plan.comparison.cells[i].visible_views)};
      plan.midpoints=points.flatMap((a,i)=>points.slice(i+1).map(b=>a.map((v,j)=>(v+b[j])/2)));
    }else{
      plan.gcps=plan.legacyGcps;plan.midpoints=plan.legacyMidpoints;
    }
    const key=$('comparisonMap').value;
    plan.networkMaps=entry?.maps;
    plan.heatmapLayer=key;
    plan.heatmap=entry?.maps?.[key]?.map(v=>typeof v==='boolean'?Number(v):v)||
      (Object.hasOwn(plan.comparison.cells[0],key)?plan.comparison.cells.map(cell=>cell[key]):null);
    renderResults();draw();
  }
  $('comparisonMethod').addEventListener('change',displayNetwork);
  $('comparisonMap').addEventListener('change',()=>{
    $('showGdop').checked=true;displayNetwork();
  });
  function setViewMode(mode){
    if(mode==='3d'&&$('mapTool').value!=='view'){
      draft=[];$('mapTool').value='view';updateMapTool();renderResults();
    }
    viewMode=mode;terrainView.setEnabled(mode==='3d');
    $('view3d').setAttribute('aria-pressed',String(mode==='3d'));
    $('view2d').setAttribute('aria-pressed',String(mode==='2d'));
    $('resetView').disabled=mode==='2d';$('surfaceStatus').hidden=mode==='2d';
    canvas.parentElement.querySelector('.north-marker').hidden=mode==='3d';
    $('viewInstructions').textContent=mode==='3d'
      ?'Drag to orbit · Scroll or pinch to zoom · Shift-drag or two fingers to pan'
      :'Top-down map · Draw boundaries and GCP exclusions using Advanced settings';
    canvas.setAttribute('aria-label',mode==='3d'
      ?'3D terrain, flight path and GCPs. Drag or use arrow keys to orbit. Scroll or use plus and minus to zoom. Zero resets.'
      :'Top-down survey boundary, flight path and numbered GCP locations');
    draw();
  }
  function draw(){
    const heatRange=GdopHeatmap.range(plan?.heatmap,plan?.heatmapLayer);
    $('gdopLegend').hidden=!$('showGdop').checked;
    const layer=$('comparisonMap'),label=layer.selectedOptions[0].textContent;
    $('gdopLegend').textContent=layer.value==='within_targets'&&plan?.networkMaps
      ?'Green means both accuracy targets and the control-distance limit are met. Red means at least one limit is exceeded.'
      :heatRange?`${label} · ${heatRange.min.toPrecision(3)} to ${heatRange.max.toPrecision(3)}${layer.value.endsWith('_m')?' m':''}. ${['visible_views','surface_views'].includes(layer.value)?'Green is more views.':'Green is lower.'} Gray marks missing estimates.`
      :plan?'Select a ranked network to view its control and accuracy maps.':'Run Find best plan to calculate the heatmap.';
    const originalMesh=$('surfaceModel').value==='mesh'&&site?.sceneMesh;
    $('surfaceModel').disabled=viewMode==='2d'||!site?.sceneMesh;
    $('verticalScale').disabled=viewMode==='2d'||!!originalMesh;
    if(originalMesh){$('verticalScale').value='1';terrainView.exaggeration=1;}
    terrainView.model=$('surfaceModel').value;
    if(viewMode==='3d'){
      transform=null;
      const {width,height}=dimensions();
      if(Number.isFinite(width)&&Number.isFinite(height)&&width>0&&height>0)
        terrainView.render({site,width,height,image,plan,boundary,exclusions,terrainAt,surfaceAt,placementAllowed,searchFrame:searchPlayback.frame,
          showGdop:$('showGdop').checked,showPlacement:$('showPlacement').checked,
          showCoverage:$('showCoverage').checked,showMidpoints:$('showMidpoints').checked});
      else{ctx.setTransform(1,0,0,1,0,0);ctx.clearRect(0,0,canvas.width,canvas.height);terrainView.surfaceRenderer.canvas.hidden=true;}
      $('surfaceStatus').textContent=terrainView.status;
      return;
    }
    const box=canvas.getBoundingClientRect(),w=box.width,h=box.height,dpr=window.devicePixelRatio||1;
    if(!w||!h)return;
    canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
    const {width,height}=dimensions();if(!(width>0&&height>0&&Number.isFinite(width)&&Number.isFinite(height))){transform=null;return;}
    const margin=30,scale=Math.max(.001,Math.min((w-2*margin)/width,(h-2*margin)/height)),x=(w-width*scale)/2,y=(h-height*scale)/2;
    transform={x,y,scale,height};const px=p=>[x+p[0]*scale,y+(height-p[1])*scale];
    if(image?.complete&&image.naturalWidth){ctx.drawImage(image,x,y,width*scale,height*scale);ctx.fillStyle='#0d233324';ctx.fillRect(x,y,width*scale,height*scale);}
    else{
      ctx.strokeStyle='#6689a119';ctx.lineWidth=1;const step=Math.max(10,Math.ceil(Math.max(width,height)/12/10)*10);
      for(let i=0;i<=width;i+=step){ctx.beginPath();ctx.moveTo(...px([i,0]));ctx.lineTo(...px([i,height]));ctx.stroke();}
      for(let i=0;i<=height;i+=step){ctx.beginPath();ctx.moveTo(...px([0,i]));ctx.lineTo(...px([width,i]));ctx.stroke();}
    }
    function line(points,color,dash=[],closed=false){if(!points.length)return;ctx.beginPath();ctx.setLineDash(dash);points.forEach((p,i)=>{if(i)ctx.lineTo(...px(p));else ctx.moveTo(...px(p));});if(closed)ctx.closePath();ctx.strokeStyle=color;ctx.lineWidth=1.5;ctx.stroke();ctx.setLineDash([]);}
    line([[0,0],[width,0],[width,height],[0,height]],'#7997ad80',[],true);
    if(boundary)line(boundary,'#b8f4df',[],true);
    if($('showPlacement').checked||($('showGdop').checked&&plan)){
      const points=plan?.points||surfacePoints();
      const size=Math.max(2,scale*Math.min(width,height)/(site?.gridSize-1||25)*.9);
      points.forEach((p,i)=>{
        if($('showGdop').checked&&plan)ctx.fillStyle=GdopHeatmap.color(plan.heatmap?.[i],heatRange);
        else{if(placementAllowed(p))return;ctx.fillStyle='rgba(242,132,109,.45)';}
        const [a,b]=px(p);ctx.fillRect(a-size/2,b-size/2,size,size);
        if($('showPlacement').checked&&$('showGdop').checked&&!placementAllowed(p)){
          ctx.strokeStyle='#ed866a';ctx.lineWidth=.8;ctx.strokeRect(a-size/2,b-size/2,size,size);
        }
      });
    }
    if(plan&&$('showCoverage').checked){
      const size=Math.max(2,scale*Math.max(width,height)/(site?.gridSize||26)*.8);
      plan.points.forEach((p,i)=>{const gap=plan.networkMaps?!plan.networkMaps.control_covered[i]:plan.analysis.counts[i]<defaults.minViews||plan.analysis.angles[i]<defaults.minAngle;if($('showGdop').checked&&!gap)return;ctx.fillStyle=gap?'#ff8f80a0':'#6cda9c38';const [a,b]=px(p);ctx.fillRect(a-size/2,b-size/2,size,size);});
    }
    if(plan){
      // Path only: individual photo dots obscure the route at survey scale.
      line(plan.path.map(p=>p.position),'#081b33aa');ctx.lineWidth=1.3;line(plan.path.map(p=>p.position),'#8bc0ffcf');
      const start=px(plan.cams[0]);ctx.fillStyle='#b9dbff';ctx.beginPath();ctx.arc(...start,4,0,2*Math.PI);ctx.fill();
    }
    exclusions.forEach(e=>{const [a,b]=px([e.x,e.y]);ctx.beginPath();ctx.arc(a,b,e.radius*scale,0,Math.PI*2);ctx.fillStyle='#e77c6b30';ctx.fill();ctx.lineWidth=1.5;ctx.strokeStyle='#f59888';ctx.setLineDash([4,3]);ctx.stroke();ctx.setLineDash([]);});
    if(plan&&$('showMidpoints').checked)plan.midpoints.forEach(p=>{
      const [a,b]=px(p);ctx.strokeStyle='#81f7e4';ctx.lineWidth=1.5;
      ctx.beginPath();ctx.arc(a,b,4,0,Math.PI*2);ctx.stroke();
    });
    if(plan)plan.gcps.points.forEach((p,i)=>{
      const [a,b]=px(p);ctx.shadowColor='#07182570';ctx.shadowBlur=6;ctx.fillStyle='#f4c768';ctx.strokeStyle='#fff0bb';ctx.lineWidth=1.5;
      ctx.beginPath();ctx.arc(a,b,11,0,Math.PI*2);ctx.fill();ctx.stroke();ctx.shadowBlur=0;
      ctx.fillStyle='#3b341f';ctx.font='600 11px Segoe UI, sans-serif';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(i+1,a,b+.5);
    });
    if(draft.length){line(draft,'#b8f4df',[5,4],draft.length>2);draft.forEach(p=>{ctx.fillStyle='#d9fff1';ctx.beginPath();ctx.arc(...px(p),4,0,Math.PI*2);ctx.fill();});}
    // Metre scale, rounded down to a useful length.
    const ideal=Math.min(width/4,100/scale),power=10**Math.floor(Math.log10(ideal)),length=[5,2,1].map(n=>n*power).find(n=>n<=ideal)||power;
    ctx.strokeStyle='#d3e1ed';ctx.lineWidth=1.5;ctx.beginPath();ctx.moveTo(20,h-20);ctx.lineTo(20+length*scale,h-20);ctx.stroke();ctx.font='10px Segoe UI, sans-serif';ctx.fillStyle='#d3e1ed';ctx.textAlign='left';ctx.fillText(length+' m',20,h-30);
  }
  function updateMapTool(){
    const mode=$('mapTool').value;if(mode!=='view'&&viewMode!=='2d')setViewMode('2d');$('boundaryActions').hidden=mode!=='boundary';$('excludeOptions').hidden=mode!=='exclude';
    canvas.classList.toggle('editing',mode!=='view');canvas.parentElement.classList.toggle('editing',mode!=='view');
    $('mapToolHint').textContent=mode==='boundary'?'Click at least three corners on the map, then Use boundary. Transit can cross outside this imaging boundary.':mode==='exclude'?'Click the map to keep GCPs away from water, unstable ground or inaccessible areas. Exclusions do not change the flight path.':'Refine the survey area or avoid unsuitable GCP locations.';
  }
  function download(content,name,type){
    const url=URL.createObjectURL(new Blob([content],{type})),a=document.createElement('a');
    a.href=url;a.download=(site?.id||'custom')+'-'+name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
  }
  function exportCsv(rows,name){download(rows.join('\n'),name+'.csv','text/csv');}
  $('exportComparison').addEventListener('click',()=>{
    if(!plan?.comparison)return;
    download(JSON.stringify({coordinates:coordinates(),points:plan.points,comparison:plan.comparison,oblique_pass:plan.diagnostics.oblique_pass}),
      'gcp-comparison.json','application/json');
  });
  $('exportComparisonCells').addEventListener('click',()=>{
    if(!plan?.comparison)return;
    const {origin_m:[x,y]}=coordinates(),c=plan.comparison;
    const shared=['surface_views','surface_gdop','weighted_gdop','visible_views','occluded_views','marker_views','gsd_m','slope_deg','eligible','observable','unobservable_reason'];
    const fields=['nearest_gcp_m','horizontal_sigma_m','vertical_sigma_m','within_targets','control_covered'];
    const rows=[['method','x_m','y_m','z_m',...shared,'selected',...fields].join(',')];
    for(const [id,entry] of Object.entries(c.methods)){
      const selected=new Set(entry.indices);
      plan.points.forEach((p,i)=>rows.push([id,p[0]+x,p[1]+y,p[2],...shared.map(key=>c.cells[i][key]),
        selected.has(i),...fields.map(key=>entry.maps?.[key][i])].join(',')));
    }
    exportCsv(rows,'gcp-comparison-cells');
  });
  $('exportGcps').addEventListener('click',()=>{
    if(!plan)return;const rows=['id,easting_m,northing_m,elevation_m,visible_geometry_score,crs,vertical_datum'];
    plan.gcps.points.forEach((p,i)=>rows.push(['GCP'+(i+1),(p[0]+(site?.west||0)).toFixed(3),(p[1]+(site?.south||0)).toFixed(3),p[2].toFixed(3),plan.gcps.values[i].toFixed(6),site?.crs||'local',site?.verticalDatum||'local'].join(',')));exportCsv(rows,'gcps');
  });
  $('exportFlight').addEventListener('click',()=>{
    if(!plan)return;const rows=['waypoint_id,capture_photo,easting_m,northing_m,camera_elevation_m,crs,vertical_datum,elapsed_estimate_s,footprint_heading_deg,tilt_from_nadir_deg,cruise_speed_mps,nominal_photo_interval_s'];
    plan.path.forEach((p,i)=>{const c=p.position,elapsed=p.elapsed??p.distance/plan.route.speed;
      rows.push([i+1,p.capture,(c[0]+(site?.west||0)).toFixed(3),(c[1]+(site?.south||0)).toFixed(3),c[2].toFixed(3),site?.crs||'local',site?.verticalDatum||'local',elapsed.toFixed(3),p.heading??heading(plan.route.axis),p.tilt??0,plan.route.speed.toFixed(3),plan.route.interval].join(','));});exportCsv(rows,'flight');
  });
  $('view3d').addEventListener('click',()=>setViewMode('3d'));
  $('view2d').addEventListener('click',()=>setViewMode('2d'));
  $('resetView').addEventListener('click',()=>{terrainView.reset();draw();});
  $('surfaceModel').addEventListener('change',draw);
  $('verticalScale').addEventListener('change',()=>{terrainView.exaggeration=number('verticalScale');draw();});
  canvas.addEventListener('dblclick',()=>{if(viewMode==='3d'){terrainView.reset();draw();}});
  $('cancelSearch').addEventListener('click',()=>PythonPlanner.cancel());
  $('showMidpoints').addEventListener('change',draw);
  $('showGdop').addEventListener('change',draw);
  $('showPlacement').addEventListener('change',draw);
  function updateCountMode(){
    const fixed=$('gcpMode').value==='fixed';
    $('countRange').hidden=fixed;$('minGcps').disabled=fixed;
    $('gcpCountLabel').textContent=fixed?'GCP count':'Maximum GCPs';
  }
  $('gcpMode').addEventListener('change',updateCountMode);updateCountMode();
  form.addEventListener('submit',optimize);
  form.addEventListener('invalid',event=>{if(event.target.closest('.advanced'))$('advancedSettings').open=true;},true);
  form.querySelectorAll('input,select').forEach(input=>input.addEventListener('input',()=>{
    if(running||['surveySelect','mapTool','excludeRadius'].includes(input.id))return;
    if(['siteWidth','siteHeight'].includes(input.id)){boundary=null;exclusions=[];draft=[];updateSiteInfo();}
    invalidate();
  }));
  $('surveySelect').addEventListener('change',selectSite);
  $('showCoverage').addEventListener('change',()=>{$('coverageKey').hidden=!$('showCoverage').checked;draw();});
  $('mapTool').addEventListener('change',()=>{draft=[];updateMapTool();renderResults();draw();});
  canvas.addEventListener('click',event=>{
    if(running||!transform)return;const mode=$('mapTool').value;if(mode==='view')return;
    const rect=canvas.getBoundingClientRect(),{x,y,scale,height}=transform,p=[(event.clientX-rect.left-x)/scale,height-(event.clientY-rect.top-y)/scale],d=dimensions();
    if(p[0]<0||p[1]<0||p[0]>d.width||p[1]>d.height)return;
    if(mode==='boundary'){draft.push(p);$('mapToolStatus').textContent=`${draft.length} boundary corners selected.`;$('mapEmpty').hidden=true;draw();}
    if(mode==='exclude'){
      const radius=number('excludeRadius');if(!Number.isFinite(radius)||radius<1||radius>100){$('mapToolStatus').textContent='Enter an exclusion radius from 1 to 100 m.';return;}
      exclusions.push({x:p[0],y:p[1],radius});$('mapToolStatus').textContent=`${exclusions.length} GCP exclusion areas.`;invalidate('GCP exclusions changed. Find a new plan.');
    }
  });
  $('finishBoundary').addEventListener('click',()=>{
    try{
      const {width,height}=dimensions(),next=CapturePlanning.polygon(JSON.stringify(draft),width,height);
      const old=boundary;boundary=next;if(surfacePoints().length<3){boundary=old;throw Error('Select a larger boundary with at least three terrain samples.');}
      draft=[];$('mapTool').value='view';updateMapTool();$('mapToolStatus').textContent='Custom survey boundary applied.';invalidate('Survey boundary changed. Find a new plan.');
    }catch(error){$('mapToolStatus').textContent=error.message;}
  });
  $('cancelBoundary').addEventListener('click',()=>{draft=[];$('mapTool').value='view';updateMapTool();$('mapToolStatus').textContent='Boundary drawing canceled.';renderResults();draw();});
  $('clearBoundary').addEventListener('click',()=>{boundary=null;draft=[];$('mapTool').value='view';updateMapTool();$('mapToolStatus').textContent='Using the full survey extent.';invalidate('Survey boundary reset. Find a new plan.');});
  $('clearExclusions').addEventListener('click',()=>{exclusions=[];$('mapToolStatus').textContent='GCP exclusions cleared.';invalidate('GCP exclusions cleared. Find a new plan.');});
  const resize=new ResizeObserver(draw);resize.observe(canvas.parentElement);
  sites.forEach(s=>{const option=document.createElement('option');option.value=s.id;option.textContent=s.name;$('surveySelect').append(option);});
  $('surveySelect').value=sites[0]?.id||'';selectSite();setViewMode('3d');
})();
