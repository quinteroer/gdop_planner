/* Render a full-resolution orbit, then encode a genuine MP4 in the browser. */
(function(root){
  'use strict';
  class OrbitRecorder {
    constructor({view,getScene}) {
      this.view=view;this.getScene=getScene;this.active=false;
      this.button=document.getElementById('recordOrbit');
      this.cancel=document.getElementById('cancelOrbit');
      this.status=document.getElementById('orbitStatus');
      this.duration=document.getElementById('orbitDuration');
      this.button.addEventListener('click',()=>this.record());
      this.cancel.addEventListener('click',()=>{this.cancelled=true;});
    }
    async record() {
      if(this.active)return;
      const scene=this.getScene();
      if(!scene){this.status.textContent='Switch to 3D terrain before recording.';return;}
      const mime=typeof MediaRecorder!=='undefined' &&
        ['video/mp4;codecs=avc1.42E028','video/mp4;codecs=avc1','video/mp4']
          .find(type=>MediaRecorder.isTypeSupported(type));
      if(!mime){this.status.textContent='MP4 recording is unavailable in this browser. Try an updated Chrome or Edge.';return;}
      const seconds=Number(this.duration.value);
      if(![15,30,60].includes(seconds))return;
      this.active=true;this.cancelled=false;this.button.disabled=true;this.duration.disabled=true;this.cancel.hidden=false;
      let stream,recorder,renderer,host,output,frame;
      const locked=[document.getElementById('plannerForm'),document.querySelector('.view-controls'),document.querySelector('.map-footer')];
      const inert=locked.map(el=>el.inert);locked.forEach(el=>el.inert=true);
      const visibility=()=>{if(document.hidden)this.cancelled=true;};
      document.addEventListener('visibilitychange',visibility);
      const check=()=>{if(this.cancelled)throw Error('Recording cancelled. Keep this tab visible while recording.');};
      try {
        host=document.createElement('div');
        host.style.cssText='position:fixed;left:-10000px;top:0;width:1920px;height:1080px;pointer-events:none';
        const overlay=document.createElement('canvas');host.append(overlay);document.body.append(host);
        renderer=new TerrainView(overlay,()=>{});
        renderer.model=this.view.model;renderer.exaggeration=this.view.exaggeration;
        if(renderer.model==='mesh'&&scene.site?.sceneMesh){
          const record=renderer.surfaceRenderer.state(scene.site.sceneMesh);
          this.status.textContent='Preparing full-resolution model…';
          const deadline=performance.now()+60000;
          while(record.loading){check();if(performance.now()>deadline)throw Error('Model loading timed out. Please retry.');await new Promise(r=>setTimeout(r,100));}
          if(record.error)throw Error(record.error);
        }
        renderer.prepare(scene);
        const initialYaw=this.view.yaw;
        renderer.pitch=this.view.pitch;renderer.zoom=this.view.zoom;
        // Center the export; screen-space panning is not portable to 1080p.
        renderer.pan=[0,0];
        output=document.createElement('canvas');output.width=1920;output.height=1080;
        output.className='orbit-preview';document.querySelector('.map-frame').append(output);
        const ctx=output.getContext('2d',{alpha:false});
        const render=progress=>{
          renderer.yaw=initialYaw+progress*2*Math.PI;
          renderer.render(scene,{width:1920,height:1080});
          ctx.fillStyle='#152938';ctx.fillRect(0,0,1920,1080);
          if(!renderer.surfaceRenderer.canvas.hidden)ctx.drawImage(renderer.surfaceRenderer.canvas,0,0);
          ctx.drawImage(overlay,0,0);
        };
        render(0);check();
        stream=output.captureStream(30);
        recorder=new MediaRecorder(stream,{mimeType:mime,videoBitsPerSecond:12000000});
        const chunks=[];
        const stopped=new Promise((resolve,reject)=>{
          recorder.ondataavailable=e=>{if(e.data.size)chunks.push(e.data);};
          recorder.onstop=resolve;recorder.onerror=e=>reject(e.error||Error('MP4 encoder failed.'));
        });
        // Attach a handler immediately, including while the animation is running.
        let encodingError=null;stopped.catch(error=>{encodingError=error;});
        recorder.start(1000);
        const start=performance.now();let lastFrame=-Infinity,lastSecond=-1;
        await new Promise((resolve,reject)=>{
          const tick=now=>{
            try{
              check();if(encodingError)throw encodingError;
              const elapsed=(now-start)/1000;
              if(now-lastFrame>=1000/30 || elapsed>=seconds){render(Math.min(elapsed/seconds,1));lastFrame=now;}
              if(Math.floor(elapsed)!==lastSecond){lastSecond=Math.floor(elapsed);this.status.textContent=`Recording ${Math.min(lastSecond,seconds)} / ${seconds} s · 1920 × 1080`;}
              if(elapsed>=seconds)resolve();else frame=requestAnimationFrame(tick);
            }catch(error){reject(error);}
          };
          frame=requestAnimationFrame(tick);
        });
        this.status.textContent='Finalizing MP4…';
        recorder.stop();await stopped;check();
        const blob=new Blob(chunks,{type:recorder.mimeType});
        if(!blob.size)throw Error('The encoder produced an empty video.');
        const url=URL.createObjectURL(blob),link=document.createElement('a');
        link.href=url;link.download=`${(scene.site?.name||'survey').replace(/[^a-z0-9]+/gi,'-')}-orbit-1080p.mp4`;
        document.body.append(link);link.click();link.remove();setTimeout(()=>URL.revokeObjectURL(url),60000);
        this.status.textContent=`MP4 exported · 1920 × 1080 · ${seconds} seconds.`;
      }catch(error){this.status.textContent=error.message||'Recording failed. Please retry.';}
      finally{
        cancelAnimationFrame(frame);
        if(recorder&&recorder.state!=='inactive')recorder.stop();
        stream?.getTracks().forEach(track=>track.stop());
        renderer?.surfaceRenderer.gl?.getExtension('WEBGL_lose_context')?.loseContext();
        host?.remove();output?.remove();
        locked.forEach((el,i)=>el.inert=inert[i]);
        document.removeEventListener('visibilitychange',visibility);
        this.active=false;this.button.disabled=false;this.duration.disabled=false;this.cancel.hidden=true;
      }
    }
  }
  root.OrbitRecorder=OrbitRecorder;
})(globalThis);
