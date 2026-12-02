/* Bounded playback of actual Python search snapshots, in local survey metres. */
(function(root){
  'use strict';
  class SearchPlayback {
    constructor(onChange){
      this.frames=[];this.index=-1;this.timer=null;this.live=true;this.onChange=onChange;
      const $=id=>document.getElementById(id);this.$=$;
      $('searchReplay').onclick=()=>this.play();
      $('searchPause').onclick=()=>this.pause();
      $('searchTimeline').oninput=()=>{this.pause();this.live=false;this.index=Number($('searchTimeline').value);this.update();};
      $('searchLive').onchange=()=>{this.live=$('searchLive').checked;if(this.live){this.pause();this.index=this.frames.length-1;this.update();}};
      $('searchOverlay').onchange=()=>this.onChange();
    }
    reset(){this.pause();this.frames=[];this.index=-1;this.live=this.$('searchLive').checked;this.update();}
    add(frame){
      if(!frame.stage)return;
      // Keep recent search history bounded, including the most recent accepted layout.
      if(this.frames.length>=240){this.frames.shift();this.index=Math.max(-1,this.index-1);}
      this.frames.push(frame);if(this.live||this.index<0)this.index=this.frames.length-1;this.update();
    }
    pause(){clearTimeout(this.timer);this.timer=null;}
    play(){
      this.pause();if(!this.frames.length)return;this.live=false;this.$('searchLive').checked=false;
      this.index=0;this.update();
      const next=()=>{if(this.index>=this.frames.length-1){this.pause();return;}this.index++;this.update();this.timer=setTimeout(next,Number(this.$('searchPace').value));};
      this.timer=setTimeout(next,Number(this.$('searchPace').value));
    }
    get frame(){return this.$('searchOverlay').checked?this.frames[this.index]||null:null;}
    update(){
      const $=this.$,f=this.frames[this.index];
      $('searchReplay').disabled=!this.frames.length;$('searchTimeline').disabled=!this.frames.length;
      $('searchTimeline').max=Math.max(0,this.frames.length-1);$('searchTimeline').value=Math.max(0,this.index);
      $('searchMath').textContent=f?[
        `Step ${this.index+1}/${this.frames.length} · Route ${f.evaluated_routes} · ${f.altitude_m} m · ${f.stage==='feasible'?'Feasible candidate (not necessarily best)':'Testing waypoint route'}`,
        f.distance_m!=null?`L = Σ ‖pᵢ₊₁ − pᵢ‖ = ${f.distance_m.toFixed(1)} m`:'Trial route shown before coverage and clearance checks.',
        f.matrix?'AᵀA = '+f.matrix.map(row=>'['+row.map(v=>v.toFixed(3)).join(', ')+']').join(' '):'',
        f.gdop!=null?`GDOP = √trace((AᵀA)⁻¹) = ${f.gdop.toFixed(4)} · ${f.cameras.length} visible photos at highlighted target`:'',
        f.matrix?'Cyan rays: visible camera observations. Gold: selected GCPs. Green: eligible candidates. Red: rejected candidates.':''
      ].filter(Boolean).join('\n'):'Run Find best plan to watch route trials and GCP geometry. Replay shows captured search snapshots; intermediate trials may be skipped.';
      this.onChange();
    }
    static draw(ctx,project,line,f){
      if(!f)return;
      line(f.path||[],f.stage==='feasible'?'#7cffa9':'#ffad69',2,[6,3]);
      const dot=(p,color,r)=>{const q=project(p);if(q.depth<=0)return;ctx.beginPath();ctx.arc(q.x,q.y,r,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();};
      for(const c of f.candidates||[])dot(c.point,c.eligible?'#79eeaa99':'#ff797977',2.5);
      for(const p of f.gcps||[])dot(p,'#ffd36e',6);
      if(f.target){
        // Bound ray drawing only; the matrix and GDOP use every visible camera.
        const cameras=f.cameras||[],stride=Math.max(1,Math.ceil(cameras.length/60));
        cameras.forEach((p,i)=>{if(i%stride===0){line([f.target,p],'#65e8ff88',1);dot(p,'#a0efff',3);}});
        dot(f.target,'#ffffff',5);
      }
    }
  }
  root.SearchPlayback=SearchPlayback;
})(globalThis);
