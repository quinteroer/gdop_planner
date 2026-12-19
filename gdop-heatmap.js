/* Relative log scale for the current route's eligible-GCP GDOP values. */
(function(root){
  'use strict';
  function range(values,layer){
    if(layer==='within_targets'&&values)return {min:0,max:1,layer};
    let min=Infinity,max=-Infinity;
    for(const value of values||[]){
      if(!Number.isFinite(value)||value<0)continue;
      min=Math.min(min,value);max=Math.max(max,value);
    }
    return Number.isFinite(min)?{min,max,layer}:null;
  }
  function color(value,scale){
    if(!scale||!Number.isFinite(value)||value<0)return 'rgba(155,163,171,.32)';
    if(scale.layer==='within_targets')return value?'#51cf83a0':'#ff706ba0';
    const delta=scale.max-scale.min;
    const t=delta<=0?0:scale.min>0&&!scale.layer?.endsWith('_views')
      ?Math.log(value/scale.min)/Math.log(scale.max/scale.min):(value-scale.min)/delta;
    const position=['visible_views','surface_views'].includes(scale.layer)?1-t:t;
    return `hsla(${140*(1-Math.max(0,Math.min(1,position)))},85%,48%,.55)`;
  }
  const api={range,color};
  if(typeof module!=='undefined')module.exports=api;else root.GdopHeatmap=api;
})(globalThis);
