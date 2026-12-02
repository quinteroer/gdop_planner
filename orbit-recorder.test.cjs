const assert=require('node:assert/strict');
const vm=require('node:vm');
const fs=require('node:fs');
async function test({supported=true,cancel=false,scene=true}={}){
  let clock=0,download=null,stops=0,removed=0,rendered=0;
  const elements=new Map();
  function element(){return {inert:false,disabled:false,hidden:false,value:'15',style:{},
    addEventListener(){},append(){},remove(){removed++;},
    click(){if(this.download)download=this.download;},
    getContext(){return {fillRect(){},drawImage(){}};},
    captureStream(fps){assert.equal(this.width,1920);assert.equal(this.height,1080);assert.equal(fps,30);return {getTracks:()=>[{stop(){stops++;}}]};}};}
  const document={hidden:false,body:element(),createElement:element,
    getElementById:id=>{if(!elements.has(id))elements.set(id,element());return elements.get(id);},
    querySelector:id=>document.getElementById(id),addEventListener(){},removeEventListener(){}};
  class TerrainView{constructor(canvas){this.canvas=canvas;this.surfaceRenderer={canvas:element()};this.surfaceRenderer.canvas.hidden=true;}
    prepare(){}render(s,viewport){assert.deepEqual({...viewport},{width:1920,height:1080});rendered++;}}
  class MediaRecorder{static isTypeSupported(){return supported;}constructor(stream,{mimeType}){this.mimeType=mimeType;this.state='inactive';}
    start(){this.state='recording';}stop(){this.state='inactive';this.ondataavailable({data:new Blob(['video'])});this.onstop();}}
  const context={document,TerrainView,MediaRecorder,Blob,performance:{now:()=>clock},
    URL:{createObjectURL:()=> 'blob:test',revokeObjectURL(){}},setTimeout:()=>0,
    requestAnimationFrame:fn=>{queueMicrotask(()=>{clock+=1000;if(cancel)rec.cancelled=true;fn(clock);});return 1;},cancelAnimationFrame(){}};
  vm.createContext(context);vm.runInContext(fs.readFileSync(__dirname+'/orbit-recorder.js','utf8'),context);
  const rec=new context.OrbitRecorder({view:{model:'ground',yaw:0,pitch:.8,zoom:1,exaggeration:1},getScene:()=>scene?{width:100,height:100}:null});
  await rec.record();assert.equal(rec.active,false);assert.equal(rec.button.disabled,false);
  if(!supported||!scene){assert.equal(download,null);return;}
  assert.equal(stops,1);assert.equal(rec.cancel.hidden,true);assert(removed>=2);
  assert.equal(document.getElementById('plannerForm').inert,false);
  if(cancel){assert.equal(download,null);assert.match(rec.status.textContent,/cancelled/);}
  else {assert.match(download,/1080p\.mp4$/);assert(rendered>=16);assert.match(rec.status.textContent,/exported/);}
}
(async()=>{await test();await test({cancel:true});await test({supported:false});await test({scene:false});console.log('Orbit lifecycle: 1080p rendering, MP4 download, cancellation, unsupported codec, 2D guard and cleanup passed.');})().catch(error=>{console.error(error);process.exitCode=1;});
