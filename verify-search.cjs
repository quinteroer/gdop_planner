const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'C:/Users/equin/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const fs=require('node:fs/promises');
const path=require('node:path');
const assert=require('node:assert/strict');
(async()=>{
  let browser;
  try{
    browser=await chromium.launch({headless:true,executablePath:process.env.CHROMIUM_PATH||'C:/Users/equin/AppData/Local/ms-playwright/chromium_headless_shell-1208/chrome-headless-shell-win64/chrome-headless-shell.exe'});
    const page=await browser.newPage();const errors=[];page.on('pageerror',e=>errors.push(e.message));
    await page.route('**/*',async route=>{
      const url=new URL(route.request().url());
      if(url.hostname!=='127.0.0.1')return route.abort();
      const name=decodeURIComponent(url.pathname==='/'?'/index.html':url.pathname);
      const target=path.resolve(__dirname,'.'+name);
      if(!target.startsWith(__dirname+path.sep))return route.abort();
      const types={'.html':'text/html','.js':'application/javascript','.json':'application/json','.css':'text/css','.png':'image/png','.jpg':'image/jpeg'};
      try{await route.fulfill({body:await fs.readFile(target),contentType:types[path.extname(target)]||'application/octet-stream'});}
      catch{await route.fulfill({status:404,body:'Not found'});}
    });
    await page.goto('http://127.0.0.1:8034');
    await page.waitForFunction(()=>document.querySelector('#surveySelect').options.length>1);
    // Exercise the actual worker-client/UI boundary without a CDN dependency.
    await page.evaluate(()=>{
      PythonPlanner.solve=async(request,onProgress)=>{
        for(let i=0;i<3;i++)onProgress({type:'progress',stage:'feasible',evaluated_routes:i+1,altitude_m:40,
          path:[[0,0,65],[30+i*10,0,65],[30,30,65]],gcps:[[10,10,25]],
          candidates:[{point:[10,10,25],eligible:true,gdop:2}],target:[10,10,25],
          cameras:[[0,0,65],[30,0,65],[30,30,65]],matrix:[[1,0,0],[0,1,0],[0,0,1]],gdop:Math.sqrt(3),distance_m:70});
        return {plan:null};
      };
    });
    await page.click('#optimizeMission');
    await page.waitForFunction(()=>document.querySelector('#searchMath').textContent.includes('Step 3/3'));
    assert.match(await page.locator('#searchMath').innerText(),/AᵀA/);
    await page.locator('#searchTimeline').evaluate(el=>{el.value='0';el.dispatchEvent(new Event('input'));});
    assert.match(await page.locator('#searchMath').innerText(),/Step 1\/3/);
    await page.selectOption('#searchPace','250');await page.click('#searchReplay');
    await page.waitForFunction(()=>document.querySelector('#searchMath').textContent.includes('Step 3/3'));
    await page.click('#searchOverlay');await page.click('#view2d');await page.click('#view3d');
    await page.selectOption('#surveySelect','');
    assert.equal(await page.locator('#searchReplay').isDisabled(),true);
    await page.evaluate(()=>{
      PythonPlanner.solve=async()=>({plan:null,search_trace:[{stage:'trial',evaluated_routes:1,altitude_m:40,path:[[0,0,40],[40,40,40]]}]});
    });
    await page.click('#optimizeMission');
    await page.waitForFunction(()=>document.querySelector('#searchMath').textContent.includes('Step 1/1'));
    assert.equal(await page.locator('#searchReplay').isDisabled(),false);
    assert.deepEqual(errors,[]);
    console.log('Search UI: initialization, live events, 3D overlay, math panel, scrub, replay, view switching and reset passed.');
  }finally{await browser?.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
