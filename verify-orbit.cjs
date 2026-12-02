const {chromium}=require('C:/Users/equin/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
(async()=>{
const browser=await chromium.launch({headless:true,executablePath:'C:/Users/equin/AppData/Local/ms-playwright/chromium_headless_shell-1208/chrome-headless-shell-win64/chrome-headless-shell.exe'});
try{
const page=await browser.newPage({acceptDownloads:true});const errors=[];page.on('pageerror',e=>errors.push(e.message));
await page.goto('http://127.0.0.1:8033');
console.log('support',await page.evaluate(()=>['video/mp4;codecs=avc1.42E028','video/mp4;codecs=avc1','video/mp4'].map(t=>[t,MediaRecorder.isTypeSupported(t)])));
await page.waitForFunction(()=>document.querySelector('#surfaceStatus').textContent.includes('triangles'),{},{timeout:60000});
await page.selectOption('#orbitDuration','15');
const download=page.waitForEvent('download',{timeout:65000});await page.click('#recordOrbit');
const result=await download;await result.saveAs('C:/Users/equin/AppData/Local/Temp/gdop-orbit-test.mp4');
console.log('download',result.suggestedFilename());console.log('status',await page.locator('#orbitStatus').innerText());
await page.click('#recordOrbit');await page.click('#cancelOrbit');await page.waitForFunction(()=>!document.querySelector('#recordOrbit').disabled);
console.log('cancel',await page.locator('#orbitStatus').innerText());
console.log('errors',errors);if(errors.length)throw Error(errors.join('\n'));
}finally{await browser.close();}
})().catch(e=>{console.error(e);process.exit(1)});
