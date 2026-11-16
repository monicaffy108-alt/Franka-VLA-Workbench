/* Optional browser E2E: synthetic hardware only; no package installation required. */
'use strict';
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const {spawn}=require('node:child_process');
const fs=require('node:fs');
const os=require('node:os');
const path=require('node:path');
const net=require('node:net');
const root=path.resolve(__dirname,'../../..');
const output=fs.mkdtempSync(path.join(os.tmpdir(),'rpent-workbench-browser-'));
let server,browser;
async function freePort(){const s=net.createServer();await new Promise(r=>s.listen(0,'127.0.0.1',r));const p=s.address().port;await new Promise(r=>s.close(r));return p;}
(async()=>{
 const port=await freePort();
 server=spawn(process.env.RPENT_PYTHON||path.join(root,'.venv/bin/python'),[path.join(root,'calibration_tools/touch_workbench.py'),'--demo','--port',String(port),'--sessions-dir',path.join(output,'sessions')],{cwd:root,stdio:['ignore','pipe','pipe']});
 server.stderr.on('data',d=>fs.appendFileSync(path.join(output,'server.log'),d));
 const url=await new Promise((resolve,reject)=>{let text='';const timer=setTimeout(()=>reject(new Error('Server startup timed out')),15000);server.once('exit',c=>{clearTimeout(timer);reject(new Error(`Server exited ${c}`));});server.stdout.on('data',d=>{text+=d;const m=text.match(/Open (http:\/\/[^\s]+)/);if(m){clearTimeout(timer);resolve(m[1]);}});});
 const options={headless:true};if(process.env.RPENT_BROWSER)options.executablePath=process.env.RPENT_BROWSER;
 browser=await chromium.launch(options);
 const page=await browser.newPage({viewport:{width:1500,height:1100}}),errors=[];
 page.on('pageerror',e=>errors.push(e.message));page.on('dialog',d=>d.accept());
 await page.goto(url);await page.locator('#claim').click();await page.locator('#init').click();await page.waitForTimeout(5500);await page.locator('#confirm-accept').click();
 await page.waitForFunction(()=>document.querySelector('#session-name').textContent.includes('demo_d435i'));
 await page.waitForFunction(()=>document.querySelectorAll('#overlay .point').length===70);
 assert.equal(await page.locator('#reference').count(),0);
 assert.equal(await page.locator('#overlay').count(),1);
 const markerBefore=await page.locator('#overlay .target-ring').evaluate(e=>[e.getAttribute('cx'),e.getAttribute('cy')]);
 assert.equal(await page.locator('#overlay').getAttribute('data-source'),'reference');
 await page.waitForFunction(()=>document.querySelector('#zoom').getContext('2d').getImageData(150,100,1,1).data[3]>0);
 await page.route('**/api/frame',async r=>{
  const response=await r.fetch();
  const headers={...response.headers(),'x-detection':JSON.stringify({state:'incomplete',points_px:[],captured_at_s:Date.now()/1000})};
  await r.fulfill({response,headers});
 });
 await page.waitForFunction(()=>document.querySelector('#detection-badge').textContent.includes('当前帧未完整检测'));
 assert.equal(await page.locator('#overlay .point').count(),70);
 assert.deepEqual(await page.locator('#overlay .target-ring').evaluate(e=>[e.getAttribute('cx'),e.getAttribute('cy')]),markerBefore);
 await page.screenshot({path:path.join(output,'occluded_locked.png')});
 await page.unroute('**/api/frame');
 await page.waitForFunction(()=>document.querySelectorAll('#overlay .point').length===70);
 // New detections must not reposition targets from the locked reference grid.
 await page.route('**/api/frame',async r=>{
  const response=await r.fetch();const detected=JSON.parse(response.headers()['x-detection']);
  if(detected.points_px)detected.points_px=detected.points_px.map(([x,y])=>[x+25,y+15]);
  await r.fulfill({response,headers:{...response.headers(),'x-detection':JSON.stringify(detected)}});
 });
 await page.waitForTimeout(1600);
 assert.deepEqual(await page.locator('#overlay .target-ring').evaluate(e=>[e.getAttribute('cx'),e.getAttribute('cy')]),markerBefore);
 await page.unroute('**/api/frame');

 await page.locator('#clear-confirm').check();await page.locator('#start').click();await page.locator('#confirm-accept').click();
 await page.waitForFunction(()=>document.querySelector('#gripper').textContent==='闭合反馈正常');
 await page.screenshot({path:path.join(output,'collecting.png')});
 for(let i=0;i<9;i++){
  await page.locator('#contact-confirm').check();await page.locator('#capture').click();
  await page.waitForFunction(n=>document.querySelectorAll('#records tr').length===n,i+1);
  await page.waitForFunction(()=>!document.querySelector('#job').textContent.includes('进行中'));
 }
 await page.waitForFunction(()=>document.querySelector('#gripper').textContent==='未保持');
 await page.locator('#board-clear-confirm').check();await page.locator('#check-solve').click();
 await page.waitForFunction(()=>document.querySelector('#result-state').textContent.includes('通过触碰门限'));
 await page.evaluate(()=>window.scrollTo(0,0));await page.screenshot({path:path.join(output,'solved.png'),fullPage:true});
 await page.locator('#show-history').check();await page.locator('#records tr').first().locator('input').check();await page.locator('#repeat').click();
 await page.waitForFunction(()=>document.querySelector('#message').textContent.includes('复测队列'));
 assert.equal(await page.locator('#records tr.excluded').count(),0);
 await page.locator('#clear-confirm').check();await page.locator('#start').click();await page.locator('#confirm-accept').click();
 await page.waitForFunction(()=>document.querySelector('#gripper').textContent==='闭合反馈正常');
 await page.locator('#contact-confirm').check();await page.locator('#capture').click();
 await page.waitForFunction(()=>document.querySelectorAll('#records tr').length===10);
 assert.equal(await page.locator('#records tr.excluded').count(),1);
 await page.waitForFunction(()=>document.querySelector('#gripper').textContent==='未保持');
 await page.locator('#records tr:not(.excluded)').first().locator('input').check();await page.locator('#repeat').click();
 await page.waitForFunction(()=>document.querySelector('#message').textContent.includes('复测队列'));
 await page.locator('#clear-confirm').check();await page.locator('#start').click();await page.locator('#confirm-accept').click();
 await page.waitForFunction(()=>document.querySelector('#gripper').textContent==='闭合反馈正常');
 await page.route('**/api/heartbeat',r=>r.abort());
 await page.waitForFunction(()=>document.querySelector('#gripper').textContent==='未保持',null,{timeout:10000});
 assert.equal(await page.locator('#capture').isDisabled(),true);
 await page.unroute('**/api/heartbeat');await page.locator('#claim').click();
 await page.waitForFunction(()=>document.querySelector('#control-mode').textContent==='本页面操作');
 await page.locator('#clear-confirm').check();await page.locator('#start').click();await page.locator('#confirm-accept').click();
 await page.waitForFunction(()=>document.querySelector('#gripper').textContent==='闭合反馈正常');
 await page.reload();await page.waitForFunction(()=>document.querySelector('#gripper').textContent==='未保持');await page.locator('#show-history').check();
 assert.equal(await page.locator('#records tr').count(),10);assert.equal(await page.locator('#start').isDisabled(),true);
 // New data management: clear visible records, archive and recover without erasure.
 await page.locator('#claim').click();
 await page.waitForFunction(()=>document.querySelector('#control-mode').textContent==='本页面操作');
 const oldName=await page.locator('#session-name').textContent();
 await page.locator('#show-history').uncheck();
 await page.locator('#reset').click();await page.locator('#confirm-accept').click();
 await page.waitForFunction(()=>document.querySelectorAll('#records tr').length===0);
 await page.locator('#show-history').check();
 await page.waitForFunction(()=>document.querySelectorAll('#records tr.excluded').length===10);
 await page.locator('#archive').click();await page.locator('#confirm-accept').click();
 await page.waitForFunction(()=>document.querySelector('#session-name').textContent==='尚未载入');
 await page.locator('#init').click();await page.locator('#confirm-accept').click();
 await page.waitForFunction(old=>{const s=document.querySelector('#session-name').textContent;return s.includes('demo_d435i')&&s!==old;},oldName);
 const oldBase=oldName.split('/').pop();
 await page.waitForFunction(name=>[...document.querySelector('#archives').options].some(o=>o.value===name),oldBase,{timeout:20000});
 await page.getByText('恢复已移除会话',{exact:true}).click();
 await page.locator('#archives').selectOption(oldBase);await page.locator('#restore').click();
 await page.waitForFunction(()=>document.querySelector('#message').textContent.includes('已恢复会话'));
 await page.setViewportSize({width:700,height:1000});await page.evaluate(()=>window.scrollTo(0,0));await page.screenshot({path:path.join(output,'mobile.png')});
 assert.deepEqual(errors,[]);console.log('PASS synthetic browser lifecycle; evidence:',output);
})().catch(e=>{console.error(e);process.exitCode=1;}).finally(async()=>{
 if(browser)await browser.close();
 if(server&&server.exitCode===null){server.kill('SIGTERM');await new Promise(resolve=>{const t=setTimeout(()=>{server.kill('SIGKILL');resolve();},10000);server.once('exit',()=>{clearTimeout(t);resolve();});});}
});
