// Optional offline browser regression: all requests are intercepted; no robot IO.
// NODE_PATH=<playwright packages> RPENT_BROWSER=<chrome> node <this file>
const { chromium } = require('playwright');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const root = path.resolve(__dirname, '../../../..');
(async () => {
  const browser = await chromium.launch({headless:true, executablePath:process.env.RPENT_BROWSER});
  try {
    for (const language of ['zh-cn', 'en']) {
      const page = await browser.newPage({viewport:{width:1440,height:1000}});
      const errors = [], writes = []; let liveRequests = 0;
      const payload = {ok:true, data:'long result '.repeat(1500), markup:'<script>not executed</script>'};
      const events = [
        {type:'tool_call',tool:'inspect',args:{camera:'wrist'}},
        {type:'tool_result',tool:'inspect',result:payload},
        {type:'tool_call',tool:'check',args:{}},
        {type:'tool_result',tool:'check',result:{is_error:true,error:'test failure'}},
      ];
      const snapshot = {task_generation:1, state:'running',session_state:'running',
        control_feedback:[],frame_available:{},n_steps:0,n_events:events.length,
        interaction:{planner_activity:'idle',input_mode:'conversation',messages:[]}};
      page.on('pageerror', e => errors.push(e.message));
      await page.addInitScript(() => {
        window.EventSource = class {
          constructor() { window.testStream = this; }
          close() {}
        };
      });
      await page.route('**/*', async route => {
        const url = new URL(route.request().url());
        if (route.request().method() !== 'GET') writes.push(url.pathname);
        let body, contentType = 'application/json';
        if (url.pathname === '/') {
          contentType = 'text/html';
          body = fs.readFileSync(path.join(root,'rpent/dashboard/index.html'),'utf8')
            .replace('__DASHBOARD_LANGUAGE__', language)
            .replace('</body>','<script type="module" src="/franka/dashboard.js"></script></body>');
        } else if (url.pathname.startsWith('/static/')) {
          contentType = url.pathname.endsWith('.css') ? 'text/css' : 'text/javascript';
          body = fs.readFileSync(path.join(root,'rpent/dashboard',url.pathname.slice(1)));
        } else if (url.pathname === '/franka/dashboard.js') {
          contentType = 'text/javascript'; body = fs.readFileSync(path.join(root,'robots/franka/dashboard.js'));
        } else if (url.pathname.endsWith('live.png')) {
          liveRequests++;
          contentType='image/svg+xml'; body='<svg xmlns="http://www.w3.org/2000/svg" width="640" height="480"><rect width="640" height="480" fill="#d5e4ea"/><text x="200" y="240" font-size="32">Camera preview</text></svg>';
        } else if (url.pathname === '/api/commands') {
          body=JSON.stringify({runtime_components:[],task:{command:'/rpent-task',usage:'/rpent-task 0',fields:[]}});
        } else if (url.pathname === '/api/session/config') {
          body=JSON.stringify({planner:'api',model:'test'});
        } else if (url.pathname === '/api/session/transcript') {
          body=JSON.stringify({events:events.slice(Number(url.searchParams.get('since') || 0))});
        } else if (url.pathname === '/api/session/state') {
          body=JSON.stringify({...snapshot,timeline:[]});
        } else if (url.pathname === '/api/franka/status') {
          body=JSON.stringify({busy:false,motion_enabled:false});
        } else { body=JSON.stringify({events:[]}); }
        await route.fulfill({body,contentType});
      });
      await page.goto('http://rpent.test/');
      await page.waitForFunction(() => document.querySelector('.camera-status')?.textContent.includes('external:'));
      assert(await page.locator('.workbench-sidebar').isVisible());
      assert.equal(await page.locator('.franka-live textarea, .franka-live form').count(),0);
      await page.waitForFunction(() => typeof window.testStream?.onmessage === 'function');
      await page.evaluate(s => window.testStream.onmessage({data:JSON.stringify(s)}),snapshot);
      await page.locator('.tg-head').click();
      const results=page.locator('.tool-result-details');
      assert.equal(await results.count(),2);
      assert(await page.locator('.ev.tool_call .args').first().isVisible());
      assert.equal(await results.first().getAttribute('open'),null);
      assert(!(await results.first().locator('pre').isVisible()));
      assert.equal(await results.nth(1).locator('.err').count(),1);
      await results.first().locator('summary').click();
      assert.equal(await results.first().locator('pre').textContent(),JSON.stringify(payload));
      assert(await results.first().locator('pre').isVisible());
      assert.equal(await results.nth(1).getAttribute('open'),null);
      await results.first().locator('summary').press('Enter');
      await page.locator('#showtools').check();
      assert.equal(await results.first().getAttribute('open'),null);
      assert(!(await results.first().locator('pre').isVisible()));
      assert(await page.locator('#chatInput').isVisible());
      const jump=page.locator('.workbench-search input');
      await jump.fill('task');
      await jump.press('Enter');
      assert.equal(await page.evaluate(() => document.activeElement.id),'chatInput');
      await page.locator('#chatInput').fill('Follow-up instruction');
      await page.locator('#chatInput').press('Enter');
      await page.waitForFunction(() => document.querySelector('#chatInput').value === '');
      assert.equal(await page.locator('.col.right > *').count(),3);
      assert.equal(await page.locator('.framewrap').count(),1);
      assert(await page.locator('#franka-camera-live').isVisible());
      assert(!(await page.locator('#franka-camera-snapshots').isVisible()));
      const stop=await page.locator('.franka-live .stop').boundingBox();
      const column=await page.locator('.col.right').boundingBox();
      assert(stop && stop.y>=column.y && stop.y+stop.height<=column.y+column.height);
      await page.locator('.wrist-camera').click();
      assert.equal(await page.locator('.wrist-camera').getAttribute('aria-pressed'),'true');
      assert.equal(await page.locator('.external-camera').getAttribute('aria-pressed'),'false');
      await page.locator('.external-camera').click();
      await page.locator('.camera-next').click();
      assert(await page.locator('#franka-camera-snapshots').isVisible());
      assert(!(await page.locator('#franka-camera-live').isVisible()));
      await page.evaluate(() => {
        const img = document.querySelector('#frame-a');
        img.src = document.querySelector('.external-camera img').src;
        img.classList.add('visible');
        document.querySelector('#frameCap').textContent = 'Step 4 · captured image';
      });
      await page.screenshot({path:`/tmp/franka-camera-capture-${language}.png`});
      await page.waitForTimeout(350); const count=liveRequests;
      await page.waitForTimeout(400); assert.equal(liveRequests,count);
      await page.locator('.camera-prev').click();
      assert(await page.locator('#franka-camera-live').isVisible());
      await page.locator('.camera-prev').press('ArrowRight');
      assert(await page.locator('#franka-camera-snapshots').isVisible());
      await page.locator('.camera-next').click();
      await page.evaluate(() => document.querySelector('.framewrap').dispatchEvent(new CustomEvent('dashboard:show-capture')));
      assert(await page.locator('#franka-camera-snapshots').isVisible());
      assert.equal(await page.locator('#frame-a').count(),1);
      assert.equal(await page.locator('#video-a').count(),1);
      await page.locator('.camera-prev').click();
      await page.screenshot({path:`/tmp/franka-camera-${language}.png`});
      await page.setViewportSize({width:900,height:700});
      const boxes=await page.locator('.franka-camera-toolbar button').evaluateAll(nodes=>nodes.map(n=>n.getBoundingClientRect().toJSON()));
      assert(boxes.every(b=>b.width>0 && b.x>=0 && b.right<=900));
      // Short windows and expanded controls must scroll with the whole right column.
      await page.setViewportSize({width:900,height:500});
      await page.evaluate(() => {
        document.querySelector('.primitive-panel').open = true;
        const timeline=document.querySelector('#timeline');
        timeline.replaceChildren(...Array.from({length:35}, (_,i) => {
          const row=document.createElement('div'); row.className='step';
          row.textContent=`Action ${i+1}`; return row;
        }));
      });
      const right=page.locator('.col.right');
      assert(await right.evaluate(e=>e.scrollHeight>e.clientHeight));
      assert.equal(await page.locator('#timeline').evaluate(e=>getComputedStyle(e).overflowY),'visible');
      await right.hover();
      await page.mouse.wheel(0,700);
      await page.waitForFunction(()=>document.querySelector('.col.right').scrollTop>0);
      assert.equal(await page.locator('#transcript').evaluate(e=>e.scrollTop),0);
      await right.evaluate(e=>e.scrollTop=e.scrollHeight);
      const last=await page.locator('#timeline .step').last().boundingBox();
      const viewport=await right.boundingBox();
      assert(last.y>=viewport.y && last.y+last.height<=viewport.y+viewport.height+1);
      await page.screenshot({path:`/tmp/franka-scroll-${language}.png`});
      await right.evaluate(e=>e.scrollTop=0);
      assert(await page.locator('.camera-next').isVisible());
      assert.deepEqual(writes,['/api/session/messages']);
      assert.deepEqual(errors,[]);
      await page.close();
      console.log(`${language}: carousel, keyboard, polling, layout, composer and nested result checks passed`);
    }
  } finally { await browser.close(); }
})().catch(error=>{console.error(error);process.exitCode=1;});
