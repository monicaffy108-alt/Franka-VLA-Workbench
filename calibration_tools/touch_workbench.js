'use strict';
const $ = id => document.getElementById(id);
const tokenFromURL = new URLSearchParams(location.hash.slice(1)).get('token');
if (tokenFromURL) { sessionStorage.setItem('touch-token',tokenFromURL); history.replaceState(null,'',location.pathname); }
const token = sessionStorage.getItem('touch-token') || '';
// sessionStorage is copied when a tab is duplicated: never restore a hardware lease from it.
let lease='', state=null, polling=false, imageBusy=false, submitting=false, targetKey='', inspected=null;
let livePoints=[], liveCapturedAt=0;
let referenceImage=null, referenceSession=null, referenceLoading=null;
function lockedPoints(){
 const points=state?.points_px;
 return !!state?.session&&Array.isArray(points)&&points.length===70&&points.every(p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite));
}
function guidance(){
 if(lockedPoints())return {points:state.points_px,locked:true,size:state.image_size};
 return {points:livePoints,locked:false,size:[$('live').naturalWidth,$('live').naturalHeight]};
}
async function loadReferenceZoom(){
 const session=state?.session;
 if(!lockedPoints()||referenceSession===session||referenceLoading===session)return;
 referenceLoading=session;
 try{
  const img=new Image();await image('/api/reference',img);
  if(state?.session===session){referenceImage=img;referenceSession=session;drawZoom(inspected||state.target?.corner);}
 }catch(e){/* Keep locked markers; never substitute an occluded live crop. */}
 finally{if(referenceLoading===session)referenceLoading=null;}
}
function guidanceStatus(){
 const g=guidance(),img=$('live');
 const mismatch=g.locked&&img.naturalWidth&&(img.naturalWidth!==g.size?.[0]||img.naturalHeight!==g.size?.[1]);
 const age=state?.frame_at?Date.now()/1000-state.frame_at:Infinity;
 let label=g.locked?'参考位置已锁定 · 遮挡时保留（非实时检测）':livePoints.length?'实时检测 · 尚未锁定会话':'等待完整棋盘检测';
 if(mismatch)label='画面尺寸与参考不一致 · 已暂停叠加定位';
 else if(g.locked&&(!state?.camera?.ok||age>3))label+=' · 实时画面不可用/过期';
 else if(g.locked&&!livePoints.length)label+=' · 当前帧未完整检测';
 const drift=state?.analysis?.drift_px;
 if(g.locked&&drift&&(drift.rms>1||drift.max>2))label+=' · 检测到与参考偏差，请勿按旧标记触碰';
 $('detection-badge').textContent=label;
 $('detection-badge').className=`badge ${g.locked?'warn':livePoints.length?'ok':'warn'}`;
}
let clientError=null, confirmPending=null, renderedSession=null;
let resultRecordsKey='', lastSpansSession='', lastResultKey='';
const selected=new Set();
function headers(extra={}) {return {'X-Workbench-Token':token,'X-Control-Lease':lease,...extra};}
async function api(path,body,extra={}) {
 const response=await fetch(path,{method:body===undefined?'GET':'POST',headers:headers(body===undefined?extra:{'Content-Type':'application/json',...extra}),body:body===undefined?undefined:JSON.stringify(body),cache:'no-store'});
 const result=await response.json();if(!response.ok)throw new Error(result.error||`HTTP ${response.status}`);return result;
}
function error(e){clientError=String(e.message||e);$('message').textContent=clientError;$('message').classList.add('error');}
function confirmAction(message){
 if(confirmPending)return Promise.resolve(false);
 $('confirm-text').textContent=message;
 return new Promise(resolve=>{confirmPending=resolve;$('confirm-dialog').showModal();});
}
function finishConfirm(value){const resolve=confirmPending;confirmPending=null;$('confirm-dialog').close();if(resolve)resolve(value);}
$('confirm-accept').onclick=()=>finishConfirm(true);
$('confirm-cancel').onclick=()=>finishConfirm(false);
$('confirm-dialog').addEventListener('cancel',e=>{e.preventDefault();finishConfirm(false);});
function sessionVersion(){return {session:state.session_id,generation:state.generation};}
async function excludeRecord(r){const expected=sessionVersion();if(await confirmAction(`排除 #${r.index}？原始记录保留在历史中，旧结果将过期。`))action('exclude',{index:r.index,...expected});}

async function action(name,payload={}) {
 if(submitting)return;submitting=true;clientError=null;renderControls();
 try{await api('/api/action',{action:name,payload},{'X-Request-ID':crypto.randomUUID()});await poll();}
 catch(e){error(e);}finally{submitting=false;renderControls();}
}
async function image(path,img) {
 const response=await fetch(path,{headers:headers(),cache:'no-store'});if(!response.ok)throw new Error('图像读取失败');
 const blob=await response.blob();const url=URL.createObjectURL(blob);
 await new Promise((resolve,reject)=>{img.onload=resolve;img.onerror=reject;img.src=url;});URL.revokeObjectURL(url);
 return response.headers.get('X-Detection');
}
function svgElement(name,attrs,text){const e=document.createElementNS('http://www.w3.org/2000/svg',name);for(const[k,v]of Object.entries(attrs))e.setAttribute(k,String(v));if(text)e.textContent=text;return e;}
function draw(){
 const overlay=$('overlay');overlay.replaceChildren();
 const img=$('live'),guide=guidance();guidanceStatus();
 if(!state||!guide.points.length||!img.naturalWidth)return drawZoom(inspected||state?.target?.corner);
 if(guide.locked&&(img.naturalWidth!==guide.size?.[0]||img.naturalHeight!==guide.size?.[1]))return drawZoom(inspected||state.target?.corner);
 overlay.setAttribute('viewBox',`0 0 ${guide.size[0]} ${guide.size[1]}`);
 overlay.setAttribute('data-source',guide.locked?'reference':'live');
 const active=new Map(state.records.filter(r=>!r.excluded).map(r=>[r.corner.join(','),r.role]));
 const planned=new Map(state.plan.map(r=>[r.corner.join(','),r.role]));
 const targetCorner=state.target?.corner,target=targetCorner?.join(',');
 for(let i=0;i<guide.points.length;i++){
  const [x,y]=guide.points[i],corner=[i%7,Math.floor(i/7)],key=corner.join(',');
  const done=active.has(key),current=target===key,role=planned.get(key);
  const g=svgElement('g',{class:'point',tabindex:0,role:'button','aria-label':`${guide.locked?'参考':'实时'}角点 ${key}`});
  if(role==='validation')g.append(svgElement('path',{d:`M${x} ${y-4} L${x+4} ${y} L${x} ${y+4} L${x-4} ${y} Z`,fill:done?'#16704a':'#fff',stroke:'#304962'}));
  else g.append(svgElement('circle',{cx:x,cy:y,r:role?3:2,fill:done?'#16704a':'#fff',stroke:'#304962','stroke-width':.75}));
  g.append(svgElement('title',{},`${guide.locked?'参考':'实时'}角点 (${key})${done?' · 已记录':''}`));
  if(role||inspected?.join(',')===key)g.append(svgElement('text',{x:x+5,y:y-5,'font-size':8,fill:current?'#b62828':'#203044'},`${done?'✓':''}${key}`));
  if(current){g.append(svgElement('circle',{cx:x,cy:y,r:11,class:'target-ring'}));g.append(svgElement('path',{d:`M${x-15} ${y}H${x-5} M${x+5} ${y}H${x+15} M${x} ${y-15}V${y-5} M${x} ${y+5}V${y+15}`,stroke:'#d13030','stroke-width':2}));}
  const inspect=()=>{inspected=corner;drawZoom(corner);};g.onclick=inspect;g.onkeydown=e=>{if(e.key==='Enter')inspect();};overlay.append(g);
 }
 drawZoom(inspected||targetCorner);
}
function drawZoom(corner){
 const canvas=$('zoom'),ctx=canvas.getContext('2d');ctx.clearRect(0,0,canvas.width,canvas.height);
 const g=guidance(),img=g.locked?(referenceSession===state.session?referenceImage:null):$('live');
 if(!corner||!g.points.length||!img?.naturalWidth){ctx.fillStyle='#64748b';ctx.font='14px sans-serif';ctx.fillText(g.locked?'正在加载锁定参考图…':'等待完整棋盘检测',30,100);return;}
 const point=g.points[corner[1]*7+corner[0]];if(!point)return;
 const width=110,height=74,x=Math.max(0,Math.min(img.naturalWidth-width,point[0]-width/2)),y=Math.max(0,Math.min(img.naturalHeight-height,point[1]-height/2));
 ctx.drawImage(img,x,y,width,height,0,0,300,200);
 const px=(point[0]-x)*300/width,py=(point[1]-y)*200/height;
 ctx.strokeStyle='#d13030';ctx.lineWidth=2;ctx.beginPath();ctx.arc(px,py,15,0,Math.PI*2);ctx.moveTo(px-22,py);ctx.lineTo(px+22,py);ctx.moveTo(px,py-22);ctx.lineTo(px,py+22);ctx.stroke();ctx.fillStyle='white';ctx.fillRect(0,0,140,25);ctx.fillStyle='#203044';ctx.font='14px sans-serif';ctx.fillText(`${g.locked?'参考':'实时'}角点 (${corner})`,8,18);
}
const holdNames={stopped:'未保持',starting:'正在闭合',holding:'闭合反馈正常',stopping:'正在请求 STOP',fault:'故障',stop_failed:'停止状态未确认'};
function render(){
 if(!state)return;
 if(renderedSession!==state.session){renderedSession=state.session;selected.clear();resultRecordsKey='';lastResultKey='';lastSpansSession='';inspected=null;referenceImage=null;referenceSession=null;}
 $('demo').classList.toggle('hidden',!state.demo);$('session-name').textContent=state.session||'尚未载入';
 $('robot').textContent=`${state.config.robot_ip} · ${state.arm?'最近检查通过（非实时）':'尚未检查'}`;
 $('camera').textContent=state.camera.ok?`${state.config.camera_serial} · ${state.camera.width}×${state.camera.height}`:state.camera.error;
 $('gripper').textContent=holdNames[state.hold_phase]||state.hold_phase;
 $('gripper-startup').textContent=state.gripper_startup?.message||'';
 const active=state.records.filter(r=>!r.excluded),planned=role=>state.plan.filter(p=>p.role===role).length;$('progress').textContent=`拟合 ${active.filter(r=>r.role==='fit').length}/${planned('fit')} · 验证 ${active.filter(r=>r.role==='validation').length}/${planned('validation')}`;
 $('control-mode').textContent=lease?'本页面操作':state.control_taken?'其他页面控制 · 只读':'尚未取得操作权';
 $('tip').textContent=state.tip?`A 点偏移（mm）：${state.tip.p_ee_tip_m.map(n=>(n*1000).toFixed(3)).join(', ')}\nF_T_EE：\n${JSON.stringify(state.tip.F_T_EE,null,2)}`:'尚未载入';
 const board=state.board;if(board){const pitch=board.pitch_xy_m||[board.square_m,board.square_m];$('pitch').textContent=`8×11 方格 · 70 内角点 · X ${ (pitch[0]*1000).toFixed(3)} / Y ${(pitch[1]*1000).toFixed(3)} mm`;
  if(lastSpansSession!==state.session){$('span-x').value=(pitch[0]*6000).toFixed(2);$('span-y').value=(pitch[1]*9000).toFixed(2);lastSpansSession=state.session;}}
 const t=state.target;const key=JSON.stringify([state.session,t?.corner,state.generation]);
 if(key!==targetKey){targetKey=key;inspected=null;$('contact-confirm').checked=false;draw();}
 $('target-title').textContent=state.session?(t?`${t.role==='fit'?'拟合':'验证'}目标 (${t.corner})`:'本轮采集已完成'):'建立或载入会话';
 $('instruction').textContent=!t&&state.session?'本轮采样完成。移开机械臂并复查求解，或勾选记录进行复测。':state.busy?'正在执行操作，请等待确认结果。':state.hold_phase==='holding'?'手动用 A 点轻触锁定参考位置标出的目标（非实时检测），停稳后勾选并记录。':state.session?'闭合保持未启动。采集前清空开合区域并明确确认。':'先让完整棋盘进入画面，再建立会话。';
 $('message').textContent=clientError||state.message;$('message').classList.toggle('error',!!clientError||state.job?.status==='failed'||!!state.stop_error);
 $('job').textContent=state.busy?`任务进行中：${state.busy}`:state.job?`上次操作：${state.job.status}`:'';
 const analysis=state.analysis;let msg=analysis.state==='complete'?`完整检测 ${analysis.corners}/70 · RMS ${analysis.rms_px.toFixed(3)} px`:`未完整检测：${analysis.message||'等待检测'}`;
 if(analysis.drift_px)msg+=` · 相对参考 RMS ${analysis.drift_px.rms.toFixed(2)} px`;
 $('vision-message').textContent=msg+'。已有会话的编号和红圈固定在初始参考位置，遮挡不会清空或重定位；相机与棋盘必须保持固定。';
 if(liveCapturedAt && Date.now()/1000-liveCapturedAt>3){livePoints=[];liveCapturedAt=0;}
 document.querySelectorAll('.steps span').forEach(e=>e.classList.remove('current'));$(state.hold_phase==='holding'||state.hold_phase==='starting'?'step3':state.result?'step4':state.session?'step2':'step1').classList.add('current');
 renderRecords();renderResult();renderControls();draw();loadReferenceZoom();
 $('events').replaceChildren(...state.events.slice().reverse().map(e=>{const li=document.createElement('li');li.textContent=`${new Date(e.time*1000).toLocaleTimeString()} · ${e.message}`;return li;}));
}
function renderRecords(){
 const signature=JSON.stringify([state.session,state.records,state.result_file,state.result_stale,$('show-history').checked]);if(signature===resultRecordsKey)return;resultRecordsKey=signature;
 const errors=new Map();if(state.result?.touch_records){const counters={fit:0,validation:0};for(const r of state.result.touch_records){errors.set(r.index,state.result.residuals_mm[r.role]?.values[counters[r.role]++]);}}
 const rows=[];for(const r of state.records){if(r.excluded&&!$('show-history').checked)continue;const tr=document.createElement('tr');if(r.excluded)tr.className='excluded';
  const td=document.createElement('td');const check=document.createElement('input');check.type='checkbox';check.disabled=r.excluded;check.checked=selected.has(r.index);check.onchange=()=>{check.checked?selected.add(r.index):selected.delete(r.index);renderControls();};td.append(check);tr.append(td);
  const texts=[`#${r.index} · (${r.corner})`,r.role==='fit'?'拟合':'验证',r.excluded?'已排除 · 保留原始记录':'有效',errors.has(r.index)?`${errors.get(r.index).toFixed(2)}${state.result_stale?'（旧）':''}`:'—',r.repeat_delta_mm?.toFixed(2)||'—'];
  for(const text of texts){const cell=document.createElement('td');cell.textContent=text;tr.append(cell);}
  const ops=document.createElement('td'),inspect=document.createElement('button');inspect.textContent='详情';inspect.onclick=()=>{$('record-json').textContent=JSON.stringify(r,null,2);$('record-dialog').showModal();};ops.append(inspect);
  if(!r.excluded){const exclude=document.createElement('button');exclude.textContent='排除';exclude.className='edit-record';exclude.onclick=()=>excludeRecord(r);ops.append(exclude);}tr.append(ops);rows.push(tr);
 }$('records').replaceChildren(...rows);$('records-empty').classList.toggle('hidden',rows.length>0);
 for(const id of selected){if(!state.records.some(r=>r.index===id&&!r.excluded))selected.delete(id);}
}
function renderResult(){
 const r=state.result;const badge=$('result-state');badge.textContent=!r?'尚未求解':state.result_stale?'结果已过期 · 需重新复查求解':r.quality_passed?'通过触碰门限 · 未启用':'未通过门限 · 禁止当作已验收结果';badge.className=`badge ${r?(state.result_stale?'warn':r.quality_passed?'ok':'bad'):''}`;
 const key=JSON.stringify([state.result_file,state.result_stale]);if(key!==lastResultKey){lastResultKey=key;$('metrics').replaceChildren();if(r){for(const role of ['fit','validation'])for(const metric of ['rms','max']){const v=r.residuals_mm[role][metric],fallback=metric==='max'?6:role==='fit'?3:5,limit=r.thresholds_mm?.[role]?.[metric]??fallback;const box=document.createElement('div');box.className='metric'+((r.threshold_comparison==='lt'?v>=limit:v>limit)?' bad':'');const small=document.createElement('small');small.textContent=`${role==='fit'?'拟合':'验证'} ${metric.toUpperCase()} / mm`;const strong=document.createElement('strong');strong.textContent=v.toFixed(2);box.append(small,strong);$('metrics').append(box);}}}
 $('matrix').textContent=r?JSON.stringify(r.T_base_camera,null,2):'尚无结果';
 $('board-check').textContent=state.board_check?`最近正式复查：RMS ${state.board_check.corner_drift_px.rms.toFixed(3)} px，最大 ${state.board_check.corner_drift_px.max.toFixed(3)} px`:'尚未通过本轮正式棋盘复查';
}
function renderControls(){
 if(!state)return;const busy=!!state.busy||submitting,owned=!!lease,idle=!['starting','holding','stopping'].includes(state.hold_phase),session=!!state.session;
 $('claim').disabled=owned||state.control_taken||!idle;$('release').disabled=!owned;
 $('stop').disabled=!token;$('start').disabled=!owned||busy||!idle||!session||!!state.stop_error||!state.target||!$('clear-confirm').checked;
 $('capture').disabled=!owned||busy||state.hold_phase!=='holding'||!state.target||!$('contact-confirm').checked;
 for(const id of ['init','load'])$(id).disabled=!owned||busy||!idle;
 for(const id of ['geometry','preflight','reset','archive'])$(id).disabled=!owned||busy||!idle||!session;
 $('restore').disabled=!owned||busy||!idle||!$('archives').value;
 $('management-hint').textContent=!owned?'请先点击顶部“取得操作权”，再新建或管理记录。':!idle?'请先停止采集并等待夹爪保持结束，再管理会话。':busy?'操作正在进行，请等待结果。':state.stop_error?'夹爪故障仍锁定：可管理数据，禁止启动夹爪。':'可建立新会话，或清空本轮／归档当前会话；原始记录可恢复。';
 $('repeat').disabled=!owned||busy||!idle||!selected.size;
 $('check-solve').disabled=!owned||busy||!idle||!session||!$('board-clear-confirm').checked;
 for(const e of document.querySelectorAll('.edit-record'))e.disabled=!owned||busy||!idle;
 $('copy').disabled=!state.result;$('download-result').disabled=!state.result;$('download-session').disabled=!session;
}
async function poll(){if(polling)return;polling=true;try{state=await api('/api/status');$('connection').textContent='服务已连接';$('connection').className='badge ok';render();}catch(e){$('connection').textContent='服务失联 · 控制已暂停';$('connection').className='badge bad';lease='';error(e);$('capture').disabled=true;$('start').disabled=true;}finally{polling=false;}}
async function heartbeat(){if(!lease)return;try{await api('/api/heartbeat',{});}catch(e){lease='';error(e);renderControls();}}
async function frameLoop(){
 if(imageBusy)return;imageBusy=true;
 try{
  const header=await image('/api/frame',$('live'));
  const detection=header?JSON.parse(header):null;
  const fresh=detection&&Date.now()/1000-detection.captured_at_s<=3;
  livePoints=fresh&&detection.state==='complete'&&Array.isArray(detection.points_px)&&detection.points_px.length===70?detection.points_px:[];
  liveCapturedAt=livePoints.length?detection.captured_at_s:0;
  $('frame-error').classList.add('hidden');
  $('frame-age').textContent=fresh?`${(Date.now()/1000-detection.captured_at_s).toFixed(1)} 秒前`:'当前画面无完整检测';
  $('detection-badge').textContent=livePoints.length?'当前帧 · 70/70 内角点':'当前帧未完整检测';
  $('detection-badge').className=`badge ${livePoints.length?'ok':'warn'}`;
 }catch(e){
  livePoints=[];liveCapturedAt=0;$('frame-error').classList.remove('hidden');
  $('detection-badge').textContent='实时画面不可用';$('detection-badge').className='badge bad';
  $('frame-age').textContent='画面不可用';
 }finally{draw();imageBusy=false;setTimeout(frameLoop,500);}
}
async function sessions(){try{
 for(const [id,path,label] of [['sessions','/api/sessions','选择会话'],['archives','/api/archives','选择已归档会话']]){
  const names=await api(path),select=$(id),before=select.value;
  if(JSON.stringify(names)!==select.dataset.names){select.replaceChildren(new Option(label,''),...names.map(n=>new Option(n,n)));select.dataset.names=JSON.stringify(names);if(names.includes(before))select.value=before;}
 }renderControls();
}catch(e){error(e);}}

function spans(){return [Number($('span-x').value),Number($('span-y').value)];}
$('claim').onclick=async()=>{try{clientError=null;lease=(await api('/api/claim',{})).lease;await poll();}catch(e){error(e);}};
$('release').onclick=async()=>{try{await api('/api/release',{});lease='';await poll();}catch(e){error(e);}};
$('stop').onclick=async()=>{try{await api('/api/stop',{});$('clear-confirm').checked=false;$('contact-confirm').checked=false;await poll();}catch(e){error(e);}};
$('init').onclick=async()=>{const measured=spans();if(await confirmAction('建立新会话并锁定当前棋盘；旧会话保留，不闭合夹爪。确认相机与棋盘已固定？'))action('init',{spans_mm:measured});};

$('reset').onclick=async()=>{const expected=sessionVersion();if(await confirmAction('清空当前会话的全部有效采样？旧记录会保留在历史和备份中。棋盘及相机必须保持原位；若已移动，请新建会话。'))action('reset',expected);};
$('archive').onclick=async()=>{const expected=sessionVersion();if(await confirmAction('从会话列表移除当前旧会话？将退出该会话并归档，文件不会永久删除，可在恢复列表找回。'))action('archive',expected);};
$('restore').onclick=()=>{if($('archives').value)action('restore',{name:$('archives').value});};
$('archives').onchange=renderControls;
$('show-history').onchange=()=>{renderRecords();renderControls();};
$('load').onclick=()=>{if($('sessions').value)action('load',{name:$('sessions').value});};
$('geometry').onclick=async()=>{if(await confirmAction('按尺量跨度修改棋盘几何？将保留备份，重新计算图像位姿，并使旧结果过期。'))action('geometry',{spans_mm:spans()});};
$('start').onclick=async()=>{if(await confirmAction('将立即真实闭合夹爪。确认开合区域无人、无物体？机械臂不会自动移动。')){action('start',{clear_confirmed:true});$('clear-confirm').checked=false;}};
$('preflight').onclick=()=>action('preflight');
$('capture').onclick=()=>{if(state?.target){const payload={corner:state.target.corner,generation:state.generation,contact_confirmed:true};$('contact-confirm').checked=false;action('capture',payload);}};
$('repeat').onclick=()=>action('repeat',{indices:[...selected]});
$('check-solve').onclick=()=>{action('check_solve');$('board-clear-confirm').checked=false;};
for(const id of ['clear-confirm','contact-confirm','board-clear-confirm'])$(id).onchange=renderControls;
$('close-dialog').onclick=()=>$('record-dialog').close();
$('copy').onclick=async()=>{try{await navigator.clipboard.writeText(JSON.stringify(state.result.T_base_camera));}catch(e){error(e);}};
async function download(path,name){try{const response=await fetch(path,{headers:headers()});if(!response.ok)throw new Error('导出失败');const url=URL.createObjectURL(await response.blob()),a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),5000);}catch(e){error(e);}}
$('download-result').onclick=()=>download('/api/result',state.result_file);
$('download-session').onclick=()=>download('/api/manifest','session.json');
function releaseOnExit(){if(confirmPending)finishConfirm(false);if(lease){fetch('/api/release',{method:'POST',headers:headers({'Content-Type':'application/json'}),body:'{}',keepalive:true}).catch(()=>{});lease='';}}
addEventListener('pagehide',releaseOnExit);
document.addEventListener('visibilitychange',()=>{if(document.hidden)releaseOnExit();});
if(!token){error('缺少访问令牌。请使用服务器输出的完整启动链接。');$('connection').textContent='未认证';document.querySelectorAll('button').forEach(b=>b.disabled=true);}else{poll();sessions();frameLoop();image('/api/contact',$('contact-diagram')).catch(()=>{});setInterval(poll,700);setInterval(heartbeat,800);setInterval(sessions,15000);}
