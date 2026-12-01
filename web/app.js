import {createScene} from './scene.js';
import {sample,originConfirmation} from './planner.js';
import {defaultWorkcell} from './workcell.js';
const $=id=>document.getElementById(id), clone=v=>JSON.parse(JSON.stringify(v));
const client=sessionStorage.getItem('jaka-v2-client')||('page-'+crypto.randomUUID());sessionStorage.setItem('jaka-v2-client',client);
let token='',route=[],defaults=[],selected=0,scene=null,plan=null,previewTime=0,playing=false,complete=false,reviewed=false,busy=false,polling=false;
let state={phase:'disconnected',connected:false,running:false,owner:'',events:[]},source='file',routeLabel='原始文件',last=0,lastHeart=0,executeError='';
let coverageValid=true;
let workcellSettings={...defaultWorkcell};
let previousLayout=null;
let previousEvents='';
try{const saved=JSON.parse(localStorage.getItem('jaka-workcell-v1')||'null');if(saved)for(const key of Object.keys(defaultWorkcell)){const input=document.querySelector('[data-workcell="'+key+'"]'),value=saved[key];if(Number.isFinite(value)&&value>=Number(input.min)&&value<=Number(input.max))workcellSettings[key]=value;}}catch{}
function assemblyStatus(phase,layout){
 const label={rest:'待取料',carried:'运送方向盘',installed:'方向盘已就位 · 示意'}[phase];
 if($('assembly-state').textContent!==label)$('assembly-state').textContent=label;
 if(layout===previousLayout)return;
 previousLayout=layout;
 $('workcell-coordinates').textContent='取料 P1：'+layout.pickPosition.toArray().map(v=>(v*1000).toFixed(1)).join(' / ')+' mm；安装：'+layout.installPosition.toArray().map(v=>(v*1000).toFixed(1)).join(' / ')+' mm。';
 $('workcell-fit').textContent='图形对齐残差 '+(layout.alignment.positionError*1000).toFixed(2)+' mm / '+(layout.alignment.angleError*180/Math.PI).toFixed(3)+'°。车架尺寸与取放动作均为示意。';
}
window.__workbenchReady=false;
function notice(text,type=''){ $('notice').textContent=text;$('notice').className=type;}
async function api(path,body){const c=new AbortController(),t=setTimeout(()=>c.abort(),5000);try{
 const r=await fetch('/api/'+path,{method:body===undefined?'GET':'POST',headers:{'X-Twin-Token':token,...(body===undefined?{}:{'Content-Type':'application/json'})},body:body===undefined?undefined:JSON.stringify({...body,client}),signal:c.signal});
 const raw=await r.text();let v;try{v=JSON.parse(raw);}catch{throw Error('本地服务返回空响应或非JSON，请确认3120服务正在运行');}if(!r.ok||v.ok!==true)throw Error(v.error||'本地请求失败');return v.data;
 }catch(e){if(e.name==='AbortError')throw Error('本地服务响应超时，请检查运行窗口');if(e instanceof TypeError)throw Error('无法连接本地服务，请重新启动平台');throw e;}finally{clearTimeout(t);}}
function timeLabel(t){return Math.floor(t/60).toString().padStart(2,'0')+':'+Math.floor(t%60).toString().padStart(2,'0');}
const jointReadouts=Array.from({length:6},(_,i)=>{
 const item=document.createElement('div');
 item.className='joint-readout';
 const name=document.createElement('small');
 name.textContent='J'+(i+1);
 const number=document.createElement('span');
 number.textContent='—';
 item.append(name,number);
 $('joint-values').append(item);
 return number;
});
function setQ(q){
 scene?.apply(q);
 q.forEach((value,i)=>{
  const text=(value*180/Math.PI).toFixed(2);
  if(jointReadouts[i].textContent!==text)jointReadouts[i].textContent=text;
 });
}
function invalidate(text){plan=null;playing=false;complete=false;reviewed=false;previewTime=0;executeError='';$('review').checked=false;scene?.path(null);source='file';$('view-label').textContent='文件点位 · 离线预览';$('timeline').value=0;$('time-label').textContent='00:00 / 00:00';renderControls();if(text)notice(text);}
function numberInput(value,step,change,label){const input=document.createElement('input');input.type='number';input.step=String(step);input.value=String(value);input.setAttribute('aria-label',label);input.disabled=state.running||playing||busy;input.addEventListener('change',()=>{const n=Number(input.value);if(input.value.trim()===''||!Number.isFinite(n)){notice('请输入有效数字','error');input.value=String(value);return;}change(n);});return input;}
function selectPoint(i){selected=i;renderTcp();for(const [j,tr]of [...$('point-rows').children].entries())tr.classList.toggle('selected',j===i);if(!playing&&!state.running){source='file';setQ(route[i].joints);scene?.inspectPoint(i,route.length);$('view-label').textContent='点位 '+route[i].name+' · 静态检查';}}
function pointChange(){invalidate('轨迹已修改，之前的预览确认已撤销。');renderTable();if(route[selected])setQ(route[selected].joints);}
function renderTable(){const body=$('point-rows');body.replaceChildren();route.forEach((p,i)=>{const tr=document.createElement('tr');tr.classList.toggle('selected',selected===i);const name=document.createElement('td'),button=document.createElement('button');button.className='point-name';button.textContent=p.name;button.addEventListener('click',()=>selectPoint(i));name.append(button);tr.append(name);
  for(let j=0;j<6;j++){const cell=document.createElement('td');cell.append(numberInput(Number((p.joints[j]*180/Math.PI).toFixed(3)),.1,n=>{if(Math.abs(n)>360){notice('关节输入范围为±360°','error');renderTable();return;}p.joints[j]=n*Math.PI/180;selected=i;pointChange();},p.name+' J'+(j+1)));tr.append(cell);}
  for(const key of ['speed','dwell']){const cell=document.createElement('td');cell.append(numberInput(p[key],.5,n=>{if((key==='speed'&&(n<=0||n>10))||(key==='dwell'&&(n<0||n>10))){notice('速度范围(0,10]°/s，停留范围[0,10]秒','error');renderTable();return;}p[key]=n;selected=i;pointChange();},p.name+' '+key));tr.append(cell);}
  const actions=document.createElement('td');for(const [text,fn,disabled]of [['↑',()=>swap(i,-1),i===0],['↓',()=>swap(i,1),i===route.length-1],['删除',()=>{route.splice(i,1);selected=Math.min(selected,route.length-1);pointChange();},route.length<=2]]){const b=document.createElement('button');b.className='row-btn';b.textContent=text;b.dataset.fixedDisabled=String(disabled);b.disabled=disabled||state.running||playing||busy;b.addEventListener('click',fn);actions.append(b);}tr.append(actions);body.append(tr);
 });$('point-count').textContent=route.length;$('route-label').textContent=routeLabel+' · '+route.length+' 个点';renderTcp();scene?.configureWorkcell(route,workcellSettings);}
function renderTcp(){const p=route[selected];if(!p)return;$('selected-point').textContent=p.name+' · TCP参考值';$('tcp-inputs').replaceChildren(...['X','Y','Z','Rx','Ry','Rz'].map((name,i)=>{const label=document.createElement('label');label.append(document.createTextNode(name));label.append(numberInput(p.tcp[i],.001,n=>{p.tcp[i]=n;pointChange();},p.name+' '+name));return label;}));}
function swap(i,d){[route[i],route[i+d]]=[route[i+d],route[i]];selected=i+d;pointChange();}
function fresh(){return state.connected&&Date.now()/1000-state.sampleTime<1;}
function currentReason(){
 if(!state.connected)return '请先连接设备。离线预览也可以先检查文件。';
 if(state.owner!==client)return '当前设备由另一个页面会话连接。';
 if(state.running)return '轨迹正在执行，可使用下方请求停止。';
 const reason=originConfirmation({plan,complete,reviewed,busy});if(reason)return reason;
 if(!fresh())return '设备反馈过期，等待恢复。';
 if(!state.powered||!state.enabled)return '请先在示教器上完成上电与使能。';
 if(executeError)return executeError;
 return '';
}
function renderControls(){
 const active=state.running,owned=state.owner===client;
 $('ip-field').hidden=$('mode').value!=='real';
 for(const input of document.querySelectorAll('[data-workcell]'))input.disabled=active||playing||busy;$('reset-workcell').disabled=active||playing||busy;
 const editingLocked=active||playing||busy;for(const input of document.querySelectorAll('#point-rows input,#tcp-inputs input'))input.disabled=editingLocked;for(const button of document.querySelectorAll('#point-rows .row-btn'))button.disabled=editingLocked||button.dataset.fixedDisabled==='true';for(const radio of document.querySelectorAll('input[name=origin]'))radio.disabled=editingLocked;
 $('connect').disabled=busy||active||state.phase==='connecting'||state.phase==='disconnecting'||state.connected;
 $('connect').textContent=state.phase==='connecting'?'正在连接…':'连接设备';
 $('disconnect').disabled=busy||active||(!state.connected&&state.phase!=='error')||!owned;
 $('mode').disabled=state.connected||active||busy||state.phase==='connecting';$('ip').disabled=$('mode').disabled;
 $('preview').disabled=busy||active||!scene||route.length<2; $('import').disabled=busy||active||playing;$('restore').disabled=busy||active||playing;
 $('add-point').disabled=busy||active||playing||route.length>=100;
 $('pause').disabled=!plan||active||complete; $('pause').textContent=playing?'暂停预览':'继续预览';
 $('review').disabled=!plan||!complete||busy||active; if(!busy)$('review').checked=reviewed;
 $('timeline').disabled=!plan||active||busy; $('rate').disabled=active;
 const reason=currentReason();$('execute-reason').textContent=reason||'已确认本版含起点预览，可提交执行。';$('execute').disabled=!!reason;$('execute').textContent=(state.connected?state.mode:$('mode').value)==='real'?'执行实体轨迹':'执行模拟轨迹';
 $('stop').disabled=!state.connected||!owned||!active;
 $('preview-status').textContent=active?'正在按确认轨迹执行':!plan?'尚未预览':complete?(reviewed?'预览已确认':'完整预览已结束，可勾选确认'):(playing?'正在播放 · '+(plan.fromLive?'包含设备起点':'离线文件点位'):'预览已暂停，点击继续');
 $('execution-progress').hidden=!active;$('execution-stage').textContent='第 '+(state.segment||0)+' / '+(state.totalSegments||0)+' 段';$('execution-meter').max=state.totalSegments||1;$('execution-meter').value=state.segment||0;
}
function renderFeedback(){
 const status=$('connection-label');status.className='status'+(state.connected?(state.mode==='real'?' connected real':' connected'):state.error?' error':'');status.textContent=state.connected?(!fresh()?'设备反馈已过期':state.mode==='real'?'实机已连接':'本机模拟已连接'):state.phase==='connecting'?'正在连接设备':'未连接设备';
 $('power').textContent='上电 '+(state.connected?(state.powered?'已上电':'未上电'):'—');$('enable').textContent='使能 '+(state.connected?(state.enabled?'已使能':'未使能'):'—');$('context').textContent='工具 '+(state.connected?(state.tool??'—'):'—')+' / 坐标系 '+(state.connected?(state.frame??'—'):'—');
 $('feedback-source').textContent=state.connected?(state.mode==='real'?'实体控制器':'本机模拟器'):'未连接';$('tcp-feedback').textContent=state.connected?state.tcp?.slice(0,3).map(v=>v.toFixed(2)).join(' / '):'—';$('sample-age').textContent=state.connected?Math.max(0,Date.now()/1000-state.sampleTime).toFixed(1)+' 秒前':'—';
 const events=state.events||[],key=JSON.stringify(events);
 if(key!==previousEvents){
  previousEvents=key;
  $('events').replaceChildren(...[...events].reverse().map(e=>{const li=document.createElement('li'),t=document.createElement('time');t.textContent=e.time;li.append(t,document.createTextNode(e.text));return li;}));
 }
 renderControls();
}
async function poll(){if(polling)return;polling=true;try{const previous=state;state=await api('state');if(state.phase==='ready'&&!previous.connected&&state.connected)notice(state.mode==='real'?'实机只读反馈已连接，请与示教器核对六轴位置。':'本机模拟已连接，可读取模拟起点预览。','success');
 if(state.running){playing=false;source='live';scene?.hidePath();if(fresh()){setQ(state.joints);scene?.liveMotion(state,route);}$('view-label').textContent=(state.mode==='real'?'实机反馈':'本机模拟反馈')+' · 第 '+state.segment+' 段';}
 else if(previous.running){plan=null;complete=false;reviewed=false;executeError='';renderTable();notice(state.error||state.message,state.error?'error':'success');}
 else if(source==='live'&&fresh()&&state.joints)setQ(state.joints);
 if(previous.connected&&!state.connected){invalidate();notice(state.error||'设备已断开','error');renderTable();}
 if(state.error&&state.error!==previous.error)notice(state.error,'error');
 renderFeedback();if(state.running&&state.owner===client&&Date.now()-lastHeart>450){lastHeart=Date.now();await api('heartbeat',{});}
 }catch(e){if(state.running){notice('反馈连接中断，请核对现场状态：'+e.message,'error');}else notice(e.message,'error');state.sampleTime=0;renderControls();}finally{polling=false;}}
async function task(fn){if(busy)return;busy=true;renderControls();try{await fn();}catch(e){notice(e.message,'error');}finally{busy=false;renderControls();}}
$('connect').onclick=()=>task(async()=>{invalidate();await api('connect',{mode:$('mode').value,ip:$('mode').value==='mock'?'127.0.0.1':$('ip').value.trim()});source='live';notice('正在连接；连接本身不会上电或移动机械臂。');await poll();});
$('disconnect').onclick=()=>task(async()=>{await api('disconnect',{});invalidate();notice('正在退出设备会话。');await poll();});
$('mode').onchange=()=>invalidate('连接方式已选择，请连接设备。');
$('preview').onclick=()=>task(async()=>{
 const useLive=document.querySelector('input[name=origin]:checked').value==='live';
 playing=false;complete=false;reviewed=false;executeError='';
 coverageValid=true;plan=await api('prepare',{points:clone(route),useLive});previewTime=0;source='preview';scene.path(plan);setQ(plan.segments[0].start);$('view-label').textContent=plan.fromLive?'仿真预览 · 包含设备起点0':'仿真预览 · 文件点位';playing=true;renderTable();notice('仅播放网页仿真，实体机械臂不会运动。');
});
$('pause').onclick=()=>{if(plan&&!complete&&!state.running){if(!coverageValid){previewTime=0;coverageValid=true;notice('已从头重新播放，请完整检查本版轨迹。');}playing=!playing;renderControls();renderTable();}};
$('timeline').oninput=()=>{if(plan&&!state.running){playing=false;complete=false;reviewed=false;coverageValid=false;previewTime=Number($('timeline').value)*plan.duration;setQ(sample(plan,previewTime).q);scene.previewMotion(plan,previewTime,route.length);renderControls();renderTable();notice('已拖动进度，请继续完整播放后重新确认。');}};
$('review').onchange=()=>{const checked=$('review').checked;task(async()=>{if(!checked){reviewed=false;return;}if(!complete||!plan){$('review').checked=false;return;}try{await api('review',{planId:plan.id});reviewed=true;notice(plan.fromLive?'本版含起点预览已确认。':'离线预览已确认。实机执行前仍需读取设备起点。','success');}catch(e){reviewed=false;$('review').checked=false;throw e;}});};
for(const radio of document.querySelectorAll('input[name=origin]'))radio.onchange=()=>{if(!state.running){invalidate('起点选择已变化，请重新预览。');renderTable();}};
$('execute').onclick=()=>{if(currentReason())return;if(state.mode==='real')$('execute-dialog').showModal();else sendExecution(false);};
async function sendExecution(real){return task(async()=>{try{await api('execute',{planId:plan.id,confirmReal:real?'已现场确认路径和实体急停':''});reviewed=false;playing=false;source='live';notice('执行已提交。数字模型将跟随实际反馈。');await poll();renderTable();}catch(e){executeError=e.message;throw e;}});}
$('execute-cancel').onclick=()=>$('execute-dialog').close();$('execute-confirm').onclick=()=>{$('execute-dialog').close();sendExecution(true);};
$('stop').onclick=async()=>{try{await api('stop',{});notice('已提交停止请求，请核对现场停稳。');}catch(e){notice('停止请求未送达，请现场处理：'+e.message,'error');}};
$('import').onclick=()=>$('file').click();$('file').onchange=()=>{const f=$('file').files[0];$('file').value='';if(!f)return;if(f.size>1024*1024){notice('点位文件不能超过1MB','error');return;}task(async()=>{const result=await api('import',{filename:f.name,text:await f.text()});route=result.points;selected=0;routeLabel=f.name;invalidate('点位已导入，请检查并预览。');renderTable();setQ(route[0].joints);});};
$('restore').onclick=()=>{route=clone(defaults);selected=0;routeLabel='原始文件';invalidate('已恢复默认坐标文件，没有修改TXT文件。');renderTable();setQ(route[0].joints);};
$('add-point').onclick=()=>{if(state.running)return;const i=selected+1;const p=clone(route[selected]);p.name='过渡点'+Date.now().toString().slice(-4);route.splice(i,0,p);selected=i;pointChange();notice('已复制所选点作为过渡点，请修改关节与TCP后重新预览。');};
$('export').onclick=()=>{const blob=new Blob([JSON.stringify({schema:'jaka-workbench-route-v1',units:'joint rad / TCP mm+rad',points:route},null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='JAKA轨迹.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
$('save').onclick=()=>{try{localStorage.setItem('jaka-v2-draft',JSON.stringify(route));notice('草稿已保存到此浏览器；分享给队友请使用“导出轨迹”。','success');}catch(e){notice('浏览器无法保存草稿，请导出JSON。','error');}};
$('help').onclick=()=>$('help-dialog').showModal();$('help-close').onclick=()=>$('help-dialog').close();
for(const [id,v]of [['home-view','home'],['front-view','front'],['top-view','top']])$(id).onclick=()=>scene?.view(v);
for(const input of document.querySelectorAll('[data-workcell]')){const key=input.dataset.workcell;input.value=workcellSettings[key];input.onchange=()=>{if(!input.checkValidity()||input.value.trim()===''){input.value=workcellSettings[key];notice('请输入工位参数允许范围内的数值','error');return;}workcellSettings[key]=Number(input.value);invalidate('工位布置已调整，请重新检查预览。');renderTable();try{localStorage.setItem('jaka-workcell-v1',JSON.stringify(workcellSettings));}catch{}};}
$('reset-workcell').onclick=()=>{workcellSettings={...defaultWorkcell};for(const input of document.querySelectorAll('[data-workcell]'))input.value=workcellSettings[input.dataset.workcell];try{localStorage.removeItem('jaka-workcell-v1');}catch{}invalidate('已根据当前文件的首末点恢复工位布置。');renderTable();};
function frame(now){requestAnimationFrame(frame);const dt=last?Math.min((now-last)/1000,.1):0;last=now;
 if(playing&&plan&&!state.running){previewTime=Math.min(plan.duration,previewTime+dt*Number($('rate').value));const s=sample(plan,previewTime);setQ(s.q);scene.previewMotion(plan,previewTime,route.length);$('timeline').value=plan.duration?previewTime/plan.duration:1;$('time-label').textContent=timeLabel(previewTime)+' / '+timeLabel(plan.duration);if(previewTime>=plan.duration){playing=false;complete=coverageValid;renderControls();renderTable();notice(coverageValid?'完整往返预览已结束。检查后勾选右侧确认框。':'进度已跳转，请点击继续预览从头检查。',coverageValid?'success':'');}}
}
async function boot(){try{const r=await fetch('/api/bootstrap'),v=await r.json();token=v.token;defaults=v.points;route=clone(defaults);const saved=localStorage.getItem('jaka-v2-draft');if(saved){try{const parsed=JSON.parse(saved);const data=await api('import',{filename:'draft.json',text:JSON.stringify(parsed)});route=data.points;routeLabel='浏览器草稿';}catch{localStorage.removeItem('jaka-v2-draft');}}
 renderTable();scene=await createScene($('viewport'),{points:route,settings:workcellSettings,onAssembly:assemblyStatus,hasCad:v.hasCad});$('model-kind').textContent='JAKA Zu12 · '+scene.modelKind;$('scene-loading').remove();setQ(route[0].joints);renderControls();await poll();setInterval(poll,250);requestAnimationFrame(frame);window.__workbenchReady=true;
 }catch(e){const loading=$('scene-loading');if(loading)loading.textContent='加载未完成：'+e.message;notice(e.message,'error');}}
boot();
