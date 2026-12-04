'use strict';
const el=id=>document.getElementById(id);
const text=(id,value)=>{el(id).textContent=value??'';};
const fmt=(n,d=2)=>Number.isFinite(n)?n.toFixed(d):'—';
let latest=null, drawing=false, imageId=null, logSignature='', stream;
const plotKeys=new Map();
let activeView='sensors';
function showTab(view){
  if(!['sensors','lidar','servos','drive','device','logs','connection'].includes(view))return;
  if(activeView==='drive' && view!=='drive')disarmDrive();
  if(activeView==='servos' && view!=='servos')releaseServoHold();
  activeView=view;
  if(view==='lidar'||view==='sensors')el(view==='lidar'?'lidar-detail-grid':'lidar-overview').append(el('lidar-raw-card'));
  document.querySelectorAll('[role=tab][data-view]').forEach(tab=>{const selected=tab.dataset.view===view;tab.setAttribute('aria-selected',String(selected));tab.tabIndex=selected?0:-1;});
  for(const name of ['sensors','lidar','servos','drive','device','logs','connection'])el(name+'-view').hidden=name!==view;
  if(latest)schedule(latest);
}
const plotLayout={paper_bgcolor:'#000',plot_bgcolor:'#000',font:{family:'ui-monospace, SFMono-Regular, Consolas, monospace',color:'#aaa',size:10},margin:{l:42,r:12,t:8,b:32},showlegend:true,legend:{orientation:'h'},xaxis:{gridcolor:'#202020',zerolinecolor:'#383838'},yaxis:{gridcolor:'#202020',zerolinecolor:'#383838'},hoverlabel:{bgcolor:'#000',bordercolor:'#777'},uirevision:'sensor-desk'};
async function command(path,data){
  text('control-error','');
  try{const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});
    if(!response.ok){const error=await response.json();throw new Error(error.error||'Control failed');}
    return await response.json();
  }catch(error){text('control-error',error.message);return null;}
}
async function plot(id,traces,layout,key){
  if(plotKeys.get(id)===key)return;
  await Plotly.react(el(id),traces,{...plotLayout,...layout,xaxis:{...plotLayout.xaxis,...layout.xaxis},yaxis:{...plotLayout.yaxis,...layout.yaxis}},{responsive:true,displaylogo:false,modeBarButtonsToRemove:['sendDataToCloud']});
  plotKeys.set(id,key);
}
function description(panel){
  return `${panel.status} · age ${panel.age===null?'—':fmt(panel.age)+' s'} · ${fmt(panel.rate_hz,1)} Hz${panel.error?' · '+panel.error:panel.last_error?' · last error: '+panel.last_error:''}`;
}
function xyz(values){return (values||[]).map(v=>fmt(v,0)).join(' / ');}
function facts(id,rows){
  el(id).replaceChildren(...rows.flatMap(([label,value])=>{
    const term=document.createElement('dt'),detail=document.createElement('dd');
    term.textContent=label;detail.textContent=value??'—';return [term,detail];
  }));
}
function battery(panel){
  const percent=panel.values?.battery_percent;
  el('battery-source').hidden=!latest?.replay;
  text('battery-percent',Number.isFinite(percent)?`${percent}%`:'—');
  el('battery-fill').style.width=`${Number.isFinite(percent)?percent:0}%`;
  el('battery-indicator').dataset.state=panel.status;
  el('battery-indicator').dataset.low=Number.isFinite(percent)&&percent<20;
  const label=`Battery: ${Number.isFinite(percent)?percent+'%':'unavailable'}${latest?.replay?' (recorded)':''} · ${description(panel)}`;
  el('battery-indicator').title=label;el('battery-indicator').setAttribute('aria-label',label);
}
function sessionNotice(state){
  const stopped=['ERROR','CLOSED'].includes(state.session.state);
  if(!state.replay)text('mode',stopped?'SESSION STOPPED':'LIVE SESSION');
  el('mode').dataset.state=!state.replay&&stopped?'STOPPED':'ACTIVE';
  el('session-notice').hidden=!!state.replay||!stopped;
  if(state.replay||!stopped)return;
  text('session-notice-title','Acquisition stopped · displaying last data');
  text('session-notice-reason',state.session.error||'The bot session has closed.');
  const lowBattery=state.session.stop_reason==='low_battery'||state.session.error?.startsWith('Battery below 5%');
  const percent=state.session.battery_percent_at_stop??state.panels.battery.values?.battery_percent;
  text('session-notice-help',lowBattery?
    `Reported battery at stop: ${Number.isFinite(percent)?percent+'%':'below 5%'}. Recharge the bot, then restart the CLI session. Switching LiDAR views or refreshing this page does not restart acquisition.`:
    state.session.stop_reason==='udp_silent'?
      'The K10 stopped sending UDP packets. Last received at '+fmt(state.session.last_udp_at,1)+' s. Check the bot and Wi-Fi, then restart the CLI session.':
    'Restart the CLI session to reconnect. Changing views does not restart acquisition.');
}
function summary(name,panel){
  const v=panel.values;
  if(!v)return panel.error||'Waiting for the first measurement';
  if(name==='lidar'||name==='intensity')return `${panel.count} frames · ${description(panel)}`;
  if(name==='imu')return `X / Y / Z: ${xyz(v.accel_mg)} mg · |a| ${fmt(Math.hypot(...v.accel_mg),0)} mg`;
  if(name==='compass')return `${v.heading_deg}° · X / Y / Z: ${xyz(v.field_ut)} µT`;
  if(name==='vision')return `${v.blocks.length} boxes · ${v.arrows.length} arrows · ${v.width} × ${v.height} px`;
  if(name==='bump')return panel.count?`${panel.count} impacts · ${['X−','X+','Y−','Y+','Z−','Z+'][v.direction]} · ${xyz(v.accel_mg)} mg`:'No impacts received · 0 events';
  if(name==='battery')return `${v.battery_percent}% · age ${fmt(panel.age)} s`;
  if(name==='camera')return description(panel);
  if(name==='logs')return `${latest.logs.length} buffered rows · ${description(panel)}`;
  if(name==='connection')return `${latest.session.state} · matched reply ${fmt(v.reply_latency_ms)} ms · max heartbeat gap ${fmt(v.heartbeat_max_gap_ms)} ms`;
  return '';
}
async function history(state,name,field,labels,id,unit){
  const rows=state.histories[name],key=JSON.stringify([rows.length,rows[0]?.time,rows.at(-1)?.time,state.time.toFixed(1)]);
  const traces=labels.map((label,i)=>({type:'scatter',mode:'lines',name:label,
    x:rows.map(r=>r.time),y:rows.map(r=>labels.length===1?r.values[field]:r.values[field][i])}));
  await plot(id,traces,{xaxis:{title:{text:'Session seconds'},range:[Math.max(0,state.time-60),Math.max(1,state.time)]},yaxis:{title:{text:unit}}},key);
}
function vision(panel){
  const v=panel.values;
  el('vision-detections').replaceChildren();
  text('vision-detail',description(panel));
  const empty=!v||(!v.blocks.length&&!v.arrows.length);
  const ids=v?[...new Set([...v.blocks,...v.arrows].map(item=>item[4]))]:[];
  text('vision-ids',ids.length?'IDs: '+ids.map(id=>'#'+id).join(' '):'IDs: —');
  el('vision-empty').hidden=!empty;
  text('vision-empty',!v?(panel.error||'Waiting for HuskyLens frames.'):`${panel.status==='LIVE'?'Frames arriving; no detections reported.':'Last frame: no detections.'} Check algorithm / learning on sensor.`);
  if(!v){const c=el('vision-canvas');c.getContext('2d').clearRect(0,0,c.width,c.height);return;}
  const canvas=el('vision-canvas');canvas.width=v.width;canvas.height=v.height;
  const ctx=canvas.getContext('2d');
  ctx.strokeStyle='#202020';ctx.lineWidth=1;
  for(let x=0;x<=v.width;x+=v.width/8){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,v.height);ctx.stroke();}
  for(let y=0;y<=v.height;y+=v.height/6){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(v.width,y);ctx.stroke();}
  if(empty){ctx.fillStyle='#b7cadb';ctx.font='16px sans-serif';ctx.textAlign='center';ctx.fillText('No detections',v.width/2,v.height/2);ctx.font='12px sans-serif';ctx.fillText(`${v.width} × ${v.height} sensor pixels`,v.width/2,v.height/2+22);}
  ctx.textAlign='left';ctx.strokeStyle='#84ff9f';ctx.fillStyle='#84ff9f';ctx.lineWidth=2;ctx.font='12px monospace';
  v.blocks.forEach(([x,y,w,h,id,confidence])=>{ctx.strokeRect(x-w/2,y-h/2,w,h);ctx.fillText(`ID ${id} · ${confidence}`,Math.max(0,x-w/2),Math.max(12,y-h/2-3));});
  v.arrows.forEach(([x1,y1,x2,y2,id,confidence])=>{ctx.beginPath();ctx.moveTo(x1,y1);ctx.lineTo(x2,y2);const a=Math.atan2(y2-y1,x2-x1);ctx.lineTo(x2-10*Math.cos(a-.4),y2-10*Math.sin(a-.4));ctx.moveTo(x2,y2);ctx.lineTo(x2-10*Math.cos(a+.4),y2-10*Math.sin(a+.4));ctx.stroke();ctx.fillText(`ID ${id} · ${confidence}`,x1,y1);});
  if(!empty){
    const table=document.createElement('table'),head=document.createElement('thead'),header=document.createElement('tr');
    for(const label of ['Type','ID','Position / extent in sensor pixels','Confidence']){const th=document.createElement('th');th.textContent=label;header.append(th);}head.append(header);table.append(head);
    const body=document.createElement('tbody');
    for(const [type,items] of [['Box',v.blocks],['Arrow',v.arrows]])for(const [a,b,c,d,id,confidence] of items){
      const row=document.createElement('tr');
      for(const value of [type,id,type==='Box'?`Center (${a}, ${b}), size ${c} × ${d}`:`(${a}, ${b}) → (${c}, ${d})`,confidence]){const cell=document.createElement('td');cell.textContent=String(value);row.append(cell);}body.append(row);
    }
    table.append(body);el('vision-detections').append(table);
  }
}
let logsPaused=false, clearedLogs=new Set();
el('pause-logs').onclick=()=>{logsPaused=!logsPaused;text('pause-logs',logsPaused?'Resume view':'Pause view');if(!logsPaused&&latest)logs(latest);};
el('clear-logs').onclick=()=>{clearedLogs=new Set((latest?.logs||[]).map(row=>JSON.stringify(row)));el('log-rows').replaceChildren();logSignature='';};
function logs(state){
  if(logsPaused)return;
  const items=state.logs.filter(row=>!clearedLogs.has(JSON.stringify(row)));
  const signature=JSON.stringify([items,el('logger-filter').value,el('level-filter').value]);
  if(signature===logSignature)return;logSignature=signature;
  for(const [id,key] of [['logger-filter','logger'],['level-filter','level']]){
    const select=el(id),value=select.value,options=[...new Set(state.logs.map(row=>String(row[key])))].sort();
    select.replaceChildren(new Option('All',''),...options.map(v=>new Option(v,v)));select.value=options.includes(value)?value:'';
  }
  const rows=items.filter(row=>(!el('logger-filter').value||String(row.logger)===el('logger-filter').value)&&(!el('level-filter').value||String(row.level)===el('level-filter').value));
  el('log-rows').replaceChildren(...rows.map(row=>{const tr=document.createElement('tr');
    for(const value of [row.ts,row.level,`${row.logger} / ${row.source}`,row.message]){const td=document.createElement('td');td.textContent=String(value);tr.append(td);}return tr;}));
}
let servoSignature='', servoHold=null;

function releaseServoHold() {
  const hold=servoHold;
  if(!hold || hold.released)return;
  hold.released=true;
  hold.button.classList.remove('servo-holding');
  void command('/servo',{action:'hold-release',id:hold.id});
}

async function runServoHold(button, channel, value) {
  if(servoHold || button.disabled)return;
  const hold={id:crypto.randomUUID().replaceAll('-',''),button,released:false};
  servoHold=hold;
  button.classList.add('servo-holding');
  try {
    let result=await command('/servo',{action:'hold',id:hold.id,channel,value});
    while(result?.ticket && !hold.released) {
      await new Promise(resolve=>setTimeout(resolve,65));
      if(hold.released)break;
      result=await command('/servo',{action:'hold-renew',id:hold.id,ticket:result.ticket});
    }
  } finally {
    button.classList.remove('servo-holding');
    if(hold.released)void command('/servo',{action:'hold-release',id:hold.id});
    servoHold=null;
    if(latest)servoPanel(latest);
  }
}
window.addEventListener('blur',releaseServoHold);
document.addEventListener('visibilitychange',()=>{if(document.hidden)releaseServoHold();});

function servoPanel(state) {
  const enabled=state.servo_control_available&&!state.replay;
  const servo=state.servos||{channels:[],busy:false,error:null};
  if(!enabled) releaseServoHold();
  text('servo-status',!enabled?(state.replay?'Replay · recorded servo commands':'Controls unavailable · a healthy live session is required'):
    servo.busy?'Command active · Stop is available':servo.channels.length+' / 6 channels configured');
  text('servo-error',servo.error||'');
  const channels=new Set(servo.channels.map(row=>row.channel));
  const available=Array.from({length:6},(_,i)=>i).filter(i=>!channels.has(i));
  const signature=JSON.stringify(servo.channels.map(({value,...config})=>config));
  const body=el('servo-rows');
  if(signature!==servoSignature) {
    servoSignature=signature;
    const selected=el('servo-channel').value;
    el('servo-channel').replaceChildren(...available.map(i=>new Option('S'+i,String(i))));
    if(selected!==''&&available.includes(Number(selected)))el('servo-channel').value=selected;
    const edits=new Map([...body.rows].map(tr=>[Number(tr.dataset.channel),
      [tr.querySelector('.servo-target').value,tr.querySelector('.servo-duration')?.value,tr.querySelector('.servo-mode')?.value]]));
    body.replaceChildren(...servo.channels.map(row=>servoRow(row,edits.get(row.channel))));
  }
  const addDisabled=!enabled||servo.busy||!available.length;
  el('servo-stop').disabled=!enabled;
  for(const control of el('servo-add').elements) control.disabled=addDisabled;
  for(const [i,tr] of [...body.rows].entries()) {
    const row=servo.channels[i], continuous=row.kind==='continuous';
    tr.cells[1].textContent=row.value===null?'—':row.value+(continuous?'%':'°');
    for(const input of tr.querySelectorAll('input,select,button')) {
      input.disabled=!enabled||((servo.busy||!!servoHold) && input!==servoHold?.button);
    }
  }
}

function servoRow(row, edit) {
  const tr=document.createElement('tr');
  tr.dataset.channel=row.channel;
  const continuous=row.kind==='continuous';
  const type=tr.insertCell();
  type.textContent='S'+row.channel+' · '+(continuous?'continuous':row.kind+'°');
  tr.insertCell();
  const targetCell=tr.insertCell(), modeCell=tr.insertCell(), actions=tr.insertCell();
  const target=document.createElement('input');
  target.type='number';target.required=true;target.className='servo-target';
  target.min=continuous?-100:row.minimum;target.max=continuous?100:row.maximum;target.step=1;
  target.value=edit?.[0]??row.value??row.home??0;
  target.setAttribute('aria-label','S'+row.channel+' target '+(continuous?'percent':'degrees'));
  const slider=document.createElement('input');
  slider.type='range';slider.min=target.min;slider.max=target.max;slider.step=1;slider.value=target.value;
  slider.setAttribute('aria-label',target.getAttribute('aria-label')+' slider');
  slider.oninput=()=>{target.value=slider.value;};
  target.oninput=()=>{slider.value=target.value;};
  targetCell.append(target,slider);
  const apply=document.createElement('button'), remove=document.createElement('button');
  apply.type=remove.type='button';
  apply.textContent='Apply';remove.textContent='Remove';
  remove.onclick=()=>command('/servo',{action:'remove',channel:row.channel});
  if(continuous) {
    const mode=document.createElement('select'), duration=document.createElement('input');
    mode.className='servo-mode';mode.setAttribute('aria-label','S'+row.channel+' run mode');
    mode.append(new Option('Continuous','continuous'),new Option('Timed','timed'));
    mode.value=edit?.[2]??'continuous';
    duration.type='number';duration.step='any';duration.className='servo-duration';
    duration.required=true;duration.value=edit?.[1]??'1';
    duration.setAttribute('aria-label','S'+row.channel+' pulse seconds');
    const updateMode=()=>{
      const timed=mode.value==='timed';
      duration.hidden=!timed;
      apply.textContent=timed?'Start':'Hold to run';
    };
    mode.onchange=updateMode;
    modeCell.append(mode,' ',duration);
    updateMode();
    const startHold=()=>{
      if(mode.value!=='continuous'||!target.reportValidity())return;
      if(target.valueAsNumber===0){text('control-error','Set a nonzero target speed.');return;}
      void runServoHold(apply,row.channel,target.valueAsNumber);
    };
    apply.onpointerdown=event=>{
      if(mode.value!=='continuous'||event.button!==0)return;
      apply.setPointerCapture(event.pointerId);
      startHold();
    };
    apply.onpointerup=apply.onpointercancel=apply.onlostpointercapture=releaseServoHold;
    apply.onkeydown=event=>{
      if(mode.value==='continuous' && [' ','Enter'].includes(event.key)){
        event.preventDefault();
        if(!event.repeat)startHold();
      }
    };
    apply.onkeyup=event=>{if([' ','Enter'].includes(event.key))releaseServoHold();};
    apply.onblur=releaseServoHold;
    apply.onclick=()=>{
      if(mode.value!=='timed'||!target.reportValidity()||!duration.reportValidity())return;
      if(!(duration.valueAsNumber>0)){text('control-error','Enter a positive duration in seconds.');return;}
      command('/servo',{action:'set',channel:row.channel,value:target.valueAsNumber,duration:duration.valueAsNumber});
    };
  } else {
    modeCell.textContent='Position';
    apply.onclick=()=>{
      if(target.reportValidity())command('/servo',{action:'set',channel:row.channel,value:target.valueAsNumber});
    };
  }
  actions.append(apply,' ',remove);
  return tr;
}
async function render(state){
  latest=state;
  sessionNotice(state);
  const near=(state.panels.lidar.values?.values_mm||[]).filter(n=>n>=100&&n<=5000);
  const overview=[
    ['quick-distance','lidar',near.length?fmt(Math.min(...near)/1000,3)+' m':'—'],
    ['quick-imu','imu',state.panels.imu.values?xyz(state.panels.imu.values.accel_mg):'—'],
    ['quick-heading','compass',state.panels.compass.values?state.panels.compass.values.heading_deg+'°':'—'],
    ['quick-impact','bump',String(state.panels.bump.count)],
    ['quick-vision','vision',state.panels.vision.values?[...new Set([...state.panels.vision.values.blocks,...state.panels.vision.values.arrows].map(item=>'#'+item[4]))].join(' ')||'none':'—'],
    ['quick-coverage','lidar',state.panels.lidar.values?fmt(near.length/512*100,0)+'%':'—']];
  for(const [id,name,value] of overview){text(id,value);el(id).parentElement.dataset.state=state.panels[name].status;el(id).parentElement.title=description(state.panels[name]);}
  text('connection-state',`${state.replay?'OFFLINE REPLAY':state.session.state}${state.session.error?' · '+state.session.error:''}`);
  const connectionLabel=state.replay?'Offline replay':`${state.session.state} · ${description(state.panels.connection)}${state.session.error?' · '+state.session.error:''}`;
  el('connection-indicator').dataset.state=state.replay?'REPLAY':state.session.state==='ERROR'?'ERROR':state.panels.connection.status;
  el('connection-indicator').title=connectionLabel;el('connection-indicator').setAttribute('aria-label',connectionLabel);
  for(const [name,panel] of Object.entries(state.panels)){
    if(name==='battery'){battery(panel);continue;}
    if(name==='lidar'||name==='intensity')continue;
    const badge=el(name+'-status');badge.textContent=panel.status;badge.dataset.state=panel.status;
    text(name+'-summary',summary(name,panel));
    if(name!=='lidar'&&name!=='vision'&&name!=='connection'&&name!=='bump'&&name!=='logs')text(name+'-detail',description(panel));
  }
  const bump=state.panels.bump,impact=bump.count?bump.values:null,h=state.health;
  facts('bump-detail',[
    ['Events received',bump.count],['Last direction',impact?['X−','X+','Y−','Y+','Z−','Z+'][impact.direction]:'No impacts received'],
    ['Last acceleration',impact?xyz(impact.accel_mg)+' mg':'—'],['Last event',impact?fmt(bump.received_at)+' s into session':'—']]);
  facts('connection-detail',[
    ['Session',state.session.state],['Matched reply',fmt(h.reply_latency_ms)+' ms'],
    ['Latest heartbeat gap',fmt(h.heartbeat_gap_ms)+' ms'],['Largest heartbeat gap',fmt(h.heartbeat_max_gap_ms)+' ms'],
    ['Heartbeats sent',h.heartbeat_count],['Packets received',h.packets],['Malformed packets',h.malformed_packets],
    ['Last UDP packet',Number.isFinite(h.last_udp_at)?fmt(h.last_udp_at,2)+' s into session':'—'],
    ['Unexpected sender / action',`${h.wrong_sender??0} / ${h.wrong_action??0}`],['Reported board watchdog events',h.board_watchdog_events??0],
    ['Session fault',state.session.error||'None'],['Last packet error',h.last_packet_error||'None'],
    ['Cleanup',state.session.cleanup_errors?.length?state.session.cleanup_errors.join('; '):'No unconfirmed cleanup steps']]);
  const info=[['Bot name',state.metadata.name||'Not reported']];
  const firmware=state.metadata.firmware?.firmware??state.metadata.firmware??{};
  for(const [label,value] of [
    ['Firmware',firmware.firmware_version??firmware.version??firmware.project_name],['Board',firmware.board],
    ['Built',firmware.built_at_utc??firmware.build_date],['Branch',firmware.git_branch??firmware.branch],
    ['Commit',firmware.git_commit??firmware.commit],['Firmware information',firmware.error]]){
    if(value!==null&&value!==undefined&&typeof value!=='object')info.push([label,String(value)]);
  }
  facts('metadata',info);
  const camera=state.panels.camera.values;
  if(camera?.image_id&&camera.image_id!==imageId){imageId=camera.image_id;el('camera-image').src='/frame?id='+encodeURIComponent(imageId);el('camera-image').hidden=false;}
  if(!camera){el('camera-image').hidden=true;imageId=null;}
  el('camera-enabled').checked=state.camera_enabled;
  el('camera-enabled').disabled=!state.camera_available||(!state.replay&&state.session.state!=='LIVE');
  el('camera-control').title=state.camera_available?'':'Camera disabled until service fix';
  el('record').textContent=state.recording.active?'Stop recording':'Record';
  el('record').disabled=['ERROR','CLOSED'].includes(state.session.state)&&!state.recording.active;
  text('record-status',state.recording.error||[state.recording.file,state.recording.complete===true?'complete':''].filter(Boolean).join(' · '));
  if(state.replay){
    const r=state.replay;el('replay-controls').hidden=false;el('record').hidden=true;el('camera-control').hidden=true;text('mode',r.position>=r.duration?'REPLAY ENDED':r.playing?'REPLAY PLAYING':'REPLAY PAUSED');
    el('play').textContent=r.playing?'Pause':r.position>=r.duration?'Restart':'Play';el('seek').min=r.start_time;el('seek').max=r.duration;if(document.activeElement!==el('seek'))el('seek').value=r.position;
    text('replay-time',`${fmt(r.position-r.start_time,1)} / ${fmt(r.duration-r.start_time,1)} s`);el('speed').value=r.speed;
    text('completeness',r.complete?'':'Incomplete recording');
    const caption=state.metadata.replay_caption;
    text('replay-caption',typeof caption==='string'?caption:'');
    el('replay-caption').hidden=typeof caption!=='string'||!caption;
  }
  if(activeView==='logs')logs(state);
  deviceAndDrive(state);
  if(activeView==='connection')updateActivity();
  servoPanel(state);
  if(activeView==='lidar'||activeView==='sensors')renderLidar(state);
  if(activeView==='lidar')updateLidarHistory();
  if(activeView==='sensors'){
    instruments(state);
    if(el('imu-panel').open)await history(state,'imu','accel_mg',['X','Y','Z'],'imu-plot','mg');
    if(el('compass-panel').open){await history(state,'compass','heading_deg',['Heading'],'compass-plot','degrees');await history(state,'compass','field_ut',['X','Y','Z'],'field-plot','µT');}
    if(el('vision-panel').open)vision(state.panels.vision);
  }
}
let pending=null;
async function schedule(state){pending=state;if(drawing)return;drawing=true;
  try{while(pending){const next=pending;pending=null;await render(next);}}
  catch(error){text('control-error','Display error: '+error.message);}
  finally{drawing=false;}
}
el('record').onclick=()=>command('/record',{active:!latest?.recording.active});
el('camera-enabled').onchange=()=>command('/camera',{enabled:el('camera-enabled').checked});
el('play').onclick=()=>{
  const r=latest?.replay;if(!r)return;
  command('/replay',r.position>=r.duration?{position:r.start_time,playing:true}:{playing:!r.playing});
};
el('speed').onchange=()=>command('/replay',{speed:Number(el('speed').value)});
el('seek').onchange=()=>command('/replay',{position:Number(el('seek').value)});
el('overview').onclick=()=>{showTab('sensors');document.querySelectorAll('main details').forEach(d=>{d.open=d.id==='vision-panel';});};
el('connection-indicator').onclick=()=>showTab('connection');
el('servo-kind').onchange=()=>{
  const kind=el('servo-kind').value;
  document.querySelectorAll('.servo-positional').forEach(node=>node.hidden=kind==='continuous');
  for(const id of ['servo-min','servo-max','servo-home'])el(id).required=kind!=='continuous';
  if(kind!=='continuous')el('servo-max').value=kind;
};
el('servo-add').onsubmit=event=>{
  event.preventDefault();const kind=el('servo-kind').value;
  const data={action:'add',channel:Number(el('servo-channel').value),kind:kind==='continuous'?kind:Number(kind)};
  if(kind!=='continuous')Object.assign(data,{home:el('servo-home').valueAsNumber,minimum:el('servo-min').valueAsNumber,maximum:el('servo-max').valueAsNumber});
  command('/servo',data);
};
el('servo-stop').onclick=()=>{releaseServoHold();return command('/servo',{action:'stop'});};
document.querySelectorAll('[role=tab][data-view]').forEach(tab=>{
  tab.onclick=()=>showTab(tab.dataset.view);
  tab.onkeydown=event=>{
    const tabs=[...document.querySelectorAll('[role=tab][data-view]')],index=tabs.indexOf(tab);
    const next=event.key==='ArrowRight'?(index+1)%tabs.length:event.key==='ArrowLeft'?(index+tabs.length-1)%tabs.length:event.key==='Home'?0:event.key==='End'?tabs.length-1:-1;
    if(next>=0){event.preventDefault();showTab(tabs[next].dataset.view);tabs[next].focus();}
  };
});
document.querySelectorAll('[data-panel]').forEach(button=>button.onclick=()=>{const panel=el(button.dataset.panel);panel.open=true;panel.scrollIntoView({block:'nearest'});});
el('lidar-open-profile').onclick=()=>{showTab('lidar');el('tab-lidar').focus();};
document.querySelectorAll('[data-lidar]').forEach(button=>button.onclick=()=>showTab('lidar'));
for(const id of ['logger-filter','level-filter'])el(id).onchange=()=>{if(latest)schedule(latest);};
document.querySelectorAll('details').forEach(detail=>detail.addEventListener('toggle',()=>{if(latest)schedule(latest);}));
const resize=new ResizeObserver(entries=>{for(const entry of entries)if(entry.target.data&&entry.contentRect.width>0&&entry.contentRect.height>0)Plotly.Plots.resize(entry.target);});
document.querySelectorAll('.plot').forEach(div=>resize.observe(div));
window.addEventListener('DOMContentLoaded',()=>{
  let lastMessage=performance.now();
  function feedLost(){
    if(driveEnabled)disarmDrive('Disarmed · dashboard stream lost');
    releaseServoHold();
    const message='Local server disconnected or delayed · showing the last snapshot. Reconnecting…';
    el('feed-notice').hidden=false;text('feed-notice',message);
    el('connection-indicator').dataset.state='ERROR';el('connection-indicator').title=message;
    el('connection-indicator').setAttribute('aria-label',message);
  }
  stream=new EventSource('/events');
  stream.onmessage=event=>{
    lastMessage=performance.now();el('feed-notice').hidden=true;
    el('browser-connection-state').hidden=true;schedule(JSON.parse(event.data));
  };
  stream.onerror=feedLost;
  setInterval(()=>{if(performance.now()-lastMessage>2500)feedLost();},500);
});
