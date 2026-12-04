'use strict';

async function deviceAction(data) {
  const result=await command('/device',data);
  if (!result) {text('device-status',el('control-error').textContent);return;}
  if (data.action==='sounds') {
    const list=result.sounds.filter(name=>typeof name==='string');
    el('sounds').replaceChildren(...list.map(name=>new Option(name,name)));
    el('play-sound').disabled=!list.length;
    text('device-status',list.length+' stored WAV files · '+result.playback);
  } else if (data.action==='vision-info') {
    el('device-algorithm').value=result.mode;
    el('light-on').disabled=el('light-off').disabled=!result.illumination;
    text('device-status','HuskyLens · '+result.mode+' · learned IDs: '+result.learned+
      ' · lamp '+(result.illumination?'supported':'unavailable'));
  } else {
    text('device-status','Acknowledged · '+data.action+(data.name?' · '+data.name:''));
  }
}
el('vision-settings').onclick=()=>{showTab('device');el('device-algorithm').focus();};
el('set-screen').onclick=()=>deviceAction({action:'screen',name:el('device-screen').value});
el('set-algorithm').onclick=()=>deviceAction({action:'algorithm',name:el('device-algorithm').value});
el('read-vision').onclick=()=>deviceAction({action:'vision-info'});
el('light-on').onclick=()=>deviceAction({action:'illumination',enabled:true});
el('light-off').onclick=()=>deviceAction({action:'illumination',enabled:false});
el('set-led').onclick=()=>{
  const [red,green,blue]=el('led-color').value.slice(1).match(/../g).map(hex=>parseInt(hex,16));
  deviceAction({action:'led',red,green,blue});
};
el('clear-led').onclick=()=>deviceAction({action:'led',red:0,green:0,blue:0});
el('play-sound').disabled=true;
el('read-sounds').onclick=()=>deviceAction({action:'sounds'});
el('play-sound').onclick=()=>deviceAction({action:'play',name:el('sounds').value});
el('stop-sound').onclick=()=>deviceAction({action:'silence'});

let activityBusy=false, activityPaused=false, activityAt=-Infinity, activityCleared=-Infinity;
let activityRows=[];
for (const name of ['RX','TX','Client','lidar','intensity','imu','compass','bump','vision','battery'])
  el('activity-filter').add(new Option(name,name));
function drawActivity() {
  const rows=activityRows.filter(([time,name])=>time>activityCleared &&
    (!el('activity-filter').value || el('activity-filter').value===name));
  el('activity-rows').replaceChildren(...rows.slice().reverse().map(([time,name,frame])=>{
    const tr=document.createElement('tr');
    for(const v of [fmt(time,3),name,frame??'—']) {
      const cell=document.createElement('td');cell.textContent=v;tr.append(cell);
    }
    return tr;
  }));
}
async function updateActivity() {
  if(!el('activity').open || activityPaused || activityBusy || performance.now()-activityAt<500)return;
  activityBusy=true;activityAt=performance.now();
  try {
    const reply=await fetch('/activity');
    if(reply.ok && !activityPaused){activityRows=await reply.json();drawActivity();}
  } catch { /* A new snapshot will retry when the server is reachable. */ }
  finally {activityBusy=false;}
}
el('activity-pause').onclick=()=>{activityPaused=!activityPaused;text('activity-pause',activityPaused?'Resume view':'Pause view');};
el('activity-clear').onclick=()=>{activityCleared=latest.time;drawActivity();};
el('activity-filter').onchange=drawActivity;

let driveEnabled=false,driveReady=false,driveSending=false,driveTicket=null,driveEpoch=0,drivePad=null;
let channelSignature='';
function deviceAndDrive(state) {
  const live=!!state.servo_control_available && !state.replay;
  el('device-controls').disabled=!live;
  el('drive-controls').disabled=!live;
  if (!live) {
    if(driveEnabled)disarmDrive('Session stopped');
    const label=state.replay?'Offline replay · controls disabled':'Waiting for a live session';
    text('drive-status',label);text('device-status',label);
  }
  const channels=(state.servos?.channels||[]).filter(row=>row.kind==='continuous').map(row=>row.channel);
  const signature=channels.join(',');
  if (signature!==channelSignature) {
    if(driveEnabled)disarmDrive('Track configuration changed');
    channelSignature=signature;
    for(const [i,id] of ['drive-left','drive-right'].entries()){
      const select=el(id),prior=select.value;
      select.replaceChildren(...channels.map(ch=>new Option('S'+ch,String(ch))));
      if(prior!=='' && channels.includes(Number(prior)))select.value=prior;
      else select.selectedIndex=Math.min(i,channels.length-1);
    }
  }
  el('drive-enable').disabled=channels.length<2 || driveEnabled || !!state.servos?.busy;
  if(live && !driveEnabled && channels.length<2)text('drive-status','Add two continuous channels in Servos.');
}
function disarmDrive(message='Disarmed', requestStop=true) {
  const hadDrive=driveEnabled && (driveTicket!==null || driveSending);
  driveEnabled=false;driveReady=false;driveTicket=null;driveEpoch++;drivePad=null;
  for(const id of ['drive-left','drive-right','left-invert','right-invert','drive-limit'])el(id).disabled=false;
  if(hadDrive && requestStop)void command('/drive',{action:'stop'});
  text('drive-status',message);return hadDrive;
}
function trackMix(x,y,limit) {
  const norm=v=>Math.sign(v)*Math.max(0,Math.min(1,(Math.abs(v)-.12)/.88));
  const forward=-norm(y),turn=norm(x),left=forward+turn,right=forward-turn;
  const scale=limit/Math.max(1,Math.abs(left),Math.abs(right));
  return [Math.round(left*scale),Math.round(right*scale)];
}
el('drive-enable').onclick=()=>{
  if(!navigator.getGamepads){text('drive-status','Gamepad API unavailable');return;}
  if(el('drive-left').value===el('drive-right').value){text('drive-status','Select two different track channels');return;}
  if(!el('drive-limit').checkValidity() || !el('drive-limit').value){text('drive-status','Choose a limit from 1 to 100%');return;}
  const pads=Array.from(navigator.getGamepads()).filter(p=>p?.connected && p.mapping==='standard');
  if(!pads.length){text('drive-status','Connect a standard gamepad and press a button to make it visible.');return;}
  driveEnabled=true;driveReady=false;drivePad=pads[0].index;driveEpoch++;
  for(const id of ['drive-left','drive-right','left-invert','right-invert','drive-limit'])el(id).disabled=true;
  text('drive-status','Centre the stick and release A.');
};
el('drive-stop').onclick=()=>{
  const sent=disarmDrive();
  // The Stop button also works from a second tab.
  if(!sent && latest?.servo_control_available)void command('/drive',{action:'stop'});
};
async function driveTick() {
  if(!driveEnabled)return;
  const pad=navigator.getGamepads()[drivePad];
  if (document.hidden || !document.hasFocus() || activeView!=='drive' || !pad?.connected ||
      pad.mapping!=='standard' || ![pad.axes[0],pad.axes[1]].every(Number.isFinite)) {
    disarmDrive('Disarmed · controller or focus lost');return;
  }
  const pressed=!!pad.buttons[0]?.pressed;
  if(!pressed){
    if(driveSending || driveTicket){disarmDrive('Stopped · enable gamepad to drive again');return;}
    driveReady=Math.max(Math.abs(pad.axes[0]),Math.abs(pad.axes[1]))<=.12;
    if(driveReady)text('drive-status','Ready · hold A with the stick centred, then steer.');
    return;
  }
  if(!driveReady || driveSending)return;
  if(!driveTicket && Math.max(Math.abs(pad.axes[0]),Math.abs(pad.axes[1]))>.12){
    driveReady=false;text('drive-status','Centre the stick and release A to enable.');return;
  }
  const epoch=driveEpoch;
  const [left,right]=trackMix(pad.axes[0],pad.axes[1],el('drive-limit').valueAsNumber);
  const data=driveTicket ? {action:'update',ticket:driveTicket,left:el('left-invert').checked?-left:left,
    right:el('right-invert').checked?-right:right} :
    {action:'arm',left:Number(el('drive-left').value),right:Number(el('drive-right').value)};
  driveSending=true;
  try {
    const result=await command('/drive',data);
    if(epoch!==driveEpoch)return;
    if(!result?.ticket){disarmDrive(el('control-error').textContent||'Drive stopped',!!driveTicket);return;}
    driveTicket=result.ticket;
    text('drive-status',data.action==='arm'?'Armed · hold A to steer':
      'Requested · left '+data.left+'% · right '+data.right+'%');
  } finally {driveSending=false;}
}
setInterval(driveTick,60);
window.addEventListener('blur',()=>{if(driveEnabled)disarmDrive('Disarmed · focus lost');});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&driveEnabled)disarmDrive('Disarmed · tab hidden');});
window.addEventListener('gamepaddisconnected',e=>{if(e.gamepad.index===drivePad)disarmDrive('Gamepad disconnected');});
