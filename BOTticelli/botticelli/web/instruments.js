'use strict';

function drawDial(id,x,y,north) {
  const canvas=el(id),ctx=canvas.getContext('2d'),cx=42,cy=46,r=29;
  ctx.clearRect(0,0,84,84);
  ctx.strokeStyle='#666';ctx.lineWidth=1;ctx.beginPath();ctx.arc(cx,cy,r,0,2*Math.PI);ctx.stroke();
  ctx.fillStyle='#ccc';ctx.textAlign='center';ctx.fillText(north?'N':'+Y',cx,12);
  if(!Number.isFinite(x)||!Number.isFinite(y))return;
  ctx.strokeStyle='#84ff9f';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(cx+r*x,cy-r*y);ctx.stroke();
  ctx.fillStyle='#84ff9f';ctx.beginPath();ctx.arc(cx+r*x,cy-r*y,2.5,0,2*Math.PI);ctx.fill();
}
function instruments(state) {
  const imu=state.panels.imu.values?.accel_mg;
  if (el('imu-panel').open) {
    const clamp=v=>Math.max(-1,Math.min(1,v/1000));
    drawDial('imu-vector',clamp(imu?.[0]),clamp(imu?.[1]),false);
  }
  if (el('compass-panel').open) {
    const angle=state.panels.compass.values?.heading_deg*Math.PI/180;
    drawDial('compass-needle',Math.sin(angle),Math.cos(angle),true);
  }
  const bump=state.panels.bump, recent=bump.count && bump.age!==null && bump.age<=1.5;
  el('quick-impact').parentElement.classList.toggle('impact-alert',!!recent);
  if(recent)text('quick-impact',bump.count+' · '+fmt(Math.hypot(...bump.values.accel_mg)/1000,2)+' g');
}
