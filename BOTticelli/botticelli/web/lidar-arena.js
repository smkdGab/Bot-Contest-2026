'use strict';

const arenaCard=el('lidar-arena');
const arenaCanvas=el('lidar-arena-map');
let arenaKey='';

function renderArenaPreview(state) {
  if(activeView!=='lidar')return;
  const scene=state.replay && state.metadata.arena_preview;
  const vector=(values,length)=>Array.isArray(values) && values.length===length && values.every(Number.isFinite);
  const valid=Array.isArray(scene?.bots) && scene.bots.length===2 && scene.bots.every(bot=>vector(bot,3)) &&
    vector(scene.sensor,2) && vector(scene.chassis,2) && Array.isArray(scene.rays) && scene.rays.length<=64 &&
    Number.isFinite(scene.gap_mm) && Number.isInteger(scene.blind_count);
  arenaCard.hidden=!valid;
  if(!valid)return;
  const key=JSON.stringify(scene);
  if(key===arenaKey)return;
  arenaKey=key;
  text('lidar-arena-gap','Modeled LiDAR-to-chassis gap · '+fmt(scene.gap_mm/10,1)+' cm');
  text('lidar-arena-blind',scene.blind_count+' / 512 rays hit the chassis inside the 10 cm minimum');

  const ctx=arenaCanvas.getContext('2d');
  const side=arenaCanvas.width-36, unit=side/1.5;
  const px=x=>18+x*unit, py=y=>18+side-y*unit;
  const [sx,sy]=scene.sensor;
  ctx.clearRect(0,0,arenaCanvas.width,arenaCanvas.height);
  ctx.save();
  ctx.beginPath();
  ctx.rect(18,18,side,side);
  ctx.clip();
  ctx.fillStyle='#111419';
  ctx.fillRect(18,18,side,side);
  ctx.lineWidth=2;
  for(const ray of scene.rays) {
    if(!Array.isArray(ray) || !vector(ray.slice(0,2),2))continue;
    const [x,y,blind]=ray;
    ctx.strokeStyle=blind===true?'#bc88f0':'#5e6b79';
    ctx.beginPath();
    ctx.moveTo(px(sx),py(sy));ctx.lineTo(px(x),py(y));ctx.stroke();
  }
  for(const [i,[x,y,yaw]] of scene.bots.entries()) {
    const [length,width]=scene.chassis.map(value=>value*unit);
    ctx.save();
    ctx.translate(px(x),py(y));ctx.rotate(-yaw);
    ctx.fillStyle=i===0?'#245b55':'#764622';
    ctx.strokeStyle=i===0?'#71e0ce':'#ffba66';
    ctx.fillRect(-length/2,-width/2,length,width);
    ctx.strokeRect(-length/2,-width/2,length,width);
    ctx.restore();
  }
  ctx.beginPath();
  ctx.arc(px(sx),py(sy),5,0,2*Math.PI);
  ctx.fillStyle='#e5fff8';ctx.fill();
  ctx.restore();
  ctx.strokeStyle='#a9b5c1';ctx.lineWidth=3;
  ctx.strokeRect(18,18,side,side);
}
