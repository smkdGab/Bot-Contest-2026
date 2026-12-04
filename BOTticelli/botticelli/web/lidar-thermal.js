'use strict';

// Colors are ordered from far (low lightness) to near (high lightness).
const thermalColors=['#241149','#6a176e','#b93258','#ef652b','#ffa738','#fff4ae'];
const thermalStops=thermalColors.map(color=>[1,3,5].map(i=>parseInt(color.slice(i,i+2),16)));
const thermalClamp=(x,min,max)=>Math.min(max,Math.max(min,x));
const thermalHint='Point to a cell or use the arrow keys. Click to pin.';
let thermalSource=null, thermalKey='', thermalCompareKey='', thermalProcessing=null;

el('lidar-thermal').style.setProperty('--thermal-ramp',
  'linear-gradient(to left,'+thermalColors.join(',')+')');

function depthAt(distance, row, col) {
  if(row>=0 && row<lidarRows && col>=0 && col<lidarColumns)return distance[row*lidarColumns+col];
}

function depthNeighbor(sample, center, limit) {
  return validDepth(sample) && Math.abs(sample-center)<=limit;
}

function thermalMedian(values) {
  values.sort((a,b)=>a-b);
  return (values[Math.floor((values.length-1)/2)]+values[Math.floor(values.length/2)])/2;
}

function localSurfaceDepth(distance, depth, row, col) {
  const predictions=[];
  for(const [dr,dc] of [[0,1],[1,0],[1,1],[1,-1]]) {
    const a=depthAt(distance,row-dr,col-dc), b=depthAt(distance,row+dr,col+dc);
    if(depthNeighbor(a,depth,80) && depthNeighbor(b,depth,80)) {
      // Inverse range is approximately affine over a small angular patch of a plane.
      predictions.push(2/(1/a+1/b));
    }
  }
  return predictions.length>=2?thermalClamp(thermalMedian(predictions),100,5000):depth;
}

function filterThermalDepth(distance, mode='median') {
  if(mode==='off')return distance;
  const bilateral=mode==='bilateral', radius=bilateral?2:1, limit=bilateral?100:80;
  return distance.map((depth,index)=>{
    if(!validDepth(depth))return depth;
    const row=cellRow(index), col=cellCol(index), neighbors=[];
    if(mode==='surface')return localSurfaceDepth(distance,depth,row,col);
    let weighted=0, total=0;
    for(let r=Math.max(0,row-radius);r<=Math.min(lidarRows-1,row+radius);r++) {
      for(let c=Math.max(0,col-radius);c<=Math.min(lidarColumns-1,col+radius);c++) {
        const sample=distance[r*lidarColumns+c];
        if(!depthNeighbor(sample,depth,limit))continue;
        neighbors.push(sample);
        if(bilateral) {
          const weight=Math.exp(-.5*((r-row)**2+(c-col)**2+((sample-depth)/30)**2));
          weighted+=sample*weight;
          total+=weight;
        }
      }
    }
    if(neighbors.length<4)return depth;
    return bilateral?thermalClamp(weighted/total,100,5000):thermalMedian(neighbors);
  });
}

function thermalColor(depth, strength, max, limits) {
  if(!validDepth(depth))return [0,0,0];
  const level=thermalClamp((max-depth)/(max-100),0,1)*(thermalStops.length-1);
  const start=thermalStops[Math.floor(level)], end=thermalStops[Math.ceil(level)];
  const fraction=level-Math.floor(level);
  const light=strength===undefined?1:.72+.28*thermalClamp((strength-limits[0])/(limits[1]-limits[0]),0,1);
  return start.map((channel,i)=>Math.round((channel+(end[i]-channel)*fraction)*light));
}

function thermalImage(canvas) {
  const ctx=canvas.getContext('2d');
  return [ctx,ctx.createImageData(lidarColumns,lidarRows)];
}

function drawThermal(canvas, distance, strength, range, limits) {
  const [ctx,pixels]=thermalImage(canvas);
  for(const [index,depth] of distance.entries()) {
    pixels.data.set([...thermalColor(depth,strength?.[index],range,limits),255],index*4);
  }
  ctx.putImageData(pixels,0,0);
}

function drawThermalChanges(canvas, distance, changes) {
  const [ctx,pixels]=thermalImage(canvas);
  for(const [index,value] of distance.entries()) {
    const delta=changes[index];
    let color=[0,0,0];
    if(validDepth(value)){
      const light=.35+.65*Math.min(1,Math.abs(delta)/40);
      color=Math.abs(delta)<.5?[54,54,54]:(delta<0?[87,215,255]:[255,189,101]).map(c=>Math.round(c*light));
    }
    pixels.data.set([...color,255],index*4);
  }
  ctx.putImageData(pixels,0,0);
}

function thermalChangeSummary(deltas) {
  let count=0, peak=0;
  for(const delta of deltas) {
    const amount=Math.abs(delta);
    if(amount>=.5)count++;
    peak=Math.max(peak,amount);
  }
  return count+(count===1?' cell':' cells')+' changed ≥0.5 mm'+(count?' · max '+fmt(peak,1)+' mm':'');
}

function renderLidarThermal() {
  if(activeView!=='lidar' || !displayedScan)return;
  const combine=el('lidar-thermal-color').value==='combined';
  const rawDistance=displayedScan.panels.lidar, rawStrength=displayedScan.panels.intensity;
  const sameFrame=frameKey(rawDistance.values)===frameKey(rawStrength.values);
  const panels=combine && !sameFrame && displayedScan.lidar_pair?matchedScan(displayedScan).panels:displayedScan.panels;
  const distance=panels.lidar;
  const strength=combine && frameKey(distance.values)===frameKey(panels.intensity.values)?panels.intensity:null;
  const frame=distance.values;
  thermalSource=frame?{distance:frame.values_mm,strength:strength?.values?.values_mm}:null;
  el('lidar-thermal-empty').hidden=!!frame;
  el('lidar-thermal-content').hidden=!frame;
  if(!frame) {
    text('lidar-thermal-status',distance.status);
    text('lidar-thermal-empty',distance.error||'Waiting for distance frames.');
    return;
  }

  const sourceDiffers=frameKey(frame)!==frameKey(rawDistance.values);
  const age=Math.max(distance.age??0,strength?.age??0);
  let status=distance.status;
  if(status==='LIVE' && strength)status=strength.status;
  if(frozenScan)status='FROZEN';
  if(displayedScan.replay && status==='LIVE')status='RECORDED';
  text('lidar-thermal-status',[
    '#'+frame.frame_id+' · '+frame.timestamp_ms+' ms',status+' · '+fmt(age,2)+' s',
    sourceDiffers?'Latest matched pair · raw distance shows a different scan':'',
    combine && !thermalSource.strength?'Distance only · waiting for matching strength':'',
  ].filter(Boolean).join(' / '));

  const range=Number(el('lidar-thermal-range').value), filter=el('lidar-thermal-denoise');
  const denoise=filter.value, compare=el('lidar-thermal-compare').value;
  el('lidar-thermal-native-map').hidden=compare==='off';
  el('lidar-thermal-delta-key').hidden=compare==='off'||compare==='native';
  text('lidar-thermal-display-label','64 × 8 · '+filter.selectedOptions[0].textContent);
  text('lidar-thermal-far','≥'+range/1000+' m');
  const values=thermalSource.distance, signals=thermalSource.strength;
  const baseKey=[frameKey(frame),distance.received_at,strength?.received_at,!!signals,range].join('/');
  const key=[baseKey,denoise].join('/');
  if(key!==thermalKey) {
    thermalKey=key;
    const limits=strengthLimits(signals?.filter((_,i)=>validDepth(values[i])),true);
    const filtered=filterThermalDepth(values,denoise);
    const deltas=values.map((value,i)=>validDepth(value)?filtered[i]-value:0);
    drawThermal(thermalCanvases[0],filtered,signals,range,limits);
    thermalProcessing={limits,deltas};
    const valid=values.filter(validDepth).length;
    const below=values.filter(value=>value>0 && value<100).length;
    text('lidar-thermal-coverage',valid+'/'+values.length+' valid · '+(values.length-valid)+' invalid'+
      (below?' · '+below+' reported below 100 mm':''));
    text('lidar-thermal-denoise-stats','Denoise · '+(denoise==='off'?'Off':thermalChangeSummary(deltas)));
    text('lidar-thermal-strength',signals?'Strength shading · '+limits.join('–')+' raw':'');
  }

  const compareKey=[compare,compare==='native'?baseKey:key].join('/');
  if(compare!=='off' && compareKey!==thermalCompareKey) {
    thermalCompareKey=compareKey;
    const canvas=thermalCanvases[1];
    if(compare==='native') {
      text('lidar-thermal-compare-label','Unfiltered · 64 × 8');
      drawThermal(canvas,values,signals,range,thermalProcessing.limits);
    } else {
      text('lidar-thermal-compare-label',denoise==='off'?'Denoise is off':'Denoise changes · vs raw cells');
      drawThermalChanges(canvas,values,thermalProcessing.deltas);
    }
  }
  updateThermalSelection();
}

function updateThermalSelection() {
  if(activeView!=='lidar' || !thermalSource)return;
  el('lidar-thermal-unpin').hidden=!pinned;
  if(inspectedIndex===null) {
    text('lidar-thermal-selection',thermalHint);
    return;
  }
  const depth=thermalSource.distance[inspectedIndex], strength=thermalSource.strength?.[inspectedIndex];
  const value=validDepth(depth)?depth+' mm':depth+' mm · '+(depth===0?'no return':'outside nominal range');
  const delta=thermalProcessing.deltas[inspectedIndex];
  text('lidar-thermal-selection','Row '+cellRow(inspectedIndex)+' · col '+cellCol(inspectedIndex)+
    ' / '+value+(strength===undefined?'':' / '+strength+' raw')+' · measured'+
    (Math.abs(delta)>=.5?' / Denoise '+(delta>0?'+':'')+fmt(delta,1)+' mm':''));
}

for(const id of ['color','range','denoise','compare'])el('lidar-thermal-'+id).onchange=renderLidarThermal;
el('lidar-thermal-unpin').onclick=()=>selectLidarCell(null);
