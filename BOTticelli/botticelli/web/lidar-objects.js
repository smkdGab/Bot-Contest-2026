'use strict';

const objectCanvas=el('lidar-object-plot');
const objectColors=[[79,226,197],[141,168,245],[242,179,104],[214,153,227],[155,204,115],[130,202,234]];
let objectKey='', objectScan=null;

function adjacentLidarCells(index) {
  const row=cellRow(index), col=cellCol(index), neighbors=[];
  if(col>0)neighbors.push(index-1);
  if(col<lidarColumns-1)neighbors.push(index+1);
  if(row>0)neighbors.push(index-lidarColumns);
  if(row<lidarRows-1)neighbors.push(index+lidarColumns);
  return neighbors;
}

function connectedLidarCells(values, usable, connected) {
  const visited=new Uint8Array(lidarColumns*lidarRows);
  const components=[];
  for(const [start,depth] of values.entries()) {
    if(visited[start]||!usable(depth))continue;
    const cells=[start];
    visited[start]=1;
    for(let cursor=0;cursor<cells.length;cursor++) {
      const index=cells[cursor];
      for(const neighbor of adjacentLidarCells(index)) {
        if(!visited[neighbor]&&usable(values[neighbor])&&connected(values[index],values[neighbor])) {
          visited[neighbor]=1;cells.push(neighbor);
        }
      }
    }
    components.push(cells);
  }
  return components;
}

function groupRangeReturns(values, maxRange, maxStep, minCells=4) {
  const usable=mm=>validDepth(mm)&&mm<=maxRange;
  const neighbors=(a,b)=>Math.abs(a-b)<=Math.min(maxStep,Math.max(60,.25*Math.min(a,b)));
  const groups=connectedLidarCells(values,usable,neighbors).filter(cells=>cells.length>=minCells).map(cells=>{
    const closest=closestCell(values,cells), columns=cells.map(cellCol);
    const firstCol=Math.min(...columns), lastCol=Math.max(...columns);
    const column=columns.reduce((sum,col)=>sum+col,0)/cells.length;
    const sector=column<21?'Left':column<43?'Center':'Right';
    return {cells,closest,range:values[closest],firstCol,lastCol,sector};
  });
  return groups.sort((a,b)=>a.range-b.range||b.cells.length-a.cells.length||a.closest-b.closest);
}

function findLidarGaps(values) {
  const components=connectedLidarCells(values,mm=>!validDepth(mm),()=>true);
  return components.filter(cells=>cells.length>=12).map(cells=>{
    const columns=cells.map(cellCol), rows=new Set(cells.map(cellRow));
    const first=Math.min(...columns), last=Math.max(...columns);
    const rim=new Set(cells.flatMap(adjacentLidarCells).filter(index=>validDepth(values[index])&&values[index]<=250));
    return {cells,first,last,rows:rows.size,near:rim.size>=4};
  }).filter(gap=>gap.last-gap.first>=3&&gap.rows>=2).sort((a,b)=>b.cells.length-a.cells.length);
}

function drawLidarObjects() {
  if(activeView!=='lidar'||!objectScan)return;
  const {frame,maxRange,cellGroup,gapCells}=objectScan;
  const ctx=objectCanvas.getContext('2d');
  const pixels=ctx.createImageData(lidarColumns,lidarRows);
  const active=cellGroup[inspectedIndex];
  for(const [i,value] of (frame?.values_mm??[]).entries()) {
    if(!validDepth(value)) {
      if(gapCells.has(i))pixels.data.set(i===inspectedIndex?[255,255,255,255]:[100,59,143,255],i*4);
      continue;
    }
    if(value>maxRange)continue;
    const group=cellGroup[i];
    const color=objectColors[group]??[66,70,74];
    const alpha=active>=0&&active!==group?102:255;
    pixels.data.set(i===inspectedIndex?[255,255,255,255]:[...color,alpha],i*4);
  }
  ctx.putImageData(pixels,0,0);
  for(const button of el('lidar-object-results').querySelectorAll('button')) {
    button.setAttribute('aria-pressed',String(active===Number(button.dataset.group)));
  }
  const index=inspectedIndex;
  const distance=index===null?null:frame?.values_mm[index];
  text('lidar-object-selection',distance===null||distance===undefined?'Select a group or cell to inspect.':
    'Row '+cellRow(index)+' · col '+cellCol(index)+' · '+(validDepth(distance)?distance+' mm':'No valid distance'));
}

function renderLidarObjects() {
  if(activeView!=='lidar'||!displayedScan)return;
  const distance=displayedScan.panels.lidar, frame=distance.values;
  const maxRange=Number(el('lidar-object-range').value), maxStep=Number(el('lidar-object-gap').value);
  const key=[frameKey(frame),distance.received_at,maxRange,maxStep].join('/');
  if(key!==objectKey) {
    objectKey=key;
    const groups=groupRangeReturns(frame?.values_mm??[],maxRange,maxStep);
    const gaps=findLidarGaps(frame?.values_mm??[]);
    const gapCells=new Set(gaps.flatMap(gap=>gap.cells));
    const cellGroup=new Int16Array(lidarColumns*lidarRows).fill(-1);
    groups.forEach(({cells},group)=>cells.forEach(index=>{cellGroup[index]=group;}));
    objectScan={frame,groups,maxRange,cellGroup,gapCells};
    const gap=gaps[0];
    el('lidar-object-gaps').hidden=!gap;
    if(gap)text('lidar-object-gaps',(gap.near?'Possible near-field occlusion':'Missing range region')+
      ' · '+gap.cells.length+' invalid cells · columns '+gap.first+'–'+gap.last+' · distance unknown'+
      (gaps.length>1?' · '+(gaps.length-1)+' additional '+(gaps.length===2?'region':'regions'):''));
    const results=el('lidar-object-results');
    const visible=groups.slice(0,objectColors.length);
    while(results.children.length>visible.length)results.lastElementChild.remove();
    for(const [index,{range,sector,cells,firstCol,lastCol}] of visible.entries()) {
      let button=results.children[index];
      if(!button) {
        button=document.createElement('button');
        button.type='button';button.dataset.group=index;
        button.style.borderLeftColor='rgb('+objectColors[index].join(' ')+')';
        button.append(document.createElement('strong'),document.createElement('span'));
        button.onclick=()=>selectLidarCell(objectScan.groups[index].closest,true);
        results.append(button);
      }
      button.firstElementChild.textContent=rangeText(range)+' · '+sector;
      button.lastElementChild.textContent=cells.length+' cells · columns '+firstCol+'–'+lastCol;
    }
    drawLidarObjects();
  }
  const label=frozenScan&&frame?'FROZEN':displayedScan.replay&&distance.status==='LIVE'?'RECORDED':distance.status;
  const count=objectScan.groups.length;
  const summary=frame?(count?count+(count===1?' candidate':' candidates')+(count>6?' · nearest 6 listed':''):
    'No groups of 4 valid cells within '+maxRange/1000+' m'):'Waiting for a distance frame';
  text('lidar-object-status',summary+' · '+label+(frame?' · #'+frame.frame_id:''));
}

objectCanvas.onpointermove=event=>{
  const index=gridIndex(event,objectCanvas);
  if(!pinned&&index!==inspectedIndex)selectLidarCell(index);
};
objectCanvas.onclick=event=>selectLidarCell(gridIndex(event,objectCanvas),true);
objectCanvas.onfocus=()=>{if(inspectedIndex===null)selectLidarCell(objectScan?.groups[0]?.closest??0);};
objectCanvas.onkeydown=event=>{
  const delta={ArrowUp:[-1,0],ArrowDown:[1,0],ArrowLeft:[0,-1],ArrowRight:[0,1]}[event.key];
  if(event.key==='Escape')selectLidarCell(null);
  if(event.key==='Enter'&&inspectedIndex!==null)selectLidarCell(inspectedIndex,!pinned);
  if(!delta)return;
  event.preventDefault();
  const row=Math.max(0,Math.min(7,cellRow(inspectedIndex??0)+delta[0]));
  const col=Math.max(0,Math.min(63,cellCol(inspectedIndex??0)+delta[1]));
  selectLidarCell(row*lidarColumns+col,pinned);
};
el('lidar-object-range').onchange=renderLidarObjects;
el('lidar-object-gap').onchange=renderLidarObjects;
el('lidar-object-vision').onclick=()=>{
  showTab('sensors');
  el('vision-panel').open=true;
  el('vision-panel').scrollIntoView({block:'nearest'});
};
