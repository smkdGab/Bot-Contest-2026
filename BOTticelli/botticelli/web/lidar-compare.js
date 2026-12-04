'use strict';

const comparison=el('lidar-compare');
const comparisonCanvas=el('lidar-compare-plot');
const bandColors=[
  ['#713644','#59465e','#35466c'],
  ['#be6952','#986d95','#597baa'],
  ['#ffc184','#dfaddc','#a5d1fd'],
];
const edgeColors={distance:'#ffb454',strength:'#63ebe3',both:'#ed9af3'};
let comparisonKey='', comparisonScan=null, comparisonLayout=null;

function classifyBands(distance, strength, limits) {
  // Cut an explicit contrast interval into three equal widths. Zero and
  // saturated sensor values still have well-defined classes and exact hover.
  const interval=(limits[1]-limits[0])/3;
  const thresholds=[limits[0]+interval,limits[0]+2*interval].map(Math.floor);
  const counts=[[0,0,0],[0,0,0],[0,0,0]];
  const cells=distance.map((mm,index)=>{
    if(!validDepth(mm))return null;
    const x=mm<=1000?0:mm<=2000?1:2;
    const signal=strength[index];
    const y=signal<=thresholds[0]?0:signal<=thresholds[1]?1:2;
    counts[y][x]++;
    return [x,y];
  });
  return {thresholds,counts,cells};
}

function compareGridEdges(distance, strength, minDepth, minStrength) {
  const edges=[];
  for(const [index,mm] of distance.entries()) {
    if(!validDepth(mm))continue;
    const row=cellRow(index), col=cellCol(index);
    const neighbors=[];
    if(col<lidarColumns-1)neighbors.push([index+1,true]);
    if(row<lidarRows-1)neighbors.push([index+lidarColumns,false]);
    for(const [other,vertical] of neighbors) {
      if(!validDepth(distance[other]))continue;
      const depthStep=Math.abs(mm-distance[other])>=minDepth;
      const strengthStep=Math.abs(strength[index]-strength[other])>=minStrength;
      if(depthStep||strengthStep) {
        edges.push({row,col,vertical,kind:depthStep?(strengthStep?'both':'distance'):'strength'});
      }
    }
  }
  return edges;
}

function updateBandLegend(bands) {
  const [low,high]=bands.thresholds;
  const headers=['0–'+low+' raw','>'+low+'–'+high+' raw','>'+high+' raw'];
  const rows=headers.map((title,row)=>{
    const line=document.createElement('tr');
    const label=document.createElement('th');
    label.scope='row';label.textContent=title;line.append(label);
    for(const [col,count] of bands.counts[row].entries()){
      const cell=line.insertCell(), chip=document.createElement('span');
      chip.className='lidar-band-chip';
      chip.style.background=bandColors[row][col];chip.setAttribute('aria-hidden','true');
      cell.append(chip,String(count));
    }
    return line;
  });
  el('lidar-band-key-rows').replaceChildren(...rows);
}

function renderLidarComparison() {
  if(activeView!=='lidar'||!comparison.open||!displayedScan)return;
  const mode=el('lidar-compare-mode').value;
  const source=el('lidar-frame-source').value;
  const distance=displayedScan.panels.lidar, strength=displayedScan.panels.intensity;
  const same=distance.values && frameKey(distance.values)===frameKey(strength.values);
  el('lidar-compare-axis-control').hidden=mode!=='scatter';
  for(const control of document.querySelectorAll('.lidar-edge-control'))control.hidden=mode!=='edges';
  el('lidar-band-key').hidden=mode!=='bands';
  el('lidar-edge-key').hidden=mode!=='edges';
  el('lidar-compare-content').hidden=!same;
  el('lidar-compare-empty').hidden=!!same;
  el('lidar-compare-pair').hidden=!!same||!!frozenScan||!latest?.lidar_pair||source==='matched';
  if(!same) {
    comparisonScan=null;comparisonKey='';
    text('lidar-compare-status','');
    text('lidar-compare-empty',frozenScan?'Resume the frozen scan to select a matching pair.':
      'Distance and strength must share a frame ID and device timestamp.');
    return;
  }
  const status=[distance.status,strength.status].find(value=>value!=='LIVE');
  const modeLabel=frozenScan?'Frozen':status??(displayedScan.replay?'Recorded':'Matched');
  text('lidar-compare-status',modeLabel+' · #'+distance.values.frame_id+' · '+distance.values.timestamp_ms+' ms');
  const log=el('lidar-compare-axis').value==='log';
  const depthStep=Number(el('lidar-edge-depth').value), strengthPercent=Number(el('lidar-edge-strength').value);
  const auto=el('intensity-scale').value==='auto';
  const key=[frameKey(distance.values),distance.received_at,strength.received_at,mode,log,depthStep,strengthPercent,auto].join('/');
  if(key!==comparisonKey) {
    comparisonKey=key;
    // One measured cell per point. Invalid distances stay out of the joint
    // diagnostics and remain accessible in the raw tables.
    const ranges=distance.values.values_mm, signals=strength.values.values_mm;
    const limits=strengthLimits(signals,auto);
    const valid=ranges.map((mm,index)=>validDepth(mm)?index:-1).filter(index=>index>=0);
    comparisonScan={ranges,signals,mode,log,valid};
    comparisonCanvas.dataset.mode=mode;
    if(mode==='bands') {
      // Preserve three distinct bins even on a nearly flat automatic scale.
      const bands=classifyBands(ranges,signals,limits[1]-limits[0]>=3?limits:[0,Math.max(3,limits[1])]);
      comparisonScan.bands=bands;
      updateBandLegend(bands);
    } else if(mode==='edges') {
      const threshold=Math.max(1,Math.ceil((limits[1]-limits[0])*strengthPercent/100));
      comparisonScan.edges=compareGridEdges(ranges,signals,depthStep,threshold);
      text('lidar-edge-limit','Strength step ≥ '+threshold+' raw · '+comparisonScan.edges.length+' marked edges');
    }
    drawLidarComparison();
  } else {
    describeComparisonSelection();
  }
}

function describeComparisonSelection() {
  if(!comparisonScan)return;
  el('lidar-compare-unpin').hidden=!pinned;
  const index=inspectedIndex, {ranges,signals,valid}=comparisonScan;
  const label=index===null?valid.length+' paired cells · Hover to inspect. Click to pin.':
    'Row '+cellRow(index)+' · col '+cellCol(index)+' / '+ranges[index]+' mm'+
    (validDepth(ranges[index])?'':' · invalid distance')+' / '+signals[index]+' raw';
  let nearby=0;
  if(index!==null&&comparisonScan.mode==='scatter'&&validDepth(ranges[index])&&comparisonLayout?.x) {
    const {x,y}=comparisonLayout;
    const px=x(ranges[index]), py=y(signals[index]);
    nearby=valid.filter(i=>(x(ranges[i])-px)**2+(y(signals[i])-py)**2<=16).length;
  }
  text('lidar-compare-selection',label+(nearby>1?' · '+nearby+' points within 4 px':''));
}

function drawComparisonGrid(ctx, width, height, scan) {
  const left=19, right=width-9, top=6, bottom=height-22;
  const stepX=(right-left)/lidarColumns, stepY=(bottom-top)/lidarRows;
  const x=col=>left+col*stepX, y=row=>top+row*stepY;
  for(const index of scan.valid) {
    if(scan.mode==='bands') {
      const [bandX,bandY]=scan.bands.cells[index];
      ctx.fillStyle=bandColors[bandY][bandX];
    } else {
      const shade=Math.round(36+(5000-scan.ranges[index])*54/4900);
      ctx.fillStyle='rgb('+shade+' '+shade+' '+shade+')';
    }
    ctx.fillRect(x(cellCol(index)),y(cellRow(index)),stepX+.25,stepY+.25);
  }
  ctx.lineWidth=2;
  for(const edge of scan.edges??[]) {
    ctx.strokeStyle=edgeColors[edge.kind];
    const dx=edge.vertical?edge.col+1:edge.col, dy=edge.vertical?edge.row:edge.row+1;
    ctx.beginPath();ctx.moveTo(x(dx),y(dy));
    ctx.lineTo(x(dx+(edge.vertical?0:1)),y(dy+(edge.vertical?1:0)));ctx.stroke();
  }
  ctx.fillStyle='#abb6c0';
  ctx.textAlign='center';
  for(const col of [0,16,32,48,63])ctx.fillText(String(col),x(col+.5),bottom+12);
  for(let row=0;row<lidarRows;row++)ctx.fillText(String(row),9,y(row+.5));
  if(inspectedIndex!==null) {
    ctx.strokeStyle='#fff';ctx.lineWidth=1.5;
    ctx.strokeRect(x(cellCol(inspectedIndex)),y(cellRow(inspectedIndex)),stepX,stepY);
  }
  comparisonLayout={left,right,top,bottom};
}

function drawComparisonScatter(ctx,width,height,scan) {
  const left=63, right=width-17, top=30, bottom=height-40;
  const peak=scan.valid.reduce((max,i)=>Math.max(max,scan.signals[i]),255);
  const ceiling=2**Math.ceil(Math.log2(peak+1))-1;
  const strengthValue=scan.log?Math.log1p:value=>value;
  const x=mm=>left+mm/5000*(right-left);
  const y=raw=>bottom-strengthValue(raw)/strengthValue(ceiling)*(bottom-top);
  ctx.fillStyle='#abb6c0';ctx.textAlign='left';ctx.fillText('Return strength · raw',left,11);
  for(let i=0;i<=5;i++) {
    const point=x(i*1000);
    ctx.fillStyle='#28323a';ctx.fillRect(point,top,1,bottom-top);
    ctx.fillStyle='#abb6c0';ctx.textAlign='center';ctx.fillText(String(i),point,bottom+11);
  }
  const ticks=scan.log?[0,10,100,1000,10000].filter(value=>y(value)-top>=15):
    Array.from({length:4},(_,i)=>Math.round(ceiling*i/4));
  ticks.push(ceiling);
  for(const value of ticks) {
    const point=y(value);
    ctx.fillStyle='#28323a';ctx.fillRect(left,point,right-left,1);
    ctx.fillStyle='#abb6c0';ctx.textAlign='right';ctx.fillText(String(value),left-5,point);
  }
  ctx.textAlign='center';ctx.fillText('Distance · m',(left+right)/2,bottom+28);
  ctx.fillStyle='#75ead599';
  for(const index of scan.valid) {
    ctx.beginPath();ctx.arc(x(scan.ranges[index]),y(scan.signals[index]),2.5,0,2*Math.PI);ctx.fill();
  }
  if(inspectedIndex!==null && validDepth(scan.ranges[inspectedIndex])) {
    ctx.strokeStyle='#fff';ctx.lineWidth=1.5;
    ctx.beginPath();ctx.arc(x(scan.ranges[inspectedIndex]),y(scan.signals[inspectedIndex]),6,0,2*Math.PI);ctx.stroke();
  }
  comparisonLayout={x,y};
}

function drawLidarComparison() {
  if(activeView!=='lidar'||!comparison.open||!comparisonScan)return;
  const {width,height}=comparisonCanvas.getBoundingClientRect();
  if(!width||!height)return;
  const ratio=devicePixelRatio||1;
  comparisonCanvas.width=Math.round(width*ratio);
  comparisonCanvas.height=Math.round(height*ratio);
  const ctx=comparisonCanvas.getContext('2d');
  ctx.scale(ratio,ratio);ctx.font='11px ui-monospace, monospace';ctx.textBaseline='middle';
  if(comparisonScan.mode==='scatter')drawComparisonScatter(ctx,width,height,comparisonScan);
  else drawComparisonGrid(ctx,width,height,comparisonScan);
  describeComparisonSelection();
}

function pickComparisonCell(event) {
  if(!comparisonScan||!comparisonLayout)return null;
  const box=comparisonCanvas.getBoundingClientRect(), px=event.clientX-box.left, py=event.clientY-box.top;
  if(comparisonScan.mode==='scatter') {
    const {x,y}=comparisonLayout;
    const {ranges,signals,valid}=comparisonScan;
    let hit=null, best=12**2;
    for(const index of valid) {
      const d=(px-x(ranges[index]))**2+(py-y(signals[index]))**2;
      if(d<best) {hit=index;best=d;}
    }
    return hit;
  }
  const {left,right,top,bottom}=comparisonLayout;
  if(px<left||px>=right||py<top||py>=bottom)return null;
  return Math.floor((py-top)/(bottom-top)*lidarRows)*lidarColumns+
    Math.floor((px-left)/(right-left)*lidarColumns);
}

comparisonCanvas.onpointermove=event=>{
  if(pinned)return;
  const index=pickComparisonCell(event);
  if(index!==null&&index!==inspectedIndex)selectLidarCell(index);
};
comparisonCanvas.onclick=event=>{
  const index=pickComparisonCell(event);
  if(index!==null)selectLidarCell(index,true);
};
comparisonCanvas.onkeydown=event=>{
  const step={ArrowUp:[-1,0],ArrowDown:[1,0],ArrowLeft:[0,-1],ArrowRight:[0,1]}[event.key];
  if(event.key==='Escape')selectLidarCell(null);
  if(event.key==='Enter'&&inspectedIndex!==null)selectLidarCell(inspectedIndex,!pinned);
  if(!step)return;
  event.preventDefault();
  const index=inspectedIndex??comparisonScan?.valid[0]??0;
  const row=Math.min(lidarRows-1,Math.max(0,cellRow(index)+step[0]));
  const col=Math.min(lidarColumns-1,Math.max(0,cellCol(index)+step[1]));
  selectLidarCell(row*lidarColumns+col,pinned);
};
comparison.addEventListener('toggle',()=>{
  renderLidarComparison();
  drawLidarComparison();
});
for(const id of ['lidar-compare-mode','lidar-compare-axis','lidar-edge-depth','lidar-edge-strength']) {
  el(id).onchange=renderLidarComparison;
}
el('lidar-compare-pair').onclick=()=>{
  if(!latest||frozenScan)return;
  el('lidar-frame-source').value='matched';
  renderLidar(latest);
};
el('lidar-compare-unpin').onclick=()=>selectLidarCell(null);
new ResizeObserver(drawLidarComparison).observe(comparisonCanvas);
