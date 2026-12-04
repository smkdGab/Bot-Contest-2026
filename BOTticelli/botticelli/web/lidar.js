'use strict';

const lidarColumns = 64;
const lidarRows = 8;
const sectorLimits = [0, 21, 43, 64];
const nearColor = '#ffba66';
const rangeColor = '#75ead5';

function validDepth(mm) { return Number.isFinite(mm) && mm >= 100 && mm <= 5000; }

function closestCell(values, candidates) {
  let closest = null;
  for (const index of candidates) {
    if (closest === null || values[index] < values[closest]) closest = index;
  }
  return closest;
}

function rangeProfile(values, firstRow, lastRow, includeIsolated) {
  const supported = new Set();
  const measured = [];
  const columns = Array.from({length:lidarColumns}, () => []);
  for(let row=firstRow;row<=lastRow;row++) {
    for(let col=0;col<lidarColumns;col++) {
      const index = row*lidarColumns+col;
      const distance = values[index];
      if(!validDepth(distance)) continue;
      measured.push(index);
      columns[col].push(index);
      let neighbors = 0;
      for(let r=Math.max(firstRow,row-1);r<=Math.min(lastRow,row+1);r++) {
        for(let c=Math.max(0,col-1);c<=Math.min(lidarColumns-1,col+1);c++) {
          const other = r*lidarColumns+c;
          if(other!==index && validDepth(values[other]) && Math.abs(values[other]-distance)<=100) neighbors++;
        }
      }
      if(neighbors>=2) supported.add(index);
    }
  }
  const nearest = columns.map(cells=>closestCell(values,cells.filter(i=>includeIsolated||supported.has(i))));
  const isolated = columns.map((cells,col)=>{
    const raw=closestCell(values,cells);
    return raw!==null && !supported.has(raw) && (nearest[col]===null || values[raw]<values[nearest[col]]) ? raw : null;
  });
  const sectors = sectorLimits.slice(0,-1).map((start,i)=>{
    const end=sectorLimits[i+1];
    const closest=closestCell(values,nearest.slice(start,end).filter(index=>index!==null));
    const raw=closestCell(values,columns.slice(start,end).flat());
    const coverage=columns.slice(start,end).filter(cells=>cells.length).length;
    return {closest, raw, coverage, columns:end-start};
  });
  return {supported,measured,nearest,isolated,sectors};
}

function strengthLimits(values, auto) {
  if(!auto || !values) return [0,255];
  const sorted=values.filter(value=>value>0).sort((a,b)=>a-b);
  if(!sorted.length) return [0,255];
  const low=sorted[Math.floor(.02*(sorted.length-1))];
  const high=sorted[Math.ceil(.98*(sorted.length-1))];
  return low===high ? [0,high] : [low,high];
}

function originalColor(value, strength, low=strength?0:300, high=strength?255:1900) {
  if(strength) {
    const t=value===0?0:Math.max(0,Math.min(1,(value-low)/(high-low)));
    return [0,Math.floor(255*t),Math.floor(90+165*t)];
  }
  if(!validDepth(value)) return [0,0,0];
  if(value<low) return [40,40,40];
  const level=Math.min(255,Math.floor(255*(value-low)/(high-low)));
  return [255,level,level];
}

const profileCanvas=el('lidar-profile');
const gridCanvases=[el('native-depth'),el('native-strength')];
const thermalCanvases=[el('lidar-thermal-plot'),el('lidar-thermal-native-plot')];
const sectorButtons=[...document.querySelectorAll('[data-sector]')];
const numberTable=el('lidar-number-table');
const numberCells=[];
let frozenScan=null, displayedScan=null, analysis=null, analysisKey='', chart=null;
let inspectedIndex=null, pinned=false, gridKey='';
let numberKey='', highlightedNumber=null;

function rangeText(mm) { return (mm/1000).toFixed(2)+' m'; }
function cellRow(index) { return Math.floor(index/lidarColumns); }
function cellCol(index) { return index%lidarColumns; }
function frameKey(frame) { return frame ? frame.frame_id+'/'+frame.timestamp_ms : ''; }

function paintGrid(canvas, values, isStrength, limits) {
  const ctx=canvas.getContext('2d');
  const pixels=ctx.createImageData(lidarColumns,lidarRows);
  values?.forEach((value,i)=>pixels.data.set([...originalColor(value,isStrength,...limits),255],i*4));
  ctx.putImageData(pixels,0,0);
}

function renderRawNumbers() {
  if(activeView!=='lidar' || !el('lidar-numbers').open || !displayedScan)return;
  const channel=el('lidar-number-channel').value;
  const panel=displayedScan.panels[channel], frame=panel.values;
  const frameLabel=frame?'Frame #'+frame.frame_id+' · '+frame.timestamp_ms+' ms':panel.error||panel.status;
  text('lidar-number-frame',frameLabel);
  const key=[channel,frameKey(frame),panel.received_at].join('/');
  if(key===numberKey)return;
  numberKey=key;
  if(!numberCells.length) {
    const head=numberTable.createTHead().insertRow();
    const corner=document.createElement('th');
    corner.textContent='Row / col';head.append(corner);
    for(let col=0;col<lidarColumns;col++) {
      const header=document.createElement('th');
      header.scope='col';header.textContent=col;head.append(header);
    }
    const body=numberTable.createTBody();
    for(let row=0;row<lidarRows;row++) {
      const line=body.insertRow(), header=document.createElement('th');
      header.scope='row';header.textContent=row;line.append(header);
      for(let col=0;col<lidarColumns;col++) {
        const cell=line.insertCell();
        cell.dataset.index=row*lidarColumns+col;
        numberCells.push(cell);
      }
    }
  }
  for(const [index,cell] of numberCells.entries()) {
    const value=frame?.values_mm[index];
    const label=value===undefined?'—':String(value);
    if(cell.textContent!==label)cell.textContent=label;
    cell.classList.toggle('invalid-range',channel==='lidar' && value!==undefined && !validDepth(value));
  }
}

function drawProfile() {
  const {width,height}=profileCanvas.getBoundingClientRect();
  if(!width || !height) return;
  const dpr=devicePixelRatio || 1;
  profileCanvas.width=Math.round(width*dpr);
  profileCanvas.height=Math.round(height*dpr);
  const ctx=profileCanvas.getContext('2d');
  ctx.scale(dpr,dpr);
  const left=49, right=width-12, top=13, bottom=height-29;
  const range=Number(el('lidar-range').value);
  const x=col=>left+(col+.5)*(right-left)/lidarColumns;
  const y=mm=>bottom-mm/range*(bottom-top);
  chart={x,y,range,left,right,top,bottom};
  ctx.font='12px ui-monospace, monospace';
  ctx.textBaseline='middle';
  for(let i=0;i<=5;i++) {
    const mm=range*i/5;
    const pos=y(mm);
    ctx.fillStyle='#a3abb4';
    ctx.textAlign='right';
    ctx.fillText((mm/1000).toFixed(1)+' m',left-7,pos);
    ctx.fillStyle=i===0?'#46505c':'#242a32';
    ctx.fillRect(left,pos,right-left,1);
  }
  for(const [i,label] of ['LEFT','CENTER','RIGHT'].entries()) {
    const a=sectorLimits[i], b=sectorLimits[i+1];
    if(i>0) {ctx.fillStyle='#414852';ctx.fillRect(x(a-.5),top,1,bottom-top);}
    ctx.fillStyle='#a3abb4';
    ctx.textAlign='center';
    ctx.fillText(label,x((a+b-1)/2),bottom+17);
  }
  if(!analysis?.measured.length) {
    ctx.fillStyle='#a3abb4';
    ctx.textAlign='center';
    ctx.fillText(displayedScan?.panels.lidar.values?'No valid returns in selected rows':'No distance frame',width/2,height/2);
    return;
  }
  const distances=displayedScan.panels.lidar.values.values_mm;
  function point(index,radius,color,outline=false) {
    if(index===null || distances[index]>range) return;
    ctx.beginPath();
    ctx.arc(x(cellCol(index)),y(distances[index]),radius,0,Math.PI*2);
    if(outline) {ctx.strokeStyle=color;ctx.lineWidth=1.5;ctx.stroke();}
    else {ctx.fillStyle=color;ctx.fill();}
  }
  for(const index of analysis.measured) point(index,1.75,'#657383');
  for(const index of analysis.nearest) point(index,3,rangeColor);
  for(const index of analysis.isolated) point(index,4,nearColor,true);
  if(inspectedIndex!==null && analysis.measured.includes(inspectedIndex)) point(inspectedIndex,6,'#fff',true);
}

function updateLidarSelection() {
  const hint='Point to a cell or use the arrow keys. Click to pin.';
  el('lidar-unpin').hidden=!pinned;
  const distance=displayedScan?.panels.lidar.values, strength=displayedScan?.panels.intensity.values;
  const index=inspectedIndex;
  for(const canvas of [...gridCanvases,...thermalCanvases]) {
    const marker=canvas.nextElementSibling;
    marker.hidden=index===null;
    if(index!==null) {
      marker.style.left=cellCol(index)/lidarColumns*100+'%';
      marker.style.top=cellRow(index)/lidarRows*100+'%';
    }
  }
  const selectedNumber=numberCells[index]??null;
  if(highlightedNumber!==selectedNumber) {
    highlightedNumber?.classList.remove('selected-cell');
    selectedNumber?.classList.add('selected-cell');
    highlightedNumber=selectedNumber;
  }
  if(index===null) {text('lidar-selection',hint);return;}
  const mm=distance?.values_mm[index];
  const signal=strength?.values_mm[index];
  text('lidar-selection',[
    'Row '+cellRow(index)+' · col '+cellCol(index),
    validDepth(mm)?mm+' mm':mm===0?'0 mm · no return':mm===undefined?'Distance unavailable':mm+' mm · out of range',
    signal===undefined?'No intensity':signal+' raw'+(distance && frameKey(distance)!==frameKey(strength)?' · different scan':''),
    ...(activeView==='lidar' && analysis?.measured.includes(index)?[analysis.supported.has(index)?'Neighbor-backed':'Isolated']:[]),
  ].join('  /  '));
}

function matchedScan(state) {
  const pair=state.lidar_pair, panels={...state.panels};
  for(const [name,member] of [['lidar','distance'],['intensity','intensity']]) {
    const panel=state.panels[name];
    const received_at=pair?.[member+'_received_at']??null;
    const age=received_at===null?null:Math.max(0,state.time-received_at);
    const status=pair?(panel.status==='LIVE' || panel.status==='STALE'?
      (age>.5?'STALE':'LIVE'):panel.status):(panel.status==='LIVE'||panel.status==='STALE'?'WAITING':panel.status);
    panels[name]={...panel,status,age,received_at,values:pair?.[member]??null,
      error:pair?panel.error:panel.error||'No matched frame'};
  }
  return {...state,panels};
}

function renderLidar(state) {
  const matched=el('lidar-frame-source').value==='matched';
  displayedScan=frozenScan??(matched?matchedScan(state):state);
  const distance=displayedScan.panels.lidar, strength=displayedScan.panels.intensity;
  const first=Number(el('lidar-first-row').value), last=Number(el('lidar-last-row').value);
  text('lidar-row-summary',first===last?'Row '+first:'Rows '+first+'–'+last);
  const raw=el('lidar-mode').value==='raw', range=Number(el('lidar-range').value);
  const depthKey=[frameKey(distance.values),distance.received_at].join('/');
  const key=[depthKey,first,last,raw,range].join('/');
  el('lidar-freeze').disabled=!distance.values&&!strength.values;
  el('lidar-frame-source').disabled=!!frozenScan;
  text('lidar-freeze',frozenScan?'Resume scan':'Freeze scan');
  el('lidar-freeze').setAttribute('aria-pressed',String(!!frozenScan));
  for(const [id,panel] of [['lidar-status',distance],['intensity-status',strength]]) {
    const badge=el(id), status=frozenScan && panel.values?'FROZEN':panel.status;
    badge.dataset.state=status;
    badge.title=description(panel);
    const label=displayedScan.replay && status==='LIVE'?'RECORDED':status;
    text(id,label+(panel.values?' · '+fmt(panel.age,2)+' s':''));
  }
  text('lidar-summary',distance.values?'64 × 8 grid · scan '+distance.values.frame_id+' · '+fmt(distance.rate_hz,1)+' Hz':
    distance.error||'Waiting for distance frames');
  if(activeView==='lidar' && key!==analysisKey) {
    analysisKey=key;
    const values=distance.values?.values_mm??[];
    analysis=rangeProfile(values,first,last,raw);
    for(const [i,sector] of analysis.sectors.entries()) {
      const button=sectorButtons[i];
      const hit=sector.closest??sector.raw;
      button.disabled=hit===null;
      button.querySelector('strong').textContent=hit===null?'—':rangeText(values[hit]);
      button.dataset.isolated=String(hit!==null && !analysis.supported.has(hit));
      const isolated=sector.raw!==null && !analysis.supported.has(sector.raw);
      const alternative=isolated && values[sector.raw]<values[hit]?' · '+rangeText(values[sector.raw])+' isolated':'';
      button.querySelector('small').textContent=hit===null?'No valid returns':
        (isolated && sector.raw===hit?'Isolated · ':'')+sector.coverage+'/'+sector.columns+' columns'+alternative;
    }
    const offscale=analysis.measured.filter(i=>values[i]>range).length;
    text('lidar-offscale',offscale?offscale+' returns beyond '+(range/1000)+' m':'');
    drawProfile();
  }
  const auto=el('intensity-scale').value==='auto';
  const wide=el('distance-scale').value==='full';
  const strengthKey=[depthKey,frameKey(strength.values),strength.received_at,auto,wide].join('/');
  if(gridKey!==strengthKey) {
    gridKey=strengthKey;
    const limits=strengthLimits(strength.values?.values_mm,auto);
    text('intensity-limits',limits.join('–')+' raw');
    paintGrid(gridCanvases[0],distance.values?.values_mm,false,wide?[100,5000]:[300,1900]);
    paintGrid(gridCanvases[1],strength.values?.values_mm,true,limits);
  }
  for(const [id,panel] of [['native-depth-status',distance],['native-strength-status',strength]]) {
    text(id,panel.values?'#'+panel.values.frame_id:panel.error||panel.status);
    el(id).title=panel.values?'Device timestamp '+panel.values.timestamp_ms+' ms':'';
  }
  const same=distance.values && frameKey(distance.values)===frameKey(strength.values);
  text('lidar-match',same?'Same scan · '+distance.values.timestamp_ms+' ms device time.':strength.values && distance.values?
    'Different scans · distance #'+distance.values.frame_id+' / '+distance.values.timestamp_ms+
    ' ms · intensity #'+strength.values.frame_id+' / '+strength.values.timestamp_ms+' ms.':matched?'Waiting for a matched pair.':'');
  renderRawNumbers();
  updateLidarSelection();
  renderArenaPreview(displayedScan);
  renderLidarThermal();
  renderLidarComparison();
  renderLidarObjects();
}

function selectLidarCell(index, pin=false) {
  inspectedIndex=index;
  pinned=pin;
  updateLidarSelection();
  updateThermalSelection();
  drawProfile();
  drawLidarComparison();
  drawLidarObjects();
}

function gridIndex(event,canvas) {
  const bounds=canvas.getBoundingClientRect();
  const col=Math.max(0,Math.min(63,Math.floor((event.clientX-bounds.left)/bounds.width*lidarColumns)));
  const row=Math.max(0,Math.min(7,Math.floor((event.clientY-bounds.top)/bounds.height*lidarRows)));
  return row*lidarColumns+col;
}

for(const canvas of gridCanvases) {
  const marker=document.createElement('span');
  marker.className='lidar-cell-marker';
  marker.hidden=true;
  const wrap=document.createElement('div');
  wrap.className='lidar-grid';
  const axes=document.createElement('div');
  axes.className='lidar-axes';
  const columns=document.createElement('div');
  columns.className='lidar-column-labels';
  for(const col of [0,16,32,48,63]) {
    const label=document.createElement('span');
    label.textContent=col;
    label.style.left=(col+.5)/lidarColumns*100+'%';
    columns.append(label);
  }
  const rows=document.createElement('div');
  rows.className='lidar-row-labels';
  for(let row=0;row<lidarRows;row++) {
    const label=document.createElement('span');
    label.textContent=row;rows.append(label);
  }
  canvas.before(axes);
  axes.append(columns,rows,wrap);
  wrap.append(canvas,marker);
}

for(const canvas of [...gridCanvases,...thermalCanvases]) {
  canvas.onpointermove=event=>{
    const index=gridIndex(event,canvas);
    if(!pinned && index!==inspectedIndex)selectLidarCell(index);
  };
  canvas.onclick=event=>selectLidarCell(gridIndex(event,canvas),true);
}

numberTable.onpointermove=event=>{
  const cell=event.target.closest('td[data-index]');
  if(cell && !pinned && Number(cell.dataset.index)!==inspectedIndex)selectLidarCell(Number(cell.dataset.index));
};
numberTable.onclick=event=>{
  const cell=event.target.closest('td[data-index]');
  if(cell)selectLidarCell(Number(cell.dataset.index),true);
};
for(const target of [profileCanvas,...gridCanvases,...thermalCanvases,numberTable]) {
  target.onfocus=()=>{if(inspectedIndex===null)selectLidarCell(0);};
  target.onkeydown=event=>{
    const delta={ArrowUp:[-1,0],ArrowDown:[1,0],ArrowLeft:[0,-1],ArrowRight:[0,1]}[event.key];
    if(event.key==='Enter' && inspectedIndex!==null)selectLidarCell(inspectedIndex,!pinned);
    else if(event.key==='Escape')selectLidarCell(null);
    else if(delta) {
      event.preventDefault();
      const row=Math.max(0,Math.min(7,cellRow(inspectedIndex??0)+delta[0]));
      const col=Math.max(0,Math.min(63,cellCol(inspectedIndex??0)+delta[1]));
      selectLidarCell(row*lidarColumns+col,pinned);
      if(target===numberTable)numberCells[inspectedIndex]?.scrollIntoView({block:'nearest',inline:'nearest'});
    }
  };
}

function pickProfileCell(event) {
  if(!chart || !analysis?.measured.length) return null;
  const box=profileCanvas.getBoundingClientRect();
  const px=event.clientX-box.left, py=event.clientY-box.top;
  const values=displayedScan.panels.lidar.values.values_mm;
  let hit=null, best=12**2;
  for(const i of analysis.measured) {
    if(values[i]>chart.range) continue;
    const d=(px-chart.x(cellCol(i)))**2+(py-chart.y(values[i]))**2;
    if(d<best) {hit=i;best=d;}
  }
  return hit;
}
profileCanvas.onpointermove=event=>{
  const hit=pickProfileCell(event);
  if(!pinned && hit!==null && hit!==inspectedIndex)selectLidarCell(hit);
};
profileCanvas.onclick=event=>{
  const hit=pickProfileCell(event);
  if(hit!==null)selectLidarCell(hit,true);
};

for(const [i,button] of sectorButtons.entries()) button.onclick=()=>{
  const sector=analysis.sectors[i];
  selectLidarCell(sector.closest??sector.raw,true);
};
for(const id of ['lidar-first-row','lidar-last-row']) {
  for(let i=0;i<lidarRows;i++)el(id).add(new Option(String(i),String(i)));
}
el('lidar-last-row').value='7';
for(const id of ['lidar-range','lidar-mode','lidar-first-row','lidar-last-row','intensity-scale','distance-scale','lidar-number-channel','lidar-frame-source']) {
  el(id).onchange=()=>{
    const first=el('lidar-first-row'), last=el('lidar-last-row');
    if(Number(first.value)>Number(last.value)) {
      if(id===first.id)last.value=first.value;else first.value=last.value;
    }
    if(latest)renderLidar(latest);
  };
}
el('lidar-numbers').addEventListener('toggle',()=>{
  renderRawNumbers();
  updateLidarSelection();
});
el('lidar-unpin').onclick=()=>selectLidarCell(null);
el('lidar-freeze').onclick=()=>{
  if(!latest)return;
  frozenScan=frozenScan?null:displayedScan;
  renderLidar(latest);
};
new ResizeObserver(drawProfile).observe(profileCanvas);
