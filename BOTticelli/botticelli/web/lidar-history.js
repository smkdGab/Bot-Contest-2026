'use strict';

const historyCanvas=el('lidar-history-plot');
const historyPanel=el('lidar-history');
const historyBins=32;
const historyBinSeconds=.25;
let historyRows=[], historyDataTime=0, historyBusy=false;
let historyLastFetch=-Infinity, historyRequestedTime=null, historyCursor=null;

function binRangeHistory(time, scans) {
  const rows=Array(historyBins).fill(null);
  for(const scan of scans) {
    const age=time-scan[0];
    const row=historyBins-1-Math.floor(age/historyBinSeconds);
    if(row>=0 && row<historyBins && (!rows[row]||scan[0]>=rows[row][0]))rows[row]=scan;
  }
  return rows;
}

function paintRangeHistory() {
  const ctx=historyCanvas.getContext('2d');
  const image=ctx.createImageData(lidarColumns,historyBins);
  for(let row=0;row<historyRows.length;row++) {
    const scan=historyRows[row];
    if(!scan)continue;
    scan[2].forEach((mm,col)=>{
      if(!validDepth(mm))return;
      const shade=Math.round(235-(mm-100)*180/4900);
      image.data.set([shade,shade,shade,255],(row*lidarColumns+col)*4);
    });
  }
  ctx.putImageData(image,0,0);
}

function describeHistoryCell() {
  const replay=latest?.replay;
  if(!historyCursor) {
    const message=historyRows.some(Boolean)?
      'Closest valid range over all rows. '+(replay?'Click a scan to seek and pause.':'Hover to inspect.'):
      'No distance scans in this time window.';
    text('lidar-history-readout',message);
    return;
  }
  const {row,col}=historyCursor, scan=historyRows[row];
  if(!scan) {
    text('lidar-history-readout','Column '+col+' · no scan in this 0.25 s interval');
    return;
  }
  const distance=scan[2][col];
  text('lidar-history-readout','Column '+col+' · '+(distance===null?'no valid return':distance+' mm')+
    ' · scan #'+scan[1]+' · '+fmt(historyDataTime-scan[0],2)+' s ago');
}

async function updateLidarHistory() {
  if(activeView!=='lidar'||!historyPanel.open||historyBusy||!latest)return;
  const now=performance.now(), requestedTime=latest.time;
  if(now-historyLastFetch<500 || requestedTime===historyRequestedTime)return;
  historyBusy=true;historyLastFetch=now;
  try {
    const reply=await fetch('/lidar-history');
    if(!reply.ok)throw new Error('History unavailable');
    const data=await reply.json();
    if(activeView!=='lidar'||!historyPanel.open)return;
    historyRequestedTime=requestedTime;
    historyDataTime=data.time;
    historyRows=binRangeHistory(data.time,data.scans);
    paintRangeHistory();
    describeHistoryCell();
  } catch {
    historyRows=[];historyCursor=null;
    paintRangeHistory();
    text('lidar-history-readout','Range history unavailable.');
  } finally {
    historyBusy=false;
  }
}

function pointHistoryCell(event) {
  const box=historyCanvas.getBoundingClientRect();
  const row=Math.max(0,Math.min(historyBins-1,Math.floor((event.clientY-box.top)*historyBins/box.height)));
  const col=Math.max(0,Math.min(lidarColumns-1,Math.floor((event.clientX-box.left)*lidarColumns/box.width)));
  historyCursor={row,col};
  describeHistoryCell();
}

function seekHistoryCell() {
  if(!latest?.replay||!historyCursor)return;
  const scan=historyRows[historyCursor.row];
  if(!scan||scan[0]<latest.replay.start_time)return;
  command('/replay',{position:scan[0],playing:false});
}

historyPanel.addEventListener('toggle',updateLidarHistory);
historyCanvas.onpointermove=pointHistoryCell;
historyCanvas.onpointerleave=()=>{historyCursor=null;describeHistoryCell();};
historyCanvas.onclick=event=>{pointHistoryCell(event);seekHistoryCell();};
historyCanvas.onfocus=()=>{
  if(!historyCursor)historyCursor={row:historyBins-1,col:32};
  describeHistoryCell();
};
historyCanvas.onkeydown=event=>{
  if(event.key==='Enter') {
    seekHistoryCell();
    return;
  }
  const step={ArrowUp:[-1,0],ArrowDown:[1,0],ArrowLeft:[0,-1],ArrowRight:[0,1]}[event.key];
  if(!step)return;
  event.preventDefault();
  const {row,col}=historyCursor??{row:historyBins-1,col:32};
  historyCursor={
    row:Math.max(0,Math.min(historyBins-1,row+step[0])),
    col:Math.max(0,Math.min(lidarColumns-1,col+step[1]))
  };
  describeHistoryCell();
};
