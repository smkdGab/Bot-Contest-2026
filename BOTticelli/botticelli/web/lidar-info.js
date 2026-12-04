'use strict';

const lidarHelp={
  raw:['LiDAR raw scan',[
    ['64 × 8','The grids show 64 columns and eight rows in sensor order. Point to a cell or use the arrow keys to inspect it. Click or press Enter to pin the selection.'],
    ['Latest / Matched pair','Latest shows the newest frame on each channel. Matched pair selects the most recent distance and strength frames with the same frame ID and device timestamp.'],
    ['Freeze scan / Resume scan','Freeze holds the displayed scan and its matching pair for inspection. Acquisition continues. Resume returns to the latest readings.'],
    ['Status and age','Live means the sample is recent. Stale means its age exceeds the 0.5-second freshness limit. Recorded marks a fresh sample on the replay clock. Frozen means the displayed scan is held. The age appears beside the status.'],
  ]],
  distance:['Distance',[
    ['Distance','Each cell gives the measured range along the sensor ray. The readout gives the exact value in millimeters.'],
    ['Color scale','The 0.3–1.9 m scale uses dark gray for closer valid returns and clips distant ones to white. The 0.1–5 m scale spans the nominal range. Black marks zero or an out-of-range measurement.'],
    ['On the course','Check which rows and columns see an obstacle, especially when the range profile shows an isolated return.'],
  ]],
  strength:['Return strength',[
    ['Raw strength','The reported return intensity depends on distance, angle, surface and sensor response.'],
    ['Fixed / Auto contrast','Fixed uses 0–255. Auto uses the 2nd and 98th percentiles of nonzero readings. These are the low and high ends of the color scale. Hover shows the integer reported by the sensor.'],
    ['On the course','Use strength to inspect weak returns or surfaces whose intensity varies across a similar distance.'],
  ]],
  thermal:['Thermal view',[
    ['Distance colors','Pale yellow is near and dark purple is far. Range sets where the far color saturates. Black means the cell has no valid distance in the 0.10–5 m nominal range. A black cell can be too close, too far or missing a usable return.'],
    ['Strength shading','Distance + strength varies brightness between 72% and 100% using the 2nd–98th percentiles of nonzero strength where distance is valid. It uses the newest matching pair when the raw channels show different scans. If there is no pair, the map shows distance colors alone.'],
    ['Gated median','Use the median of at least four valid samples in a 3 × 3 window within 80 mm of the center. This reduces spikes on surfaces.'],
    ['Bilateral','Use a weighted average in a 5 × 5 window. Nearby cells and similar depths have more weight. A 100 mm gate excludes large depth steps. This reduces fine variation on continuous surfaces.'],
    ['Local surface','Estimate the center from the median of opposing neighbor pairs on the same surface. It uses inverse range for the midpoint and requires at least two pairs. This tends to preserve a sloped face.'],
    ['Compare · Unfiltered','Show the same scan with the same color scale and strength shading, bypassing the filter. All views keep the 64 × 8 sensor grid and leave invalid cells black.'],
    ['Compare · Denoise changes','Compare filtered and measured distances. Cyan means the filtered value is closer. Amber means it is farther. Gray means the change is smaller than 0.5 mm. The readout gives the original measurement.'],
    ['On the course','Watch for a warm patch interrupting a cooler surface as an obstacle crosses the field of view. A solid patch can show the shape of the visible face, with black gaps where range is unavailable.'],
  ]],
  objects:['Object candidates',[
    ['Candidate','A group of at least four valid cells connected above, below or to the side. Colors identify the six nearest groups. Other valid returns within the range limit are gray.'],
    ['Max range / Join within','Max range limits the distance inspected. Join within caps the allowed jump between neighboring returns. Near the LiDAR an extra limit rejects jumps above 25% of the nearer distance, with a 60 mm floor.'],
    ['Range, direction and size','Each result gives the closest return, the sector containing the group center and the number of occupied sensor cells. Select a group to highlight it and pin its nearest cell.'],
    ['On the course','Use this view to locate an obstacle and see how much of the scan it covers. Walls also produce groups. Groups are recomputed for every scan.'],
    ['Missing range region','Purple identifies a connected patch of at least 12 invalid cells across four columns and two rows. Four neighboring valid returns within 250 mm flag possible near-field occlusion. An invalid region has no measured distance.'],
    ['Identity','HuskyLens may report IDs according to its current mode and training. The button opens those detections. Assigning a HuskyLens ID to a LiDAR distance requires synchronized, calibrated sensors.'],
  ]],
  arena:['Arena preview',[
    ['Square and bots','The square outline is the 1.50 × 1.50 m arena. Colored rectangles are the scripted chassis footprints. The white dot marks the LiDAR origin.'],
    ['Ray paths','The map shows a subset of the simulated upper row projected onto the floor plane. Purple rays hit the opposing chassis below the nominal minimum. Gray rays continue to their first modeled surface.'],
    ['Gap and count','The gap is the model’s shortest distance from the sensor to the opposing chassis. The ray count covers all 512 cells and uses simulated geometry. The thermal view and range groups use simulated sensor samples.'],
  ]],
  profile:['Range by column and sectors',[
    ['Axes and sectors','The horizontal axis is sensor column 0 through 63. The vertical axis is measured distance in meters. Left covers columns 0–20, Center 21–42 and Right 43–63.'],
    ['Range / Rows','Range changes the vertical scale. Returns beyond counts valid readings past that scale. Rows limits the samples used by the plot and sector summaries.'],
    ['Closest per column','The cyan point uses the chosen rule. Any valid return uses the raw minimum. Neighbor-backed requires at least two surrounding cells within 100 mm of the point’s range.'],
    ['Gray dots and amber rings','Gray dots are other valid returns. Amber marks an isolated closer return or the only available reading in a sector. A thin obstacle can produce an isolated return.'],
    ['Coverage','Each sector counts columns containing at least one valid return. Check the raw grid to distinguish missing returns from points beyond the plot scale.'],
    ['On the course','Read the distance to an obstacle ahead or to the side. Select a sector or point to inspect its raw cell.'],
  ]],
  numbers:['Raw values',[
    ['Channel','Choose the exact integers received for distance in millimeters or return strength in raw units. Rows and columns follow the sensor grid.'],
    ['Highlighted values','Amber marks distance integers outside the nominal range. A dash means the frame is unavailable. Click or use the arrow keys to select the corresponding cell in the maps.'],
  ]],
  scatter:['Distance vs strength',[
    ['Point','One cell with valid distance from the matched pair. X is distance in meters. Y is raw intensity.'],
    ['Linear / Log','Linear spacing gives equal space to equal differences. Log compresses high values so weaker returns are easier to compare. It includes zero using log(1 + strength). Tick labels are in raw units.'],
    ['Points within 4 px','Samples can overlap at this scale. The count shows how many fall within four pixels of the selection. Use the grid to inspect an exact cell.'],
    ['On the course','Use this diagnostic view to check where weak returns occur at close range or how strength changes with distance.'],
  ]],
  bands:['Combined map',[
    ['3 × 3 legend','Columns divide distance into three bands. Rows divide the current strength scale into three bands. Each number counts cells with that combination.'],
    ['Color and black','Color identifies the pair of bands. Black marks an invalid distance. Hover shows both measured values.'],
    ['On the course','Use this view to locate broad combinations of range and return strength. The range profile gives the nearest distance by column.'],
  ]],
  edges:['Compare edges',[
    ['Distance step','The minimum difference in millimeters between adjacent valid distances. Amber marks a range step.'],
    ['Strength step','The minimum intensity difference, expressed as a percentage of the current strength scale span. The legend gives the equivalent raw units. Cyan marks an intensity step.'],
    ['Both','Purple means both differences meet their thresholds. Black cells have invalid distance.'],
    ['On the course','A cyan-only edge can occur on a single wall at nearly constant range. A range step shows where one measured surface gives way to another.'],
  ]],
  history:['Range history',[
    ['Axes','Columns follow the sensor. Time advances from top to bottom across the last 8 seconds. Each row uses the most recent scan in a 0.25 s window.'],
    ['Color','Each cell shows the closest valid range in its column across all eight sensor rows. Bright means near. Black marks an invalid column or a gap in scans. Hover distinguishes those cases.'],
    ['Replay','Click a row with data to seek to its scan and pause. History follows session time while the raw scan is frozen.'],
    ['On the course','Review an approach or check whether a short-range measurement lasted only one frame. Robot motion also changes measured distances.'],
  ]],
};

const lidarInfo=el('lidar-info-dialog');
for(const button of document.querySelectorAll('[data-lidar-info]')) {
  button.onclick=()=>{
    const key=button.dataset.lidarInfo==='compare'?el('lidar-compare-mode').value:button.dataset.lidarInfo;
    const [title,terms]=lidarHelp[key];
    text('lidar-info-title',title);
    facts('lidar-info-terms',terms);
    lidarInfo.showModal();
  };
}
