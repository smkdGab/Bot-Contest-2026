"""Development-only browser acceptance; install the dashboard-test extra."""
import json
import os
from pathlib import Path
import shutil

import pytest

playwright = pytest.importorskip('playwright.sync_api')

from botticelli.recording import Recorder
from botticelli.sensor_session import ReplaySession
from test_sensor_web import services, web
from test_hardware import bot

pytestmark = pytest.mark.browser


@pytest.fixture
def browser():
    executable = os.environ.get('BOTTICELLI_BROWSER') or shutil.which('google-chrome') or shutil.which('chromium')
    with playwright.sync_playwright() as engine:
        try:
            instance = engine.chromium.launch(executable_path=executable, headless=True)
        except playwright.Error as error:
            pytest.skip(f'Install Playwright Chromium or set BOTTICELLI_BROWSER: {error}')
        yield instance
        instance.close()


@pytest.fixture
def recording(tmp_path, services):
    path = tmp_path/'browser.jsonl'
    recorder = Recorder(str(path), None, 'sensors', sensor_metadata={})
    origin = recorder.origin
    values = [100+i for i in range(512)]
    values[:3] = [0, 50, 6000]
    recorder.emit('sensor', dict(name='lidar', values=dict(frame_id=1, timestamp_ms=42, values_mm=values)), now=origin)
    recorder.emit('sensor', dict(name='intensity', values=dict(frame_id=1, timestamp_ms=42, values_mm=list(range(512)))), now=origin)
    recorder.emit('sensor', dict(name='vision', values=dict(frame_id=1, width=320, height=240, blocks=[], arrows=[])), now=origin)
    recorder.emit('sensor', dict(name='imu', values=dict(frame_id=1, accel_mg=[1,-2,1000])), now=origin)
    recorder.emit('sensor', dict(name='battery', values=dict(battery_percent=37)), now=origin)
    recorder.emit('sensor', dict(name='vision', values=dict(frame_id=2, width=320, height=240,
        blocks=[[100,120,30,40,2,88]], arrows=[[10,20,80,90,7,99]])), now=origin+1)
    recorder.emit_image(dict(values=dict(image_id='1')), services[1]['jpeg'], now=origin)
    recorder.emit('logs', dict(rows=[dict(ts=0, level='INFO', logger='bot', source='test', message='<img src=x onerror="window.hacked=1">'),
                                   dict(ts=1, level='ERROR', logger='svc', source='test', message='a normal error')]), now=origin)
    recorder.emit('session', dict(state='LIVE', error=None), now=origin)
    recorder.emit('health', dict(heartbeat_max_gap_ms=25, reply_latency_ms=2), now=origin)
    recorder.emit('session', dict(state='CLOSED', error=None), now=origin+80)
    recorder.close()
    return path


def test_grid_all_cells_hover_resize_replay_filters_and_safe_strings(browser, recording, tmp_path):
    session = ReplaySession(recording)
    errors, remote = [], []
    with web(session) as server:
        context = browser.new_context(viewport=dict(width=1360, height=1000))
        # Fail closed if the page tries any Internet or bot connection.
        def route(request):
            if not request.request.url.startswith(server.origin+'/'):
                remote.append(request.request.url)
                request.abort()
            else:
                request.continue_()
        context.route('**/*', route)
        page = context.new_page()
        page.on('pageerror', lambda error: errors.append(str(error)))
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        page.wait_for_function('analysis?.measured.length > 0')
        assert page.evaluate('Plotly.version') == '4.2.0'
        assert page.locator('#vision-summary').text_content().startswith('0 boxes · 0 arrows')
        assert page.locator('#battery-panel').count() == 0
        assert page.locator('#battery-percent').inner_text() == '37%'
        assert 'Battery: 37%' in page.locator('#battery-indicator').get_attribute('aria-label')
        assert page.locator('pre').count() == 0
        page.locator('#vision-panel').evaluate('e=>e.open=true')
        page.wait_for_function("document.getElementById('vision-empty').textContent.includes('no detections reported')")
        assert 'no detections reported' in page.locator('#vision-empty').inner_text()
        page.locator('#connection-indicator').click()
        assert page.locator('#tab-connection').get_attribute('aria-selected') == 'true'
        assert page.locator('#connection-detail dt').count() > 5
        assert 'heartbeat_max_gap_ms' not in page.locator('body').inner_text()
        page.locator('#tab-sensors').click()
        page.wait_for_function("document.getElementById('camera-image').naturalWidth===2")
        page.locator('#tab-lidar').click()
        assert page.locator('#lidar-status').get_attribute('data-state') == 'LIVE'
        assert page.evaluate("getComputedStyle(document.body).backgroundColor") == 'rgb(0, 0, 0)'
        wrong = page.evaluate("""() => {
          const canvas=el('native-depth'), box=canvas.getBoundingClientRect(), wrong=[];
          for(let r=0;r<8;r++) for(let c=0;c<64;c++) {
            canvas.dispatchEvent(new PointerEvent('pointermove',{clientX:box.x+(c+.5)*box.width/64,
              clientY:box.y+(r+.5)*box.height/8}));
            const readout=el('lidar-selection').textContent;
            if(!readout.includes('Row '+r+' · col '+c+'  /  ') ||
               !readout.includes((r*64+c)+' raw'))wrong.push([r,c,readout]);
          }
          return wrong;
        }""")
        assert wrong == []
        canvas=page.locator('#native-depth')
        canvas.scroll_into_view_if_needed()
        bounds=canvas.bounding_box()
        page.mouse.move(bounds['x']+31.5*bounds['width']/64,bounds['y']+3.5*bounds['height']/8)
        assert '323 mm' in page.locator('#lidar-selection').inner_text()
        page.locator('#lidar-numbers > summary').click()
        table=page.locator('#lidar-number-table')
        page.wait_for_function("el('lidar-number-table').querySelectorAll('td').length===512")
        assert table.locator('td').all_text_contents() == ['0','50','6000',*[str(100+i) for i in range(3,512)]]
        invalid=table.locator('td[data-index="2"]')
        invalid.click()
        assert '6000 mm · out of range' in page.locator('#lidar-selection').inner_text()
        assert 'selected-cell' in invalid.get_attribute('class')
        page.select_option('#lidar-number-channel','intensity')
        assert table.locator('td').all_text_contents() == [str(i) for i in range(512)]
        page.locator('#lidar-unpin').click()
        page.locator('#lidar-numbers > summary').click()
        page.select_option('#distance-scale','full')
        assert page.evaluate("originalColor(2800,false,100,5000)[1] < 255")
        page.select_option('#intensity-scale','auto')
        assert 'raw' in page.locator('#intensity-limits').inner_text()
        page.set_viewport_size(dict(width=650,height=900))
        assert canvas.bounding_box()['width'] < 650
        page.locator('#tab-logs').click()
        assert page.locator('#sensors-view').is_hidden()
        page.wait_for_function("document.querySelectorAll('#log-rows tr').length===2")
        assert page.locator('#log-rows img').count() == 0
        assert page.evaluate('window.hacked') is None
        assert '<img src=x' in page.locator('#log-rows').inner_text()
        page.select_option('#level-filter', 'ERROR')
        page.wait_for_function("document.querySelectorAll('#log-rows tr').length===1")
        page.locator('#tab-sensors').click()
        # Paused replay clock preserves freshness; seeking changes it deterministically.
        page.wait_for_timeout(650)
        assert page.locator('#lidar-status').get_attribute('data-state') == 'LIVE'
        page.evaluate("fetch('/replay',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({position:1})})")
        page.wait_for_function("document.querySelectorAll('#vision-detections tbody tr').length===2")
        assert page.locator('#vision-empty').is_hidden()
        assert 'Center (100, 120), size 30 × 40' in page.locator('#vision-detections').inner_text()
        assert '(10, 20) → (80, 90)' in page.locator('#vision-detections').inner_text()
        assert page.locator('#vision-ids').inner_text() == 'IDs: #2 #7'
        page.evaluate("fetch('/replay',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({position:10})})")
        page.locator('#tab-lidar').click()
        page.wait_for_function("el('lidar-status').dataset.state==='STALE'")
        page.locator('#play').click()
        page.wait_for_function("document.getElementById('play').textContent==='Pause'")
        page.locator('#play').click()
        page.select_option('#speed', '2')
        assert page.locator('#record').is_hidden()
        page.locator('#overview').click()
        assert page.locator('#lidar-view').is_hidden()
        assert page.locator('#lidar-overview #native-depth').is_visible()
        page.screenshot(path=str(tmp_path/'sensor-dashboard.png'), full_page=True)
        assert not errors
        assert not remote
        context.close()


def test_profile_distinguishes_isolated_returns_and_uses_original_measurements(browser, recording):
    with web(ReplaySession(recording)) as server:
        page = browser.new_page(viewport=dict(width=385,height=800))
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        page.wait_for_function('analysis?.measured.length > 0')
        result = page.evaluate("""() => {
          const values=Array(512).fill(2100);values[32]=150;values[63]=0;
          const supported=rangeProfile(values,0,7,false), raw=rangeProfile(values,0,7,true);
          const narrow=rangeProfile(values,0,0,false);
          return [supported.nearest[32],supported.isolated[32],raw.nearest[32],
            values[supported.sectors[1].closest],narrow.sectors[1].coverage];
        }""")
        assert result == [96,32,32,2100,22]
        assert page.evaluate("strengthLimits([0,1021,1021],true)") == [0,1021]
        assert page.evaluate("strengthLimits([0,0],true)") == [0,255]
        assert page.evaluate("originalColor(300,false)") == [255,0,0]
        assert page.evaluate("originalColor(1100,false)") == [255,127,127]
        assert page.evaluate("originalColor(511,true)") == [0,255,255]
        assert page.evaluate('document.documentElement.scrollWidth <= innerWidth')
        for tab in ['sensors','servos','drive','device','logs','connection']:
            page.locator('#tab-'+tab).click()
            assert page.locator('#lidar-view').is_hidden()
            assert page.locator('#lidar-raw-card').is_visible() == (tab=='sensors')
        page.locator('#tab-sensors').click()
        page.locator('#lidar-open-profile').click()
        assert page.locator('#lidar-view #lidar-raw-card').is_visible()
        page.locator('#tab-servos').click()
        assert page.locator('#servo-add-button').is_disabled()
        page.close()


def test_freeze_keeps_frame_and_labels_unmatched_intensity(browser, tmp_path):
    path = tmp_path/'unpaired.jsonl'
    writer = Recorder(str(path),None,'sensors',sensor_metadata={})
    for name,frame,stamp,value in [
        ('lidar',1,0,750),('intensity',1,0,700),('intensity',2,0,900),('lidar',3,1,1000),
    ]:
        writer.emit('sensor',dict(name=name,values=dict(frame_id=frame,timestamp_ms=42,values_mm=[value]*512)),
                    now=writer.origin+stamp)
    writer.close()
    session=ReplaySession(path)
    with web(session) as server:
        page=browser.new_page()
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        page.wait_for_function('analysis?.measured.length > 0')
        page.locator('[data-sector="1"]').click()
        assert '750 mm' in page.locator('#lidar-selection').inner_text()
        assert '900 raw · different scan' in page.locator('#lidar-selection').inner_text()
        assert '700 raw' in page.locator('#lidar-thermal-selection').inner_text()
        page.locator('#lidar-compare > summary').click()
        assert page.locator('#lidar-compare-plot').is_hidden()
        page.locator('#lidar-compare-pair').click()
        assert page.locator('#lidar-compare-plot').is_visible()
        assert '700 raw' in page.locator('#lidar-selection').inner_text()
        assert 'different scan' not in page.locator('#lidar-selection').inner_text()
        assert page.locator('#native-strength-status').inner_text() == '#1'
        page.select_option('#lidar-frame-source','latest')
        page.locator('#lidar-freeze').click()
        page.locator('#tab-sensors').click()
        assert page.locator('#lidar-overview #lidar-raw-card').is_visible()
        session.control(position=1)
        page.wait_for_function('latest.replay.position===1')
        assert '#1' == page.locator('#native-depth-status').inner_text()
        assert page.locator('#lidar-status').get_attribute('data-state') == 'FROZEN'
        page.locator('#tab-lidar').click()
        assert 'FROZEN' in page.locator('#lidar-thermal-status').inner_text()
        page.locator('#lidar-freeze').click()
        assert '#3' == page.locator('#native-depth-status').inner_text()
        assert '1000 mm' in page.locator('#lidar-selection').inner_text()
        assert 'raw distance shows a different scan' in page.locator('#lidar-thermal-status').inner_text()
        page.select_option('#lidar-thermal-color','distance')
        assert '1000 mm' in page.locator('#lidar-thermal-selection').inner_text()
        assert 'raw' not in page.locator('#lidar-thermal-selection').inner_text()
        page.close()


def test_matched_comparison_preserves_bins_edges_and_linked_cells(browser, recording):
    with web(ReplaySession(recording)) as server:
        page=browser.new_page(viewport=dict(width=720,height=840))
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        page.locator('#lidar-compare > summary').click()
        page.wait_for_function("comparisonScan?.valid.length===509")
        result=page.evaluate("""() => {
          const distances=Array(512).fill(0),signals=Array(512).fill(0);
          distances.splice(0,6,900,1900,1910,3100,0,3200);
          signals.splice(0,6,100,100,500,100,600,500);
          const bands=classifyBands(distances,signals,[0,600]);
          const edges=compareGridEdges(distances,signals,200,200);
          return {cells:bands.cells.slice(0,6), totals:bands.counts.flat().reduce((a,b)=>a+b),
                  directions:edges.map(edge=>[edge.col,edge.vertical,edge.kind])};
        }""")
        assert result == {'cells': [[0,0],[1,0],[1,2],[2,0],None,[2,2]], 'totals': 5,
                          'directions': [[0,True,'distance'],[1,True,'strength'],[2,True,'both']]}
        page.select_option('#lidar-compare-axis','log')
        assert page.evaluate("comparisonScan.log")
        page.locator('#lidar-compare-plot').scroll_into_view_if_needed()
        page.locator('#lidar-compare-plot').evaluate("""(plot) => {
          const box=plot.getBoundingClientRect();
          plot.dispatchEvent(new MouseEvent('click',{clientX:box.x+comparisonLayout.x(611),
            clientY:box.y+comparisonLayout.y(511)}));
        }""")
        selection=page.evaluate('inspectedIndex')
        assert 504 <= selection <= 511
        assert f'{100+selection} mm / {selection} raw' in page.locator('#lidar-compare-selection').inner_text()
        assert f'{100+selection} mm' in page.locator('#lidar-selection').inner_text()
        page.locator('#lidar-compare-plot').press('ArrowRight')
        assert page.evaluate('inspectedIndex') == min(selection+1,511)
        page.select_option('#lidar-compare-mode','bands')
        assert page.locator('#lidar-band-key').is_visible()
        assert page.locator('#lidar-band-key td').count() == 9
        page.select_option('#lidar-compare-mode','edges')
        assert 'raw' in page.locator('#lidar-edge-limit').inner_text()
        page.locator('#lidar-compare-unpin').click()
        assert page.locator('#lidar-unpin').is_hidden()
        page.set_viewport_size(dict(width=390,height=844))
        page.select_option('#lidar-compare-mode','bands')
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
        page.close()


def test_lidar_info_and_grouped_returns(browser, recording):
    with web(ReplaySession(recording)) as server:
        page=browser.new_page(viewport=dict(width=790,height=900))
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        page.wait_for_function("objectScan?.groups.length>0")
        assert page.locator('#lidar-view > header + #lidar-detail-grid #lidar-raw-card').is_visible()
        assert page.get_by_text('How to read this scan',exact=True).count() == 0
        groups=page.evaluate("""() => {
          const values=Array(512).fill(0);
          for(const index of [1,2,65,66,11,12,75,76,32,190,191,192,193]) values[index]=600;
          for(const index of [13,14,77,78]) values[index]=1000;
          return groupRangeReturns(values,2000,180).map(g=>[g.range,g.cells.length,g.firstCol,g.lastCol]);
        }""")
        assert groups == [[600,4,1,2],[600,4,11,12],[1000,4,13,14]]
        candidate=page.locator('#lidar-object-results button').first
        candidate.click()
        assert candidate.get_attribute('aria-pressed')=='true'
        assert 'mm' in page.locator('#lidar-object-selection').inner_text()
        dialog=page.get_by_role('dialog')
        def info(selector, term):
            page.locator(selector).click()
            assert term in dialog.inner_text()
            dialog.get_by_role('button',name='Close').click()
        info('[data-lidar-info="objects"]','Join within')
        info('[data-lidar-info="profile"]','Neighbor-backed')
        page.locator('#lidar-compare > summary').click()
        for mode,term in [('scatter','Linear / Log'),('bands','3 × 3 legend'),('edges','Strength step')]:
            page.select_option('#lidar-compare-mode',mode)
            info('[data-lidar-info="compare"]',term)
        page.locator('#lidar-history > summary').click()
        info('[data-lidar-info="history"]','0.25 s')
        info('[data-lidar-info="thermal"]','opposing neighbor pairs')
        page.locator('#lidar-numbers > summary').click()
        info('[data-lidar-info="numbers"]','Channel')
        page.locator('#tab-sensors').click()
        assert page.locator('#sensors-view > #lidar-overview:first-child #lidar-raw-card').is_visible()
        assert page.locator('#lidar-numbers').is_hidden()
        info('[data-lidar-info="raw"]','device timestamp')
        info('[data-lidar-info="distance"]','millimeters')
        info('[data-lidar-info="strength"]','percentiles')
        page.close()


def test_thermal_view_preserves_occluder_edges_and_invalid_cells(browser, tmp_path):
    path=tmp_path/'thermal.jsonl'
    writer=Recorder(str(path),None,'sensors',sensor_metadata={})
    distances=[480 if 20<=i%64<32 and 2<=i//64<7 else 1800 for i in range(512)]
    distances[3*64+27]=0
    distances[4*64+25]=540
    signals=[35 if depth<600 else 500 for depth in distances]
    writer.emit('sensor',dict(name='lidar',values=dict(frame_id=1,timestamp_ms=42,values_mm=distances)),now=writer.origin)
    writer.emit('sensor',dict(name='intensity',values=dict(frame_id=1,timestamp_ms=42,values_mm=signals)),now=writer.origin)
    writer.emit('health',{},now=writer.origin+1)
    writer.close()
    session=ReplaySession(path)
    with web(session) as server:
        page=browser.new_page(viewport=dict(width=730,height=850))
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        page.wait_for_function("thermalSource?.distance.length===512")
        depths=page.evaluate("""() => {
          const {distance}=thermalSource;
          return ['off','median','bilateral','surface'].map(mode=>{
            const filtered=filterThermalDepth(distance,mode);
            return [filtered[281],filtered[4*64+31],filtered[4*64+32],filtered[3*64+27]];
          });
        }""")
        assert depths[0] == [540,480,1800,0]
        assert depths[1] == [480,480,1800,0]
        assert 480 < depths[2][0] < 540
        assert depths[2][2:] == pytest.approx([1800,0])
        assert depths[3] == pytest.approx([480,480,1800,0])
        page.select_option('#lidar-thermal-compare','native')
        assert page.locator('#lidar-thermal-native-plot').is_visible()
        assert page.evaluate("""() => {
          const pixel=(id,x,y)=>Array.from(el(id).getContext('2d').getImageData(x,y,1,1).data);
          const canvas=el('lidar-thermal-plot');
          return pixel(canvas.id,27,3).join()==='0,0,0,255' &&
            pixel(canvas.id,31,4).join()===pixel('lidar-thermal-native-plot',31,4).join() &&
            pixel(canvas.id,32,4).join()===pixel('lidar-thermal-native-plot',32,4).join() &&
            pixel(canvas.id,25,4).join()!==pixel('lidar-thermal-native-plot',25,4).join();
        }""")
        assert '1 cell changed ≥0.5 mm · max 60.0 mm' in page.locator('#lidar-thermal-denoise-stats').inner_text()
        assert '511/512 valid · 1 invalid' == page.locator('#lidar-thermal-coverage').inner_text()
        page.select_option('#lidar-thermal-compare','denoise')
        assert page.evaluate("""() => {
          const ctx=el('lidar-thermal-native-plot').getContext('2d');
          const color=(x,y)=>Array.from(ctx.getImageData(x,y,1,1).data);
          return color(25,4).join()==='87,215,255,255' && color(27,3).join()==='0,0,0,255';
        }""")
        for mode in ('bilateral','surface'):
            page.select_option('#lidar-thermal-denoise',mode)
            assert 'max ' in page.locator('#lidar-thermal-denoise-stats').inner_text()
        page.select_option('#lidar-thermal-denoise','off')
        assert page.locator('#lidar-thermal-compare-label').inner_text() == 'Denoise is off'
        assert page.evaluate("el('lidar-thermal-plot').width") == 64
        cell=page.locator('#lidar-thermal-plot')
        cell.scroll_into_view_if_needed()
        bounds=cell.bounding_box()
        page.mouse.move(bounds['x']+25.5*bounds['width']/64,bounds['y']+4.5*bounds['height']/8)
        assert 'Row 4 · col 25 / 540 mm / 35 raw' in page.locator('#lidar-thermal-selection').inner_text()
        session.control(position=1)
        page.wait_for_function("el('lidar-thermal-status').textContent.includes('STALE')")
        page.close()


def test_near_field_no_return_regions_stay_separate_from_measured_groups(browser, recording):
    with web(ReplaySession(recording)) as server:
        page=browser.new_page()
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        stats=page.evaluate("""() => {
          const values=Array.from({length:512},(_,i)=>i%64<16?220:310);
          for(let row=2;row<6;row++)for(let col=10;col<15;col++)values[row*64+col]=0;
          values[7*64+63]=0;
          const groups=groupRangeReturns(values,2000,180);
          const gaps=findLidarGaps(values);
          const farGaps=findLidarGaps(values.map(v=>v===0?0:1500));
          return [groups.map(g=>g.range),gaps.map(g=>[g.cells.length,g.near]),farGaps[0].near];
        }""")
        assert stats == [[220,310],[[20,True]],False]
        assert page.locator('#lidar-arena').is_hidden()
        page.close()


def test_range_history_has_gaps_and_can_seek_a_measured_scan(browser, tmp_path):
    path=tmp_path/'history.jsonl'
    writer=Recorder(str(path),None,'sensors',sensor_metadata={})
    for frame,stamp,depth in [(1,0,1000),(2,.8,720),(3,10,1350),(4,11,1700)]:
        values=[depth]*512
        values[0],values[64]=20,depth-20
        writer.emit('sensor',dict(name='lidar',values=dict(frame_id=frame,timestamp_ms=frame*42,values_mm=values)),
                    now=writer.origin+stamp)
    writer.close()
    session=ReplaySession(path)
    session.control(position=11)
    assert [scan[1] for scan in session.lidar_history()['scans']] == [3,4]
    with web(session) as server:
        page=browser.new_page()
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        page.locator('#lidar-history > summary').click()
        page.wait_for_function("historyRows[31]?.[1]===4")
        assert page.evaluate("historyRows[27][2][0]") == 1330
        assert page.evaluate("historyRows[28]") is None
        canvas=page.locator('#lidar-history-plot')
        bounds=canvas.bounding_box()
        canvas.click(position=dict(x=bounds['width']*.5/64,y=bounds['height']*27.5/32))
        page.wait_for_function("latest.replay.position===10 && !latest.replay.playing")
        assert '#3' == page.locator('#native-depth-status').inner_text()
        assert [scan[1] for scan in session.lidar_history()['scans']] == [3]
        page.close()


def test_servo_browser_explicit_actions_and_six_channel_capacity(browser, bot, services):
    from test_sensor_web import live
    with live(bot,services) as session, web(session) as server:
        page=browser.new_page()
        page.goto(server.origin)
        page.locator('#tab-servos').click()
        page.wait_for_function("!document.getElementById('servo-add-button').disabled")
        page.locator('#servo-add-button').click()
        page.wait_for_function("document.querySelectorAll('#servo-rows tr').length===1")
        assert bytes([0x22,1,0]) in bot.frames()
        assert not any(f[0]==0x24 for f in bot.frames())
        target=page.get_by_label('S0 target degrees',exact=True)
        target.fill('120')
        page.get_by_role('button',name='Apply',exact=True).click()
        page.wait_for_function("document.querySelector('#servo-rows tr td:nth-child(2)').textContent==='120°'")
        assert b'\x24\x01\x00x' in bot.frames()
        page.select_option('#servo-kind','continuous')
        for count in range(2,7):
            page.locator('#servo-add-button').click()
            page.wait_for_function('(n)=>document.querySelectorAll("#servo-rows tr").length===n',arg=count)
            page.wait_for_function("!latest.servos.busy")
        assert page.locator('#servo-add-button').is_disabled()
        assert page.locator('#servo-rows tr').count() == 6
        continuous = page.locator('tr[data-channel="1"]')
        assert continuous.get_by_label('S1 run mode').input_value() == 'continuous'
        continuous.get_by_label('S1 target percent',exact=True).fill('20')
        hold = continuous.get_by_role('button',name='Hold to run')
        hold.hover()
        page.mouse.down()
        page.wait_for_function("latest.servos.channels[1].value===20")
        page.wait_for_timeout(400)
        assert page.evaluate("latest.servos.channels[1].value") == 20
        page.mouse.up()
        page.wait_for_function("latest.servos.channels[1].value===0&&!latest.servos.busy")
        continuous.get_by_label('S1 run mode').select_option('timed')
        continuous.get_by_label('S1 pulse seconds').fill('3600')
        continuous.get_by_role('button',name='Start',exact=True).click()
        page.wait_for_function("latest.servos.channels[1].value===20")
        page.locator('#servo-stop').click()
        page.wait_for_function("latest.servos.channels[1].value===0&&!latest.servos.busy")
        page.close()


def test_range_profile_keeps_live_updates_and_battery_stop_is_visible_on_every_tab(browser, bot, services, monkeypatch):
    from test_sensor_web import live
    low={'active':False}
    monkeypatch.setattr('botticelli.primitives.Robot.battery',
        lambda self,**kwargs:dict(battery_percent=0 if low['active'] else 85))
    with live(bot,services) as session, web(session) as server:
        page=browser.new_page(viewport=dict(width=1280,height=900))
        errors,posts=[],[]
        page.on('pageerror',lambda error:errors.append(str(error)))
        page.on('request',lambda request: posts.append(request.url) if request.method=='POST' else None)
        page.goto(server.origin)
        page.locator('#tab-lidar').click()
        page.wait_for_function('analysis?.measured.length > 0')
        assert page.locator('#session-notice').is_hidden()
        page.select_option('#lidar-range','5000')
        page.select_option('#lidar-mode','raw')
        first=page.evaluate('latest.panels.lidar.count')
        page.wait_for_function('(n)=>latest.panels.lidar.count>n+10',arg=first)
        assert session.snapshot()['session']['state']=='LIVE'
        assert page.locator('#lidar-status').get_attribute('data-state')=='LIVE'
        assert page.locator('#session-notice').is_hidden()
        low['active']=True
        page.wait_for_function("!document.getElementById('session-notice').hidden",timeout=8000)
        assert 'Battery below 5%' in page.locator('#session-notice-reason').inner_text()
        assert 'reported 0%' in page.locator('#session-notice-reason').inner_text()
        assert 'Reported battery at stop: 0%' in page.locator('#session-notice-help').inner_text()
        assert page.locator('#mode').inner_text()=='SESSION STOPPED'
        assert page.locator('#camera-enabled').is_disabled()
        assert page.locator('#record').is_disabled()
        assert 'restart the CLI session' in page.locator('#session-notice-help').inner_text()
        for tab in ['logs','connection','servos','sensors']:
            page.locator('#tab-'+tab).click()
            assert page.locator('#session-notice').is_visible()
        page.locator('#tab-lidar').click()
        page.wait_for_function("el('lidar-status').dataset.state==='STALE'")
        assert not posts  # View settings do not send device commands
        assert not errors
        page.close()


def test_generic_session_fault_banner_and_replay_explanation(browser, recording):
    replay=ReplaySession(recording)
    with web(replay) as server:
        page=browser.new_page()
        page.goto(server.origin)
        page.wait_for_function("latest?.replay")
        assert page.locator('#session-notice').is_hidden()
        page.evaluate('''() => {
          stream.close();
          const state=structuredClone(latest);state.replay=null;
          state.session={state:'ERROR',error:'UDP timed out <script>unsafe</script>',cleanup_errors:[]};
          return schedule(state);
        }''')
        assert page.locator('#session-notice').is_visible()
        assert page.locator('#session-notice script').count()==0
        assert '<script>unsafe</script>' in page.locator('#session-notice-reason').inner_text()
        assert 'Restart the CLI session' in page.locator('#session-notice-help').inner_text()
        page.close()


def test_replay_restarts_at_end(browser, recording):
    session = ReplaySession(recording)
    session.control(position=session.duration)
    with web(session) as server:
        page = browser.new_page()
        page.goto(server.origin)
        page.get_by_role('button', name='Restart', exact=True).click()
        page.wait_for_function("latest.replay.playing && latest.replay.position < latest.replay.duration")
        page.close()
