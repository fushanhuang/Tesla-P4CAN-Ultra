// Run the actual embedded page. Never contact a vehicle, a board or a remote origin.
const fs = require('node:fs'), path = require('node:path'), zlib = require('node:zlib');
const assert = require('node:assert/strict');
const {chromium} = require('playwright');
const root = path.resolve(__dirname, '..');
const read = name => fs.readFileSync(path.join(root, name), 'utf8');
const bytes = read('index_html.h').match(/0x[\da-f]{2}/ig).map(Number);
const html = zlib.gunzipSync(Buffer.from(bytes)).toString();
assert.equal(html, read('zh-CN/dashboard_source.zh-CN.html'));
const screenshots = process.env.P4_UI_SCREENSHOTS;
const battery = {ok:true, sohValid:true, energySeen:true, socUiSeen:true, tempSeen:true,
  cellSeen:true, sohPct:'96.8', socPct:'78.0', maxTempC:'26.5', minTempC:'24.5',
  deltaCellMv:8, origKwhX10:600, fullKwh:'58.1', remKwh:'45.3', idealKwh:'45.3', degPct:'3.2'};
const traffic={};
for(let i=1;i<=3;i++)Object.assign(traffic,{
  ['can'+i+'State']:1,['can'+i+'Ready']:true,['can'+i+'TrafficSeen']:true,
  ['can'+i+'TrafficOnline']:true,['can'+i+'TrafficAgeMs']:10
});
(async()=>{
  const browser=await chromium.launch({executablePath:process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE||chromium.executablePath()});
  try{
    const page=await browser.newPage({viewport:{width:390,height:844},hasTouch:true,reducedMotion:'reduce',deviceScaleFactor:2});
    page.setDefaultTimeout(4000);
    const errors=[], writes=[], requests=[];
    let enabled=true, supported=true, model=5, offline=false, valid=true;
    let power=-18.6,failedWrite=false,holdHeatRead=null;
    const posted=[];
    const heat={ok:true,enabled:false,active:false,targetC:35,targetReached:false,blocked:false,heatingSeen:true,
      heatingActive:false,evalAgeMs:10,ptAvgSeen:true,ptAvgAgeMs:50,ptPackAvgC:12.5,txOk:0,txFail:0};
    page.on('pageerror',e=>errors.push(e.message));
    await page.route('**/*',async route=>{
      const req=route.request(), url=new URL(req.url()), p=url.pathname;
      assert.equal(url.hostname,'offline.invalid');
      if(p==='/')return route.fulfill({contentType:'text/html;charset=utf-8',body:html});
      if(p.startsWith('/fonts/')){
        const font=p.includes('mono')?'geist-mono-latin':'geist-latin';
        return route.fulfill({path:path.join(root,'fonts',font+'.woff2'),contentType:'font/woff2'});
      }
      if(req.method()!=='GET')writes.push(p);
      if(!p.startsWith('/api/'))return route.fulfill({status:204});
      requests.push(p);
      if(offline)return route.abort();
      let json={ok:true,enabled:false,supported:true};
      if(p==='/api/profile/status')json={...json,setupMode:false,profile:model,topology:model===1?1:2,
        turn:1,nagSupported:true,advancedEapSupported:true,preheatSupported:supported,pedalMapSupported:true};
      if(p==='/api/features/status')json={...json,s3xy:enabled,preheatSupported:supported,pedalMapSupported:true,apDriveProfileSupported:true};
      if(p==='/api/nag/config')json={...json,mode:7,method:0,torque:[],hoRatePct:50,burstMs:100,pauseMs:100};
      if(p==='/api/snapshot')json={
        fast:{nag:{torque:0.35,torqueValid:true,handsOnState:1},blink:{dasStateValid:true,dasState:5,alcValid:true,alcState:8,roadValid:true,roadHighway:true,roadNav:true},summon:{},r79:{gearName:'P'},cantraffic:traffic},
        slow:{s3xy:{bluetoothEnabled:enabled,pairedCount:2,connectedCount:2}},
        board:{tempValid:true,chipTempC:42.1,thermalLevel:0},system:{fwVersion:'3.48.1-Ultra-rc1'}
      };
      if(p==='/api/ultra/hud')json={ok:true,speedKphX10:824,speedOk:valid,speedAgeMs:12,gear:valid?4:0,
        driveMode:0,socOk:valid,socPct:'78',powerOk:valid,powerKw:power.toFixed(1)};
      if(p==='/api/preheat/stats'||p==='/api/preheat/set'){
        if(p.endsWith('/set')){
          assert.equal(req.method(),'POST');
          posted.push(url.search);
          if(failedWrite){failedWrite=false;return route.fulfill({status:503,json:{ok:false}})}
          await new Promise(done=>setTimeout(done,90));
          if(url.searchParams.has('enabled')){
            heat.enabled=url.searchParams.get('enabled')==='1';
            heat.active=heat.enabled;
            heat.heatingActive=false;
          }
          if(url.searchParams.has('targetC'))heat.targetC=Number(url.searchParams.get('targetC'));
        }
        json={...heat,supported,ptAvgSeen:valid};
        if(holdHeatRead&&p.endsWith('/stats')){
          const signal=holdHeatRead;holdHeatRead=null;
          await new Promise(release=>signal(release));
        }
      }
      if(p==='/api/ultra/battery/stats')json=valid?battery:{...battery,sohValid:false,energySeen:false,socUiSeen:false,tempSeen:false,cellSeen:false};
      if(p==='/api/ultra/ambient/stats')json={...json,enabled:true,connected:true,power:true,colorHex:'#0EA5E9',bri:68,mode:0};
      if(p==='/api/s3xy/stats')json={...json,devices:[],bluetoothEnabled:true};
      if(p==='/api/system/stats')json={...json,internalRamFreeBytes:300000,internalRamMinFreeBytes:280000,internalRamLargestBlockBytes:200000};
      return route.fulfill({json});
    });
    const tap=sel=>page.locator(sel).tap();
    const tab=name=>tap('#bottomNav [data-page="'+name+'"]');
    const go=id=>tap('#aPins [data-go="'+id+'"]');
    const close=()=>tap('.panel.show .backbtn');
    const pinIds=()=>page.locator('#aPins button').evaluateAll(ns=>ns.map(n=>n.dataset.go));
    const snap=async name=>{
      if(!screenshots)return;
      fs.mkdirSync(screenshots,{recursive:true});
      await page.screenshot({path:path.join(screenshots,name+'.png')});
    };
    const boot=async()=>{
      await page.goto('http://offline.invalid/');
      await page.waitForFunction(()=>universalBootReady&&document.getElementById('aSoc').textContent==='78%');
    };
    await boot();
    const defaults=['ambient','timer','assist','lab','drive','wink','strobe','park'];
    const waitText=(id,value)=>page.waitForFunction(([k,v])=>document.getElementById(k).textContent===v,[id,value]);
    await waitText('heatAvg','12.5');
    await waitText('aAp','NOA 导航');
    assert.equal(await page.locator('#aApRoad').textContent(),'高速导航');
    assert.equal(await page.locator('#aApLane').textContent(),'双侧可变');
    assert.equal(await page.locator('#aApTorque').textContent(),'+0.35 Nm');
    assert.deepEqual(await page.locator('#aPins button').evaluateAll(es=>es.map(e=>e.textContent)),
      ['氛围灯','加速计时','自动驾驶','进阶设置','动力模式','眨眼雨刮','远光频闪','离车泊入']);
    assert.equal(await page.locator('#aHealth,#aDelta,main[data-page=home] .aSystem').count(),0);
    assert.equal(await page.locator('#aSpeed').textContent(),'82');
    assert.equal(await page.locator('#wattDirection').textContent(),'放电');
    assert.equal(await page.locator('#wattValue').textContent(),'18.6');
    assert.equal(await page.locator('#heatGoal').textContent(),'35');
    assert.deepEqual(await pinIds(),defaults);
    assert.equal(await page.locator('.aRows [data-item]').count(),44);
    assert.equal(await page.locator('main[data-page=home] img').count(),0);
    assert(!html.includes('image/webp;base64,'));
    assert.equal(await page.locator('#aGear').innerText(),'D');
    assert.equal(await page.locator('#aSoc').textContent(),'78%');
    assert.equal(await page.locator('main[data-page=home] .powerHistory,#powerTrace,[data-seconds]').count(),0);
    assert(!html.includes('powerSamples')&&!html.includes('recordPower('));
    assert(await page.locator('.driveGrid #wattValue').isVisible());
    assert(await page.locator('main[data-page=home] .aDeck > #homeHeat:first-child').isVisible());
    power=12.5;
    await waitText('wattDirection','充电 / 回收');
    assert.equal(await page.locator('#wattValue').textContent(),'12.5');
    power=-18.6;
    await waitText('wattDirection','放电');
    assert.match(await page.locator('#aCan').innerText(),/3 路/);
    for(const [width,height] of [[320,568],[375,667],[390,844],[430,932],[492,623],[390,736],[717,512],[844,390],[768,1024]]){
      await page.setViewportSize({width,height});
      for(const theme of ['dark','light']){
        await page.emulateMedia({colorScheme:theme});
        await page.waitForFunction(t=>document.documentElement.dataset.theme===t,theme);
        const issues=await page.evaluate(()=>{
          const nav=document.getElementById('bottomNav').getBoundingClientRect();
          return [...document.querySelectorAll('#aPins button,#bottomNav button,#heatAction,.drivePower,.driveAssist')].filter(b=>{
            const r=b.getBoundingClientRect();
            return !r.height||r.left<0||r.right>innerWidth+.5||b.scrollWidth>b.clientWidth+1||
              (b.closest('#aPins')&&r.bottom>nav.top);
          }).map(b=>b.innerText);
        });
        assert.deepEqual(issues,[],width+'/'+theme);
        assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
        await snap('home-'+width+'-'+theme);
      }
    }
    await page.setViewportSize({width:390,height:844});
    await tap('.aDeck [data-ui=edit]');
    await tap('[data-pin=down][data-key=ambient]');
    await tap('[data-pin=remove][data-key=lab]');
    await tap('[data-pin=add][data-key=board]');
    await snap('edit');
    await tap('[data-ui=savePins]');
    await boot();
    assert.deepEqual(await pinIds(),['timer','ambient','assist','drive','wink','strobe','park','board']);
    await tap('.aDeck [data-ui=edit]');await tap('[data-ui=resetPins]');await tap('[data-ui=savePins]');
    assert.deepEqual(await pinIds(),defaults);
    for(const [id,selector,panel] of [
      ['heat','.heatTitle','panelBatteryPreheat'],['battery','.aCharge','panelUltraBattery'],
      ['ambient','#aPins [data-go=ambient]','panelUltraAmbient'],['timer','#aPins [data-go=timer]','panelUltraDrag']
    ]){
      await tap(selector);
      assert.equal(await page.locator('.panel.show').getAttribute('id'),panel);
      if(id==='ambient'){
        await page.waitForFunction(()=>document.getElementById('uAmbBri').value==='68');
        await snap('ambient');
      }
      await close();
      assert(await page.locator('main[data-page=home]').isVisible());
    }
    await tap('.driveHud');assert(await page.locator('#ultraHudOverlay').isVisible());
    await tap('#hudExitBtn');assert(!await page.locator('#ultraHudOverlay').isVisible());
    for(const [id,first] of [['assist','apmode'],['lab','park'],['assist','apmode']]){
      await go(id);
      assert(await page.locator('main[data-page=features]').isVisible());
      assert.equal(await page.locator('[data-filter][aria-pressed=true]').getAttribute('data-filter'),id);
      assert.equal(await page.locator('main.active [data-group]:visible').getAttribute('data-group'),id);
      assert(await page.locator('[data-item='+first+']').isVisible());
      assert.equal(await page.locator('.panel.show').count(),0);
      await snap(id);
      await tab('home');
    }
    await tap('.driveAssist');
    assert.equal(await page.locator('[data-filter][aria-pressed=true]').getAttribute('data-filter'),'assist');
    await tap('.aLinks [data-go=buttons]');assert(await page.locator('main[data-page=devices]').isVisible());
    await tap('[data-ui=deviceBack]');assert(await page.locator('main[data-page=features]').isVisible());
    await tab('home');
    await tap('header [data-ui=search]');
    const search=key=>page.locator('#aInput').fill(key);
    for(const [term,id] of [['灯带','ambient'],['SoH','battery'],['CAN','can'],['OTA','ota'],['智能 CAN 联动氛围灯','ambient']]){
      await search(term);
      assert.equal(await page.locator('#aResults .aHit').first().getAttribute('data-go'),id);
    }
    await search('电池');await snap('search');
    await search('恢复出厂设置');await tap('#aResults [data-go=reset]');
    assert(await page.locator('#factoryResetBtn').isVisible());
    assert(!await page.locator('#factoryWarningModal').isVisible());
    await tab('features');await snap('features');
    await tap('[data-filter=light]');await tap('[data-item=ambient]');await close();
    assert.equal(await page.locator('[data-filter=light]').getAttribute('aria-pressed'),'true');
    await tap('[data-item=lamp]');assert(await page.locator('#panelLighting').isVisible());await close();
    await tab('diagnose');await snap('diagnose');
    await tap('[data-item=can]');assert(await page.locator('#panelUltraInsp').isVisible());await close();
    await tap('[data-item=diag]');await tap('[data-diag-toggle=memory]');
    await page.waitForFunction(()=>document.querySelector('[data-diag-toggle=memory]').getAttribute('aria-expanded')==='true');
    await page.waitForFunction(()=>document.querySelector('#diagBodyMemory').textContent.includes('293')||document.querySelector('#diagBodyMemory').textContent.includes('300'));
    await close();await tab('settings');await snap('settings');
    enabled=false;supported=false;await boot();
    assert(!await page.locator('#homeHeat').isVisible());
    await tap('header [data-ui=search]');await search('电池预热');
    assert.equal(await page.locator('#aResults button').count(),0);
    await tap('[data-ui=cancel]');await tab('features');await tap('.aLinks [data-go=buttons]');
    assert(await page.locator('[data-item=buttons]').isVisible());
    assert(!await page.locator('#s3xyFeatureToggle').isChecked());
    enabled=true;supported=true;await boot();
    assert.deepEqual(writes,[],'Opening panels, changing tabs, search and editing must not post');
    await waitText('heatAvg','12.5');
    await tap('#homeHeatTarget');
    await page.locator('#selectSheetList [role=option]').filter({hasText:'40.0'}).tap();
    await waitText('heatGoal','40');
    assert.deepEqual(posted,['?targetC=40.0']);
    const held=new Promise(resolve=>{holdHeatRead=resolve});
    await page.evaluate(()=>{void fetchPreheat()});
    const release=await held;
    await page.evaluate(()=>{const b=document.getElementById('heatAction');b.click();b.click()});
    await waitText('heatState','等待加热反馈');
    release();
    await page.waitForTimeout(150);
    assert.equal(await page.locator('#heatState').innerText(),'等待加热反馈');
    assert.deepEqual(posted,['?targetC=40.0','?enabled=1']);
    heat.blocked=true;heat.blockedReason='NO_TRIP_ID';heat.heatingActive=true;
    await page.evaluate(()=>fetchPreheat());
    await waitText('heatState','等待车辆信号');
    heat.blocked=false;
    await page.evaluate(()=>fetchPreheat());
    await waitText('heatState','加热中');await snap('heating');
    await tap('.heatTitle');
    assert(await page.locator('#preheatToggle').isChecked());
    assert.equal(await page.locator('#preheatTargetC').inputValue(),'40.0');
    await close();
    await tap('#heatAction');
    await waitText('heatState','未开启');
    failedWrite=true;
    await tap('#heatAction');
    await page.waitForFunction(()=>document.getElementById('homeHeatNote').textContent.includes('未确认'));
    await waitText('heatState','未开启');
    assert.deepEqual(posted,['?targetC=40.0','?enabled=1','?enabled=0','?enabled=1']);
    assert.deepEqual(writes.splice(0),Array(4).fill('/api/preheat/set'));
    heat.targetReached=true;await page.evaluate(()=>fetchPreheat());
    assert(await page.locator('#heatAction').isDisabled());
    heat.targetReached=false;
    valid=false;
    await page.waitForFunction(()=>['heatAvg','aSpeed','wattValue','aSoc'].every(id=>document.getElementById(id).textContent==='—'));
    valid=true;await boot();offline=true;
    await page.waitForFunction(()=>document.getElementById('aSoc').textContent==='—'&&document.getElementById('aGear').textContent==='—'&&document.querySelector('[data-conn]').textContent==='已断开',null,{timeout:6800});
    assert(await page.locator('#heatAction').isDisabled());await snap('offline');offline=false;
    await page.waitForFunction(()=>document.getElementById('aSoc').textContent==='78%');
    await tab('settings');requests.length=0;await page.waitForTimeout(2250);
    assert(!requests.some(p=>['/api/ultra/battery/stats','/api/ultra/hud','/api/preheat/stats'].includes(p)));
    assert.deepEqual(writes,[]);assert.deepEqual(errors,[]);
    console.log('PASS combined dashboard: 8 direct entries (2x4), category selection, preferences, search, model gates, instant power without history, preheat writes, late/failed responses, data expiry, 9 viewports x 2 themes');
  }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
