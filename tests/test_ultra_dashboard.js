// Published-language dashboard. Every HTTP request is intercepted in process.
const fs=require('fs'),path=require('path'),assert=require('assert/strict'),zlib=require('zlib');
const {chromium}=require('playwright');
const root=path.resolve(__dirname,'..');
const read=f=>fs.readFileSync(path.join(root,f),'utf8');
const html=read('zh-CN/dashboard_source.zh-CN.html');
const gzip=Buffer.from([...read('index_html.h').matchAll(/0x([\da-f]{2})/ig)].map(m=>parseInt(m[1],16)));
assert.equal(zlib.gunzipSync(gzip).toString(),html);
(async()=>{
 const browser=await chromium.launch({headless:true,executablePath:process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE||chromium.executablePath()});
 try{
  for(const model of [1,2,3,4,5]){
   const page=await browser.newPage({viewport:{width:390,height:844},reducedMotion:'reduce'});
   let errors=[],posts=[];
   page.on('pageerror',e=>errors.push(e.message));
   await page.route('**/*',route=>{
    const req=route.request(),url=new URL(req.url());
    if(url.pathname==='/')return route.fulfill({contentType:'text/html;charset=utf-8',body:html});
    if(req.method()==='POST')posts.push(url.pathname);
    if(url.pathname==='/api/profile/status')return route.fulfill({json:{ok:true,setupMode:false,nvsError:false,profile:model,turn:1,topology:model===1?1:2,pedalMapSupported:true,nagSupported:true}});
    return route.fulfill({json:{ok:true,s3xy:true,lab:true,enabled:false,phase:'idle',frames:[],devices:[],supported:model!==1,restoreSupported:model!==1}});
   });
   await page.goto('http://offline.invalid/');
   await page.waitForFunction(()=>universalBootReady);
   const report=await page.evaluate(()=>{
    const ids=[...document.querySelectorAll('.panel[id]')].map(p=>p.id);
    const missed=ids.filter(id=>{openPanel(id);return !$(id).classList.contains('show')});
    const snapshot={active:false,total:4,count:4,frames:[[10,0,280,1,'12'],[11,1,280,1,'34'],[12,0,280,1,'12'],[13,1,280,1,'34']]};
    $('uInspView').value='summary';renderUltraInsp(snapshot);
    const rows=$('uInspList').children.length,summary=$('uInspList').textContent;
    $('uInspView').value='changed';renderUltraInsp(snapshot);
    const changes=$('uInspList').textContent;
    renderHud({speedKphX10:880,speedOk:true,powerKw:'-4',powerOk:true});
    const speed=$('hudSpeed').textContent;
    renderHud({speedKphX10:880,speedOk:false,powerKw:'-4',powerOk:false});
    const stale=[$('hudSpeed').textContent,$('hudPwrVal').textContent];
    renderServiceSettings({canEnter:true,restoreSupported:false});
    renderFsdSettings({supported:false});
    const blocked=$('chinaRestore').disabled && $('fsdMaster').disabled;
    renderServiceSettings({canEnter:true,restoreSupported:true});
    renderFsdSettings({supported:true});
    const restored=!$('chinaRestore').disabled&&!$('fsdMaster').disabled;
    renderUltraAwayPark({phase:'aborting',stopPending:true,reasonText:'正在重试中止请求',lastErr:2});
    const pending=$('uApStatus').textContent==='正在重试中止请求' && $('uApBeginBtn').disabled;
    renderUltraAmbient({saveFailed:true,connected:true,scan:[]});
    const failed=$('uAmbStatus').textContent.includes('保存未确认');
    for(const id of ['uApEnable','uAmbEnable','uKdToggle','uStrAuth'])$(id).dispatchEvent(new Event('change'));
    return {count:ids.length,missed,rows,summary,changes,speed,stale,blocked,restored,pending,failed};
   });
   assert(report.count>=38);assert.deepEqual(report.missed,[]);assert.equal(report.rows,2);
   assert(!report.changes.includes('0x118'));assert(report.summary.includes(model===1?'VEHICLE':'CHASSIS'));
   assert.equal(report.speed,'88');assert.deepEqual(report.stale,['—','—']);assert(report.blocked&&report.restored);assert(report.pending&&report.failed);
   await page.waitForTimeout(200);
   for(const action of ['away-park/control','ambient/update','drive/update','strobe/update'])
     assert(posts.includes('/api/ultra/'+action),action);
   assert.deepEqual(errors,[]);
   console.log('PASS offline zh-CN profile',model,report.count,'panels and status/controls');
   await page.close();
  }
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
