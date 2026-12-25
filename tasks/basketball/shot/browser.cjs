'use strict';
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||"playwright");
const {pathToFileURL}=require("node:url");
const assert=require("node:assert/strict");
const path=require("node:path"),fs=require("node:fs");
async function test(){
 const browser=await chromium.launch({executablePath:process.env.CHROME,args:["--disable-dev-shm-usage","--disable-background-timer-throttling"]});
 const [source,out]=process.argv.slice(2);
 const urls=[pathToFileURL(path.resolve(source)).href];
 if(process.env.INSPECTION_URL) urls.push(process.env.INSPECTION_URL+"/O01_actions.html");
 try{
 let report=[];
 for(let i=0;i<urls.length;i++){
  const p=await browser.newPage({viewport:{width:1410,height:934}}),errors=[];
  p.on("pageerror",e=>errors.push(e.message.slice(0,250)));
  await p.goto(urls[i],{waitUntil:"domcontentloaded"});
  await p.waitForFunction(()=>film.readyState>=2&&!film.seeking&&Math.abs(film.currentTime-1.012)<.001,undefined,{timeout:25000});
  assert.equal(await p.textContent("#target"),"-0.9403");assert.equal(await p.textContent("#applied"),"-24.800");
  await p.screenshot({path:path.join(out,'action-'+i+'.png'),fullPage:true});
  await p.click("#next");assert.equal(await p.textContent("#clock"),'1.01225 s');
  await p.click("#prev");assert.equal(await p.textContent("#clock"),'1.01200 s');
  const archive=await p.waitForSelector("#archive");
  assert.ok(archive);
  const [action]=await Promise.all([p.waitForEvent('download'),p.click("#archive")]);
  const actual=fs.readFileSync(await action.path());
  const expected=fs.readFileSync(path.join(path.dirname(source),'..','actions.npz'));
  assert.ok(actual.equals(expected),"Downloaded actions differ from bound file");
  if(await p.evaluate(()=>Boolean(d.stageCount))){
    await p.click('#sample');
    const state=await p.evaluate(()=>({at:curr,axis:j,expected:d.edit,cells:document.querySelectorAll('#phases output').length,
      edited:document.querySelectorAll('#phases div.edited').length}));
    assert.equal(state.at,state.expected[0]*8);assert.equal(state.axis,state.expected[1]);
    assert.equal(state.edited,1);assert.equal(state.cells,6);
    const [table]=await Promise.all([p.waitForEvent('download'),p.click("#csv")]);
    const rows=fs.readFileSync(await table.path(),'utf8').trim().split('\n');
    assert.equal(rows.length,1681);assert.equal(rows[0].split(',').length,12);
    const edit=rows[1+state.expected[0]].split(',');assert.notEqual(+edit[4],+edit[5]);
  }
  const checked=await p.evaluate(()=>{
    let n=0;
    for(let group of Object.keys(d.groups)){
      el('group').value=group;choices();
      for(const item of el('joint').options){
        el('joint').value=item.value;assemble();
        for(let s of [0,1150,4048,4577,6800,12040,13439]){
          draw(s);
          if(!series.every(a=>Number.isFinite(a[s])))throw Error('Nonfinite data');
          const tau=Math.min(d.limits[j][1],Math.max(d.limits[j][0],series[2][s]));
          if(Math.abs(tau-series[3][s])>1.e-7)throw Error('PD trace');
        }
        n++;
      }
    }return n;
  });
  assert.equal(checked,71);
  await p.getByText("Release",{exact:true}).click();
  await p.waitForFunction(()=>!film.seeking && Math.abs(film.currentTime-d.events.release_s)<.001);
  await p.selectOption('#speed','.5');await p.click('#play');
  await p.waitForFunction(()=>!film.paused&&film.currentTime>1.44);
  await p.click('#play');
  await p.selectOption('#group','left_hand');await p.selectOption('#joint','22');
  await p.setViewportSize({width:393,height:852});
  await p.waitForTimeout(150);
  const mob=await p.evaluate(()=>[document.documentElement.scrollWidth,innerWidth,film.readyState]);
  assert(mob[0]<=mob[1]);assert.equal(errors.length,0,JSON.stringify(errors));
  await p.screenshot({path:path.join(out,'action-mob-'+i+'.png'),fullPage:true});
  await p.close();report.push({source:i?'http':'file',checked,samples:checked*7,mobile:mob,errors});
 }
 fs.writeFileSync(path.join(out,'browser.json'),JSON.stringify(report,null,2)+'\n');
 console.log(JSON.stringify(report));
 }finally{await browser.close()}
}
test().catch(e=>{console.error(e.message.slice(0,900));process.exitCode=1});
