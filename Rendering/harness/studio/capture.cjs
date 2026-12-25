'use strict';
const fs=require('node:fs');
const path=require('node:path');
const {pathToFileURL}=require('node:url');
const {once}=require('node:events');
const {chromium}=require('playwright');

function verify(value,message){if(!value)throw Error(message);}
async function openPage(browser,html,mode,width,height) {
  const capture=['object','film','page'].includes(mode)?mode:'page';
  const logical=capture==='object'||mode==='check'?width:(width>height?1280:414);
  const ratio=width/logical;
  const h=Math.round(height/ratio);
  const page=await browser.newPage({viewport:{width:logical,height:h},deviceScaleFactor:ratio,
    reducedMotion:'reduce',acceptDownloads:true,offline:true,serviceWorkers:'block'});
  let issues=[];
  page.on('pageerror',err=>issues.push(err.message));
  page.on('console',m=>{if(m.type()==='error')issues.push(m.text().slice(0,300));});
  page.on('request',req=>{if(/^https?:/.test(req.url()))issues.push('External request '+req.url().slice(0,140));});
  const url=pathToFileURL(html);url.searchParams.set('capture',capture);
  await page.goto(url.href,{timeout:60000});
  await page.evaluate(()=>window.Studio.ready);
  const info=await page.evaluate(()=>window.Studio.info);
  async function select(i,t) {
    verify(Number.isInteger(i)&&i>=1&&i<=info.count,'Unknown chapter '+i);
    await page.evaluate(([ix,time])=>window.Studio.select(ix-1,time),[i,t]);
  }
  async function layout(){
    const result=await page.evaluate(()=>{
      const v=document.querySelector('canvas');
      const s=window.Studio.info;
      const html=document.documentElement;
      return {width:innerWidth,height:innerHeight,scrollWidth:html.scrollWidth,scrollHeight:html.scrollHeight,
        triangles:s.triangles,kind:s.kind,chapter:s.chapter+1,
        canvas:[v.width,v.height],formulaPaths:document.querySelectorAll('#formula path').length,
        title:document.querySelector('h1').textContent};
    });
    verify(!issues.length,issues.join('\n'));
    verify(result.triangles>0&&result.canvas.every(i=>i>0),'No triangles in chapter '+result.chapter);
    verify(result.scrollWidth<=logical+2,'Horizontal overflow in '+JSON.stringify(result));
    if(capture!=='page')verify(result.scrollHeight<=h+2,'Page is too tall. Shorten the copy, change --size or use --layout object. '+JSON.stringify(result));
    return result;
  }
  async function frame(t){
    await page.evaluate(t=>window.Studio.seek(t),t);
    const data=await page.screenshot({type:'png',animations:'disabled',scale:'device',timeout:60000});
    const actual=[data.readUInt32BE(16),data.readUInt32BE(20)];
    verify(actual[0]===width&&actual[1]===height,'Unsupported size '+width+'x'+height+'. Closest raster '+actual.join('x'));
    verify(!issues.length,issues.join('\n'));
    return data;
  }
  return {page,info,select,frame,layout,issues};
}

async function verifyPage(browser,html){
  const report=[];
  for (const [width,height] of [[1440,900],[1024,768],[390,844],[320,730]]) {
    const {page,info,select,layout,issues}=await openPage(browser,html,'check',width,height);
    for(let i=1;i<=info.count;i++){
      await select(i,info.duration*.34);
      report.push(await layout());
      const steps=await page.evaluate(()=>window.Studio.info.steps||[]);
      for(const at of [...steps].reverse()){
        const ok=await page.evaluate(t=>{
          window.Studio.seek(t);
          const f=document.querySelector('#formula');
          return Number(f.dataset.at)===t&&!!f.querySelector('svg');
        },at);
        verify(ok,'Equation timeline failed at '+at);
        await layout();
      }
    }
    await select(1,info.duration*.5);
    await page.locator('#play').click();await page.waitForFunction(()=>window.Studio.info.playing);
    await page.evaluate(()=>window.Studio.pause());
    await page.locator('#seek').evaluate(el=>{el.value='7200';el.dispatchEvent(new Event('input'));});
    const current=await page.evaluate(()=>window.Studio.info);
    verify(Math.abs(current.time-.72*info.duration)<.001&&!current.playing,'Scrubber failed');
    if(info.count>1) {
      await page.locator('#next').click();
      await page.waitForFunction(()=>window.Studio.info.chapter===1);
      await page.locator('#prev').click();
      await page.waitForFunction(()=>window.Studio.info.chapter===0);
    }
    await page.locator('#reset').click();
    verify(!issues.length,issues.join('\n'));
    await page.close();
  }
  console.log(JSON.stringify({offline:true,layouts:report,controls:'passed'}));
}
async function main(){
  const [source,options]=process.argv.slice(2);
  const opts=JSON.parse(options);
  verify(['still','video','check'].includes(opts.action),'Expected still, video or check');
  const args=['--disable-dev-shm-usage','--enable-unsafe-swiftshader','--disable-background-networking'];
  const browser=await chromium.launch({args,headless:true,chromiumSandbox:false,
    executablePath:process.env.STUDIO_CHROMIUM||undefined,timeout:60000});
  try {
    if(opts.action==='check')return await verifyPage(browser,source);
    const {page,info,select,layout,frame}=await openPage(browser,source,opts.layout,opts.width,opts.height);
    const chapters=opts.chapter==='all'?Array.from({length:info.count},(_,i)=>i+1):[Number(opts.chapter)];
    if(opts.action==='video') {
      const duration=opts.duration||info.duration;
      const n=Math.max(1,Math.round(opts.fps*duration));
      for(const i of chapters){
        await select(i,opts.time);
        await layout();
        for(let k=0;k<n;k++){
          const t=(opts.time+k/n*info.duration)%info.duration;
          const png=await frame(t);
          if(!process.stdout.write(png))await once(process.stdout,'drain');
        }
      }
    }else{
      verify(opts.time<=info.duration,'Still time exceeds chapter duration');
      await select(chapters[0],opts.time);
      const metrics=await layout();
      if(opts.action==='still'){
        fs.writeFileSync(opts.output,await frame(opts.time));
      }
      console.log(JSON.stringify(metrics));
    }
  } finally {await browser.close();}
}
main().catch(e=>{console.error(e.stack.slice(0,1500));process.exitCode=1;});
