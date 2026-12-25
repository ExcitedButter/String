// Run with Playwright Chromium. Exercises the downloadable file with all network access disabled.
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const {pathToFileURL}=require('node:url');

async function main(file,output) {
  fs.mkdirSync(output,{recursive:true});
  const browser=await chromium.launch({args:['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  try {
    const page=await browser.newPage({viewport:{width:1440,height:900},acceptDownloads:true,offline:true});
    const errors=[];
    page.on('pageerror',error=>errors.push(error.message));
    const watch=(selector,fn,arg)=>page.waitForFunction(({selector,fn,arg})=>{
      const n=document.querySelector(selector);
      if(fn==='model')return n.dataset.model===arg;
      if(fn==='count')return n.options.length===arg;
      return n.textContent.includes(arg);
    },{selector,fn,arg},{timeout:45000});
    const save=async(id,name)=>{
      // Software WebGL renders every frame for the WebM export.
      const timeout=id==='#movie'?300000:45000;
      const download=page.waitForEvent('download',{timeout});
      await page.click(id);await (await download).saveAs(path.join(output,name));
    };
    const choose=async key=>{
      await page.selectOption('#model',key);await watch('#mode','model',key);
    };
    const input=async(id,value)=>page.locator(id).evaluate((n,v)=>{n.value=v;n.dispatchEvent(new Event('input',{bubbles:true}));},String(value));
    await page.goto(pathToFileURL(path.resolve(file)).href);
    await watch('#mode','model','custom');
    for(const [key,count] of [['custom',6],['panda',7],['lite6',6]]) {
      if(key!=='custom')await choose(key);
      assert.equal(await page.locator('#joints input').count(),count);
      await save('#save',key+'.json');
      if(key==='panda'){
        await page.screenshot({path:path.join(output,'panda.png')});
        await save('#movie','panda-motion.webm');
        assert.equal(await page.locator('#mode').getAttribute('data-frame'),'0');
      }
    }
    await choose('custom');
    await input('#cursor',35);
    const old=await page.locator('#actual-0').textContent();
    await input('#joint-0',50);
    await watch('#branch','count',2);
    assert.equal(await page.locator('#actual-0').textContent(),old);
    for(let i=0;i<6;i++)await page.click('#one');
    assert.notEqual(await page.locator('#actual-0').textContent(),old);
    await save('#save','branch.json');
    await page.selectOption('#branch','0');
    assert.equal(await page.locator('#cursor').getAttribute('max'),'90');
    await page.locator('#runfile').setInputFiles(path.join(output,'branch.json'));
    await watch('#branch','count',3);
    assert.equal(await page.locator('#mode').getAttribute('data-frame'),'41');
    await page.click('#dtab');await page.fill('#param-upper','.32');await page.click('#apply');
    await watch('#branch','count',1);await save('#xmlout','custom-arm.xml');
    assert.match(fs.readFileSync(path.join(output,'custom-arm.xml'),'utf8'),/fromto="0 0 0 0.32 0 0"/);
    await page.fill('#param-upper','.27');await page.click('#apply');await watch('#branch','count',3);
    await page.locator('#videofile').setInputFiles(path.join(output,'panda-motion.webm'));
    await page.waitForFunction(()=>document.querySelector('video').readyState>=2);
    await input('#offset',.2);await input('#cursor',15);
    await page.waitForFunction(()=>Math.abs(document.querySelector('video').currentTime-.71)<.04);
    await page.click('#closevideo');
    const inputRecord=JSON.parse(fs.readFileSync(path.join(output,'branch.json')));
    inputRecord.digest='wrong-model';
    await page.locator('#runfile').setInputFiles({name:'different.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(inputRecord))});
    await watch('#message','text','mismatch');
    assert.deepEqual(errors,[]);
    console.log('Three offline models, saved states, branch, seek, reload, design recompilation, video encoding and reference synchronization passed.');
  } finally {await browser.close();}
}

main(process.argv[2],process.argv[3]).catch(e=>{console.error(e);process.exitCode=1;});
