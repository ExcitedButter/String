import fs from 'node:fs/promises';
import path from 'node:path';
import {spawn} from 'node:child_process';
import {setTimeout as delay} from 'node:timers/promises';
const root=process.cwd(),out=path.join(root,'outputs/air_neutral_hold_20261115'),profile=path.join(root,'work/air_neutral_hold_20261115/chrome-'+Date.now());
await fs.mkdir(profile,{recursive:true});await fs.mkdir(path.join(out,'browser'),{recursive:true});
const chrome=spawn('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',['--headless=new','--disable-gpu','--remote-debugging-port=0','--user-data-dir='+profile,'--no-first-run','--no-default-browser-check','--autoplay-policy=no-user-gesture-required','--mute-audio','--window-size=1440,1000','about:blank'],{stdio:'ignore'});
let socket;
try{
 let port;
 for(let n=0;n<100;n++){try{port=(await fs.readFile(path.join(profile,'DevToolsActivePort'),'utf8')).split('\n')[0];break;}catch{await delay(100)}}
 if(!port)throw Error('Browser did not start');
 const pages=await(await fetch('http://127.0.0.1:'+port+'/json/list')).json(),target=pages.find(p=>p.type==='page');
 socket=new WebSocket(target.webSocketDebuggerUrl);await new Promise((ok,bad)=>{socket.addEventListener('open',ok,{once:true});socket.addEventListener('error',bad,{once:true})});
 let id=0;const pending=new Map();socket.addEventListener('message',e=>{const d=JSON.parse(e.data);if(d.id&&pending.has(d.id)){let[ok,bad]=pending.get(d.id);pending.delete(d.id);d.error?bad(Error(JSON.stringify(d.error))):ok(d.result)}});
 const send=(method,params={})=>new Promise((ok,bad)=>{let k=++id;pending.set(k,[ok,bad]);socket.send(JSON.stringify({id:k,method,params}))});
 const evaluate=async(expression)=>{let r=await send('Runtime.evaluate',{expression,awaitPromise:true,returnByValue:true});if(r.exceptionDetails)throw Error(JSON.stringify(r.exceptionDetails));return r.result.value};
 await send('Page.enable');await send('Runtime.enable');await send('Emulation.setDeviceMetricsOverride',{width:1440,height:1000,deviceScaleFactor:1,mobile:false});
 const url='http://127.0.0.1:8766/outputs/air_neutral_hold_20261115/index.html';await send('Page.navigate',{url});
 for(let n=0;n<100;n++){if(await evaluate('document.querySelectorAll("video").length===2&&Array.from(document.querySelectorAll("video")).every(v=>v.readyState>=2)'))break;await delay(200)}
 const state='Array.from(document.querySelectorAll("video")).map(v=>({src:v.currentSrc,time:v.currentTime,duration:v.duration,paused:v.paused,ended:v.ended,width:v.videoWidth,height:v.videoHeight,ready:v.readyState,error:v.error?.message??null}))';
 const expected=JSON.parse(await fs.readFile(path.join(out,'verification.json'),'utf8')).videos.map(v=>v.frames/v.fps);let before=await evaluate(state);if(before.length!==2||before.some((v,i)=>Math.abs(v.duration-expected[i])>.001||v.error))throw Error(JSON.stringify(before));
 await evaluate('(async()=>{for(let v of document.querySelectorAll("video")){v.muted=true;await v.play()}return true})()');
 let samples=[],shots=[];
 for(let n=0;n<300;n++){
  let s=await evaluate(state);if(s.some(v=>v.error))throw Error(JSON.stringify(s));
  if(n%10===0){samples.push(s);console.log(JSON.stringify(s.map(v=>({time:v.time,ended:v.ended}))))}
  if(n===2||n===4){await evaluate('document.querySelectorAll("video")['+(n===2?0:1)+'].scrollIntoView({block:"center"})');let p=await send('Page.captureScreenshot',{format:'jpeg',quality:92,captureBeyondViewport:false});let file=path.join(out,'browser',n===2?'air-slow-playing.jpg':'air-normal-playing.jpg');await fs.writeFile(file,Buffer.from(p.data,'base64'));shots.push(file)}
  if(s.every((v,i)=>v.ended&&Math.abs(v.time-expected[i])<.001)){await fs.writeFile(path.join(out,'browser-review.json'),JSON.stringify({passed:true,url,browser:'Isolated Chrome; existing browser tabs unchanged',before,samples,final:s,screenshots:shots,actual_playback_to_end:true,manual_every_frame_viewed:false,at:new Date().toISOString()},null,2));console.log('BROWSER_REVIEW_PASSED');break}
  await delay(250);
 }
 if(!(await fs.readFile(path.join(out,'browser-review.json'),'utf8')).includes('"passed": true'))throw Error('Playback incomplete');
}finally{if(socket)socket.close();chrome.kill('SIGTERM')}
