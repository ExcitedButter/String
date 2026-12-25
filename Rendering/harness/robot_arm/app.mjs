import loadMujoco from 'mujoco';
import {Muxer,ArrayBufferTarget} from 'webm-muxer';
import {compileScene} from 'robot-session';
import {RobotView} from 'robot-view';

const $=id=>document.getElementById(id);
const catalog=JSON.parse($('catalog').textContent);
const byKey=new Map(), archives=new Map();
const maxFrames=9000, degrees=180/Math.PI;
let mj,view,session,modelKey,parameters,signature,branches,branchIndex,cursor;
let exporting=false,cancelExport=false,running=false,busy=false,last=0,accumulator=0,videoURL;
const current=()=>branches[branchIndex];
const message=text=>{$('message').textContent=text;};
function binary(s) {
  if (Uint8Array.fromBase64) return Uint8Array.fromBase64(s);
  const raw=atob(s),bytes=new Uint8Array(raw.length);
  for(let i=0;i<raw.length;i++) bytes[i]=raw.charCodeAt(i);
  return bytes;
}
async function unpack(id) {
  const zipped=binary($(id).textContent);
  return new Response(new Blob([zipped]).stream().pipeThrough(new DecompressionStream('gzip')));
}
function defaults(key) {
  return Object.fromEntries(Object.entries(catalog[key].parameters).map(([k,v])=>[k,v.value]));
}
function checkedParams(key,p) {
  const fields=catalog[key].parameters,result={};
  if (!p || Object.keys(p).length!==Object.keys(fields).length) throw Error('Model parameter count mismatch');
  for (const [k,field] of Object.entries(fields)) {
    const val=p[k];
    if (!Number.isFinite(val)||val<field.min||val>field.max) throw Error(field.label+' is outside the design range');
    result[k]=val;
  }
  return result;
}
async function pack(key) {
  if (!byKey.has(key)) {
    const source=await (await unpack('pack-'+key)).json();
    byKey.set(key,{xml:source.xml,files:Object.fromEntries(Object.entries(source.files).map(([k,v])=>[k,binary(v)]))});
  }
  return byKey.get(key);
}
function makeExample(s) {
  const frames=[s.snapshot()], home=Array.from(s.data.ctrl);
  for (let f=1;f<=90;f++) {
    const a=(1-Math.cos(f*Math.PI/45))/2;
    s.target(home.map((x,i)=>x+([.44,-.14,.16,.18,-.19,.13,.12][i]??0)*a));
    s.step();frames.push(s.snapshot());
  }
  s.restore(frames[0]);
  return [{name:'Original',frames}];
}
function pause() {
  running=false;accumulator=0;$('play').textContent='Play';
}
function seek(i) {
  cursor=i;session.restore(current().frames[cursor]);update();
}
function updateBranches() {
  $('branch').replaceChildren(...branches.map((b,i)=>new Option(b.name,String(i))));
  $('branch').value=String(branchIndex);
}
function buildControls() {
  $('joints').replaceChildren();
  session.joints.forEach((j,i)=>{
    const box=document.createElement('div');box.className='joint';
    const row=document.createElement('div');row.className='row';
    const lab=document.createElement('label');lab.htmlFor='joint-'+i;
    const val=document.createElement('span');val.id='actual-'+i;
    const input=document.createElement('input');input.type='range';input.id=lab.htmlFor;
    input.min=j.low*degrees;input.max=j.high*degrees;input.step='.1';
    input.setAttribute('aria-label',j.name+' target angle');
    input.oninput=()=>{
      if (busy) return;
      if (cursor<current().frames.length-1) {
        const frames=current().frames.slice(0,cursor+1);
        branches.push({name:'Branch '+branches.length,frames});branchIndex=branches.length-1;
        updateBranches();
      }
      const target=Array.from(session.data.ctrl);target[i]=Number(input.value)/degrees;
      session.target(target);
      current().frames[cursor]=session.snapshot();
      update();message('Joint target updated. Press Play or Step to see the response.');
    };
    row.append(lab,val);box.append(row,input);$('joints').append(box);
  });
  $('params').replaceChildren();
  const fields=Object.entries(catalog[modelKey].parameters);
  for (const [name,f] of fields) {
    const label=document.createElement('label');label.className='param';label.textContent=f.label+' ('+f.unit+')';
    const input=document.createElement('input');input.type='number';input.id='param-'+name;
    Object.assign(input,{min:f.min,max:f.max,step:f.step,value:parameters[name]});label.append(input);$('params').append(label);
  }
  $('apply').hidden=!fields.length;$('xmlout').hidden=!fields.length;
  $('designnote').textContent=fields.length?'Changing a length rebuilds the link geometry and inertia. Payload mass is concentrated at the tool sphere.':'This is a reference model. Select the custom arm to change link lengths and payload.';
}
function syncVideo() {
  const video=$('reference').querySelector('video');
  if (videoURL && video.readyState>=1) {
    const t=Math.max(0,Math.min(Number.isFinite(video.duration)?video.duration:Infinity,session.data.time+(Number($('offset').value)||0)));
    if (!video.seeking && Math.abs(t-video.currentTime)>.017) video.currentTime=t;
  }
}
function update() {
  const d=session.data;
  session.joints.forEach((j,i)=>{
    const inp=$('joint-'+i);inp.value=d.ctrl[i]*degrees;
    inp.labels[0].textContent=j.name+'  ·  '+(d.ctrl[i]*degrees).toFixed(1)+'°';
    $('actual-'+i).textContent=(d.qpos[j.q]*degrees).toFixed(1)+'°';
  });
  $('time').textContent=d.time.toFixed(3)+' s';
  $('xyz').textContent=Array.from(d.site_xpos.slice(3*session.tcp,3*session.tcp+3),x=>(1000*x).toFixed(1)).join('  /  ');
  $('dt').textContent=(1000*session.dt).toFixed(1)+' ms';$('contacts').textContent=d.ncon;
  $('cursor').max=current().frames.length-1;$('cursor').value=cursor;
  $('mode').textContent=running?(cursor===current().frames.length-1?'Simulating':'Replay'):'Paused';
  $('mode').dataset.frame=String(cursor);$('mode').dataset.model=modelKey;
  syncVideo();
}

async function activate(key,values) {
  if (busy) return false;
  if (key===modelKey && JSON.stringify(values)===JSON.stringify(parameters)) {pause();update();return true;}
  busy=true;pause();$('model').disabled=true;message('Compiling arm model…');
  let next;
  try {
    const p=checkedParams(key,values),fresh=await pack(key);
    const xml=fresh.xml.replace(/\{(upper|fore|payload)\}/g,(_,k)=>String(p[k]));
    next=compileScene(mj,xml,fresh.files,catalog[key].tcp);
    const id=[mj.mj_versionString(),catalog[key].digest,JSON.stringify(p)].join('|');
    const saved=archives.get(id);
    const list=saved?.branches??makeExample(next);
    const index=saved?.branchIndex??0, frame=saved?.cursor??0;
    next.restore(list[index].frames[frame]);
    if (session) archives.set(signature,{branches,branchIndex,cursor});
    view.setModel(next);session?.dispose();session=next;next=null;
    signature=id;modelKey=key;parameters=p;branches=list;branchIndex=index;cursor=frame;
    $('model').value=key;$('modelKind').textContent=catalog[key].kind+'  /  '+session.joints.length+' DOF  /  MuJoCo '+mj.mj_versionString();
    buildControls();updateBranches();update();message('');return true;
  } finally {
    next?.dispose();busy=false;$('model').disabled=false;if(modelKey)$('model').value=modelKey;
  }
}

function advance() {
  if (cursor+1<current().frames.length) {seek(cursor+1);return;}
  if (current().frames.length>=maxFrames) {pause();message('Trace limit reached. Save it or branch from an earlier frame.');return;}
  session.step();current().frames.push(session.snapshot());cursor++;update();
}
function animate(now) {
  if (running && !busy) {
    accumulator+=Math.min((now-last)/1000,.12);
    const interval=session.dt*session.substeps;
    while (running && accumulator>=interval) {accumulator-=interval;advance();}
  }
  last=now;
  view.draw(session);requestAnimationFrame(animate);
}
function report(error) {message(String(error.message??error));}
function download(data,name,mime='application/json') {
  const url=URL.createObjectURL(new Blob([data],{type:mime}));
  const a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1500);
}
function tab(design) {
  $('controls').hidden=design;$('design').hidden=!design;
  $('jtab').setAttribute('aria-selected',String(!design));$('dtab').setAttribute('aria-selected',String(design));
}
$('help').onclick=()=>$('guide').showModal();$('dismiss').onclick=()=>$('guide').close();
$('jtab').onclick=()=>tab(false);$('dtab').onclick=()=>tab(true);
$('camera').onclick=()=>view?.homeView();
$('model').onchange=()=>activate($('model').value,defaults($('model').value)).catch(report);
$('apply').onclick=()=>{
  const fields=Object.keys(catalog[modelKey].parameters);
  const p=Object.fromEntries(fields.map(k=>[k,$('param-'+k).valueAsNumber]));
  if (JSON.stringify(p)===JSON.stringify(parameters)) {message('This design is already active.');return;}
  activate(modelKey,p).catch(report);
};
$('play').onclick=()=>{if(!session||busy)return;if(running)pause();else{running=true;last=performance.now();$('play').textContent='Pause';}update();};
$('one').onclick=()=>{if(session&&!busy){pause();advance();}};
$('cursor').oninput=()=>{if(session&&!busy){pause();seek(Number($('cursor').value));}};
$('reset').onclick=()=>{if(session&&!busy){pause();seek(0);}};
$('branch').onchange=()=>{if(session&&!busy){pause();branchIndex=Number($('branch').value);seek(0);}};
$('movie').onclick=async()=>{
  if (exporting) {cancelExport=true;return;}
  if (!session||busy) return;
  if (!globalThis.VideoEncoder) {message('WebCodecs is unavailable in this browser. You can still save the trace.');return;}
  pause();busy=true;exporting=true;cancelExport=false;
  $('movie').textContent='Cancel export';
  const previous=cursor,frames=current().frames,interval=session.dt*session.substeps;
  const controls=[...document.querySelectorAll('main button,main select,main input')].filter(e=>e!==$('movie')&&!e.disabled);
  for (const control of controls) control.disabled=true;
  const canvas=$('view'),off=document.createElement('canvas');
  off.width=Math.max(2,canvas.width&~1);off.height=Math.max(2,canvas.height&~1);
  const ctx=off.getContext('2d',{alpha:false});
  let encoder,encodingError;
  try {
    const settings={codec:'vp09.00.10.08',width:off.width,height:off.height,framerate:1/interval,bitrate:4000000};
    if (!(await VideoEncoder.isConfigSupported(settings)).supported) throw Error('This browser cannot encode VP9. You can still save the trace.');
    const mux=new Muxer({target:new ArrayBufferTarget(),video:{codec:'V_VP9',width:off.width,height:off.height,frameRate:1/interval}});
    encoder=new VideoEncoder({output:(chunk,meta)=>mux.addVideoChunk(chunk,meta),error:e=>{encodingError=e;}});
    encoder.configure(settings);
    for(let i=0;i<frames.length&&!cancelExport;i++){
      cursor=i;session.restore(frames[i]);view.draw(session);ctx.drawImage(canvas,0,0,off.width,off.height);
      const us=Math.round(i*interval*1e6);
      const frame=new VideoFrame(off,{timestamp:us,duration:Math.round((i+1)*interval*1e6)-us});
      try{encoder.encode(frame,{keyFrame:i%60===0});}finally{frame.close();}
      if (i%8===0 || encoder.encodeQueueSize>8) {
        if(encodingError)throw encodingError;
        await encoder.flush();update();$('mode').textContent='Exporting video';
        await new Promise(resolve=>setTimeout(resolve,0));
      }
    }
    if(encodingError)throw encodingError;
    if (!cancelExport) {
      await encoder.flush();mux.finalize();
      download(mux.target.buffer,modelKey+'-motion.webm','video/webm');message('Video exported using simulation timestamps.');
    } else message('Video export cancelled.');
  } catch(err) {report(err);}
  finally {
    if(encoder && encoder.state!=='closed')encoder.close();
    busy=false;exporting=false;$('movie').textContent='Export video';
    for(const control of controls)control.disabled=false;
    seek(previous);
  }
};
$('xmlout').onclick=async()=>{
  if (busy||modelKey!=='custom') return;
  const src=await pack(modelKey);
  download(src.xml.replace(/\{(upper|fore|payload)\}/g,(_,k)=>String(parameters[k])),'custom-arm.xml','application/xml');
};
$('save').onclick=()=>{
  if (!session||busy) return;
  const run={format:'string-world-arm/1',engine:mj.mj_versionString(),key:modelKey,digest:catalog[modelKey].digest,parameters,
    substeps:session.substeps,frame:cursor,frames:current().frames.map(f=>Array.from(f))};
  download(JSON.stringify(run),modelKey+'-trajectory.json');
};
$('load').onclick=()=>$('runfile').click();
$('runfile').onchange=async e=>{
  const file=e.target.files[0];e.target.value='';if(!file||busy)return;
  try {
    if (file.size>64*1024*1024) throw Error('Trace exceeds 64 MiB');
    const r=JSON.parse(await file.text()),model=catalog[r.key];
    if (r.format!=='string-world-arm/1'||!model||r.engine!==mj.mj_versionString()||model.digest!==r.digest)
      throw Error('Trace version, backend or model fingerprint mismatch');
    if (!Array.isArray(r.frames)||!r.frames.length||r.frames.length>maxFrames||!Number.isInteger(r.frame)||r.frame<0||r.frame>=r.frames.length)
      throw Error('Invalid trace frame range');
    const p=checkedParams(r.key,r.parameters),rowLength=r.frames[0]?.length;
    if (!Number.isInteger(rowLength)||r.frames.some(f=>!Array.isArray(f)||f.length!==rowLength||!f.every(Number.isFinite))) throw Error('The trace contains an invalid state');
    const shadow=await pack(r.key);
    const test=compileScene(mj,shadow.xml.replace(/\{(upper|fore|payload)\}/g,(_,k)=>String(p[k])),shadow.files,model.tcp);
    try {
      if (rowLength!==test.buffer.GetElementCount()||r.substeps!==test.substeps||
        r.frames.some((f,i)=>Math.abs(f[0]-i*test.dt*test.substeps)>1e-6)) throw Error('Trace dimensions or time base mismatch');
    } finally {test.dispose();}
    if (!await activate(r.key,p)) return;
    branches.push({name:'Imported '+branches.length,frames:r.frames.map(f=>Float64Array.from(f))});branchIndex=branches.length-1;
    updateBranches();seek(r.frame);message('Trace restored.');
  } catch(err){report(err);}
};
$('ref').onclick=()=>$('videofile').click();
$('videofile').onchange=e=>{
  const file=e.target.files[0];e.target.value='';if(!file)return;
  if(videoURL)URL.revokeObjectURL(videoURL);videoURL=URL.createObjectURL(file);
  const video=$('reference').querySelector('video');video.onloadedmetadata=syncVideo;video.onseeked=syncVideo;video.src=videoURL;$('reference').hidden=false;
};
$('offset').oninput=syncVideo;
$('closevideo').onclick=()=>{
  const video=$('reference').querySelector('video');video.removeAttribute('src');video.load();
  URL.revokeObjectURL(videoURL);videoURL=null;$('reference').hidden=true;
};

try {
  $('model').replaceChildren(...Object.entries(catalog).map(([k,v])=>new Option(v.label,k)));
  mj=await loadMujoco({wasmBinary:new Uint8Array(await (await unpack('physics-wasm')).arrayBuffer()),locateFile:n=>n});
  view=new RobotView($('view'));
  await activate('custom',defaults('custom'));
  requestAnimationFrame(animate);
} catch(error) {
  $('mode').textContent='Load failed';report(error);
}
