// String World Robotics design session. Only delayed object poses cross the live interface.
// The canonical short-task executor later replays its issued targets from the same home.
import fs from 'node:fs';
import os from 'node:os';
import { createHash } from 'node:crypto';
import { pathToFileURL } from 'node:url';
import { createInterface } from 'node:readline';

if (os.endianness() !== 'LE') throw new Error('Expected little-endian host');
const digest = bytes => createHash('sha256').update(bytes).digest('hex');
const spec = JSON.parse(fs.readFileSync('design.json','utf8'));
const { runtime, model: info, plan, sensor, windows } = spec;
const { compileScene } = await import(pathToFileURL(runtime.session));
const { default: load } = await import(pathToFileURL(runtime.js));
const mj = await load({wasmBinary: fs.readFileSync(runtime.wasm)});
const sim = compileScene(mj,fs.readFileSync(spec.scene,'utf8'),{},info.site);

function indices(row, ticks, axes) {
  const {frames, at, end, channels, request} = row;
  if (![request,at,end,...frames,...channels].every(Number.isSafeInteger) ||
      !(frames.length && frames[0]>=0 && frames.at(-1)<=request && request<at && at<end && end<=ticks) ||
      frames.some((f,i)=>i>0 && f<=frames[i-1]) || !channels.length ||
      channels.some(c=>c<0 || c>=axes) || new Set(channels).size!==channels.length)
    throw new Error('Invalid input times or channel indices');
}

const input = createInterface({input: process.stdin,terminal:false});
const replies = input[Symbol.asyncIterator]();
try {
  const {model:m, data:d}=sim;
  const id=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT.value,sensor);
  const addr=m.jnt_qposadr[id], names=sim.joints.map(j=>j.name);
  if (id<0 || m.jnt_type[id]!==mj.mjtJoint.mjJNT_FREE.value || addr!==spec.sensor_offset ||
      sensor===info.root_joint || m.nmocap || m.neq || m.nkey!==1 || m.nplugin ||
      sim.dt!==info.dt_physics_s || m.nq!==info.nq || m.nv!==info.nv || m.nu!==info.axes ||
      mj.mj_versionString()!==info.backend_version || JSON.stringify(names)!==JSON.stringify(info.joints))
    throw new Error('Unexpected sensor or rig');
  const n=info.samples;
  const raw=fs.readFileSync('plan.bin');
  if(digest(raw)!==plan)throw new Error('Reference changed');
  const u=new Float64Array(raw.buffer.slice(raw.byteOffset,raw.byteOffset+raw.byteLength));
  if(u.length!==n*m.nu || !u.every(Number.isFinite))throw new Error('Invalid reference');
  sim.substeps=info.stride;
  const requests=new Map();
  for(const window of windows) {
    indices(window,n,m.nu);
    if(requests.has(window.request))throw new Error('Duplicate request time');
    requests.set(window.request,window);
  }
  const width=1+m.nq+m.nv+m.nu;
  const states=new Float64Array((n+1)*width);
  const times=[];
  const record=k=>{
    if(Math.abs(d.time-k*sim.substeps*sim.dt)>1e-8 ||
       d.xfrc_applied.some(x=>x!==0) || d.qfrc_applied.some(x=>x!==0))
      throw new Error('External force or clock mismatch');
    let i=k*width;
    states[i++]=d.time;
    states.set(d.qpos,i); states.set(d.qvel,i+m.nq); states.set(d.actuator_force,i+m.nq+m.nv);
  };
  record(0);
  for(let k=0;k<n;k++){
    const row=requests.get(k);
    if(row){
      const start=performance.now();
      const pose=row.frames.map(j=>{
        const first=j*width+1+addr;
        return Array.from(states.subarray(first,first+7));
      });
      process.stdout.write(JSON.stringify({at:row.at,pose})+'\n');
      const reply=await replies.next();
      if(reply.done)throw new Error('Controller stopped');
      const result=JSON.parse(reply.value);
      if(Object.keys(result).sort().join(',')!=='at,targets' || result.at!==row.at ||
          !Array.isArray(result.targets) || result.targets.length!==row.end-row.at)
        throw new Error('Controller changed a time window');
      result.targets.forEach((values,i)=>{
        if(!Array.isArray(values) || values.length!==row.channels.length)
          throw new Error('Controller changed the action dimensions');
        values.forEach((value,j)=>{
          const c=row.channels[j], [lo,hi]=info.control_range_rad[c];
          if(!Number.isFinite(value)||value<lo||value>hi)throw new Error('Out-of-range action');
          u[(row.at+i)*m.nu+c]=value;
        });
      });
      times.push({request:k,at:row.at,last_sample:row.frames.at(-1),wall_ms:performance.now()-start});
    }
    const goal=u.subarray(k*m.nu,(k+1)*m.nu);
    sim.target(goal);
    if(d.qpos.some((x,i)=>x!==states[k*width+1+i]) ||
       d.qvel.some((x,i)=>x!==states[k*width+1+m.nq+i]) ||
       d.ctrl.some((x,i)=>x!==goal[i]))
      throw new Error('Unexpected state or target change');
    sim.step();
    if(d.ctrl.some((x,i)=>x!==goal[i]))throw new Error('Driver changed a target');
    record(k+1);
  }
  if(!states.every(Number.isFinite) || times.length!==windows.length)throw new Error('Incomplete session');
  const actions=Buffer.from(u.buffer);
  fs.writeFileSync('issued.bin',actions,{flag:'wx'});
  fs.writeFileSync('capture.json',JSON.stringify({
    pose_source:'simulated free joint, xyz and wxyz',ticks:n,steps:n*info.stride,times,
    target_sha256:digest(actions),state_sha256:digest(Buffer.from(states.buffer)),external_forces:false
  },null,2),{flag:'wx'});
} finally{
  input.close();
  sim.dispose();
}
