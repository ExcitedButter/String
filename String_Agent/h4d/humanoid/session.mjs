// Thin driver for the existing String World Robotics session.
// The only inputs after reset are named, bounded joint position targets.
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import { createHash } from 'node:crypto';

if (os.endianness() !== 'LE') throw new Error('Expected little-endian numeric storage');
const file = name => path.join(process.env.H4D_RUN_DIR, name);
const spec = JSON.parse(fs.readFileSync(file('spec.json'), 'utf8'));
const info = JSON.parse(fs.readFileSync(file('model.json'), 'utf8'));
const runtime = spec.identity.runtime;
const { compileScene } = await import(pathToFileURL(runtime.session));
const { default: init } = await import(pathToFileURL(runtime.js));
const mj = await init({wasmBinary: fs.readFileSync(runtime.wasm)});
const sim = compileScene(mj, fs.readFileSync(file('scene.xml'), 'utf8'), {}, info.site);
try {
  const { model: m, data: d } = sim;
  const joints = sim.joints.map(j => j.name);
  const ticks = info.samples, stride = info.stride;
  if (JSON.stringify(joints) !== JSON.stringify(info.joints) ||
      m.nq !== info.nq || m.nv !== info.nv || m.nu !== info.axes ||
      m.nmocap || m.neq || m.nkey !== 1 || m.nplugin || d.time !== 0 ||
      sim.dt !== info.dt_physics_s || mj.mj_versionString() !== info.backend_version ||
      !Number.isSafeInteger(stride) || stride <= 0 || !Number.isSafeInteger(ticks) || ticks <= 0)
    throw new Error('WASM/native model contract mismatch');
  sim.substeps = stride;
  const raw = fs.readFileSync(file('targets.bin'));
  const u = new Float64Array(raw.buffer.slice(raw.byteOffset, raw.byteOffset + raw.length));
  if (u.length !== ticks * m.nu || !u.every(Number.isFinite)) throw new Error('Bad command array');
  const width = 1 + m.nq + m.nv + m.nu;
  const states = new Float64Array((ticks + 1)*width);
  const check = k => {
    if (Math.abs(d.time-k*stride*sim.dt) > 1e-8 ||
        d.xfrc_applied.some(x => x !== 0) || d.qfrc_applied.some(x => x !== 0))
      throw new Error('Unexpected external force or clock change');
  };
  const record = k => {
    check(k);
    let i = k*width;
    states[i++] = d.time;
    states.set(d.qpos, i);
    states.set(d.qvel, i+m.nq);
    states.set(d.actuator_force, i+m.nq+m.nv);
  };
  record(0);
  for (let k=0; k<ticks; k++) {
    const target = u.subarray(k*m.nu, (k+1)*m.nu);
    sim.target(target);
    check(k);
    if (d.qpos.some((x,i) => x !== states[k*width+1+i]) ||
        d.qvel.some((x,i) => x !== states[k*width+1+m.nq+i]) ||
        d.ctrl.some((x,i) => x !== target[i]))
      throw new Error('State or target changed outside integration');
    sim.step();
    if (d.ctrl.some((x,i) => x !== target[i])) throw new Error('Unexpected target change');
    record(k+1);
  }
  if (!states.every(Number.isFinite)) throw new Error('Non-finite motion');
  fs.writeFileSync(file('states.bin'), Buffer.from(states.buffer), {flag:'wx'});
  fs.writeFileSync(file('backend.json'), JSON.stringify({
    engine:'String World Robotics / ArmSession', version:mj.mj_versionString(), joints,
    ticks, stride, physics_steps:ticks*stride, dt_physics_s:sim.dt,
    target_sha256:createHash('sha256').update(raw).digest('hex'),
    external_forces:false, checked_boundaries:ticks+1
  }, null, 2), {flag:'wx'});
} finally {
  sim.dispose();
}
