// Rigid-arm simulation, independent of the renderer, task and robot model.
let nextDirectory = 0;

function loadModel(mj, xml, assets) {
  if (!Object.keys(assets).length) return mj.MjModel.from_xml_string(xml);
  const root = '/arm-model-' + (++nextDirectory), fs = mj.FS;
  const paths = [], dirs = new Set([root]);
  fs.mkdir(root);
  try {
    for (const [name, data] of Object.entries({...assets, 'scene.xml': xml})) {
      const parts = name.split('/');
      if (parts.some(s => !s || s==='.' || s==='..')) throw Error('Invalid asset path');
      let dir = root;
      for (const part of parts.slice(0,-1)) {
        dir += '/'+part;
        if (!dirs.has(dir)) {fs.mkdir(dir);dirs.add(dir);}
      }
      const file=root+'/'+name;
      fs.writeFile(file,data);paths.push(file);
    }
    return mj.MjModel.from_xml_path(root+'/scene.xml');
  } finally {
    for (const f of paths) fs.unlink(f);
    for (const dir of [...dirs].reverse()) fs.rmdir(dir);
  }
}

export function compileScene(mj, xml, files, tcpName) {
  const model = loadModel(mj, xml, files);
  try {
    return new ArmSession(mj, model, tcpName);
  } catch (e) {
    model.delete();
    throw e;
  }
}

export class ArmSession {
  constructor(mj, model, tcpName) {
    this.mj = mj;
    this.model = model;
    this.tcp = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE.value, tcpName);
    if (this.tcp < 0) throw Error('Missing tool site ' + tcpName);
    this.joints = [];
    for (let i = 0; i < model.nu; i++) {
      const j = model.actuator_trnid[2*i];
      if (model.actuator_trntype[i] !== 0 || model.jnt_type[j] !== 3)
        throw Error('Expected a position actuator on a directly driven hinge');
      const gear = model.actuator_gear[6*i];
      const kp = model.actuator_gainprm[10*i];
      if (gear !== 1 || kp <= 0 || Math.abs(kp+model.actuator_biasprm[10*i+1])>1e-6)
        throw Error('Expected an angular position target in radians');
      let low = -Math.PI, high = Math.PI;
      if (model.jnt_limited[j]) [low, high] = model.jnt_range.slice(2*j, 2*j+2);
      if (model.actuator_ctrllimited[i]) {
        low = Math.max(low, model.actuator_ctrlrange[2*i]);
        high = Math.min(high, model.actuator_ctrlrange[2*i+1]);
      }
      if (low >= high) throw Error('Joint and control ranges do not overlap');
      this.joints.push({name: mj.mj_id2name(model,mj.mjtObj.mjOBJ_JOINT.value,j),
        q: model.jnt_qposadr[j], dof: model.jnt_dofadr[j], low, high});
    }
    if (!this.joints.length) throw Error('The model has no position actuators');
    const opt = model.opt;
    this.dt = opt.timestep;
    opt.delete();
    this.substeps = Math.max(1, Math.round(1/(30*this.dt)));
    this.mask = mj.mjtState.mjSTATE_INTEGRATION.value;
    this.data = new mj.MjData(model);
    this.buffer = new mj.DoubleBuffer(mj.mj_stateSize(model, this.mask));
    const home=mj.mj_name2id(model,mj.mjtObj.mjOBJ_KEY.value,'home');
    if (home >= 0) mj.mj_resetDataKeyframe(model,this.data,home);
    mj.mj_forward(model, this.data);
  }

  target(values) {
    if (values.length !== this.joints.length || !values.every(Number.isFinite)) throw Error('Invalid joint target');
    this.data.ctrl.set(values.map((v,i) => Math.min(this.joints[i].high,Math.max(this.joints[i].low,v))));
  }

  step() {
    for (let i=0;i<this.substeps;i++) this.mj.mj_step(this.model,this.data);
    this.mj.mj_forward(this.model,this.data);
  }

  snapshot() {
    this.mj.mj_getState(this.model,this.data,this.buffer,this.mask);
    return this.buffer.GetView().slice();
  }

  restore(state) {
    if (state.length !== this.buffer.GetElementCount()) throw Error('State length differs from the current model');
    this.mj.mj_setState(this.model,this.data,state,this.mask);
    this.mj.mj_forward(this.model,this.data);
  }

  dispose() {
    this.buffer.delete();
    this.data.delete();
    this.model.delete();
  }
}
