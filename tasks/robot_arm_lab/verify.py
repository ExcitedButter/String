"""Numerical regressions for a design model, state branching, robot import and measured-TCP evaluation."""
import argparse
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter_ns

import mujoco as mj
import numpy as np

from models import ROOT, LOCK, model_inputs
sys.path.insert(0,str(ROOT))
from String_World.solvers.mujoco.check_tcp import evaluate
from String_World.solvers.mujoco.import_urdf import convert


def model(key, assets, **values):
    xml, files=model_inputs(key,assets)
    if key=="custom":
        xml=xml.format(**dict({"upper":.27,"fore":.22,"payload":.25},**values))
    if not files:
        return mj.MjModel.from_xml_string(xml)
    with TemporaryDirectory() as temp:
        path=Path(temp)/"scene.xml";path.write_text(xml)
        (path.parent/"assets").symlink_to((assets/LOCK["models"][key]["directory"]/"assets").resolve(),target_is_directory=True)
        return mj.MjModel.from_xml_path(str(path))


def integration(mod,d):
    mask=mj.mjtState.mjSTATE_INTEGRATION
    out=np.zeros(mj.mj_stateSize(mod,mask))
    mj.mj_getState(mod,d,out,mask)
    return out


def advance(mod,d):
    mj.mj_step(mod,d,nstep=round(1/(30*mod.opt.timestep)))
    mj.mj_forward(mod,d)


def benchmark(mod, controls, end, repeats=10):
    """Time only the same native advance used by the branch test, after warmup."""
    steps = round(1 / (30 * mod.opt.timestep))
    period = steps * mod.opt.timestep
    samples = []
    for _ in range(repeats):
        d = mj.MjData(mod)
        mj.mj_resetDataKeyframe(mod, d, mod.key("home").id)
        mj.mj_forward(mod, d)
        for control in controls:
            d.ctrl[:] = control
            start = perf_counter_ns()
            advance(mod, d)
            samples.append((perf_counter_ns() - start) * 1e-6)
        if np.any(d.warning.number) or not np.allclose(d.qpos, end, rtol=0, atol=1e-9):
            raise ValueError("Repeated native trajectory diverged or raised a solver warning")
    ms = np.asarray(samples)
    return dict(repeats=repeats, intervals=len(samples), native_steps=len(samples) * steps,
                simulation_dt_s=mod.opt.timestep, interval_simulated_s=period,
                simulated_s=len(samples) * period, elapsed_s=float(ms.sum()) * .001,
                mean_interval_ms=float(ms.mean()), p99_interval_ms=float(np.percentile(ms, 99)),
                max_interval_ms=float(ms.max()), over_simulated_interval=int((ms > period * 1000).sum()),
                rtf=float(period * 1000 / ms.mean()))


def trajectory(mod, browser=None):
    d=mj.MjData(mod)
    mj.mj_resetDataKeyframe(mod,d,mod.key("home").id);mj.mj_forward(mod,d)
    home=d.ctrl.copy()
    frames=[integration(mod,d)]
    controls = []
    for frame in range(1,91):
        a=(1-np.cos(frame*np.pi/45))/2
        goals=home+np.array([.44,-.14,.16,.18,-.19,.13,.12][:mod.nu])*a
        for i,(j, _) in enumerate(mod.actuator_trnid):
            lo,hi=mod.jnt_range[j]
            if mod.actuator_ctrllimited[i]:
                lo=max(lo,mod.actuator_ctrlrange[i,0]);hi=min(hi,mod.actuator_ctrlrange[i,1])
            goals[i]=np.clip(goals[i],lo,hi)
        controls.append(goals.copy())
        d.ctrl[:]=goals;advance(mod,d);frames.append(integration(mod,d))
    end=d.qpos.copy()
    mask=mj.mjtState.mjSTATE_INTEGRATION
    mj.mj_setState(mod,d,frames[30],mask);mj.mj_forward(mod,d)
    for frame in frames[31:]:
        ref=mj.MjData(mod);mj.mj_setState(mod,ref,frame,mask)
        d.ctrl[:]=ref.ctrl;advance(mod,d)
    original_difference=float(np.max(abs(end-d.qpos)))
    assert original_difference<1e-9
    mj.mj_setState(mod,d,frames[30],mask);mj.mj_forward(mod,d);d.ctrl[0]+=.3
    for _ in range(60):advance(mod,d)
    changed=float(abs(d.qpos[0]-end[0]))
    assert changed>.08 and np.isfinite(frames).all() and not np.any(d.warning.number)
    report={"dof":mod.nv,"steps_per_frame":round(1/(30*mod.opt.timestep)),"restore_max_q_error_rad":original_difference,
            "branch_joint1_difference_rad":changed, "native_timing":benchmark(mod, controls, end)}
    if browser:
        run=json.loads(browser.read_bytes());assert run['engine']==mj.__version__ and len(run["frames"])==len(frames)
        qmax=vmax=0.
        for a,b in zip(frames,run["frames"]):
            d1=mj.MjData(mod);d2=mj.MjData(mod)
            mj.mj_setState(mod,d1,a,mask);mj.mj_setState(mod,d2,np.asarray(b),mask)
            qmax=max(qmax,float(max(abs(d1.qpos-d2.qpos))))
            vmax=max(vmax,float(max(abs(d1.qvel-d2.qvel))))
        assert qmax<1e-7 and vmax<1e-5,(qmax,vmax)
        report.update(native_browser_max_q_rad=qmax,native_browser_max_dq_rad_s=vmax)
    return report


def import_check(work):
    urdf=work/"fixture.urdf"
    urdf.write_text('''<robot name="fixture"><link name="base"/>
    <joint name="axis" type="revolute"><parent link="base"/><child link="arm"/><origin xyz="0 0 .1"/>
    <axis xyz="0 0 1"/><limit lower="-1.2" upper="1.2" effort="6" velocity="2"/></joint>
    <link name="arm"><inertial><origin xyz=".1 0 0"/><mass value="1"/>
    <inertia ixx=".006" ixy="0" ixz="0" iyy=".009" iyz="0" izz=".009"/></inertial>
    <collision><origin xyz=".1 0 0"/><geometry><box size=".2 .04 .04"/></geometry></collision>
    </link></robot>''')
    spec={"label":"Test turntable","flange":"arm","tcp_xyz_m":[.2,0,0],"tcp_wxyz":[1,0,0,0],
          "drives":{"axis":{"home_rad":0,"kp_Nm_per_rad":10,"kd_Nms_per_rad":1}}}
    convert(urdf,spec,{},work/"bundle")
    scene=work/"bundle/scene.xml"
    rows=[{"time_s":t,"axis_rad":t,"tcp_x_m":.2*np.cos(t)+.001,"tcp_y_m":.2*np.sin(t),"tcp_z_m":.1}
          for t in (0.,.2,.6,1.)]
    metrics=evaluate(scene,"lab_tool_point",rows)
    assert abs(metrics["rms_mm"]-1)<1e-8,metrics
    urdf.write_text(urdf.read_text().replace('ixx=".006"','ixx="0"'))
    try:convert(urdf,spec,{},work/"invalid")
    except ValueError as e:assert "inertia" in str(e)
    else:raise AssertionError("zero inertia accepted")
    assert not (work/"invalid").exists()
    return metrics


def main(assets,output,browser_dir):
    runs={key:trajectory(model(key,assets),browser_dir/(key+'.json') if browser_dir else None)
          for key in ("custom","panda","lite6")}
    def horizontal(**params):
        m=model("custom",assets,**params);d=mj.MjData(m);mj.mj_forward(m,d)
        return d.site_xpos[m.site("attachment_site").id],d.qfrc_bias.copy()
    nominal,bias=horizontal()
    assert np.max(abs(nominal-[.27+.22+.065+.042+.071,0,.175]))<1e-10
    longer,_=horizontal(upper=.32);_,heavy=horizontal(payload=.75)
    extension=longer[0]-nominal[0]
    torque=abs(heavy[1]-bias[1]);expected=.5*9.81*(.27+.22+.065+.042+.048)
    assert abs(extension-.05)<1e-10 and abs(torque-expected)<1e-10
    with TemporaryDirectory() as tmp:calibration=import_check(Path(tmp))
    result={"engine":mj.__version__,"runs":runs,"extended_TCP_m":extension,
            "extra_shoulder_gravity_Nm":torque,"analytic_Nm":expected,"synthetic_tcp_check":calibration}
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(output.read_text())


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--assets",required=True,type=Path);p.add_argument("--output",required=True,type=Path)
    p.add_argument("--browser-traces",type=Path);args=p.parse_args();main(args.assets,args.output,args.browser_traces)
