"""Build a local observation binding against the existing String World solver.
Only instrument the binding, without modifying any source in the checkout.
"""
from pathlib import Path
import json, os, hashlib, sys, subprocess, sysconfig
from shutil import copyfile

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def build(source, directory):
    source=source.resolve()
    directory=directory.resolve()
    assert directory!=source and not directory.is_relative_to(source)
    directory.mkdir(exist_ok=True,parents=True)
    code=(source/'bind.cpp').read_text()
    probe=Path(__file__).with_name('observe.inc')
    # Only the externally supplied values of two existing material parameters
    # can be set between calls. There is no modification of a solver equation.
    substitutions=[
        ('    vector<JawRow> jawLog;', '    vector<JawRow> jawLog;\n'+probe.read_text()),
        ('        jawLog.clear();', '        jawLog.clear();\n        pairLog.clear();'),
        ('            if(traceJaws)recordJaws(s-1);', '            if(traceJaws)recordJaws(s-1);\n            recordPairs(s-1);'),
        ('     .def("jaw_samples",&Sim::jawSamples)', '''     .def("pair_samples",&Sim::pairSamples)
     .def_property("strand_mu", [](const Sim& a){return a.rod.mu;},
           [](Sim& a,double value){require(std::isfinite(value)&&value>=0,"invalid friction");a.rod.mu=value;})
     .def("jaw_samples",&Sim::jawSamples)''')]
    for old,new in substitutions:
        assert code.count(old)==1,old
        code=code.replace(old,new)
    (directory/'bind.cpp').write_text(code)
    # Use the checked-in flags and original numerical headers, byte for byte.
    shared=['build.sh','world.hpp','discrete.hpp','coupled.inc','guides.inc','rigid.inc']
    for f in shared:
        copyfile(source/f,directory/f)
        assert sha(source/f)==sha(directory/f)
    compiler=os.environ.get('CXX','c++')
    env=dict(os.environ,PYTHON_EXE=sys.executable,FILAMENT_MOVING_SURFACES='1')
    subprocess.run(['bash',str(directory/'build.sh'),str(directory)],env=env,check=True)
    lib=directory/('filament_contact'+sysconfig.get_config_var('EXT_SUFFIX'))
    report=dict(original={f:sha(source/f)for f in ['bind.cpp',*shared,'string_spec.py']},
                observer=sha(probe),binding=sha(directory/'bind.cpp'),binary=sha(lib),
                compiler=subprocess.check_output([compiler,'--version'],text=True).splitlines()[0],
                python=sys.version.split()[0])
    (directory/'build.json').write_text(json.dumps(report,indent=2)+'\n')
    print('Built',lib.name,report['binary'])
if __name__=='__main__':build(Path(os.environ['SX']),Path(sys.argv[1]))
