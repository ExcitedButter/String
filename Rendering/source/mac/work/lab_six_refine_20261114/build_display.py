from pathlib import Path
import json,subprocess,hashlib,shutil,ast,time,cv2,numpy as np
from PIL import Image,ImageDraw,ImageFont
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';OLD=W/'outputs/human_sim_real_20261113';N=900;FPS=30;CASES=['rope','cloth','shuffle','bread','pipette','shoelace'];ROLES=['human','sim','real']
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def clips(selected=None):
    locks=json.loads((O/'motion-lock.json').read_text())['cases'];(O/'clips').mkdir(exist_ok=True)
    for row in locks:
        c=row['case']
        if selected and c not in selected:continue
        for r in ['real']:
            src=Path(row['previous_comparison_streams'][r]['file']);assert sha(src)==row['previous_comparison_streams'][r]['sha256'];shutil.copy2(src,O/'clips'/src.name)
        source=O/'native'/f'{c}-estimated-head-camera.mp4';record=json.loads(source.with_suffix('.json').read_text());assert sha(source)==record['sha256']and record['frames']==900
        H=np.array(row['new_sim_display_transform']);out=O/'clips'/f'{c}-sim.mp4';temp=out.with_suffix('.partial.mp4')
        if out.exists()and out.with_suffix('.json').exists():
            previous=json.loads(out.with_suffix('.json').read_text())
            if previous['source_sha256']==record['sha256']and np.array_equal(previous['matrix'],H)and previous['sha256']==sha(out):continue
        cap=cv2.VideoCapture(str(source));assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT))==900
        cmd=['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','960x540','-r','30','-i','-','-an','-c:v','libx264','-threads','2','-preset','fast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(temp)];proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
        try:
            for i in range(900):
                ok,im=cap.read();assert ok,(c,i);im=cv2.warpPerspective(im,H,(960,540),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=(10,10,10));proc.stdin.write(im.tobytes())
            proc.stdin.close();assert proc.wait()==0
        except BaseException:proc.kill();raise
        finally:cap.release()
        temp.replace(out);(out.with_suffix('.json')).write_text(json.dumps(dict(source=str(source),source_sha256=sha(source),sha256=sha(out),frames=900,fps=30,matrix=H.tolist(),same_display_transform_as_real=True,independent_sim_homography=False,calibration='estimated'),indent=2))
def assemble(selected=None):
    # Reuse the accepted composition exactly without importing its source/timing
    # preparation side effects. Only Sim video inputs and its estimate label change.
    tree=ast.parse((W/'work/human_sim_real_20261113/build.py').read_text());nodes=[]
    for node in tree.body:
        if isinstance(node,ast.FunctionDef)and node.name in ['font','centered','assemble']:
            if node.name=='assemble':
                first_loop=next(x for x in node.body if isinstance(x,ast.For));assert isinstance(first_loop.iter,ast.IfExp)and isinstance(first_loop.iter.orelse,ast.Name)and first_loop.iter.orelse.id=='CASES'
                first_loop.iter.orelse=ast.Name(id='STANDALONE_CASES',ctx=ast.Load())
            nodes.append(node)
        elif isinstance(node,ast.Assign)and any(isinstance(t,ast.Name)and t.id in ['TITLES','FONT','BOLD']for t in node.targets):nodes.append(node)
    env=dict(globals());env.update(STANDALONE_CASES=selected or CASES,LABELS={'human':'HUMAN DEMONSTRATION','sim':'SIMULATION · ESTIMATED HEAD CAMERA','real':'REAL ROBOT'})
    exec(compile(ast.fix_missing_locations(ast.Module(body=nodes,type_ignores=[])),'<accepted composition>','exec'),env);env['assemble']()
if __name__=='__main__':
    import sys
    if sys.argv[1]=='clips':clips(sys.argv[2:])
    elif sys.argv[1]=='assemble':assemble(sys.argv[2:])
