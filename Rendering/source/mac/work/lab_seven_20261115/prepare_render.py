from pathlib import Path
import json,time,subprocess,shlex,base64,numpy as np,hashlib
W=Path(__file__).resolve().parent;O=W.parents[1]/'outputs/lab_seven_20261115';R='/data/hymanzzs/codex/lab_seven_20261115'
map_b=np.load(O.parents[0]/'lab_real_headcam_fix_20261113/mappings/bread.npz')['native_render_state'].tolist();map_s=np.load(O.parents[0]/'lab_real_headcam_fix_20261113/mappings/shoelace.npz')['native_render_state'].tolist();assert len(map_b)==len(map_s)==900
maps={'bread':map_b,'shoelace':map_s,'box':np.rint(np.linspace(0,1631,900)).astype(int).tolist()};(O/'display-maps.json').write_text(json.dumps(maps))
s=(W/'bread_source/sources/render.py').read_text();old="""  # Preserve the source's two plate colours while using ceramic reflectance.
  key='plate_left' if '_left_' in name else 'plate_right'
  if key not in shared:shared[key]=material(key,g['rgba'],0,.28)
  mat=shared[key]""";assert old in s
s=s.replace(old,"""  key='Matched beige paper plates'
  if key not in shared:
   shared[key]=material(key,(.58,.52,.41),0,.74)
   shared[key].node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.12
  mat=shared[key]""").replace("s.cycles.device='GPU'","s.cycles.device='GPU';s.cycles.denoising_use_gpu=True")
s=s.replace("frames=list(range(2691)) if a.frames=='all' else list(map(int,a.frames.split(',')))","frames=list(range(900)) if a.frames=='all' else list(map(int,a.frames.split(',')));display_map=json.loads((r/'display-map.json').read_text())")
s=s.replace("(source/f'preview-particles-{i}.npy').exists() for i in frames","(source/f'preview-particles-{display_map[i]}.npy').exists() for i in frames")
s=s.replace("for fi in frames:\n dst=out/f'frame-{fi:04d}.png';receipt=out/f'frame-{fi:04d}.json'","for output_fi in frames:\n fi=int(display_map[output_fi])\n dst=out/f'frame-{output_fi:04d}.png';receipt=out/f'frame-{output_fi:04d}.json'")
s=s.replace("s.render.filepath=str(dst.with_suffix('.render.png'));__import__('matched_camera').render(s,cam,fi,bpy.ops.render.render);dst.with_suffix('.render.png').replace(dst)","s.render.filepath=str(dst);__import__('matched_camera').render(s,cam,output_fi if os.environ.get('PRETTY_MODE') else fi,bpy.ops.render.render)")
s=s.replace("rec['byte_identical_surface_reused']=surface_reused;receipt.write_text", "rec['byte_identical_surface_reused']=surface_reused;rec['output_frame']=output_fi;rec['plate_material']={'name':'Matched beige paper plates','base_color_linear':[.58,.52,.41],'roughness':.74,'specular':.12,'shared_by_both_plates':True};receipt.write_text")
(W/'render_bread.py').write_text(s)
code='''from pathlib import Path
import shutil,json,base64
r=Path(ROOT);r.mkdir(exist_ok=True);old=Path('/data/hymanzzs/codex/lab_six_refine_20261114')
for case in ['bread','shoelace']:
 for look in ['lab','pretty']:
  d=r/(case+'_'+look);d.mkdir(exist_ok=False);(d/'sources').mkdir()
  for p in(old/case/'sources').glob('*.py'):shutil.copy2(p,d/'sources'/p.name)
  for n in ['camera.json','layout.json','setup-offset.json','camera-contract.json','final-lighting.json','source-provenance.json','arms.json','camera-design.json']:
   if(old/case/n).exists():shutil.copy2(old/case/n,d/n)
  for n in ['scene','surface-cache','arms-prefix.npz']:
   if(old/case/n).exists():(d/n).symlink_to((old/case/n).resolve())
  for n in ['preview','frames','logs']:(d/n).mkdir()
  (d/'display-map.json').write_text(json.dumps(MAPS[case]));(d/'accepted-surface-recipes.json').write_text('[]')
  if case=='bread':(d/'sources/render.py').write_bytes(base64.b64decode(RENDER))
  else:
   s=(d/'sources/render.py').read_text().replace(str(old/case),str(d))
   s=s.replace("gold=mat('Golden textile strand',(.68,.34,.012),0,.72)","gold=mat('Purple textile strand A',(.26,.025,.34),0,.72)")
   s=s.replace("for fi in frames:\\n    dst=out/f'frame-{fi:04d}.png';recpath=dst.with_suffix('.json')","display_map=json.loads((R/'display-map.json').read_text())\\nfor output_fi in frames:\\n    fi=int(display_map[output_fi])\\n    dst=out/f'frame-{output_fi:04d}.png';recpath=dst.with_suffix('.json')")
   s=s.replace("if args.frames=='all'","if args.frames=='all'")
   s=s.replace("frames=list(range(meta['unique_frames']))","frames=list(range(900))")
   s=s.replace("__import__('matched_camera').render(s,cam,fi,bpy.ops.render.render)","__import__('matched_camera').render(s,cam,output_fi if os.environ.get('PRETTY_MODE') else fi,bpy.ops.render.render)")
   s=s.replace("recpath.write_text(json.dumps(rec))","rec['output_frame']=output_fi;rec['lace_color']='uniform purple';recpath.write_text(json.dumps(rec))")
   (d/'sources/render.py').write_text(s)
box=r/'box_pretty';box.mkdir(exist_ok=False);(box/'sources').mkdir();prior=Path('/data/hymanzzs/codex/box_reference_correction_20261115')
for n in ['scene.npz','scene.json','source-receipts.json']:(box/n).symlink_to(prior/n)
for n in ['camera.json','common-environment.json']:shutil.copy2(prior/n,box/n)
s=(prior/'render.py').read_text().replace(str(prior),str(box));s=s.replace("poses=z['poses']","poses=z['poses'];display_map=json.loads((R/'display-map.json').read_text())")
s=s.replace("for fi in (range(info['frames'])if a.frames=='all'else list(map(int,a.frames.split(',')))):","for output_fi in (range(900)if a.frames=='all'else list(map(int,a.frames.split(',')))):\\n    fi=int(display_map[output_fi])")
s=s.replace("path=O/f'frame-{fi:04d}.png'","path=O/f'frame-{output_fi:04d}.png'")
s=s.replace("__import__('matched_camera').render(s,cam,fi,bpy.ops.render.render)","__import__('matched_camera').render(s,cam,output_fi,bpy.ops.render.render)")
s=s.replace("dict(frame=fi,","dict(output_frame=output_fi,frame=fi,")
(box/'sources/render.py').write_text(s);(box/'display-map.json').write_text(json.dumps(MAPS['box']))
for n in ['preview','frames','logs']:(box/n).mkdir()
shutil.copy2(old/'common-environment.json',r/'common-environment.json');print('Five isolated scene copies ready; all source geometry and states linked read-only')
'''.replace('ROOT',repr(R)).replace('RENDER',repr(base64.b64encode(s.encode()).decode())).replace('MAPS',repr(maps))
p=subprocess.run(['ssh','-o','BatchMode=yes','maui','python3 -c '+shlex.quote(code)],capture_output=True,check=True);print(p.stdout.decode())
(O/'plan.json').write_text(json.dumps(dict(phase='preparing_previews',updated=time.time(),tasks=['seven-case30s','bread matching paper plates','box Pretty30s','bread Pretty30s','all current Lab/Pretty shoelace strands purple'],remote_root=R,source_actions_modified=False,source_physics_steps=0,box_reference_sha256='383f2c810dddd4144ca600e552a54fdd8c766d011cbc82f5b34823c76f8cc449'),indent=2));(W/'continue.json').write_bytes((O/'plan.json').read_bytes())
