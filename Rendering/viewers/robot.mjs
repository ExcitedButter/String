import * as T from 'three';

function geometry(model, id) {
  const [a,b,c] = model.geom_size.slice(3*id,3*id+3);
  switch (model.geom_type[id]) {
    case 2: return new T.SphereGeometry(a,32,20);
    case 3: return new T.CapsuleGeometry(a,2*b,12,28).rotateX(Math.PI/2);
    case 4: return new T.SphereGeometry(1,28,20).scale(a,b,c);
    case 5: return new T.CylinderGeometry(a,a,2*b,40).rotateX(Math.PI/2);
    case 6: return new T.BoxGeometry(2*a,2*b,2*c);
    case 7: {
      const mesh=model.geom_dataid[id], v=model.mesh_vertadr[mesh], f=model.mesh_faceadr[mesh];
      const g=new T.BufferGeometry();
      g.setAttribute('position',new T.BufferAttribute(model.mesh_vert.slice(3*v,3*(v+model.mesh_vertnum[mesh])),3));
      g.setIndex(new T.BufferAttribute(new Uint32Array(model.mesh_face.slice(3*f,3*(f+model.mesh_facenum[mesh]))),1));
      g.computeVertexNormals();
      return g;
    }
    default: return null;
  }
}

export class RobotView {
  constructor(canvas) {
    this.canvas=canvas;
    this.renderer=new T.WebGLRenderer({canvas,antialias:true,preserveDrawingBuffer:true});
    this.renderer.setPixelRatio(Math.min(devicePixelRatio,2));
    this.renderer.shadowMap.enabled=true;
    this.renderer.shadowMap.type=T.PCFSoftShadowMap;
    this.scene=new T.Scene();
    this.scene.background=new T.Color('#e8ece8');
    this.scene.fog=new T.FogExp2('#e8ece8',.32);
    this.camera=new T.PerspectiveCamera(34,1,.02,14);
    this.camera.up.set(0,0,1);
    this.aim=new T.Vector3(.12,0,.32);
    this.homeView();
    this.scene.add(new T.HemisphereLight(0xffffff,0xb7c5b9,2.0));
    const key=new T.DirectionalLight(0xfff4db,2.3);
    key.position.set(1.1,-1.5,2.8);key.castShadow=true;
    key.shadow.mapSize.set(1024,1024);
    Object.assign(key.shadow.camera,{left:-1.2,right:1.2,top:1.2,bottom:-1.2,near:.1,far:6});
    key.shadow.normalBias=.002;
    this.scene.add(key);
    const floor=new T.Mesh(new T.PlaneGeometry(12,12),new T.MeshStandardMaterial({color:0xdfe5df,roughness:1}));
    floor.receiveShadow=true; floor.position.z=-.003;this.scene.add(floor);
    const grid=new T.GridHelper(8,80,0xa5b5ac,0xc2cfc6);
    grid.rotation.x=Math.PI/2;grid.position.z=-.002;this.scene.add(grid);
    this.tcp=new T.Mesh(new T.SphereGeometry(.009,20,12),new T.MeshBasicMaterial({color:0xeb592a}));
    this.scene.add(this.tcp);
    this.axes=new T.AxesHelper(.06);
    this.scene.add(this.axes);
    this.objects=[];
    const onMove=e=>{
      if (!canvas.hasPointerCapture(e.pointerId)) return;
      this.azimuth-=e.movementX*.009;
      this.polar=T.MathUtils.clamp(this.polar+e.movementY*.007,.15,1.53);
    };
    canvas.addEventListener('pointerdown',e=>canvas.setPointerCapture(e.pointerId));
    canvas.addEventListener('pointermove',onMove);
    canvas.addEventListener('pointerup',e=>{if(canvas.hasPointerCapture(e.pointerId))canvas.releasePointerCapture(e.pointerId);});
    canvas.addEventListener('wheel',e=>{e.preventDefault();this.radius=T.MathUtils.clamp(this.radius*Math.exp(e.deltaY*.001),.7,3.6);},{passive:false});
    this.resize=new ResizeObserver(()=>{
      const w=canvas.clientWidth,h=canvas.clientHeight;
      this.renderer.setSize(w,h,false);this.camera.aspect=w/Math.max(1,h);this.camera.updateProjectionMatrix();
    });
    this.resize.observe(canvas);
  }

  homeView() { this.azimuth=-1.10;this.polar=1.20;this.radius=1.7; }

  setModel(session) {
    for (const [,mesh] of this.objects) {
      this.scene.remove(mesh);mesh.geometry.dispose();mesh.material.dispose();
    }
    this.objects=[];
    const m=session.model;
    for (let i=0;i<m.ngeom;i++) {
      if (m.geom_group[i]===3 || m.geom_type[i]===0) continue;
      const g=geometry(m,i);
      if (!g) continue;
      const mat=m.geom_matid[i];
      const rgba=mat<0?m.geom_rgba.slice(4*i,4*i+4):m.mat_rgba.slice(4*mat,4*mat+4);
      const mesh=new T.Mesh(g,new T.MeshStandardMaterial({
        color:new T.Color().setRGB(...rgba.slice(0,3),T.SRGBColorSpace),roughness:.48,metalness:.22}));
      mesh.castShadow=true;mesh.receiveShadow=true;
      this.scene.add(mesh);this.objects.push([i,mesh]);
    }
    const pos=session.data.site_xpos.slice(3*session.tcp,3*session.tcp+3);
    this.aim.set(pos[0]*.35,pos[1]*.35,Math.max(.22,pos[2]*.64));
    this.radius=Math.max(1.23,Math.hypot(...pos)*2.35);
  }

  draw(session) {
    if (!session) return;
    const d=session.data;
    const setPose=(obj,positions,matrices,id)=>{
      const p=id*3,r=id*9;
      obj.position.fromArray(positions,p);
      obj.quaternion.setFromRotationMatrix(this.matrix.set(
        matrices[r],matrices[r+1],matrices[r+2],0,
        matrices[r+3],matrices[r+4],matrices[r+5],0,
        matrices[r+6],matrices[r+7],matrices[r+8],0,0,0,0,1));
    };
    this.matrix??=new T.Matrix4();
    const xyz=d.geom_xpos,rot=d.geom_xmat;
    for (const [i,obj] of this.objects) setPose(obj,xyz,rot,i);
    setPose(this.axes,d.site_xpos,d.site_xmat,session.tcp);
    this.tcp.position.copy(this.axes.position);
    this.camera.position.set(this.radius*Math.sin(this.polar)*Math.cos(this.azimuth),
      this.radius*Math.sin(this.polar)*Math.sin(this.azimuth),this.radius*Math.cos(this.polar)).add(this.aim);
    this.camera.lookAt(this.aim);
    this.renderer.render(this.scene,this.camera);
  }
}
