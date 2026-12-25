/* Local WebGL 2 playback for indexed meshes and sampled centrelines.
 * Coordinates, camera distance and clipping planes must use the same units.
 * No frame interpolation or simulation is performed here. */
"use strict";
class MeshView {
  static sub = (a,b) => [a[0]-b[0],a[1]-b[1],a[2]-b[2]];
  static cross = (a,b) => [
    a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]
  ];
  static unit(v) {
    const length = Math.hypot(...v);
    return length > 1e-10 ? v.map(x => x / length) : [0,0,0];
  }
  constructor(canvas) {
    const gl = this.gl = canvas.getContext("webgl2", {antialias:true, alpha:false});
    if (!gl) throw Error("This preview needs WebGL 2");
    const program = gl.createProgram();
    function shader(type, source) {
      const s = gl.createShader(type);
      gl.shaderSource(s, source);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s,gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(s));
      gl.attachShader(program,s);
      gl.deleteShader(s);
    }
    shader(gl.VERTEX_SHADER, `#version 300 es
      layout(location=0) in vec3 vertex;
      layout(location=1) in vec3 normal;
      uniform vec3 eye, origin, right, up, forward;
      uniform vec4 lens;
      uniform mat3 rotation;
      out vec3 n, gaze;
      void main() {
        vec3 delta = vertex * rotation + origin - eye;
        gaze = -delta;
        n = normal * rotation;
        float z = dot(forward,delta);
        gl_Position = vec4(dot(right,delta)*lens.x, dot(up,delta)*lens.y,
                           z*lens.z+lens.w, z);
      }`);
    shader(gl.FRAGMENT_SHADER, `#version 300 es
      precision highp float;
      in vec3 n, gaze;
      uniform vec3 albedo;
      uniform vec2 surface;
      out vec4 pixel;
      void main() {
        vec3 N = normalize(n), V = normalize(gaze);
        if (dot(N,V)<0.) N = -N;
        vec3 L = normalize(vec3(-.43,-.63,.86));
        float metal = surface.x, rough = clamp(surface.y,.12,.96);
        vec3 ambient = mix(vec3(.26,.31,.35),vec3(.61,.70,.76),.5+.5*N.z);
        float diffuse = max(dot(N,L),0.);
        float shine = pow(max(dot(normalize(L+V),N),0.),mix(158.,4.,rough*rough));
        float edge = pow(1.-clamp(dot(N,V),0.,1.),3.);
        vec3 reflected = reflect(-V,N);
        float strip = smoothstep(.67,.79,abs(reflected.y));
        vec3 f0 = mix(vec3(.045),albedo,metal);
        vec3 light = albedo*(ambient+diffuse*.75)*(1.-metal*.38)
                  + f0*((1.8-rough)*shine + .36*strip + .28)
                  + vec3(.16,.20,.25)*edge;
        pixel = vec4(pow(max(light,vec3(0.)),vec3(1./2.2)),1.);
      }`);
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
    gl.useProgram(program);
    gl.enable(gl.DEPTH_TEST);
    gl.clearColor(.877,.909,.905,1);
    this.u = Object.fromEntries("eye origin right up forward lens rotation albedo surface".split(" ")
      .map(k => [k,gl.getUniformLocation(program,k)]));
    this.items = [];
  }

  // Rotation is a row-major 3x3 matrix, albedo uses linear RGB.
  mesh(points, triangles, albedo, metal=.08, rough=.55, dynamic=false) {
    const gl = this.gl;
    const item = {rotation:[1,0,0,0,1,0,0,0,1], origin:[0,0,0], albedo,
      surface:[metal,rough], count:triangles.length, visible:true, vao:gl.createVertexArray()};
    gl.bindVertexArray(item.vao);
    const faces = gl.createBuffer();
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,faces);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,triangles,gl.STATIC_DRAW);
    item.kind = triangles instanceof Uint32Array ? gl.UNSIGNED_INT : gl.UNSIGNED_SHORT;
    const size = points.length, normals = new Float32Array(size);
    const inputs = [0,1].map(loc => {
      const b = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER,b);
      gl.bufferData(gl.ARRAY_BUFFER,size*4,dynamic ? gl.DYNAMIC_DRAW : gl.STATIC_DRAW);
      gl.enableVertexAttribArray(loc);
      gl.vertexAttribPointer(loc,3,gl.FLOAT,false,0,0);
      return b;
    });
    gl.bindVertexArray(null);
    function update(p) {
      if (p.length !== size) throw Error("Vertex count changed during replay");
      normals.fill(0);
      for (let i=0;i<triangles.length;i+=3) {
        const a=3*triangles[i], b=3*triangles[i+1], c=3*triangles[i+2];
        const x=p[b]-p[a], y=p[b+1]-p[a+1], z=p[b+2]-p[a+2];
        const u=p[c]-p[a], v=p[c+1]-p[a+1], w=p[c+2]-p[a+2];
        const nx=y*w-z*v, ny=z*u-x*w, nz=x*v-y*u;
        for (const k of [a,b,c]) {
          normals[k]+=nx; normals[k+1]+=ny; normals[k+2]+=nz;
        }
      }
      for (let i=0;i<size;i+=3) {
        const len=Math.hypot(normals[i],normals[i+1],normals[i+2]) || 1;
        normals[i]/=len; normals[i+1]/=len; normals[i+2]/=len;
      }
      [p,normals].forEach((v,i) => {
        gl.bindBuffer(gl.ARRAY_BUFFER,inputs[i]);
        gl.bufferSubData(gl.ARRAY_BUFFER,0,v);
      });
    }
    if (dynamic) item.update=update;
    else update(points);
    this.items.push(item);
    return item;
  }

  tube(count, radius, color, metal=0, sides=12) {
    const {unit,cross} = MeshView;
    const xyz = new Float32Array(count*sides*3);
    const Index = count*sides > 65535 ? Uint32Array : Uint16Array;
    const ix = new Index((count-1)*sides*6);
    const circle = Array.from({length:sides},(_,i)=>{
      const angle=2*Math.PI*i/sides;
      return [Math.cos(angle),Math.sin(angle)];
    });
    for (let i=0;i<count-1;i++) for (let j=0;j<sides;j++) {
      const a=i*sides+j, b=i*sides+(j+1)%sides;
      ix.set([a,b,a+sides,a+sides,b,b+sides],6*a);
    }
    const obj = this.mesh(xyz,ix,color,metal,.37,true);
    obj.path = p => {
      let last=[1,0,0], axis=[0,0,1];
      for (let i=0;i<count;i++) {
        const a=3*Math.max(0,i-1), b=3*Math.min(i+1,count-1);
        const v=unit([p[b]-p[a],p[b+1]-p[a+1],p[b+2]-p[a+2]]);
        if (Math.hypot(...v)>.5) axis=v;
        let side=unit(cross(axis,last));
        if (Math.hypot(...side)<.5) side=unit(cross(axis,Math.abs(axis[2])<.8?[0,0,1]:[0,1,0]));
        last=unit(cross(side,axis));
        const r=typeof radius==="number"?radius:radius[i];
        for (let j=0;j<sides;j++) for (let k=0;k<3;k++)
          xyz[3*(i*sides+j)+k]=p[3*i+k]+r*(circle[j][0]*last[k]+circle[j][1]*side[k]);
      }
      obj.update(xyz);
    };
    return obj;
  }

  draw({eye,target,up=[0,0,1],width,near=.1,far=20000}) {
    const {sub,cross,unit}=MeshView, gl=this.gl, u=this.u, c=gl.canvas;
    const density=Math.min(devicePixelRatio,2);
    const w=Math.max(1,Math.round(c.clientWidth*density));
    const h=Math.max(1,Math.round(c.clientHeight*density));
    if (c.width!==w || c.height!==h) { c.width=w; c.height=h; }
    gl.viewport(0,0,w,h);
    gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
    const delta=sub(target,eye), forward=unit(delta), right=unit(cross(forward,up));
    const f=2*Math.hypot(...delta)/width;
    gl.uniform3fv(u.eye,eye);
    gl.uniform3fv(u.forward,forward);
    gl.uniform3fv(u.right,right);
    gl.uniform3fv(u.up,cross(right,forward));
    gl.uniform4f(u.lens,f,f*w/h,(far+near)/(far-near),-2*far*near/(far-near));
    for (const item of this.items) {
      if (!item.visible) continue;
      gl.bindVertexArray(item.vao);
      gl.uniform3fv(u.origin,item.origin);
      gl.uniformMatrix3fv(u.rotation,false,item.rotation);
      gl.uniform3fv(u.albedo,item.albedo);
      gl.uniform2fv(u.surface,item.surface);
      gl.drawElements(gl.TRIANGLES,item.count,item.kind,0);
    }
    gl.bindVertexArray(null);
  }
}
