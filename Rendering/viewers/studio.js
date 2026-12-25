import * as T from 'three';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';

export function viewport(host,fixed) {
  const scene=new T.Scene();
  const camera=new T.OrthographicCamera(-2,2,2,-2,.05,100);
  const renderer=new T.WebGLRenderer({alpha:true,antialias:true,preserveDrawingBuffer:!!fixed,powerPreference:'low-power'});
  renderer.setPixelRatio(fixed?(window.devicePixelRatio||1):Math.min(1.8,window.devicePixelRatio||1));
  renderer.toneMapping=T.ACESFilmicToneMapping;
  renderer.toneMappingExposure=1.17;
  renderer.outputColorSpace=T.SRGBColorSpace;
  renderer.shadowMap.enabled=true;renderer.shadowMap.type=T.PCFSoftShadowMap;
  renderer.setClearColor(0,0);
  host.appendChild(renderer.domElement);
  const environment=new RoomEnvironment();
  const pmrem=new T.PMREMGenerator(renderer);
  const reflection=pmrem.fromScene(environment,.035);
  scene.environment=reflection.texture;scene.environmentIntensity=1.18;
  environment.dispose();pmrem.dispose();
  const key=new T.DirectionalLight(0xfff5d9,2.4),back=new T.DirectionalLight(0xdaf1ff,1.72);
  key.position.set(-4,7,4);back.position.set(1,3,-6);
  const top=new T.HemisphereLight(0xfff5ed,0x6f9183,.78);
  key.castShadow=true;
  key.shadow.mapSize.set(1024,1024);key.shadow.bias=-.0005;key.shadow.normalBias=.012;
  Object.assign(key.shadow.camera,{left:-3.4,right:3.4,top:3.4,bottom:-3.4,near:.1,far:20});
  key.shadow.camera.updateProjectionMatrix();
  scene.add(key,back,top);
  const controls=new OrbitControls(camera,renderer.domElement);
  controls.enablePan=false;controls.minZoom=.62;controls.maxZoom=3;
  return {scene,camera,renderer,controls};
}
