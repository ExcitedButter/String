// CPU relighting of a replacement prop, with the original camera and occluders.
// Each layer is a scene mask. Shared surfaces participate in both visibility tests.
#include <embree4/rtcore.h>
#include <cmath>
#include <vector>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cassert>
using namespace std;
struct V{
 float x,y,z;
 V operator+(V a)const{return {x+a.x,y+a.y,z+a.z};}
 V operator-(V a)const{return {x-a.x,y-a.y,z-a.z};}
 V operator*(float k)const{return {x*k,y*k,z*k};}
 V operator*(V a)const{return {x*a.x,y*a.y,z*a.z};}
 float dot(V a)const{return x*a.x+y*a.y+z*a.z;}
 V norm()const{return *this*(1.f/sqrtf(max(dot(*this),1e-28f)));}
 V cross(V b) const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
};
struct Transform{
 V x;float tx;V y;float ty;V z;float tz;
 V point(V p)const{return {x.dot(p)+tx,y.dot(p)+ty,z.dot(p)+tz};}
 V normal(V n)const{
  V a=y.cross(z),b=z.cross(x),c=x.cross(y);
  return V{a.dot(n),b.dot(n),c.dot(n)}.norm();
 }
};
struct Surface{V color;float roughness,metal,glass,light;};
struct Part{
 RTCScene scene;RTCGeometry instance;Transform pose;unsigned mask;
 vector<V> corners;vector<int> slots;
};
static RTCDevice device;
static RTCScene scene;
static vector<Part> parts;
static vector<Surface> pal;
static int threads;
extern "C" void start(int n){
 threads=n;char cfg[40];snprintf(cfg,sizeof(cfg),"threads=%d",n);
 device=rtcNewDevice(cfg);scene=rtcNewScene(device);
 rtcSetSceneFlags(scene,RTC_SCENE_FLAG_DYNAMIC);
 rtcSetSceneBuildQuality(scene,RTC_BUILD_QUALITY_LOW);
}
extern "C" void palette(int n,Surface *p){pal.assign(p,p+n);}
extern "C" int part(int nv,V *points,int nf,int *faces,V *normals,int *slots,unsigned mask){
 unsigned id=parts.size();parts.emplace_back();auto &p=parts.back();
 p.scene=rtcNewScene(device);p.mask=mask;
 auto g=rtcNewGeometry(device,RTC_GEOMETRY_TYPE_TRIANGLE);
 auto vertex=rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_VERTEX,0,RTC_FORMAT_FLOAT3,sizeof(V),nv);
 auto index=rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_INDEX,0,RTC_FORMAT_UINT3,sizeof(int)*3,nf);
 copy_n(points,nv,(V*)vertex);copy_n(faces,nf*3,(int*)index);
 p.corners.assign(normals,normals+nf*3);p.slots.assign(slots,slots+nf);
 rtcSetGeometryMask(g,0xffffffffu);rtcCommitGeometry(g);rtcAttachGeometry(p.scene,g);rtcReleaseGeometry(g);rtcCommitScene(p.scene);
 p.instance=rtcNewGeometry(device,RTC_GEOMETRY_TYPE_INSTANCE);
 rtcSetGeometryInstancedScene(p.instance,p.scene);rtcSetGeometryMask(p.instance,mask);
 rtcCommitGeometry(p.instance);rtcAttachGeometryByID(scene,p.instance,id);
 return (int)id;
}
extern "C" void poses(int n,int *ids,Transform *x,unsigned* masks){
 for(int k=0;k<n;k++){
  auto &p=parts[ids[k]];p.pose=x[k];p.mask=masks[k];
  rtcSetGeometryMask(p.instance,p.mask<=2 ? (p.mask|4) : 3);
  if(p.mask){
   rtcEnableGeometry(p.instance);
   rtcSetGeometryTransform(p.instance,0,RTC_FORMAT_FLOAT3X4_ROW_MAJOR,&p.pose);
  }else rtcDisableGeometry(p.instance);
  rtcCommitGeometry(p.instance);
 }
 rtcCommitScene(scene);
}
inline RTCRayHit query(V eye,V dir,unsigned mask,float from,float stop=1e4f){
 RTCRayHit r{};r.ray.org_x=eye.x;r.ray.org_y=eye.y;r.ray.org_z=eye.z;r.ray.dir_x=dir.x;r.ray.dir_y=dir.y;r.ray.dir_z=dir.z;
 r.ray.mask=mask;r.ray.tnear=from;r.ray.tfar=stop;r.hit.geomID=RTC_INVALID_GEOMETRY_ID;rtcIntersect1(scene,&r);return r;
}
inline bool found(const RTCRayHit& h){return h.hit.geomID!=RTC_INVALID_GEOMETRY_ID;}
inline float clamp1(float x){return min(1.f,max(x,0.f));}
inline V mix(V a,V b,float f){return a*(1.f-f)+b*f;}
inline float bell(float a,float spread){return expf(-a*a/spread);}
inline V studio(V r,float t){
 float broad=bell(r.x+.45f,.065f+t*.34f)*clamp1(r.z*1.55f+.2f);
 float rim=bell(r.y-.65f,.007f+t*.11f)*clamp1(.6f+r.z);
 float soft=bell(r.x-.15f,.003f+t*.06f)*clamp1(-r.y);
 return V{.19f,.25f,.31f}*(1.f+.51f*r.z)+V{.8f,.94f,1.f}*(broad+rim+soft)*(2.74f-1.68f*t);
}
V shade(V eye,V ray,const RTCRayHit &h,int level=0){
 if(!found(h))return studio(ray,.93f)*.52f;
 auto &part=parts[h.hit.instID[0]];int j=h.hit.primID;
 const auto &m=pal[part.slots[j]];
 auto *v=&part.corners[3*j];
 V pos=eye+ray*h.ray.tfar;
 V n=part.pose.normal(v[0]*(1-h.hit.u-h.hit.v)+v[1]*h.hit.u+v[2]*h.hit.v);
 if(n.dot(ray)>0)n=n*(-1.f);
 const float facing=clamp1(-n.dot(ray)),fres=powf(1.f-facing,4);
 V reflect=ray+n*(2*facing);
 V softbox=V{-.5f,.3f,.85f}.norm();
 V top=V{.47f,-.76f,.39f}.norm();
 float occlusion=1.f;
 if(level==0){
  V q=pos+n*.0007f;
  for(V d:{n,(n+top*.78f).norm(),(n+softbox*.91f).norm()}){
   auto r=query(q,d,2,.0003f,.60f);
   if(found(r))occlusion-=.204f*(1.f-r.ray.tfar/.60f);
  }
 }
 float key=.53f+.41f*clamp1(n.dot(softbox))+.35f*clamp1(n.dot(top))+.19f*n.z;
 V diff=m.color*key*occlusion;
 V spec=studio(reflect,m.roughness);
 V col=mix(diff,m.color*spec,m.metal*.82f)+spec*((.038f+.21f*fres)*(.95f-.44f*m.roughness)*occlusion)+m.color*m.light;
 if(m.glass>.01f && level<4){
  auto next=query(pos,ray,2,.00024f);
  col=mix(col,shade(pos,ray,next,level+1),m.glass*(1.f-.62f*fres))+spec*(.04f+fres*.09f);
 }
 return col;
}
inline unsigned char encode(float l){
 l=max(l,0.f);
 return (unsigned char)(255.f*clamp1(powf(l/(.98f+.38f*l),.464f))+.5f);
}
// cam = eye, first pixel, horizontal and vertical increments. Normalized clipping
// distance uses the unnormalized ray so that the near plane remains planar.
extern "C" void compose(int w,int h,int stride,unsigned char* rgb,V*cam,float clip,int x0,int y0,int x1,int y1,int all,int aa,const unsigned char* plate){
 const V eye=cam[0],c=cam[1],dx=cam[2],dy=cam[3];
 #pragma omp parallel for num_threads(threads) schedule(dynamic,6)
 for(int y=y0;y<y1;y++)for(int x=x0;x<x1;x++){
  V out{};int active=0;
  for(int k=0;k<aa;k++){
   float ix=aa==1?0:((k*3+1)%aa+.5f)/aa-.5f,iy=aa==1?0:(k+.5f)/aa-.5f;
   V u=c+dx*(x+ix)+dy*(y+iy);V d=u.norm();float near=clip*sqrtf(u.dot(u));
   if(all==2){
    auto old=query(eye,d,1,near);
    if(found(old) && parts[old.hit.instID[0]].mask!=3){
      for(int j=0;j<3;j++)rgb[y*stride+3*x+j]=0;
    }
    continue;
   }
   if(!all && !found(query(eye,d,4,near)))continue;
   auto hit=query(eye,d,2,near);
   if(!all && (!found(hit)||parts[hit.hit.instID[0]].mask>=3)){
    auto prior=query(eye,d,1,near,found(hit)?hit.ray.tfar+.000002f:1e4f);
    if(!found(prior)||parts[prior.hit.instID[0]].mask!=1)continue;
    if(plate&&(!found(hit)||parts[hit.hit.instID[0]].mask==3)){
     auto a=&plate[3*(x+y*w)];
     for(int j=0;j<3;j++)rgb[y*stride+3*x+j]=a[j];
     continue;
    }
   }
   out=out+shade(eye,d,hit);active++;
  }
  if(!active)continue;
  auto pix=rgb+y*stride+3*x;
  out=out*(1.f/active);
  int ch=0;for(float a:{out.x,out.y,out.z}){
   pix[ch]=(pix[ch]*(aa-active)+encode(a)*active+aa/2)/aa;ch++;
  }
 }
}
extern "C" void finish(){
 rtcReleaseScene(scene);for(auto &p:parts){rtcReleaseGeometry(p.instance);rtcReleaseScene(p.scene);}
 parts.clear();pal.clear();rtcReleaseDevice(device);
}
