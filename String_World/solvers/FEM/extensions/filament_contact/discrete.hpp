#pragma once
// String World FEM extension. Coordinates in mm, seconds and kg. Forces in mN.
// Constant axial section, discrete curvature, volumetric lattice, free rigid arc.
// No scene trajectories or robot-specific attachment points in this library.
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <vector>
#include <cmath>
#include <tuple>
#include <stdexcept>
#include <limits>
#include <iostream>
#include <numeric>
namespace filament {
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
using Q=Eigen::Quaterniond;
using std::vector;
constexpr double eps=1e-13;
inline V zero(){return V::Zero();}
inline M identity(){return M::Identity();}
inline double sat(double x){return std::min(std::max(x,0.),1.);}
inline V clip(V x, double r) {
    double l=x.squaredNorm();
    return l>r*r?V(x*(r/std::sqrt(l))):x;
}
inline M skew(V x){M a;a<<0,-x.z(),x.y(),x.z(),0,-x.x(),-x.y(),x.x(),0;return a;}
inline M rot(const V &w){
    double a=w.norm();
    if(a<1.e-3){
        M m=skew(w);
        return identity()+(1-a*a/6)*m+(.5-a*a/24)*m*m;
    }
    return Eigen::AngleAxisd(a,w/a).toRotationMatrix();
}
inline V logRot(const M &m){
    Q q(m);q.normalize();
    if(q.w()<0)q.coeffs()*=-1;
    const double s=q.vec().norm();
    return s<1.e-7?V(2*q.vec()):V(q.vec()*(2*atan2(s,q.w())/s));
}
inline V nearestTri(const V &p,const V &a,const V &b,const V &c) {
    const V ab=b-a,ac=c-a,ap=p-a;
    const double d1=ab.dot(ap),d2=ac.dot(ap);
    if(d1<=0&&d2<=0)return {1,0,0};
    const V bp=p-b;
    const double d3=ab.dot(bp),d4=ac.dot(bp);
    if(d3>=0&&d4<=d3)return {0,1,0};
    const double vc=d1*d4-d3*d2;
    if(vc<=0&&d1>=0&&d3<=0){double v=d1/(d1-d3+eps);return {1-v,v,0};}
    const V cp=p-c;
    const double d5=ab.dot(cp),d6=ac.dot(cp);
    if(d6>=0&&d5<=d6)return {0,0,1};
    const double vb=d5*d2-d1*d6;
    if(vb<=0&&d2>=0&&d6<=0){double w=d2/(d2-d6+eps);return {1-w,0,w};}
    const double va=d3*d6-d5*d4;
    if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0){
        double w=(d4-d3)/(d4-d3+d5-d6+eps);return {0,1-w,w};
    }
    double inv=1/(va+vb+vc+eps);
    return {va*inv,vb*inv,vc*inv};
}
inline void closestSegments(V a,V b,V c,V d,double& s,double& t){
    V u=b-a,v=d-c,r=a-c;
    double A=u.dot(u),B=u.dot(v),C=v.dot(v),D=u.dot(r),E=v.dot(r);
    double det=A*C-B*B;
    s=det>eps?sat((B*E-C*D)/det):0.;
    t=(B*s+E)/(C+eps);
    if(t<0){t=0;s=sat(-D/(A+eps));}
    if(t>1){t=1;s=sat((B-D)/(A+eps));}
}
struct Box{
    V lo=V::Constant(1.e15),hi=V::Constant(-1.e15);
    void extend(V p){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
    void both(const Box& a,const Box& b){lo=a.lo.cwiseMin(b.lo);hi=a.hi.cwiseMax(b.hi);}
    bool touches(const V &p,double r)const{return (lo.array()<=p.array()+r).all() && (hi.array()>=p.array()-r).all();}
};
struct Point{
    V x=zero(),p=zero(),v=zero();
    double w=0,r=0;
    int tag=0;
};
struct Tetra{
    int i[4];double v0,k,lambda;
};
struct Link{
    int a,b;double L,k,lambda;
};
struct Face{
    int i,j,k;
};
struct Tree{
    struct Node{Box box;int a=-1,b=-1,id=-1;};
    vector<Node> nodes;
    vector<int> ids;
    template<typename Center> int build(int i,int j,Center& cent){
        int n=int(nodes.size());nodes.emplace_back();
        if(j==i+1){nodes[n].id=ids[i];return n;}
        Box b;
        for(int k=i;k<j;k++)b.extend(cent(ids[k]));
        int axis;
        (b.hi-b.lo).maxCoeff(&axis);int h=(i+j)/2;
        std::nth_element(ids.begin()+i,ids.begin()+h,ids.begin()+j,
          [&](int l,int r){return cent(l)[axis]<cent(r)[axis];});
        int l=build(i,h,cent);int r=build(h,j,cent);
        nodes[n].a=l;nodes[n].b=r;return n;
    }
    template<typename GetBox> void refit(int size,GetBox boxes){
        if(!size)return;
        if(int(ids.size())!=size){
            ids.resize(size);std::iota(ids.begin(),ids.end(),0);
            nodes.clear();nodes.reserve(size*2);
            auto cent=[&](int i){auto b=boxes(i);return V(b.lo+b.hi);};
            build(0,size,cent);
        }
        for(int i=int(nodes.size())-1;i>=0;i--){
            auto &n=nodes[i];
            if(n.id>=0)n.box=boxes(n.id);
            else n.box.both(nodes[n.a].box,nodes[n.b].box);
        }
    }
    template<typename Fn> void query(V p,double r,Fn hit)const{
        if(nodes.empty())return;
        int stack[96]={0},count=1;
        while(count){
            const auto& n=nodes[stack[--count]];
            if(!n.box.touches(p,r))continue;
            if(n.id>=0)hit(n.id);
            else{stack[count++]=n.a;stack[count++]=n.b;}
        }
    }
};
struct Rigid{
    V x=zero(),old=zero(),v=zero(),omega=zero();
    M R=identity(),Rold=identity(),I=identity(),Iw=identity();
    double w=0;
    vector<V> bead;
    vector<double> radius;
    void predict(double dt,V g,double drag,bool inertialDamping){
        old=x;Rold=R;
        if(w==0)return;
        const double loss=exp(-dt*drag);
        if(inertialDamping)v=loss*v+dt*g;
        else {v+=dt*g;v*=loss;}
        omega*=loss;
        x+=dt*v;
        // Transport angular momentum, including free precession.
        V H=R*(I.inverse()*(R.transpose()*omega));
        R=rot(omega*dt)*R;
        Iw=R*I*R.transpose();
        omega=Iw*H;
    }
    void finish(double dt){
        if(!w)return;
        R=Q(R).normalized().toRotationMatrix();
        v=(x-old)/dt;omega=logRot(R*Rold.transpose())/dt;
    }
    void project(V lever,V impulse){
        if(!w)return;
        x+=w*impulse;
        R=rot(Iw*(lever.cross(impulse)))*R;
    }
};
struct Frame{
    V x=zero();M R=identity();double gap=1;
    V local(V a)const{return R.transpose()*(a-x);}
    V world(V a)const{return x+R*a;}
};
struct Jaw{
    Frame old,cur;
    V half={.75,.30,.52};
    double bevel=.083,mu=.82,k=650,kt=2700,spin=.095;
};
struct History{
    bool active=false;
    V uv=zero();
};
struct Touch{
    int pt,j,side;
    V n=zero(),tangent=zero();
    double l=0,preload=0;
    bool paired=false,slip=false;
    V ref=zero();
    double depth=0, K=0;
};
struct TangentState{
    int kind=0;int i[4]={};V normal=zero(),stretch=zero();
};
struct Contact{
    int i[4];V n;double a[4];
    double offset=0,mu=0,alpha=0,lambda=0;V tangent=zero();
    int kind=0;
    double tangentAlpha=0.;
    V stretch=zero();
};
struct Wrench{
    double normals[2]={0.,0.};
    double shear=0,paired=0,slide=0,depth=0;
    V resultant=zero(),loc=zero();
    int minID=1000000,maxID=-1,number=0;
    void add(int id,int face,double force){
        normals[face]+=force;
        minID=std::min(id,minID);maxID=std::max(id,maxID);
    }
};
struct Torque{
    bool engaged=false;
    M ref=identity();V lambda=zero();
    double limit=0;
};
struct Ground{
    vector<double> surf;
    double ox=0,oy=0,ds=1,base=-1e5,mu=.34,k=110;
    int nx=0,ny=0;
    bool sample(V p,double pad,V &n,double &height)const{
        if(!nx){n=V::UnitZ();height=base;return p.z()<base+pad;}
        double x=(p.x()-ox)/ds,y=(p.y()-oy)/ds;
        if(x<0||y<0||x>=nx-1||y>=ny-1){n=V::UnitZ();height=base;return p.z()<base+pad;}
        int i=int(x),j=int(y);double t=x-i,u=y-j;auto z=&surf[j*nx+i];
        double a=z[0]*(1-t)+t*z[1],b=z[nx]*(1-t)+t*z[nx+1];
        double h=(1-u)*a+u*b;
        if(p.z()>h+pad*3)return false;
        n=V(-((1-u)*(z[1]-z[0])+u*(z[nx+1]-z[nx]))/ds,-(b-a)/ds,1.).normalized();
        height=n.dot(V(p.x(),p.y(),h));return p.dot(n)-height<pad;
    }
};
struct Rod{
    int count=0;
    double len=.4,ks=1000,kb=.0006,mu=.22,normal=320.;
    vector<double> lam,diag,upper,rhs;
    vector<V> dir,bend,work;
    vector<int> bc;
    vector<M> absorb;
    void reset(int n){
        count=n;lam.assign(n,0.);diag.resize(n);upper.resize(n);rhs.resize(n);dir.resize(n);bend.assign(n,zero());work.resize(n);bc.assign(n,-1);absorb.resize(n);
    }
    inline V effective(int i,V impulse,double w)const{
        if(bc[i]==-1)return w*impulse;
        return w*(impulse-absorb[i]*impulse);
    }
    template<typename Reaction>
    void solve(vector<Point>& b,double h2,Reaction applyReaction){
        if(count<2)return;
        // Project discrete Euler-Bernoulli curvature using a three-node stencil.
        const double alpha=1/(kb*h2);
        for(int i=1;i+1<count;i++){
            auto &l=b[i-1],&m=b[i],&r=b[i+1];
            V res=-(l.x-2*m.x+r.x+alpha*bend[i]);
            double diag=l.w+4*m.w+r.w+alpha;
            if(bc[i-1]==-1&&bc[i]==-1&&bc[i+1]==-1){
                V dl=res/diag;
                l.x+=l.w*dl;m.x-=2*m.w*dl;r.x+=r.w*dl;
                bend[i]+=dl;
            }else{
                M D=diag*identity();
                for(int j=i-1;j<=i+1;j++)if(bc[j]!=-1)
                    D-=b[j].w*(i==j?4.:1.)*absorb[j];
                V dl=D.inverse()*res;
                for(int j=i-1;j<=i+1;j++){
                    V f=(i==j?-2.:1.)*dl;
                    if(bc[j]!=-1){
                        V reaction=absorb[j]*f;
                        applyReaction(j,bc[j],reaction);
                        f-=reaction;
                    }
                    b[j].x+=b[j].w*f;
                }
                bend[i]+=dl;
            }
        }
        // One linearization of the entire axial system. J M^-1 J^T is tridiagonal.
        const double ca=1./(ks*h2);
        for(int i=0;i<count-1;i++){
            auto &l=b[i],&r=b[i+1];V v=r.x-l.x;
            double d=std::max(v.norm(),eps);dir[i]=v/d;
            V left=effective(i,dir[i],l.w),right=effective(i+1,dir[i],r.w);
            rhs[i]=len-d-ca*lam[i];diag[i]=dir[i].dot(left+right)+ca;
            if(i){
                double off=-dir[i-1].dot(left);
                upper[i-1]=off;double factor=off/diag[i-1];
                diag[i]-=factor*off;rhs[i]-=factor*rhs[i-1];
            }
        }
        work[count-1].setZero();
        for(int i=count-2;i>=0;i--){
            if(i+1<count-1)rhs[i]-=upper[i]*rhs[i+1];
            double dl=rhs[i]/diag[i];lam[i]+=dl;rhs[i]=dl;
            V impulse=dir[i]*dl;
            work[i]=-impulse;work[i+1]+=impulse;
        }
        for(int i=0;i<count;i++){
            V f=work[i];
            if(bc[i]!=-1){
                V reaction=absorb[i]*f;
                applyReaction(i,bc[i],reaction);
                f-=reaction;
            }
            b[i].x+=b[i].w*f;
        }
    }
};
} // namespace filament
