#pragma once
#include "rigid.hpp"
#include "air.hpp"
namespace rt {
class Soft {
    struct Edge { int i,j; double rest, compliance, lambda=0; };
    struct Tet { int i,j,k,l; double rest, lambda=0; };
    vector<Edge> edges;
    vector<Tet> tets;
    vector<double> inv;
    vector<V> home,old;
    double compliance,bend,damping,area;
    int nx,ny,nz;
    int id(int i,int j,int k) const { return i+nx*(j+ny*k); }
    void edge(int i,int j,double c) { edges.push_back({i,j,len(x[i]-x[j]),c}); }
    double vol(int i,int j,int k,int l) const {
        return dot(x[j]-x[i],cross(x[k]-x[i],x[l]-x[i]))/6;
    }
    void tet(int i,int j,int k,int l) { tets.push_back({i,j,k,l,vol(i,j,k,l)}); }
    void project(double dt) {
        const double f=1./(dt*dt);
        for(Edge& e:edges) {
            const V d=x[e.i]-x[e.j];
            const double r=len(d);
            const double alpha=e.compliance*f;
            const double den=inv[e.i]+inv[e.j]+alpha;
            if(r<1e-12 || den==0) continue;
            const double dl=(e.rest-r-alpha*e.lambda)/den;
            e.lambda+=dl;
            const V corr=d*(dl/r);
            x[e.i]+=corr*inv[e.i];
            x[e.j]-=corr*inv[e.j];
        }
        for(Tet& t:tets) {
            const V a=x[t.j]-x[t.i], b=x[t.k]-x[t.i], c=x[t.l]-x[t.i];
            const V g1=cross(b,c)/6, g2=cross(c,a)/6, g3=cross(a,b)/6;
            const V g0=(g1+g2+g3)*(-1);
            const double alpha=f*std::abs(t.rest)/50000.;
            const double den=inv[t.i]*norm2(g0)+inv[t.j]*norm2(g1)+inv[t.k]*norm2(g2)+inv[t.l]*norm2(g3)+alpha;
            const double dl=(t.rest-dot(a,g1)-alpha*t.lambda)/den;
            t.lambda+=dl;
            x[t.i]+=g0*(dl*inv[t.i]);
            x[t.j]+=g1*(dl*inv[t.j]);
            x[t.k]+=g2*(dl*inv[t.k]);
            x[t.l]+=g3*(dl*inv[t.l]);
        }
    }
public:
    vector<V> x,v;
    double mass;
    int contacts=0;
    explicit Soft(const Config& c,bool block=false):compliance(c.compliance),bend(c.bend),damping(c.damping) {
        // 0 cloth, 1 filament, 2 tetrahedral solid.
        const int geometry=block ? 2 : c.geometry;
        const int n=block ? c.solid_n : geometry==2 ? (c.sheet_n+1)/2 : c.sheet_n;
        nx=geometry==2 ? max(3,n/3) : 1;
        ny=geometry==1 ? 1 : n;
        nz=geometry==1 ? 4*n : n;
        mass=(geometry==2?.65:geometry==1?.024:.105)/(nx*ny*nz);
        area=(geometry==1?.006:.24)/(nx*ny*nz);
        for(int k=0;k<nz;k++) for(int j=0;j<ny;j++) for(int i=0;i<nx;i++) {
            x.push_back({.674+.12*(double(i)/max(1,nx-1)-(nx>1?.5:0)),
                         ny>1?.26+.48*j/(ny-1):.5,.92-.51*k/(nz-1)});
            if(block) x.back()={.26+.12*i/(nx-1),.71+.21*j/(ny-1),.84-.24*k/(nz-1)};
            inv.push_back(k==0?0:1./mass);
        }
        home=old=x;
        v.resize(x.size());
        for(int k=0;k<nz;k++) for(int j=0;j<ny;j++) for(int i=0;i<nx;i++) {
            int a=id(i,j,k),b=a+1,c1=a+nx,d=a+nx*ny;
            if(i+1<nx) edge(a,b,compliance);
            if(j+1<ny) edge(a,c1,compliance);
            if(k+1<nz) edge(a,d,compliance);
            if(j+2<ny) edge(a,a+2*nx,bend);
            if(k+2<nz) edge(a,a+2*ny*nx,bend);
            if(j+1<ny && k+1<nz) {
                edge(a,d+nx,2*compliance);
                edge(c1,d,2*compliance);
            }
            if(i+1<nx && j+1<ny && k+1<nz) {
                int e=c1+1,f=d+1,g=d+nx,h=d+nx+1;
                edge(a,e,2*compliance); edge(a,f,2*compliance); edge(a,h,2*compliance);
                tet(a,b,e,h); tet(a,e,c1,h); tet(a,c1,g,h);
                tet(a,g,d,h); tet(a,d,f,h); tet(a,f,b,h);
            }
        }
    }
    void step(double dt,const Air* air,Ball* ball,V pin,int passes) {
        old=x;
        for(int i=0;i<int(x.size());i++) {
            if(inv[i]==0) { x[i]=home[i]+pin; continue; }
            const V rel=(air ? air->velocity(x[i]):V{})-v[i];
            const V drag=rel*(.5*1.204*1.15*area*len(rel)*inv[i]);
            v[i]=(v[i]+(gravity+drag)*dt)*std::exp(-damping*dt);
            x[i]+=v[i]*dt;
        }
        for(auto& e:edges) e.lambda=0;
        for(auto& t:tets) t.lambda=0;
        // Project unilateral contacts and elastic constraints in the same
        // iteration. The displacement handed back to the ball carries the
        // opposite impulse. Pinned nodes are external constraints.
        V reaction{};
        for(int n=0;n<passes;n++) {
            if(ball) {
                const double r=ball->radius+.006;
                const double part=mass/(mass+ball->mass);
                for(int i=0;i<int(x.size());i++) {
                    if(!inv[i]) continue;
                    const V delta=x[i]-ball->p;
                    const double d2=norm2(delta);
                    if(d2>=r*r || d2<=1e-18) continue;
                    const V corr=delta*(r/std::sqrt(d2)-1);
                    x[i]+=corr*(1-part);
                    ball->p-=corr*part;
                    reaction-=corr*part;
                    if(n==0) contacts++;
                }
            }
            project(dt);
        }
        if(ball) {
            ball->v+=reaction/dt;
            ball->impact+=ball->mass*len(reaction)/dt;
        }
        for(int i=0;i<int(x.size());i++) {
            v[i]=(x[i]-old[i])/dt;
            if(!inv[i]) continue;
            for(int j=0;j<3;j++)
                if(x[i][j]<.005 || x[i][j]>.995) {
                    x[i][j]=std::clamp(x[i][j],.005,.995);
                    v[i][j]=0;
                }
            if(!valid(x[i]) || !valid(v[i])) throw std::runtime_error("non-finite soft state");
        }
        if(ball) ball->walls();
    }
    double strain() const {
        double result=0;
        for(auto e:edges) if(e.compliance<=compliance)
            result=max(result,std::abs(len(x[e.i]-x[e.j])/e.rest-1));
        return result;
    }
    double min_ratio() const {
        double r=1;
        for(auto t:tets) r=min(r,vol(t.i,t.j,t.k,t.l)/t.rest);
        return r;
    }
    double pin_error(V pin) const {
        double result=0;
        for(int i=0;i<nx*ny;i++) result=max(result,len(x[i]-home[i]-pin));
        return result;
    }
};
} // namespace rt
