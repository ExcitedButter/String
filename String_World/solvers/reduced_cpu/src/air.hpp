#pragma once
#include "common.hpp"

namespace rt {
// Closed unit box. The lower face of each component lives at an integer
// coordinate along that component. Cell centres have a half-cell offset.
class Air {
    int n, pitch, slab;
    vector<V> u, adv;
    vector<double> rhs, pressure;
    int idx(int i,int j,int k) const { return i+pitch*j+slab*k; }
    double interp(V p,int a) const {
        if(!valid(p)) throw std::runtime_error("non-finite air sample position");
        p=p*double(n)+V{.5,.5,.5};
        p[a]+=.5;
        int q[3];
        for(int j=0;j<3;++j) {
            p[j]=std::clamp(p[j],1.,double(n+(j==a)));
            q[j]=int(p[j]);
            p[j]-=q[j];
        }
        const int s=idx(q[0],q[1],q[2]);
        auto row=[&](int r){return (1-p.x)*u[r][a]+p.x*u[r+1][a];};
        auto layer=[&](int r){return (1-p.y)*row(r)+p.y*row(r+pitch);};
        return (1-p.z)*layer(s)+p.z*layer(s+slab);
    }
    template<class F> void cells(F f) const {
        for(int k=1;k<=n;k++) for(int j=1;j<=n;j++) for(int i=1;i<=n;i++)
            f(i,j,k,idx(i,j,k));
    }
    double divergence(int s) const {
        return u[s+1].x-u[s].x+u[s+pitch].y-u[s].y+u[s+slab].z-u[s].z;
    }
public:
    double before=0, after=0, peak=0;
    explicit Air(int size): n(size), pitch(n+3), slab(pitch*pitch),
        u(slab*pitch), adv(u.size()), rhs(u.size()), pressure(u.size()) {}
    V velocity(V p) const { return {interp(p,0),interp(p,1),interp(p,2)}; }
    void step(double dt, double jet, int passes) {
        // Semi-Lagrangian transport. Accelerate the air in a small inlet
        // region, leaving solid-wall face velocities equal to zero.
        cells([&](int i,int j,int k,int s) {
            const V x{(i-.5)/n,(j-.5)/n,(k-.5)/n};
            const V center{.5*(u[s].x+u[s+1].x),.5*(u[s].y+u[s+pitch].y),.5*(u[s].z+u[s+slab].z)};
            const V back=x-center*dt;
            const double h=.5/n;
            V v{};
            if(i>1) v.x=interp(back-V{h,0,0},0);
            if(j>1) v.y=interp(back-V{0,h,0},1);
            if(k>1) v.z=interp(back-V{0,0,h},2);
            if(i>1 && x.x<=.36 && std::abs(x.y-.5)<.20 && std::abs(x.z-.65)<.19)
                v.x+=(jet-v.x)*min(1.,30*dt);
            adv[s]=v*(1-.10*dt);
        });
        u.swap(adv);
        before=after=peak=0;
        cells([&](int,int,int,int s) {
            rhs[s]=divergence(s);
            before+=rhs[s]*rhs[s];
            pressure[s]=0;
        });
        // Discrete Neumann Poisson system. The mean of the RHS is zero
        // because solid faces are closed. The additive constant cancels.
        for(int pass=0;pass<passes;pass++) {
            cells([&](int i,int j,int k,int s){
                const int count=6-(i==1)-(i==n)-(j==1)-(j==n)-(k==1)-(k==n);
                pressure[s]=(pressure[s-1]+pressure[s+1]+pressure[s-pitch]+pressure[s+pitch]
                           +pressure[s-slab]+pressure[s+slab]-rhs[s])/count;
            });
        }
        cells([&](int i,int j,int k,int s){
            if(i>1) u[s].x-=pressure[s]-pressure[s-1];
            if(j>1) u[s].y-=pressure[s]-pressure[s-pitch];
            if(k>1) u[s].z-=pressure[s]-pressure[s-slab];
            peak=max(peak,norm2(u[s]));
        });
        cells([&](int,int,int,int s){ double d=divergence(s);after+=d*d; });
        before=std::sqrt(before/n);
        after=std::sqrt(after/n);
        peak=std::sqrt(peak);
    }
    void dump(vector<V>& out) const {
        cells([&](int,int,int,int s){
            out.push_back(V{.5*(u[s].x+u[s+1].x),.5*(u[s].y+u[s+pitch].y),.5*(u[s].z+u[s+slab].z)});
        });
    }
};
} // namespace rt
