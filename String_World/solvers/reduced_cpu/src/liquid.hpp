#pragma once
#include "rigid.hpp"

namespace rt {
// 3-D weakly compressible SPH. The kernel sum is normalized on the rest
// lattice. Free surfaces support compression only. Reuse each pair in both
// density and force updates, with equal and opposite accelerations.
class Water {
    struct Pair { int a,b; V minus_gradient; double weight; };
    int cells;
    vector<int> head, next, bin;
    vector<Pair> pairs;
    vector<double> pressure;
    vector<V> accel;
    double kernel_scale=0;
    const V lo{.14,.365,0},hi{.86,.635,1};
    double cutoff, sound, viscosity;
    int index(V a) const {
        if(!valid(a) || min({a.x,a.y,a.z})<0 || max({a.x,a.y,a.z})>1)
            throw std::runtime_error("SPH sample outside domain");
        return 1+int(a.x/cutoff)+cells*(1+int(a.y/cutoff)+cells*(1+int(a.z/cutoff)));
    }
    static double kernel(double q) {
        const double w=max(1-q,0.);
        return w*w*w*w*(1+4*q);
    }
    void confine(int i) {
        for(int k=0;k<3;k++) {
            const double a=lo[k]+.48*dx,b=hi[k]-.48*dx;
            if(x[i][k]<a || x[i][k]>b) {
                const double sign=x[i][k]<a?1:-1;
                x[i][k]=std::clamp(x[i][k],a,b);
                if(sign*v[i][k]<0) v[i][k]*=-.04;
            }
        }
    }
    void forces() {
        pairs.clear();
        std::fill(head.begin(),head.end(),-1);
        std::fill(rho.begin(),rho.end(),kernel_scale);
        const double k2=cutoff*cutoff;
        for(int i=0;i<int(x.size());i++) {
            const int s=bin[i]=index(x[i]);
            next[i]=head[s];
            head[s]=i;
        }
        for(int i=0;i<int(x.size());i++) {
            for(int dz=-1;dz<=1;dz++) for(int dy=-1;dy<=1;dy++) for(int dx0=-1;dx0<=1;dx0++) {
                int start=bin[i]+dx0+cells*(dy+cells*dz);
                for(int j=head[start];j>i;j=next[j]) {
                    const V r=x[i]-x[j];
                    const double d2=norm2(r);
                    if(d2>=k2) continue;
                    const double q=std::sqrt(d2)/cutoff;
                    const double w=1-q, t=w*w*w*kernel_scale;
                    const double mass_weight=t*w*(1+4*q);
                    rho[i]+=mass_weight;
                    rho[j]+=mass_weight;
                    pairs.push_back({i,j,r*(20*t/k2),mass_weight});
                }
            }
        }
        for(int i=0;i<int(x.size());i++) {
            pressure[i]=sound*sound*max(0.,rho[i]-1.)/(rho[i]*rho[i]);
            compression=max(compression,rho[i]-1.);
        }
        std::fill(accel.begin(),accel.end(),V{});
        for(const auto& pair:pairs) {
            int i=pair.a,j=pair.b;
            V a=pair.minus_gradient*(pressure[i]+pressure[j])+(v[j]-v[i])*(viscosity*pair.weight);
            accel[i]+=a;
            accel[j]-=a;
        }
    }
public:
    vector<V> x,v;
    vector<double> rho;
    double dx,mass,compression=0, max_cfl=0;
    int contacts=0;
    explicit Water(const Config& c):sound(c.sound),viscosity(c.viscosity) {
        int scale=c.water_scale;
        dx=.09/scale;
        mass=1000*dx*dx*dx;
        cutoff=1.94*dx;
        cells=int(1./cutoff)+3;
        for(int l=-2;l<=2;l++) for(int j=-2;j<=2;j++) for(int k=-2;k<=2;k++)
            kernel_scale+=kernel(std::sqrt(double(l*l+j*j+k*k))*dx/cutoff);
        kernel_scale=1/kernel_scale;
        for(int k=0;k<2*scale;k++) for(int j=0;j<3*scale;j++) for(int i=0;i<4*scale;i++)
            x.push_back({.46+(i+.5)*dx,.365+(j+.5)*dx,(k+.5)*dx});
        v.resize(x.size()); accel.resize(x.size()); rho.resize(x.size(),1.);
        pressure.resize(x.size()); next.resize(x.size()); bin.resize(x.size());
        head.resize(cells*cells*cells);
        pairs.reserve(x.size()*20);
    }
    void step(double dt,double tank_accel,Ball* ball) {
        forces();
        double peak2=0;
        for(int i=0;i<int(x.size());i++) {
            v[i]+=(accel[i]+gravity+V{tank_accel,0,0})*dt;
            x[i]+=v[i]*dt;
            if(ball) contacts+=ball->contact(x[i],v[i],mass,.48*dx);
            confine(i);
            if(!valid(x[i]) || !valid(v[i]))
                throw std::runtime_error("non-finite SPH state");
            peak2=max(peak2,norm2(v[i]));
        }
        max_cfl=max(max_cfl,(sound+std::sqrt(peak2))*dt/dx);
        if(max_cfl>.50) throw std::runtime_error("liquid CFL exceeded 0.50, increase water_hz");
        if(ball) ball->walls();
    }
    V force_residual() {
        forces();
        V sum{};
        for(V a:accel) sum+=a*mass;
        return sum;
    }
};
} // namespace rt
