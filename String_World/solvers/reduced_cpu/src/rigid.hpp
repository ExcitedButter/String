#pragma once
#include "common.hpp"
namespace rt {
struct Ball {
    double radius,mass,inv_inertia,restitution;
    V p{.25,.50,.76}, v{1.90,0,0}, spin{0,3,0};
    std::array<double,4> q{1,0,0,0};
    int contacts=0;
    double impact=0;
    explicit Ball(const Config& c):radius(c.radius),mass(c.mass),
        inv_inertia(2.5/(c.mass*c.radius*c.radius)),restitution(c.restitution){}
    void impulse(V j, V r={}) {
        v+=j/mass;
        spin+=cross(r,j)*inv_inertia;
    }
    void walls() {
        for(int a=0;a<3;a++) {
            if(p[a]>=radius && p[a]<=1-radius) continue;
            V n{}; n[a]=p[a]<radius ? 1 : -1;
            p[a]=std::clamp(p[a],radius,1-radius);
            const double vn=dot(v,n);
            if(vn>=0) continue;
            contacts++;
            const double jn=-mass*(1+(vn<-.15 ? restitution:0))*vn;
            if(vn<-.15) impact+=jn;
            const V r=n*(-radius);
            const V slip=v+cross(spin,r)-n*vn;
            const double jt=min(1./(1./mass+radius*radius*inv_inertia),.32*jn/max(1e-12,len(slip)));
            impulse(n*jn-slip*jt,r);
        }
    }
    void step(double dt,V wind,V force) {
        V rel=wind-v;
        const double Cd=.47;
        v+=(gravity+(force+rel*(.5*1.204*Cd*pi*radius*radius*len(rel)))/mass)*dt;
        p+=v*dt;
        walls();
        const double w=q[0];
        const V r{q[1],q[2],q[3]};
        const double a=w-.5*dt*dot(spin,r);
        const V b=r+(spin*w+cross(spin,r))*(.5*dt);
        const double inv=1./std::sqrt(a*a+norm2(b));
        q={a*inv,b.x*inv,b.y*inv,b.z*inv};
    }
    // Momentum-conserving normal collision with one material point.
    bool contact(V& x,V& vel,double point_mass,double skin) {
        const V diff=x-p;
        const double R=radius+skin, d2=norm2(diff);
        if(d2>=R*R) return false;
        const double d=std::sqrt(d2);
        const V n=d>1e-10 ? diff/d : V{0,0,1};
        const double part=point_mass/(point_mass+mass);
        x+=n*((R-d)*(1-part));
        p-=n*((R-d)*part);
        const double approach=dot(vel-v,n);
        if(approach<0) {
            V j=n*(-approach/(1./mass+1./point_mass));
            vel+=j/point_mass;
            if(approach<-.15) impact+=len(j);
            impulse(j*(-1));
        }
        return true;
    }
};
} // namespace rt
