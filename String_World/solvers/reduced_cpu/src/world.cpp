#include <memory>
#include <string>
#include "liquid.hpp"
#include "soft.hpp"
#include "audio.hpp"

namespace rt {
struct World {
    Config c;
    Ball ball;
    Water water;
    Soft soft,solid;
    ImpactAudio audio;
    Air air;
    int tick=0;
    double block_strain=0, block_min=1;
    V offset{};
    double max_strain=0,min_volume=1,max_div=0;
    explicit World(const Config& param):c(param),ball(c),water(c),soft(c),solid(c,true),audio(c),air(c.grid) {}
    bool on(int m) const { return (c.mask&m)!=0; }
    void step(const Controls& controls) {
        const int sub=std::max({c.air_hz,c.rigid_hz,c.soft_hz,c.solid_hz,c.water_hz});
        Ball* b=on(RIGID)? &ball : nullptr;
        const Air* a=on(GAS)? &air : nullptr;
        for(int s=0;s<sub/c.hz;s++) {
            ball.impact=0;
            auto due=[&](int rate){return s%(sub/rate)==0;};
            if(a && due(c.air_hz)) {
                air.step(1./c.air_hz,controls.wind,c.poisson);
                max_div=max(max_div,air.after);
                if(!std::isfinite(air.after)) throw std::runtime_error("non-finite gas state");
            }
            if(b && due(c.rigid_hz))
                b->step(1./c.rigid_hz,a?a->velocity(b->p):V{},controls.force);
            if(on(SOFT) && due(c.soft_hz)) {
                const V delta=controls.pin_offset-offset;
                offset+=delta*min(1.,.4/(c.soft_hz*max(1.e-10,len(delta))));
                soft.step(1./c.soft_hz,a,b,offset,c.iterations);
                max_strain=max(max_strain,soft.strain());
                min_volume=min(min_volume,soft.min_ratio());
                if(min_volume<=0) throw std::runtime_error("inverted tetrahedron, retune soft body");
            }
            if(on(SOLID) && due(c.solid_hz)) {
                solid.step(1./c.solid_hz,a,b,V{},c.solid_iterations);
                block_strain=max(block_strain,solid.strain());
                block_min=min(block_min,solid.min_ratio());
                if(block_min<=0) throw std::runtime_error("inverted block, retune solid");
            }
            if(on(LIQUID) && due(c.water_hz))
                water.step(1./c.water_hz,controls.tank_accel,b);
            if(on(AUDIO)) audio.excite(s,sub/c.hz,ball.impact);
            if(b && (!valid(b->p)||!valid(b->v)||!valid(b->spin)))
                throw std::runtime_error("non-finite rigid state");
        }
        if(on(AUDIO)) audio.render();
        tick++;
    }
    void report(double* dst) const {
        auto put=[&](double v){*dst++=v;};
        auto vec=[&](V v){put(v.x);put(v.y);put(v.z);};
        auto mean=[](const vector<V>& x){ V v{};for(auto p:x)v+=p;return v/double(x.size()); };
        put(double(tick)/c.hz);
        put(air.peak);put(air.before);put(air.after);put(max_div);
        vec(ball.p);vec(ball.v);vec(ball.spin); for(auto q:ball.q) put(q);
        put(ball.contacts);
        vec(mean(water.x));put(water.mass*water.x.size());put(water.compression);
        put(water.max_cfl);put(water.contacts);
        vec(mean(soft.x));put(soft.strain());put(max_strain);put(min_volume);
        put(soft.pin_error(offset));put(soft.contacts);
        vec(offset);
        vec(mean(solid.x));put(block_strain);put(block_min);put(solid.pin_error({}));put(solid.contacts);
        put(double(audio.count));put(audio.rms);put(audio.peak);
    }
    vector<V> data(int field) const {
        if(field==0 && on(GAS)) { vector<V> out;air.dump(out);return out; }
        if(field==1 && on(LIQUID)) return water.x;
        if(field==2 && on(LIQUID)) return water.v;
        if(field==3 && on(SOFT)) return soft.x;
        if(field==4 && on(SOFT)) return soft.v;
        if(field==5 && on(SOLID)) return solid.x;
        if(field==6 && on(SOLID)) return solid.v;
        return {};
    }
};
} // namespace rt
// All arrays are passed by the Python binding in realtime.py. The C ABI
// never propagates an exception into Python.
namespace { thread_local std::string message; }
extern "C" {
const char* rt_error(){ return message.c_str(); }
int rt_config_size(){return int(sizeof(rt::Config));}
rt::World* rt_new(const rt::Config* c) {
    try {return new rt::World(*c);}
    catch(const std::exception& e){message=e.what();return nullptr;}
}
void rt_free(rt::World* w){delete w;}
int rt_step(rt::World* w,const double* u){
    const rt::Controls controls{u[0],u[1],{u[2],u[3],u[4]},{u[5],u[6],u[7]}};
    try { w->step(controls);return 1; }
    catch(const std::exception& e){message=e.what();return 0;}
}
int rt_report(rt::World* w,double* out,int count) {
    if(count!=47) return 0;
    w->report(out);
    return 1;
}
int rt_audio(rt::World* w,float* dst,int count){
    if(!w->on(rt::AUDIO) || count!=int(w->audio.samples.size())) return 0;
    std::copy(w->audio.samples.begin(),w->audio.samples.end(),dst);
    return count;
}
int rt_field(rt::World* w,int field,double* out,int count) {
    try {
        auto data=w->data(field);
        int n=int(data.size());
        if(count>=3*n) for(auto v:data) { *out++=v.x;*out++=v.y;*out++=v.z; }
        return n;
    } catch(const std::exception& e){message=e.what();return -1;}
}
}
