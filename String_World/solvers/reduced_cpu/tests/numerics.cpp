#include "../src/liquid.hpp"
#include "../src/soft.hpp"
#include "../src/audio.hpp"
#include <cassert>
using namespace rt;

int main(){
    Config c{15,60,60,480,480,1920,12,12,2,13,10,2,480,6,8,48000,8,18,24,.00002,.04,.9,.085,.42,.52,185,.12};
    ImpactAudio audio(c);
    audio.excite(0,32,1.);
    audio.render();
    double level=audio.rms;
    assert(level>0 && audio.peak<1);
    for(int j=0;j<100;j++) audio.render();
    assert(audio.rms<level*1e-4);
    Water water(c);
    water.x[10].x+=.015;
    water.v[5].x=2;
    assert(len(water.force_residual())<1e-10);
    assert(water.compression>0);
    Ball ball(c);
    V x=ball.p+V{.08,0,0}, v{-.7,.18,0};
    const V before=ball.v*ball.mass+v*water.mass;
    assert(ball.contact(x,v,water.mass,.005));
    assert(len(ball.v*ball.mass+v*water.mass-before)<1.e-11);
    assert(std::abs(len(x-ball.p)-.09)<1e-12);
    assert(std::abs(ball.v.x-v.x)<1.e-12);
    Soft soft(c);
    assert(soft.min_ratio()>.999999);
    for(int i=0;i<240;i++) soft.step(1./c.soft_hz,nullptr,nullptr,V{},c.iterations);
    assert(soft.min_ratio()>.95);
    assert(soft.pin_error({})<1e-12);
}
