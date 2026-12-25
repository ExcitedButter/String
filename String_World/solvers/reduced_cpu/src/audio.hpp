#pragma once
#include "common.hpp"

namespace rt {
// Discrete response of a bank of damped oscillators to contact impulses.
// State carries across control blocks. A constant load produces no tone.
struct ImpactAudio {
    struct Resonator {
        double c, r2, gain;
        double y=0, older=0;
        double step(double impulse) {
            const double z=c*y-r2*older+gain*impulse;
            older=y;
            return y=z;
        }
    };
    vector<Resonator> modes;
    vector<float> samples;
    vector<double> excitation;
    std::uint64_t count=0;
    double peak=0, rms=0;
    explicit ImpactAudio(const Config& c):samples(c.sample_rate/c.hz),excitation(samples.size()) {
        constexpr double ratios[]={1.,1.57,2.31,3.14,4.64,6.18,8.03,10.1};
        for(int i=0;i<c.audio_modes;++i) {
            const double a=2*pi*c.fundamental*ratios[i]/c.sample_rate;
            const double r=std::exp(-(1.+.18*i)/(c.decay*c.sample_rate));
            modes.push_back({2*r*std::cos(a),r*r,.48*std::sin(a)/(1.+i)});
        }
    }
    void excite(int substep,int steps,double impulse) {
        excitation[std::size_t(substep)*samples.size()/steps]+=impulse;
    }
    void render() {
        double power=0;
        for(std::size_t i=0;i<samples.size();++i) {
            double out=0;
            for(auto& mode:modes) out+=mode.step(excitation[i]);
            excitation[i]=0;
            samples[i]=float(std::tanh(out));
            power+=double(samples[i])*samples[i];
            peak=max(peak,std::abs(double(samples[i])));
        }
        rms=std::sqrt(power/samples.size());
        count+=samples.size();
        if(!std::isfinite(rms)) throw std::runtime_error("non-finite modal output");
    }
};
} // namespace rt
