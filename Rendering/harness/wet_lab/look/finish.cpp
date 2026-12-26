// Single-threaded, in-place Rec.709 finish for aligned 4:2:0 camera windows.
// ISO C++17. The caller owns each frame and uses one Lens per view.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {
using Byte = std::uint8_t;
using std::clamp;
float smooth(float a, float b, float x) {
    const float t = clamp((x - a) / (b - a), 0.f, 1.f);
    return t * t * (3 - 2*t);
}

float curve(float y) {
    // Full-range display codes. Leave headroom for small reflective features.
    constexpr float source[] = {0, 24, 55, 95, 130, 160, 180, 198, 212, 226, 238, 248, 255};
    constexpr float print[]  = {3,  9, 17, 27,  40,  56,  70,  90, 113, 146, 182, 215, 243};
    for (int i = 1; i < 13; ++i)
        if (y <= source[i])
            return print[i-1] + (y-source[i-1]) * (print[i]-print[i-1]) / (source[i]-source[i-1]);
    return 236;
}

struct Lens {
    int w, h;
    std::vector<int> integral;
    std::vector<float> light;
    std::array<float, 256> tone, tint;
    bool macro, dark;

    Lens(int width, int height, bool close, bool low_key)
        : w(width), h(height), integral((w+1)*(h+1)), light(w*h/4), macro(close), dark(low_key) {
        for (int i=0; i<256; ++i) {
            float y = clamp((i-16)*(255.f/219.f), 0.f, 255.f);
            tone[i] = curve(y) + (dark ? 15 * smooth(24,138,y) * (1-smooth(170,248,y)) : 0);
            tint[i] = smooth(0,54,y) * (1-.96f*smooth(88,204,y));
        }
        // Fixed camera-space illumination. No running histogram or auto-exposure.
        for (int j=0; j<h/2; ++j) for (int i=0; i<w/2; ++i) {
            const float x = (4*i+2.f)/w - 1, y = (4*j+2.f)/h - 1;
            const float edge = x*x*.55f + (y-.06f)*(y-.06f);
            const float strip = x-.28f+.34f*y;
            const float key = std::exp(-strip*strip*6.f);
            light[j*w/2+i] = macro ?
                1.025f + .07f*key - .19f*edge - .16f*smooth(.4f,1,-y) :
                .958f + .14f*key - .161f*edge - .16f*smooth(.15f,.86f,-y);
        }
    }

    float local(int x, int y, int r) const {
        const int l=std::max(0,x-r), u=std::max(0,y-r);
        const int b=std::min(h,y+r+1), a=std::min(w,x+r+1);
        const int* top = integral.data()+u*(w+1);
        const int* bottom = integral.data()+b*(w+1);
        return float(bottom[a]-bottom[l]-top[a]+top[l]) / ((a-l)*(b-u));
    }

    void run(Byte *Y, Byte *U, Byte *V, int stride) {
        // Keep each window's neighbourhoods independent, including at the seam.
        for (int j=0; j<h; ++j) {
            int *row=integral.data()+1+(j+1)*(w+1);
            int sum=0;
            for (int i=0; i<w; ++i) {
                sum += Y[j*stride+i];
                row[i] = sum+row[i-w-1];
            }
        }
        for (int j=0; j<h; j+=2) for (int i=0; i<w; i+=2) {
            const int c = j/2*(stride/2)+i/2;
            const float cb=U[c]-128, cr=V[c]-128;
            float sat = std::sqrt(cb*cb+cr*cr);
            float accent = smooth(9,37,sat);
            const float key = light[j/2*(w/2)+i/2];
            float sum=0;
            for (int dy=0; dy<2; ++dy) for (int dx=0; dx<2; ++dx) {
                const int x=i+dx, y=j+dy;
                Byte &sample = Y[y*stride+x];
                const float v = sample;
                const float fine = v-local(x,y,2);
                const float relief = v-local(x,y,macro ? 26 : 15);
                const float micro = clamp(fine,-12.f,12.f)*.25f;
                const float contour = clamp(relief,-20.f,22.f)*.37f;
                // Positive, narrow reflections survive the broad diffuse roll-off.
                const float glint = smooth(150,220,v)*smooth(4,33,relief)*
                                    (1-.68f*accent)*(macro ? 41.f : 29.f);
                float base = tone[sample];
                base += accent * std::min(34.f, std::max(0.f, (v-16)*.86f-base)*.53f);
                const float density = base*key + micro + contour + glint;
                sample = Byte(clamp(16.5f+density*(219.f/255.f), 16.f, 235.f));
                sum += sample;
            }
            const int l = int(sum*.25f);
            // Retain coloured parts, cool the neutral range and ease out at white.
            const float amount = tint[l]*(1-.92f*accent);
            const float gain = (.58f+.20f*accent)*(.37f+.63f*smooth(20,74,l));
            U[c] = Byte(clamp(128.5f + cb*gain + 4.6f*amount, 16.f, 240.f));
            V[c] = Byte(clamp(128.5f + cr*gain - 5.15f*amount, 16.f, 240.f));
        }
    }
};
}

extern "C" {
void* make_lens(int w, int h, int close, int low_key) {
    if (w<2 || h<2 || (w|h)&1 || w>4096 || h>2048) return nullptr;
    try { return new Lens(w,h,close,low_key); } catch (...) { return nullptr; }
}
void free_lens(Lens* lens) { delete lens; }
int finish(Lens* lens, Byte* data, int w, int h, int x, int y) {
    if (!lens || !data || w>8192 || h>8192 || x<0 || y<0 || (x|y|w|h)&1 ||
        w<lens->w || h<lens->h || x>w-lens->w || y>h-lens->h) return -1;
    Byte* u = data+w*h+(y/2)*(w/2)+x/2;
    lens->run(data+y*w+x, u, u+(w*h)/4, w);
    return 0;
}
}
