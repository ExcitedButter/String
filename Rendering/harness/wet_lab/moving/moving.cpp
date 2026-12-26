// Fixed camera compositing with a cached static beauty pass.
// Compile this translation unit by itself with the parent directory on the include path.
#include "optics.cpp"
#include <utility>

namespace {
struct Receiver {
    int x, y;
    V point, normal;
    float metal;
};

struct Cache {
    vector<Receiver> visible;
    V camera[4];
    int width = 0, height = 0;
    float clip = 0, unit = 1;
};
Cache cache;

bool valid(V v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

V direction(const V* camera, float x, float y) {
    return camera[1] + camera[2]*x + camera[3]*y;
}

V surface_normal(const RTCRayHit& h, V d) {
    const auto& part = parts[h.hit.instID[0]];
    const auto* p = &part.corners[3*h.hit.primID];
    V n = part.pose.normal(p[0]*(1-h.hit.u-h.hit.v) + p[1]*h.hit.u + p[2]*h.hit.v);
    return n.dot(d)>0.f ? n*(-1.f) : n;
}

Surface material_at(const RTCRayHit& h) {
    const auto& part = parts[h.hit.instID[0]];
    return pal[part.slots[h.hit.primID]];
}

float blocked(V p, V d, float distance, unsigned mask) {
    const float reach = distance * cache.unit;
    auto h = query(p, d, mask, .0001f*cache.unit, reach);
    return found(h) ? 1.f-h.ray.tfar/reach : 0.f;
}

// Smooth rectangular reflections. The diffuse lobes share these light directions.
V sky(V d, float rough) {
    float u=d.x, v=d.y, w=d.z;
    float broad = bell(u+.52f,.05f+rough*.25f)*bell(v+.40f,.18f+rough*.22f)*clamp1(w*2);
    float hair = bell(v-.62f,.004f+rough*.045f)*clamp1(w*2);
    float side = bell(u-.88f,.006f+rough*.05f)*clamp1(w*3+.2f);
    float front = bell(v+.87f,.04f+rough*.08f)*clamp1(w*2+.4f);
    return V{.084f,.116f,.16f}*(1+.59f*w) +
           V{.86f,.94f,1.f}*((broad*1.4f+hair*1.38f+side*1.8f+front*.55f)*(1.28f-.84f*rough));
}

V beauty(V eye, V d, const RTCRayHit& h, int level=0) {
    if (!found(h)) return V{.095f,.12f,.145f};
    auto m = material_at(h);
    V pos=eye+d*h.ray.tfar, n=surface_normal(h,d), q=pos+n*(.0001f*cache.unit);
    V a=V{-.86f,-.62f,1.19f}.norm(), b=V{.26f,.8f,1.03f}.norm(), c=V{.88f,-.13f,.53f}.norm();
    float ao=1.f, key=clamp1(n.dot(a)), rim=clamp1(n.dot(b)), edge=clamp1(n.dot(c));
    if (!level) {
        ao -= .30f*blocked(q,n,.059f,2)+.20f*blocked(q,(n+a*.85f).norm(),.07f,2)
            + .18f*blocked(q,(n+b*.86f).norm(),.062f,2);
        if (key>.02f) key*=1-.68f*blocked(q,a,.4f,2);
        if (rim>.02f) rim*=1-.68f*blocked(q,b,.4f,2);
    }
    float facing=clamp1(-n.dot(d)), fr=powf(1.f-facing,4);
    V refl=d+n*(2.f*facing);
    V spec=sky(refl,m.roughness);
    V diff=m.color*V{.74f,.88f,1.f}*((.17f+.082f*n.z+.52f*key+.24f*rim+.14f*edge)*ao);
    V col=mix(diff,m.color*spec*(.88f*ao),m.metal)+spec*((.046f+.28f*fr)*ao)+m.color*m.light*.5f;
    if (m.glass>.02f && level<3) {
        auto next=query(pos,d,2,.00005f*cache.unit);
        col=mix(col,beauty(pos,d,next,level+1),m.glass*(1-.77f*fr))+spec*.028f;
    }
    return col;
}

// Project all eight corners of each moving instance's local bounds. Perspective
// projection is convex in front of the eye. When the bounds intersect the eye
// plane we must retain the entire frame. The one-pixel guard covers the AA taps.
using Span = pair<int, int>;
vector<Span> moving_spans(int width, int height) {
    vector<Span> spans(height, Span{width, 0});
    const V* c = cache.camera;
    const V depth = c[2].cross(c[3]);
    const V right = c[3].cross(c[1]);
    const V down = c[1].cross(c[2]);
    const float det = depth.dot(c[1]);
    for (const auto& part : parts) {
        if (part.mask != 2) continue;
        RTCBounds b;
        rtcGetSceneBounds(part.scene, &b);
        float left = float(width), top = float(height), end = 0, bottom = 0;
        for (int k=0; k<8; ++k) {
            V p = part.pose.point({k&1 ? b.upper_x : b.lower_x,
                                   k&2 ? b.upper_y : b.lower_y,
                                   k&4 ? b.upper_z : b.lower_z}) - c[0];
            float z = depth.dot(p);
            if (!(z/det > 1e-6f)) return vector<Span>(height, Span{0, width});
            float x = right.dot(p)/z, y = down.dot(p)/z;
            if (!isfinite(x) || !isfinite(y)) return vector<Span>(height, Span{0, width});
            left = min(left, x-1.f);
            top = min(top, y-1.f);
            end = max(end, x+1.f);
            bottom = max(bottom, y+1.f);
        }
        int x0 = int(max(0.f, left)), x1 = int(ceilf(min(float(width), end)));
        int y0 = int(max(0.f, top)), y1 = int(ceilf(min(float(height), bottom)));
        if (x1 <= x0) continue;
        for (int y=y0; y<y1; ++y) {
            spans[y].first = min(spans[y].first, x0);
            spans[y].second = max(spans[y].second, x1);
        }
    }
    return spans;
}

float display(float x) {
    x=max(0.f,x);
    return 255.f*clamp1(powf(x/(1.08f+x*.91f),.498f));
}
}  // namespace

extern "C" void moving_reset() {
    cache = Cache{};
}

// The caller supplies the world-space region where shadows and reflections matter.
// No geometry changes are made. The cache holds a copy of the lens vectors.
extern "C" int moving_prepare(int w, int h, const V* camera, float clip,
                              float units_per_metre, const V* bounds) {
    moving_reset();
    if (!camera || !bounds || w<1 || h<1 || w>8192 || h>8192 || !scene ||
        parts.empty() || pal.empty() || !isfinite(clip) || clip<0 ||
        !isfinite(units_per_metre) || units_per_metre<=0) return -1;
    V lo=bounds[0], hi=bounds[1];
    if (!valid(lo) || !valid(hi) || lo.x>=hi.x || lo.y>=hi.y || lo.z>=hi.z) return -1;
    for (int k=0;k<4;k++) if (!valid(camera[k])) return -1;
    V cross=camera[2].cross(camera[3]);
    if (fabsf(cross.dot(camera[1]))<1e-16f) return -1;
    for (const auto& p:parts) if (p.mask==1 || p.mask>3) return -1;
    cache.width=w;
    cache.height=h;
    cache.unit=units_per_metre;
    cache.clip=clip;
    copy_n(camera,4,cache.camera);
    vector<vector<Receiver>> rows(h);
    #pragma omp parallel for num_threads(threads) schedule(dynamic,8)
    for (int y=0;y<h;y++) for (int x=0;x<w;x++) {
        V u=direction(camera,x,y), d=u.norm();
        auto hit=query(camera[0],d,1,clip*sqrtf(u.dot(u)));
        if (!found(hit)) continue;
        V p=camera[0]+d*hit.ray.tfar;
        if (p.x<lo.x || p.x>hi.x || p.y<lo.y || p.y>hi.y || p.z<lo.z || p.z>hi.z) continue;
        V n=surface_normal(hit,d);
        rows[y].push_back({x,y,p+n*(.00012f*cache.unit),n,material_at(hit).metal});
    }
    for (auto& row:rows) cache.visible.insert(cache.visible.end(),row.begin(),row.end());
    return int(cache.visible.size());
}

// Start from a fresh packed RGB8 copy of the static image on each call.
extern "C" int moving_paint(int w, int h, unsigned char* image, size_t bytes,
                            int aa, float gain) {
    if (!image || w<=0 || h<=0 || w!=cache.width || h!=cache.height ||
        bytes!=size_t(w)*h*3 || !isfinite(gain) || gain<=0 ||
        (aa!=1 && aa!=2 && aa!=4 && aa!=8) || parts.empty()) return -1;
    const V* camera=cache.camera;
    const V eye=camera[0];
    const V key=V{-.86f,-.62f,1.25f}.norm(), fill=V{.25f,.8f,1.f}.norm(), side=V{.8f,-.18f,.64f}.norm();
    #pragma omp parallel for num_threads(threads) schedule(static)
    for (int i=0;i<int(cache.visible.size());i++) {
        const auto& r=cache.visible[i];
        auto p=r.point, n=r.normal;
        auto pix=image+3*(r.x+w*r.y);
        float occl=blocked(p,n,.062f,4)*.29f;
        occl+=blocked(p,key,.3f,4)*.12f+blocked(p,fill,.22f,4)*.091f+blocked(p,side,.19f,4)*.07f;
        if (n.z>.8f && r.metal>.42f) {
            V d=(p-eye).norm(), refl=d-n*(2*n.dot(d));
            const float limit=.6f*cache.unit;
            auto bounce=query(p,refl,4,.0001f*cache.unit,limit);
            if (found(bounce)) {
                auto light=beauty(p,refl,bounce,1);
                float f=.29f*(1-bounce.ray.tfar/limit);
                int j=0;
                for (float a:{light.x,light.y,light.z}) {
                    pix[j]=uint8_t(pix[j]*(1-f)+f*display(gain*a)+.5f);
                    ++j;
                }
            }
        }
        if (occl>.001f) for (int j=0;j<3;++j) pix[j]=uint8_t(pix[j]*(1.f-occl)+.5f);
    }
    const auto spans = moving_spans(w, h);
    #pragma omp parallel for num_threads(threads) schedule(dynamic,6)
    for (int y=0;y<h;y++) for (int x=spans[y].first;x<spans[y].second;x++) {
        int used=0;
        V color{};
        for (int k=0;k<aa;k++) {
            float dx=aa==1?0:((k*3+1)%aa+.5f)/aa-.5f;
            float dy=aa==1?0:(k+.5f)/aa-.5f;
            V u=direction(camera,x+dx,y+dy), d=u.norm();
            float near=cache.clip*sqrtf(u.dot(u));
            auto hit=query(eye,d,4,near);
            if (!found(hit)) continue;
            float stop=hit.ray.tfar-.00005f*cache.unit;
            if (stop>near && found(query(eye,d,1,near,stop))) continue;
            color=color+beauty(eye,d,hit);
            used++;
        }
        if (!used) continue;
        auto pix=image+3*(x+y*w);
        color=color*(gain/used);
        int j=0;
        for (float chan:{color.x,color.y,color.z}) {
            pix[j]=uint8_t((pix[j]*(aa-used)+display(chan)*used)/aa+.5f);
            j++;
        }
    }
    return 0;
}
