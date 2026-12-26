// D3Q19 lattice Boltzmann air with a floating, two-mode folded sheet.
// Physical velocities are in m/s. Populations use lattice units and unit
// reference density. The impulse spread is the transpose of interpolation.
#include "timing.cuh"
using V = float3;
#define D __device__ inline
D V operator+(V a, V b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
D V operator-(V a, V b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
D V operator*(V a, float t) {
    return {a.x * t, a.y * t, a.z * t};
}
D float dot(V a, V b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
D V cross(V a, V b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
D V unit(V a) {
    return a * rsqrtf(fmaxf(dot(a, a), 1.e-24f));
}
D void add(V *a, V b) {
    atomicAdd(&a->x, b.x);
    atomicAdd(&a->y, b.y);
    atomicAdd(&a->z, b.z);
}

constexpr int X = 175, Y = 100, Z = 50, N = X * Y * Z, F = 4158;
constexpr int hz = 600, steps = 1440, release = 630;
constexpr float dt = 1.f / hz, dx = .04f, speed = dx * hz * 3, rho = 1.2f,
                air_mass = rho * dx * dx * dx;
__constant__ int3 direction[19] = {{0, 0, 0},  {1, 0, 0},   {-1, 0, 0},  {0, 1, 0},   {0, -1, 0},
                                   {0, 0, 1},  {0, 0, -1},  {1, 1, 0},   {-1, -1, 0}, {1, -1, 0},
                                   {-1, 1, 0}, {1, 0, 1},   {-1, 0, -1}, {1, 0, -1},  {-1, 0, 1},
                                   {0, 1, 1},  {0, -1, -1}, {0, 1, -1},  {0, -1, 1}};
D float weight(int i) {
    return i == 0 ? 1.f / 3 : (i < 7 ? 1.f / 18 : 1.f / 36);
}
struct Frame {
    V c, x, y, z;
    D V rotate(V b) const { return x * b.x + y * b.y + z * b.z; }
    D V local(V b) const { return {dot(x, b), dot(y, b), dot(z, b)}; }
};
struct Sheet {
    int tick;
    Frame pose;
    V v, w;
    float q[2], qdot[2];
    V impulse, torque;
    float modal[2];
    int invalid;
};
struct Panel {
    V p, area;
    // Displacement and x,y gradients for each mode.
    V modes[2];
};
struct Material {
    float mass;
    V inertia[3], inverse[3];
    float inv_modal[4], stiffness[4], jet;
};
struct Sample {
    Frame frame;
    V v, w;
    float q[2];
    V impulse;
    float invalid;
};

__global__ void lattice(const float *in, float *out, V *field, V *reaction, Sheet *s,
                        const Material *mat, bool exchange) {
    int id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= N)
        return;
    int x = id % X, y = (id / X) % Y, z = id / (X * Y);
    bool edge = x == 0 || y == 0 || z == 0 || x == X - 1 || y == Y - 1 || z == Z - 1;
    float f[19], density = 0;
    V u{};
#pragma unroll
    for (int i = 0; i < 19; i++) {
        int3 a = direction[i];
        int j = id - a.x - X * a.y - X * Y * a.z;
        // Ambient reservoirs on the five open sides and a reflecting floor.
        float value;
        if (edge && (unsigned(x - a.x) >= X || unsigned(y - a.y) >= Y || z - a.z >= Z))
            value = 0;
        else if (z == 0 && a.z > 0)
            value = in[(i + (i % 2 ? 1 : -1)) * N + id];
        else
            value = in[i * N + j];
        // Store offsets from equilibrium for a resting initial field.
        f[i] = value;
        density += value;
        u = u + V{float(a.x), float(a.y), float(a.z)} * value;
    }
    density += 1;
    if (exchange) {
        u = u + reaction[id] * (1 / (air_mass * speed));
        reaction[id] = V{};
    }
    u = u * (1 / density);
    if (y == 25 && z == 25 && (x == 22 || x == 18)) {
        // One outlet cell and one intake cell. Match circular volume flux.
        u = V{mat->jet * fminf(1.f, (s->tick + 1) * dt / .1f) / speed, 0, 0};
    }
    float uu = dot(u, u);
    if (!(density > .5f && density < 1.5f && uu < .09f))
        atomicExch(&s->invalid, 1);
    field[id] = u * speed;
#pragma unroll
    for (int i = 0; i < 19; i++) {
        int3 a = direction[i];
        float eu = a.x * u.x + a.y * u.y + a.z * u.z;
        float eq = weight(i) * ((density - 1) + density * (3 * eu + 4.5f * eu * eu - 1.5f * uu));
        out[i * N + id] = f[i] + (eq - f[i]) * (1.f / .56f);
    }
}

__global__ void exchange(const Panel *panels, Sheet *s, const V *field, V *reaction) {
    int id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= F)
        return;
    Panel p = panels[id];
    Frame b = s->pose;
    V delta = p.modes[0] * s->q[0] + p.modes[1] * s->q[1];
    p.p.z += delta.x;
    p.area.x -= delta.y * p.area.z;
    p.area.y -= delta.z * p.area.z;
    V position = b.c + b.rotate(p.p);
    V local = cross(s->w, p.p);
    local.z += p.modes[0].x * s->qdot[0] + p.modes[1].x * s->qdot[1];
    V velocity = s->v + b.rotate(local);
    V r = position * (1 / dx);
    int x = int(floorf(r.x)), y = int(floorf(r.y)), z = int(floorf(r.z));
    if (unsigned(x) >= X - 1 || unsigned(y) >= Y - 1 || unsigned(z) >= Z - 1) {
        atomicExch(&s->invalid, 2);
        return;
    }
    r = r - V{float(x), float(y), float(z)};
    int cell = x + X * y + X * Y * z;
    float w[8];
    V air{};
#pragma unroll
    for (int i = 0; i < 8; i++) {
        w[i] = (i & 1 ? r.x : 1 - r.x) * (i & 2 ? r.y : 1 - r.y) * (i & 4 ? r.z : 1 - r.z);
        air = air + field[cell + (i & 1) + X * ((i >> 1) & 1) + X * Y * (i >> 2)] * w[i];
    }
    V normal = unit(b.rotate(p.area));
    float area = sqrtf(dot(p.area, p.area));
    V slip = air - velocity;
    V J =
        (normal * (dot(normal, slip) * .18f * dx) + slip * (.005f * dt * sqrtf(dot(slip, slip)))) *
        (rho * area);
#pragma unroll
    for (int i = 0; i < 8; i++)
        add(reaction + cell + (i & 1) + X * ((i >> 1) & 1) + X * Y * (i >> 2), J * (-w[i]));
    V body = b.local(J);
    add(&s->impulse, J);

    add(&s->torque, cross(p.p, body));
    for (int i = 0; i < 2; i++)
        atomicAdd(s->modal + i, p.modes[i].x * body.z);
}

D V mul(const V *a, V v) {
    return {dot(a[0], v), dot(a[1], v), dot(a[2], v)};
}
__global__ void integrate(Sheet *s, const Frame *hold, const Material *m, Sample *history) {
    int t = ++s->tick;
    Frame b = s->pose;
    float J[2];
    for (int i = 0; i < 2; i++)
        J[i] =
            s->modal[i] - dt * (m->stiffness[i * 2] * s->q[0] + m->stiffness[i * 2 + 1] * s->q[1]);
    for (int i = 0; i < 2; i++) {
        s->qdot[i] =
            .99f * (s->qdot[i] + m->inv_modal[2 * i] * J[0] + m->inv_modal[2 * i + 1] * J[1]);
        s->q[i] += dt * s->qdot[i];
        s->modal[i] = 0;
    }
    if (t <= release) {
        Frame next = hold[t];
        s->v = (next.c - b.c) * (1 / dt);
        s->w = b.local(cross(b.x, next.x) + cross(b.y, next.y) + cross(b.z, next.z)) * (.5f / dt);
        s->pose = next;
    } else {
        s->v = s->v + s->impulse * (1 / m->mass) + V{0, 0, -9.81f * dt};
        s->w = s->w + mul(m->inverse, s->torque - cross(s->w, mul(m->inertia, s->w)) * dt);
        V angle = b.rotate(s->w) * dt;
        b.x = unit(b.x + cross(angle, b.x));
        b.z = unit(cross(b.x, b.y + cross(angle, b.y)));
        b.y = cross(b.z, b.x);
        b.c = b.c + s->v * dt;
        s->pose = b;
    }
    history[t - 1] = {s->pose, s->v, s->w, {s->q[0], s->q[1]}, s->impulse, float(s->invalid)};
    s->impulse = s->torque = V{};
}

// Project the deepest penetrating vertex, including the nose and keel.
// Apply an inelastic normal impulse and a Coulomb-limited tangential one.
struct Vertex {
    V p;
    float f, g;
};
__global__ void ground(const Vertex *rest, Sheet *s, const Material *m, Sample *history) {
    if (s->tick <= release || s->pose.c.z > .65f)
        return;
    __shared__ float depth[128];
    __shared__ V point[128];
    int i = threadIdx.x;
    Frame frame = s->pose;
    float best = 0;
    V arm{};
    for (int k = i; k < 2963; k += 128) {
        Vertex node = rest[k];
        V p = node.p;
        p.z += node.f * s->q[0] + node.g * s->q[1];
        V world = frame.c + frame.rotate(p);
        bool table = world.x >= .8376531f && world.x <= 2.274494f && world.y >= .114824f &&
                     world.y <= 1.551665f;
        float h = (table ? .4063f : .0625f) + .00005f - world.z;
        if (h > best) {
            best = h;
            arm = p;
        }
    }
    depth[i] = best;
    point[i] = arm;
    __syncthreads();
    for (int n = 64; n > 0; n >>= 1) {
        if (i < n && depth[i + n] > depth[i]) {
            depth[i] = depth[i + n];
            point[i] = point[i + n];
        }
        __syncthreads();
    }
    if (i != 0 || depth[0] <= 0)
        return;
    s->pose.c.z += depth[0];
    arm = point[0];
    float limit = 0;
    for (int k = 0; k < 2; k++) {
        V vel = s->v + frame.rotate(cross(s->w, arm));
        V dir = k == 0 ? V{0, 0, 1} : unit(V{-vel.x, -vel.y, 0});
        V r = cross(arm, frame.local(dir));
        V dw = mul(m->inverse, r);
        float j = fmaxf(0.f, -dot(vel, dir) / (1 / m->mass + dot(r, dw)));
        if (k == 0)
            limit = .5f * j;
        else
            j = fminf(limit, j);
        s->v = s->v + dir * (j / m->mass);
        s->w = s->w + dw * j;
    }
    Sample &saved = history[s->tick - 1];
    saved.frame = s->pose;
    saved.v = s->v;
    saved.w = s->w;
}

int main() {
    auto panels = read_device<Panel>(F);
    auto hold = read_device<Frame>(release + 1);
    auto mat = read_device<Material>(1);
    auto rest = read_device<Vertex>(2963);
    auto s = device<Sheet>(1);
    check(cudaMemcpy(&s->pose, hold, sizeof(Frame), cudaMemcpyDeviceToDevice));
    auto history = device<Sample>(steps);
    auto a = device<float>(19 * N), b = device<float>(19 * N);
    auto field = device<V>(N), reaction = device<V>(N);
    measure(hz, steps, 2, [&](cudaStream_t stream) {
        for (int i = 0; i < 2; i++) {
            exchange<<<(F + 127) / 128, 128, 0, stream>>>(panels, s, field, reaction);
            for (int k = 0; k < 3; k++) {
                lattice<<<(N + 255) / 256, 256, 0, stream>>>(a, b, field, reaction, s, mat, k == 0);
                std::swap(a, b);
            }
            integrate<<<1, 1, 0, stream>>>(s, hold, mat, history);
            ground<<<1, 128, 0, stream>>>(rest, s, mat, history);
        }
    });
    write_device(history, steps);
}
