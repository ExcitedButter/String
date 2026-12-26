// Inextensible elastic strips with active contact in the shuffle cross-section.
#include "timing.cuh"
constexpr int C = 54, H = 27, L = 8, N = C * L, steps = 3630, substeps = 3, iterations = 54;
constexpr float dt = .002f / substeps, gap = .00023f, floor_z = .00505f;
using P = float2;
#define D __device__ inline
D P operator+(P a, P b) {
    return {a.x + b.x, a.y + b.y};
}
D P operator-(P a, P b) {
    return {a.x - b.x, a.y - b.y};
}
D P operator*(P a, float u) {
    return {a.x * u, a.y * u};
}
D float dot(P a, P b) {
    return a.x * b.x + a.y * b.y;
}
D float clamp(float a, float b) {
    return fmaxf(-b, fminf(a, b));
}
D P unit(P a) {
    return a * rsqrtf(fmaxf(1.e-18f, dot(a, a)));
}
D P mix(P a, P b, float u) {
    return a + (b - a) * u;
}
// Accumulate contact corrections as integers (0.1 nm units) to avoid
// order-dependent roundoff in the two symmetric piles.
D void push(int2 &p, P d) {
    atomicAdd(&p.x, __float2int_rn(1.e10f * d.x));
    atomicAdd(&p.y, __float2int_rn(1.e10f * d.y));
}
struct Hand {
    P thumb;
    float palm, padding;
    float3 pad[17];
};
struct Shape {
    float length[L], inv[L], filter[3][L][L];
};
struct State {
    P position[N], velocity[N];
    float arrival[C];
    int tick;
};

// Project a node against a segment of a neighbouring strip. The two
// piles acquire a local vertical order as their free ends start to overlap.
D void contact(int i, int c, int above, const P *p, const P *prev, const float *w, int2 *delta) {
    int j = c * L;
    float dir = c < H ? -1.f : 1.f;
    float x = p[i].x;
    if ((x - p[j].x) * dir < -.00035f || (x - p[j + L - 1].x) * dir > .00035f)
        return;
#pragma unroll
    for (int n = 4; n > 0; n /= 2)
        if ((x - p[j + n].x) * dir > 0)
            j += n;
    j = min(j, c * L + L - 2);
    P edge = p[j + 1] - p[j];
    P tangent = unit(edge);
    P normal = P{-tangent.y, tangent.x} * (dir * above);
    float depth = gap - dot(p[i] - p[j], normal);
    if (depth <= 0)
        return;
    float t = fminf(1.f, fmaxf(0.f, dot(p[i] - p[j], edge) / fmaxf(1.e-14f, dot(edge, edge))));
    float u = 1 - t;
    float mass = w[i] + w[j] * u * u + w[j + 1] * t * t;
    if (mass <= 0)
        return;
    P diff = p[i] - prev[i] - mix(p[j] - prev[j], p[j + 1] - prev[j + 1], t);
    P correction =
        (normal * fminf(depth, .0004f) - tangent * clamp(dot(diff, tangent), .02f * depth)) *
        (.38f / mass);
    push(delta[i], correction * w[i]);
    push(delta[j], correction * (-u * w[j]));
    push(delta[j + 1], correction * (-t * w[j + 1]));
}

D P slide(P p, P previous, P direction, float penetration, float friction) {
    P tangent = P{-direction.y, direction.x};
    return p + direction * penetration -
           tangent * clamp(dot(p - previous, tangent), friction * penetration);
}

__global__ void advance(State *s, const Shape *shape, const P *targets, const Hand *hands,
                        int sub) {
    int i = threadIdx.x, c = i / L, k = i % L, base = i - k, side = c / H;
    __shared__ P p[N], prev[N];
    __shared__ int2 delta[N];
    __shared__ float w[N];
    __shared__ float arrival[C];
    int frame = s->tick;
    if (i < C)
        arrival[i] = s->arrival[i];
    P q = s->position[i], v = s->velocity[i];
    int fixed = int(frame < 550) + int(frame < 450);
    w[i] = k < fixed ? 0.f : shape->inv[k];
    // Hand support planes and target locations are linear in the rig time.
    float dir = side ? 1.f : -1.f;
    float alpha = float(sub) / substeps;
    int hi = frame * 2 + side;
    Hand a = hands[hi], b = hands[hi + 2];
    int opp = frame * 2 + 1 - side;
    float other = mix({hands[opp].palm, 0}, {hands[opp + 2].palm, 0}, alpha).x;
    P thumb = mix(a.thumb, b.thumb, alpha);
    float boundary[17];
    for (int j = 0; j < 17; j++)
        boundary[j] = a.pad[j].z + alpha * (b.pad[j].z - a.pad[j].z);
    float palm = a.palm + alpha * (b.palm - a.palm);
    prev[i] = q;
    P pred = q + (v + P{0, -9.81f * dt}) * dt;
    if (k < fixed) {
        int index = (frame * C + c) * 2 + k;
        pred = mix(targets[index], targets[index + C * 2], alpha);
    }
    p[i] = pred;
    __syncthreads();
    // Backward Euler curvature solve. Rows of the three small inverses
    // differ by how many columns the hand still prescribes.
    P smooth{};
    for (int j = 0; j < L; j++)
        smooth = smooth + (p[base + j] - pred) * shape->filter[fixed][k][j];
    __syncthreads();
    p[i] = pred + smooth;
    delta[i] = int2{};
    __syncthreads();
    // Merge the two stacks by the time each edge reaches the centre.
    // Retain the within-stack order even when the tips are curved.
    if (i < 2) {
        float last = 0;
        for (int j = i * H; j < (i + 1) * H; j++) {
            P tip = p[j * L];
            float distance = (i ? tip.x : -tip.x);
            if (arrival[j] == 0 && distance < .001f && (j == i * H || arrival[j - 1] > 0)) {
                float time = frame + alpha + (distance - .001f) * 100;
                arrival[j] = fmaxf(last + .0005f, time);
            }
            last = arrival[j] > 0 ? arrival[j] : frame + alpha;
        }
    }
    __syncthreads();
    int below = -1, above = -1;
    if (arrival[c] > 0) {
        for (int j = 0; j < H; j++) {
            int other = j + (1 - side) * H;
            if (arrival[other] == 0)
                break;
            if (arrival[c] > arrival[other] || (arrival[c] == arrival[other] && side))
                below = other;
            else {
                above = other;
                break;
            }
        }
    }
    for (int it = 0; it < iterations; it++) {
        for (int color = 0; color < 2; color++) {
            if (k < L - 1 && (k % 2) == color && (w[i] + w[i + 1]) > 0) {
                P e = p[i + 1] - p[i];
                // A strip is a height field. Project length and enforce
                // positive run together so the contact map stays regular.
                P tangent = unit(e);
                if (tangent.x * dir < .20f)
                    tangent = {.20f * dir, copysignf(sqrtf(.96f), e.y)};
                P corr = (e - tangent * shape->length[k]) * (1.f / (w[i] + w[i + 1]));
                p[i] = p[i] + corr * w[i];
                p[i + 1] = p[i + 1] - corr * w[i + 1];
            }
            __syncthreads();
        }
        if (c % H > 0)
            contact(i, c - 1, 1, p, prev, w, delta);
        if (c % H < H - 1)
            contact(i, c + 1, -1, p, prev, w, delta);
        if (below >= 0)
            contact(i, below, 1, p, prev, w, delta);
        if (above >= 0)
            contact(i, above, -1, p, prev, w, delta);
        __syncthreads();
        P z = p[i] + P{float(delta[i].x), float(delta[i].y)} * 1.e-10f;
        delta[i] = int2{};
        if (k >= fixed) {
            if (z.y < floor_z)
                z = slide(z, q, {0, 1}, floor_z - z.y, .5f);
            if ((z.x - palm) * dir > 0 && z.y < .10f)
                z = slide(z, q + P{(b.palm - a.palm) / substeps, 0}, {-dir, 0}, dir * (z.x - palm),
                          .8f);
            if ((other - z.x) * dir > 0 && z.y < .10f)
                z = slide(z, q + P{(hands[opp + 2].palm - hands[opp].palm) / substeps, 0}, {dir, 0},
                          dir * (other - z.x), .8f);
            P r = z - thumb;
            if (dot(r, r) < .0005f) {
                P normal{};
                float max_dist = -1;
                for (int j = 0; j < 17; j++) {
                    P n = {a.pad[j].x, a.pad[j].y};
                    float dist = dot(z, n) - boundary[j];
                    if (dist > max_dist) {
                        max_dist = dist;
                        normal = n;
                    }
                }
                if (max_dist < .00005f)
                    z = slide(z, q + (b.thumb - a.thumb) * (1.f / substeps), normal,
                              .00005f - max_dist, .7f);
            }
        }
        p[i] = z;
        __syncthreads();
    }
    v = (p[i] - q) * (.995f / dt);
    q = p[i];
    __syncthreads();
    if (i < C)
        s->arrival[i] = arrival[i];
    s->position[i] = q;
    s->velocity[i] = v;
}

constexpr float margin = .000112f;
// Residual contact pass for all 1,431 pairs. Walk each pile from the bottom,
// merging in order of arrival. A segment's maximum height deficit occurs at
// a breakpoint or an endpoint. Include a square offset around the other edge.
D float deficit(P a, P b, P c, P d) {
    if (a.x > b.x) {
        P t = a;
        a = b;
        b = t;
    }
    if (c.x > d.x) {
        P t = c;
        c = d;
        d = t;
    }
    if (a.x > d.x + margin || b.x < c.x - margin || fminf(a.y, b.y) > fmaxf(c.y, d.y) + margin)
        return 0;
    float m = (d.y - c.y) / (d.x - c.x);
    float n = (b.y - a.y) / (b.x - a.x);
    float offset = copysignf(margin, m);
    float left = fmaxf(a.x, c.x - margin), right = fminf(b.x, d.x + margin);
    float corner = fminf(right, fmaxf(left, (m > 0 ? d.x : c.x) - offset));
    float height = 0;
#pragma unroll
    for (int k = 0; k < 3; k++) {
        float x = k == 0 ? left : (k == 1 ? right : corner);
        float y = c.y + m * (fminf(d.x, fmaxf(c.x, x + offset)) - c.x);
        height = fmaxf(height, y + margin - (a.y + n * (x - a.x)));
    }
    return height;
}

__global__ void stack(State *s, P *history, bool last) {
    int i = threadIdx.x, c = i / L, k = i % L;
    __shared__ P p[N];
    __shared__ int sorted[C];
    __shared__ float rise[N];
    p[i] = s->position[i];
    if (i == 0) {
        int a = 0, b = H;
        for (int j = 0; j < C; j++) {
            bool left =
                b == C || (a < H && (s->arrival[b] == 0 ||
                                     (s->arrival[a] > 0 && s->arrival[a] <= s->arrival[b])));
            sorted[j] = left ? a++ : b++;
        }
    }
    __syncthreads();
    bool active = true;
    for (int j = 0; j < C - 1; j++) {
        int other = sorted[j];
        float adjust = 0;
        if (active && c != other && k < L - 1) {
            P a = p[i], b = p[i + 1];
            for (int l = 0; l < L - 1; l++) {
                int h = other * L + l;
                adjust = fmaxf(adjust, deficit(a, b, p[h], p[h + 1]));
            }
        }
        rise[i] = adjust;
        __syncthreads();
        if (c == other)
            active = false;
        if (active)
            p[i].y += fmaxf(adjust, k == 0 ? 0 : rise[i - 1]);
        __syncthreads();
    }
    float lift = p[i].y - s->position[i].y;
    if (lift > 0)
        s->velocity[i].y += fminf(lift / dt, fmaxf(-s->velocity[i].y, 0.f));
    s->position[i] = p[i];
    if (last) {
        history[s->tick * N + i] = p[i];
        __syncthreads();
        if (i == 0)
            ++s->tick;
    }
}
// Offline validation, independent of the contact projection. The strips
// have identical spans, so 2D segment distances are the surface distances.
D float det(P a, P b) {
    return a.x * b.y - a.y * b.x;
}
D float distance2(P p, P a, P b) {
    P edge = b - a;
    float u = fminf(1.f, fmaxf(0.f, dot(p - a, edge) / dot(edge, edge)));
    P d = p - (a + edge * u);
    return dot(d, d);
}

__global__ void clearance(const P *history, float *result) {
    int frame = blockIdx.x, i = blockIdx.y;
    int j = threadIdx.x;
    __shared__ float min2[64];
    float best = 1;
    if (i < j && j < C) {
        const P *a = history + frame * N + i * L;
        const P *b = history + frame * N + j * L;
        for (int u = 0; u < L - 1; u++) {
            for (int v = 0; v < L - 1; v++) {
                P p = a[u], q = a[u + 1], r = b[v], s = b[v + 1];
                if (det(q - p, r - p) * det(q - p, s - p) < 0 &&
                    det(s - r, p - r) * det(s - r, q - r) < 0)
                    best = 0;
                best = fminf(best, fminf(distance2(p, r, s), distance2(q, r, s)));
                best = fminf(best, fminf(distance2(r, p, q), distance2(s, p, q)));
            }
        }
    }
    min2[j] = best;
    __syncthreads();
    for (int n = 32; n > 0; n /= 2) {
        if (j < n)
            min2[j] = fminf(min2[j], min2[j + n]);
        __syncthreads();
    }
    if (j == 0)
        result[frame * (C - 1) + i] = sqrtf(min2[0]);
}

static_assert(sizeof(Hand) == 56 * sizeof(float));
int main() {
    auto s = device<State>(1);
    auto initial = read_device<P>(N);
    check(cudaMemcpy(s->position, initial, sizeof(P) * N, cudaMemcpyDeviceToDevice));
    auto shape = read_device<Shape>(1);
    auto targets = read_device<P>((steps + 1) * C * 2);
    auto hands = read_device<Hand>((steps + 1) * 2);
    auto history = device<P>(steps * N);
    measure(500, steps, 1, [&](cudaStream_t stream) {
        for (int sub = 1; sub <= substeps; sub++) {
            advance<<<1, N, 0, stream>>>(s, shape, targets, hands, sub);
            stack<<<1, N, 0, stream>>>(s, history, sub == substeps);
        }
    });
    write_device(history, steps * N);
    auto distances = device<float>(steps * (C - 1));
    clearance<<<dim3(steps, C - 1), 64>>>(history, distances);
    check(cudaGetLastError());
    write_device(distances, steps * (C - 1));
}
