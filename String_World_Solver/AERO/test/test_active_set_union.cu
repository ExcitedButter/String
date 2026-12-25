// Device active-set union (implementation spec §6.10 step 7) against a host reference that is
// the M1 host merge it replaced: the union of the surviving entries of C with the kept hits
// (sorted, duplicates dropped, keys already in C keep C's record), bitwise, plus the counts;
// run twice for determinism; empty and degenerate inputs; and a timing at compressor scale.
#include <contact/active_set.cuh>
#include <core/cuda_check.h>
#include <core/typedef.cuh>
#include <algorithm>
#include <cstdio>
#include <cstdint>
#include <random>
#include <vector>

namespace {

int failures = 0;
void check(bool ok, const char* what, double got = 0.0, double want = 0.0) {
    if (!ok) { ++failures; std::printf("  FAIL %s (got %.12g, want %.12g)\n", what, got, want); }
    else std::printf("  ok   %s (%.12g)\n", what, got);
}

using key_t = unsigned long long;

struct HostSet {
    std::vector<key_t> key;
    std::vector<unsigned char> type;
    std::vector<int4> idx;
    std::vector<cs::real> xi, lambda;
    std::vector<int> ninact;
    size_t size() const { return key.size(); }
};

struct Case {
    HostSet C;
    std::vector<int> keep_flag;
    std::vector<key_t> cand_key;
    std::vector<unsigned char> cand_type;
    std::vector<int4> cand_idx;
    std::vector<cs::real> cand_xi;
    std::vector<int> cand_keep;
};

key_t make_key(int type, int a, int b) { return (key_t(unsigned(type)) << 60) | (key_t(unsigned(a)) << 30) | key_t(unsigned(b)); }

Case make_case(int n_pairs, int hits, unsigned seed, double p_keep = 0.8, double p_cand_keep = 0.7,
               double p_member = 0.1, double p_dup = 0.1) {
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> vert(0, 1 << 20), ty(0, 3);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    Case c;
    std::vector<key_t> keys;
    while (int(keys.size()) < n_pairs) keys.push_back(make_key(ty(rng), vert(rng), vert(rng)));
    std::sort(keys.begin(), keys.end());
    keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
    for (key_t k : keys) {
        c.C.key.push_back(k);
        c.C.type.push_back((unsigned char)(k >> 60));
        c.C.idx.push_back(make_int4(vert(rng), vert(rng), vert(rng), vert(rng)));
        c.C.xi.push_back(cs::real(u(rng)));
        c.C.lambda.push_back(cs::real(u(rng) * 10.0));
        c.C.ninact.push_back(int(u(rng) * 50));
        c.keep_flag.push_back(u(rng) < p_keep ? 1 : 0);
    }
    for (int j = 0; j < hits; ++j) {
        key_t k;
        int dup = -1;
        if (!keys.empty() && u(rng) < p_member) k = keys[size_t(u(rng) * keys.size()) % keys.size()];
        else if (!c.cand_key.empty() && u(rng) < p_dup) { dup = int(size_t(u(rng) * c.cand_key.size()) % c.cand_key.size()); k = c.cand_key[dup]; }
        else k = make_key(ty(rng), vert(rng), vert(rng));
        c.cand_key.push_back(k);
        c.cand_type.push_back((unsigned char)(k >> 60));
        // a duplicate hit is the same pair reported twice: same indices and offset, as in the
        // solver, so the result cannot depend on which copy the sort keeps
        c.cand_idx.push_back(dup >= 0 ? c.cand_idx[dup] : make_int4(vert(rng), vert(rng), vert(rng), vert(rng)));
        c.cand_xi.push_back(dup >= 0 ? c.cand_xi[dup] : cs::real(u(rng)));
        c.cand_keep.push_back(u(rng) < p_cand_keep ? 1 : 0);
    }
    return c;
}

// The host merge of M1, verbatim in its rules.
HostSet host_reference(const Case& c, int& removed, int& kept, int counts[4]) {
    HostSet a;
    removed = 0;
    for (size_t i = 0; i < c.C.size(); ++i) {
        if (!c.keep_flag[i]) { ++removed; continue; }
        a.key.push_back(c.C.key[i]); a.type.push_back(c.C.type[i]); a.idx.push_back(c.C.idx[i]);
        a.xi.push_back(c.C.xi[i]); a.lambda.push_back(c.C.lambda[i]); a.ninact.push_back(c.C.ninact[i]);
    }
    struct Cand { key_t k; int4 id; cs::real xi; unsigned char type; };
    std::vector<Cand> cands;
    for (size_t j = 0; j < c.cand_key.size(); ++j)
        if (c.cand_keep[j]) cands.push_back({c.cand_key[j], c.cand_idx[j], c.cand_xi[j], c.cand_type[j]});
    std::stable_sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.k < y.k; });
    cands.erase(std::unique(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.k == y.k; }), cands.end());
    kept = int(cands.size());
    HostSet m;
    counts[0] = counts[1] = counts[2] = counts[3] = 0;
    size_t p = 0, q = 0;
    auto push = [&](key_t k, unsigned char t, int4 id, cs::real x, cs::real l, int n) {
        m.key.push_back(k); m.type.push_back(t); m.idx.push_back(id); m.xi.push_back(x); m.lambda.push_back(l);
        m.ninact.push_back(n); ++counts[t & 3];
    };
    while (p < a.size() || q < cands.size()) {
        if (q >= cands.size() || (p < a.size() && a.key[p] <= cands[q].k)) {
            if (q < cands.size() && a.key[p] == cands[q].k) ++q;
            push(a.key[p], a.type[p], a.idx[p], a.xi[p], a.lambda[p], a.ninact[p]);
            ++p;
        } else {
            push(cands[q].k, cands[q].type, cands[q].id, cands[q].xi, cs::real(0), 0);
            ++q;
        }
    }
    return m;
}

struct DeviceRun {
    HostSet out;
    cs::UnionResult r;
    float ms = 0.0f;
};

DeviceRun run_device(cs::ActiveSetUnion& un, const Case& c) {
    cs::DeviceArray<key_t> key(c.C.key);
    cs::DeviceArray<unsigned char> type(c.C.type);
    cs::DeviceArray<int4> idx(c.C.idx);
    cs::DeviceArray<cs::real> xi(c.C.xi), lambda(c.C.lambda);
    cs::DeviceArray<int> ninact(c.C.ninact), keep(c.keep_flag);
    cs::DeviceArray<key_t> ck(c.cand_key);
    cs::DeviceArray<unsigned char> ct(c.cand_type);
    cs::DeviceArray<int4> ci(c.cand_idx);
    cs::DeviceArray<cs::real> cx(c.cand_xi);
    cs::DeviceArray<int> ckeep(c.cand_keep);
    if (c.C.size() == 0) { key.resize(0); type.resize(0); idx.resize(0); xi.resize(0); lambda.resize(0); ninact.resize(0); }
    cudaEvent_t e0, e1;
    CS_CUDA_CHECK(cudaEventCreate(&e0)); CS_CUDA_CHECK(cudaEventCreate(&e1));
    CS_CUDA_CHECK(cudaEventRecord(e0));
    DeviceRun d;
    d.r = un.unite(int(c.C.size()), key, type, idx, xi, lambda, ninact, keep.data(), int(c.cand_key.size()),
                   ck.data(), ct.data(), ci.data(), cx.data(), ckeep.data());
    CS_CUDA_CHECK(cudaEventRecord(e1)); CS_CUDA_CHECK(cudaEventSynchronize(e1));
    CS_CUDA_CHECK(cudaEventElapsedTime(&d.ms, e0, e1));
    key.download(d.out.key); type.download(d.out.type); idx.download(d.out.idx);
    xi.download(d.out.xi); lambda.download(d.out.lambda); ninact.download(d.out.ninact);
    return d;
}

bool same_set(const HostSet& a, const HostSet& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a.key[i] != b.key[i] || a.type[i] != b.type[i] || a.xi[i] != b.xi[i] || a.lambda[i] != b.lambda[i] ||
            a.ninact[i] != b.ninact[i])
            return false;
        if (a.idx[i].x != b.idx[i].x || a.idx[i].y != b.idx[i].y || a.idx[i].z != b.idx[i].z || a.idx[i].w != b.idx[i].w)
            return false;
    }
    return true;
}

void run_case(const char* name, const Case& c, cs::ActiveSetUnion& un, bool print_time = false) {
    std::printf("%s: |C| = %zu, hits = %zu\n", name, c.C.size(), c.cand_key.size());
    int removed = 0, kept = 0, counts[4] = {0, 0, 0, 0};
    const HostSet ref = host_reference(c, removed, kept, counts);
    const DeviceRun d1 = run_device(un, c);
    const DeviceRun d2 = run_device(un, c);
    check(d1.r.n_new == int(ref.size()), "size of the union", d1.r.n_new, double(ref.size()));
    check(same_set(d1.out, ref), "union matches the host reference bitwise");
    check(d1.r.removed == removed, "removed count", d1.r.removed, removed);
    check(d1.r.kept == kept, "kept count", d1.r.kept, kept);
    bool cnt = true;
    for (int t = 0; t < 4; ++t) cnt = cnt && d1.r.counts[t] == counts[t];
    check(cnt, "per-type counts", d1.r.counts[0] + 10 * d1.r.counts[1] + 100 * d1.r.counts[2] + 1000 * d1.r.counts[3],
          counts[0] + 10 * counts[1] + 100 * counts[2] + 1000 * counts[3]);
    check(same_set(d1.out, d2.out) && d2.r.n_new == d1.r.n_new, "second run is identical (deterministic)");
    if (print_time) std::printf("       device union: %.3f ms (second run, warm pool)\n", d2.ms);
}

}  // namespace

int main() {
    cs::ActiveSetUnion un;
    run_case("small", make_case(200, 120, 1), un);
    run_case("empty C", make_case(0, 50, 2), un);
    run_case("no hits", make_case(300, 0, 3), un);
    run_case("everything removed, nothing kept", make_case(100, 40, 4, 0.0, 0.0), un);
    run_case("all hits already members", make_case(500, 200, 5, 1.0, 1.0, 1.0, 0.0), un);
    run_case("all hits duplicates of one another", make_case(50, 400, 6, 0.9, 1.0, 0.0, 0.95), un);
    run_case("compressor scale", make_case(1700000, 200000, 7), un, true);
    run_case("compressor scale, second seed (pool reuse)", make_case(1700000, 250000, 8), un, true);

    std::printf("friction compaction:\n");
    {
        std::mt19937 rng(9);
        std::uniform_real_distribution<double> u(0.0, 1.0);
        const int n = 100000;
        std::vector<int> keep(n);
        std::vector<int4> idx(n);
        std::vector<cs::real4> w(n);
        std::vector<cs::real3> b(2 * n);
        std::vector<cs::real> f(n);
        for (int i = 0; i < n; ++i) {
            keep[i] = u(rng) < 0.3 ? 1 : 0;
            idx[i] = make_int4(i, i + 1, i + 2, i + 3);
            w[i] = cs::real4{cs::real(u(rng)), cs::real(u(rng)), cs::real(u(rng)), cs::real(u(rng))};
            b[2 * i] = cs::make_real3(cs::real(u(rng)), cs::real(u(rng)), cs::real(u(rng)));
            b[2 * i + 1] = cs::make_real3(cs::real(u(rng)), cs::real(u(rng)), cs::real(u(rng)));
            f[i] = cs::real(u(rng));
        }
        cs::DeviceArray<int> dkeep(keep), sel;
        cs::DeviceArray<int4> didx(idx), fi;
        cs::DeviceArray<cs::real4> dw(w), fw;
        cs::DeviceArray<cs::real3> db(b), fb;
        cs::DeviceArray<cs::real> df(f), ff;
        cs::DevicePool pool;
        const int n_fr = cs::compact_friction(n, dkeep.data(), didx.data(), dw.data(), db.data(), df.data(), fi, fw, fb, ff, sel, pool);
        int want = 0;
        for (int k : keep) want += k;
        check(n_fr == want, "friction count", n_fr, want);
        std::vector<int4> hi; std::vector<cs::real4> hw; std::vector<cs::real3> hb; std::vector<cs::real> hf;
        fi.download(hi); fw.download(hw); fb.download(hb); ff.download(hf);
        bool ok = int(hi.size()) == n_fr;
        int j = 0;
        for (int i = 0; i < n && ok; ++i) {
            if (!keep[i]) continue;
            ok = hi[j].x == idx[i].x && hi[j].w == idx[i].w && hw[j].x == w[i].x && hw[j].w == w[i].w &&
                 hb[2 * j].x == b[2 * i].x && hb[2 * j + 1].z == b[2 * i + 1].z && hf[j] == f[i];
            ++j;
        }
        check(ok, "compacted friction records match, in order");
    }

    std::printf(failures ? "test_active_set_union: %d FAILURES\n" : "test_active_set_union: OK\n", failures);
    return failures ? 1 : 0;
}
