#pragma once
#include "common.cuh"
#include "axis.h"
#include "couple/ledger.h"
namespace rt {
struct AirStats {
    double speed = 0., adv_cfl = 0., pressure = 0., bound = 0., divergence = 0., rounded = 0., jeterr = 0.,
           flux = 0., probe = 0., dye = 0., predictor = 0.;
    int n = 0, ns = 0, solid = 0, particles = 0, nout = 0, first_iters = 0, second_iters = 0;
};
struct Kinematics {
    V x, v, mid;
    double speed, motion, toi, maxaxis;
};
struct Air {
    struct Impl;
    Impl *p;
    AirStats obs{};
    Kinematics card{};
    explicit Air(const Scene &scene, Matrix &m, State st);
    Air(const Air &) = delete;
    Air &operator=(const Air &) = delete;
    ~Air();
    void lift(State st, double t);
    bool robin(State st, couple::LedgerRow &row);
    void commit(State st, couple::LedgerRow &row);
};
} // namespace rt
