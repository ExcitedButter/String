#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace rt {
using std::max;
using std::min;
using std::vector;
constexpr double pi = 3.14159265358979323846;
struct V {
    double x=0, y=0, z=0;
    double operator[](int i) const { return i==0 ? x : i==1 ? y : z; }
    double& operator[](int i) { return i==0 ? x : i==1 ? y : z; }
    V operator+(V b) const { return {x+b.x,y+b.y,z+b.z}; }
    V operator-(V b) const { return {x-b.x,y-b.y,z-b.z}; }
    V operator*(double c) const { return {x*c,y*c,z*c}; }
    V operator/(double c) const { return *this*(1./c); }
    V& operator+=(V b) { return *this=*this+b; }
    V& operator-=(V b) { return *this=*this-b; }
    V& operator*=(double a) { return *this=*this*a; }
};
inline double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline V cross(V a,V b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
inline double norm2(V a) { return dot(a,a); }
inline double len(V a) { return std::sqrt(norm2(a)); }
inline bool valid(V a) { return std::isfinite(norm2(a)); }
constexpr V gravity{0,0,-9.81};
enum Mode { GAS=1, LIQUID=2, RIGID=4, SOFT=8, SOLID=16, AUDIO=32 };
struct Config {
    int mask, hz, air_hz, soft_hz, rigid_hz, water_hz;
    int grid, poisson, water_scale, sheet_n, iterations, geometry;
    int solid_hz, solid_n, solid_iterations, sample_rate, audio_modes;
    double sound, viscosity, compliance, bend, damping, radius, mass, restitution, fundamental, decay;
};
struct Controls {
    double wind, tank_accel;
    V force, pin_offset;
};
} // namespace rt
