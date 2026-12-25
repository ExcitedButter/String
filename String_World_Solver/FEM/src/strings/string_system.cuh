#pragma once
// Vibrating strings (doc/strings.md): the harp's strings are one-dimensional bodies with their own time
// integrator, fine-stepped inside every solver step. A string is a chain of nodes under a prestressed
// tension T0 (the geometrically exact stretching force EA (|d| / h0 - 1), which carries the transverse
// waves at c = sqrt(T0 / mu) and the longitudinal ones at sqrt(EA / mu), and the pitch glide of a large
// pluck), Euler-Bernoulli bending EI (the inharmonicity of the stiff string), the frequency-dependent
// loss model of Bilbao's stiff string (2 sigma0 u_t and 2 sigma1 u_txx, fitted by the scene generator
// to the air, material and end losses of the real string), gravity, and a penalty contact with
// Coulomb friction against the keyframed colliders (the hands), which move linearly over the step.
//
// Why a separate integrator: the audible vibration (130-1050 Hz for the harp here) is far above what
// the solver's 2 ms backward-Euler step can carry (it damps anything above ~80 Hz in a few steps), so
// the strings are stepped explicitly (symplectic Euler) at the Courant limit of their longitudinal
// wave, 1-4 us, one CUDA block per string with the nodes in shared memory. The strings touch only
// the colliders named in the config; they are not part of the contact system (no free vertex of the
// solver ever touches them), so the solver sees nothing of them and a scene of colliders and strings
// alone has no linear system to solve.
//
// Output per step: the node positions (strings_<step>.npy), the bridge force of every string sampled
// at the audio rate (the force the first segment exerts on its soundboard anchor, projected on the
// string's pickup direction; the sound of the run is synthesised from it), and per-string statistics.
#include "core/typedef.cuh"
#include "core/device_buffer.cuh"
#include "scene/scene.h"
#include <nlohmann/json_fwd.hpp>
#include <string>
#include <vector>

namespace cs {

// Host record of one string (also what strings_meta.json reports).
struct StringInfo {
    std::string name;
    int first = 0, n = 0;        // node range in the system's numbering
    double length = 0.0;         // speaking length (m)
    double f0 = 0.0;             // design fundamental (Hz), informative
    double tension = 0.0;        // T0 (N)
    double mu = 0.0;             // linear density (kg/m)
    double EA = 0.0;             // axial stiffness (N)
    double EI = 0.0;             // bending stiffness (N m^2)
    double radius = 0.0;         // string radius (m), the contact radius with the config's offset added
    double sigma0 = 0.0;         // frequency-independent loss (1/s)
    double sigma1 = 0.0;         // frequency-dependent loss (m^2/s)
    double dt = 0.0;             // fine step (s)
    int substeps = 0;            // fine steps per solver step
    Vec3 p0 = Vec3::Zero();      // soundboard end (the bridge: the audio pickup)
    Vec3 p1 = Vec3::Zero();      // neck end
    Vec3 pick = Vec3::Zero();    // unit pickup direction (the soundboard normal)
};

class StringSystem {
public:
    // Reads desc.file, builds the strings, selects the colliders' triangles. h = the solver step.
    StringSystem(const Scene& scene, const StringsDesc& desc, double h);
    ~StringSystem();
    StringSystem(const StringSystem&) = delete;
    StringSystem& operator=(const StringSystem&) = delete;

    int n_strings() const;
    int n_nodes() const;
    const std::vector<StringInfo>& strings() const;

    // Advance all strings over one solver step. xc0 / xc1: the scene's vertex positions at the start of
    // the step and the step's targets (all vertices, global numbering); the colliders move linearly.
    void step(const real3* xc0, const real3* xc1);

    // State (node-major xyz, 3 n_nodes doubles).
    void positions(std::vector<double>& x) const;
    void velocities(std::vector<double>& v) const;
    void set_state(const std::vector<double>& x, const std::vector<double>& v);

    // Audio: samples_per_step samples of the bridge force per string per step, two channels (along the pickup, the
    // soundboard normal, and along u x pickup, out of the string plane), sample-major ([sample][string][2], float32),
    // at `rate` Hz. rate 0 = no audio (samples_per_step 1, no data).
    int audio_rate() const;
    int audio_samples_per_step() const;
    const std::vector<float>& audio_last_step() const;

    // Statistics of the last step: strings in contact with a collider, largest transverse displacement
    // from the rest line over all nodes and fine steps (m), and how many times the candidate lists had to
    // grow in this step (a list that overflows is rebuilt with a larger cap, so they are always complete).
    int last_in_contact() const;
    double last_max_amp() const;
    int last_overflow() const;

    // strings_meta.json: the strings, their node ranges and parameters, the audio layout.
    nlohmann::json meta() const;

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace cs
