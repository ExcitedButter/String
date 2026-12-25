#pragma once
#include <cstdlib>

// Opt-in observation only. Read once per process, never alter solver settings.
inline bool h4d_observe_frame(int frame) {
    static const char* directory = std::getenv("H4D_AL_CONTACT_DIR");
    static const int stride = std::getenv("H4D_AL_CONTACT_STRIDE") ? std::atoi(std::getenv("H4D_AL_CONTACT_STRIDE")) : 1;
    static const int first = std::getenv("H4D_AL_CONTACT_FIRST") ? std::atoi(std::getenv("H4D_AL_CONTACT_FIRST")) : 1;
    return directory && stride > 0 && frame >= first && frame % stride == 0;
}
