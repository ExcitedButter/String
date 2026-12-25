// aero_canary [--root DIR]: S7's canary (canary.h); prints its JSON as the last line. Exit 1 with the error on failure.
#include "canary.h"
#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

int main(int argc, char** argv) {
    std::string root = CS_SOURCE_ROOT;
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], "--root") == 0 && i + 1 < argc) root = argv[++i];
    try {
        std::printf("%s\n", canary::to_json(canary::run(root)).c_str());
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "aero_canary: %s\n", e.what());
        return 1;
    }
}
