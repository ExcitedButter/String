// Keep one CUDA context for a sequence of otherwise independent cs_run jobs.
// Each call builds a new native RunSession and loads its own checkpoint.
#include <solver/run.h>
#include <core/version.h>
#include <spdlog/spdlog.h>
#include <cstdio>
#include <exception>
#include <iostream>
#include <string>

int main() {
    std::string path;
    while (std::getline(std::cin, path)) {
        int status = 1;
        try {
            spdlog::info("contact_solver {}", cs::version_string());
            status = cs::run_simulation_file(path, cs::RunOptions{});
        } catch (const std::exception& e) {
            spdlog::error("fatal: {}", e.what());
        }
        std::fflush(nullptr);
        std::cout << "\nSTRING_SEGMENT_EXIT " << status << std::endl;
        if (status != 0) return status;
    }
    return 0;
}
