// NVTX v3 ranges of S7's instrument (doc/aero-s7-performance-spec.md section 4.4), in one domain, "S7". AIR_NVTX_RANGE("name") opens a
// range until the end of the enclosing scope. Header-only (the toolkit's <nvtx3/nvToolsExt.h>): it includes no Cirrus and no
// contact_solver header, so the C++17 air and the C++20 shell and driver both include it (section 9.1). A range costs tens of ns
// without a tool attached; the ranges stay in the release build.
//
// A range that must end before its scope does (a part of a function whose declarations outlive the part) is a
// std::optional<air::NvtxRange>: constructed in place where the part starts, emplace() for the next part (the previous range ends
// first), reset() where the part ends; its destructor ends it on any other way out.
#pragma once
#include <nvtx3/nvToolsExt.h>
#include <optional>

namespace air {

inline nvtxDomainHandle_t NvtxDomain() {
    static const nvtxDomainHandle_t domain = nvtxDomainCreateA("S7");
    return domain;
}

class NvtxRange {
public:
    explicit NvtxRange(const char* name) {
        nvtxEventAttributes_t a = {};
        a.version = NVTX_VERSION;
        a.size = NVTX_EVENT_ATTRIB_STRUCT_SIZE;
        a.messageType = NVTX_MESSAGE_TYPE_ASCII;
        a.message.ascii = name;
        nvtxDomainRangePushEx(NvtxDomain(), &a);
    }
    ~NvtxRange() { nvtxDomainRangePop(NvtxDomain()); }
    NvtxRange(const NvtxRange&) = delete;
    NvtxRange& operator=(const NvtxRange&) = delete;
};

// "sweep 0" .. "sweep 16" (the coupled step's sweep ranges; k_max is at most 16 in every committed scene), "sweep" past them
inline const char* SweepRangeName(int k) {
    static const char* const names[] = {"sweep 0", "sweep 1", "sweep 2", "sweep 3", "sweep 4", "sweep 5", "sweep 6", "sweep 7", "sweep 8",
                                        "sweep 9", "sweep 10", "sweep 11", "sweep 12", "sweep 13", "sweep 14", "sweep 15", "sweep 16"};
    return k >= 0 && k <= 16 ? names[k] : "sweep";
}

}  // namespace air

#define AIR_NVTX_CAT2(a, b) a##b
#define AIR_NVTX_CAT(a, b) AIR_NVTX_CAT2(a, b)
#define AIR_NVTX_RANGE(name) ::air::NvtxRange AIR_NVTX_CAT(air_nvtx_range_, __LINE__)(name)
