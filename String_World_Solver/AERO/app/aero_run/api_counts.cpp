// api_counts.cpp - see api_counts.h.
#include "api_counts.h"
#include <cupti.h>
#include <atomic>
#include <stdexcept>
#include <string>

namespace s7 {
namespace {

std::atomic<long long> g_launches{0}, g_graphs{0}, g_syncs{0}, g_allocs{0};

void CUPTIAPI on_runtime_api(void*, CUpti_CallbackDomain domain, CUpti_CallbackId cbid, const void* data) {
    if (domain != CUPTI_CB_DOMAIN_RUNTIME_API || static_cast<const CUpti_CallbackData*>(data)->callbackSite != CUPTI_API_ENTER) return;
    switch (cbid) {
        case CUPTI_RUNTIME_TRACE_CBID_cudaLaunchKernel_v7000:
        case CUPTI_RUNTIME_TRACE_CBID_cudaLaunchKernel_ptsz_v7000:
        case CUPTI_RUNTIME_TRACE_CBID_cudaLaunchCooperativeKernel_v9000:
        case CUPTI_RUNTIME_TRACE_CBID_cudaLaunchCooperativeKernel_ptsz_v9000:
        case CUPTI_RUNTIME_TRACE_CBID_cudaLaunchKernelExC_v11060:
        case CUPTI_RUNTIME_TRACE_CBID_cudaLaunchKernelExC_ptsz_v11060: ++g_launches; break;
        case CUPTI_RUNTIME_TRACE_CBID_cudaGraphLaunch_v10000:
        case CUPTI_RUNTIME_TRACE_CBID_cudaGraphLaunch_ptsz_v10000: ++g_graphs; break;
        case CUPTI_RUNTIME_TRACE_CBID_cudaDeviceSynchronize_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaStreamSynchronize_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaStreamSynchronize_ptsz_v7000:
        case CUPTI_RUNTIME_TRACE_CBID_cudaEventSynchronize_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaMemcpy_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaMemcpy_ptds_v7000:
        case CUPTI_RUNTIME_TRACE_CBID_cudaMemset_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaMemset_ptds_v7000: ++g_syncs; break;
        case CUPTI_RUNTIME_TRACE_CBID_cudaMalloc_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaFree_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaMallocHost_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaFreeHost_v3020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaMallocAsync_v11020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaMallocAsync_ptsz_v11020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaFreeAsync_v11020:
        case CUPTI_RUNTIME_TRACE_CBID_cudaFreeAsync_ptsz_v11020: ++g_allocs; break;
        default: break;
    }
}

void check(CUptiResult r, const char* what) {
    if (r == CUPTI_SUCCESS) return;
    const char* msg = nullptr;
    cuptiGetResultString(r, &msg);
    throw std::runtime_error(std::string("--api-counts: ") + what + ": " + (msg ? msg : "CUPTI error"));
}

}  // namespace

ApiCounter::ApiCounter() {
    CUpti_SubscriberHandle s = nullptr;
    check(cuptiSubscribe(&s, reinterpret_cast<CUpti_CallbackFunc>(on_runtime_api), nullptr), "cuptiSubscribe");
    subscriber_ = s;
    check(cuptiEnableDomain(1, s, CUPTI_CB_DOMAIN_RUNTIME_API), "cuptiEnableDomain");
}

ApiCounter::~ApiCounter() {
    if (subscriber_) (void)cuptiUnsubscribe(static_cast<CUpti_SubscriberHandle>(subscriber_));
}

ApiCounts ApiCounter::take() {
    ApiCounts c;
    c.launches = g_launches.exchange(0);
    c.graph_launches = g_graphs.exchange(0);
    c.syncs = g_syncs.exchange(0);
    c.allocs = g_allocs.exchange(0);
    return c;
}

}  // namespace s7
