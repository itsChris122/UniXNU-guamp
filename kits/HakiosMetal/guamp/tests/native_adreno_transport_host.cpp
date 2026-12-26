// SPDX-License-Identifier: MIT
// guamp: host test of the NativeAdreno transport (native_adreno_transport.cpp) against a fake kernel that behaves as NativeAdreno's
// ABI says: client-chosen addresses inside the aperture, BO handles, CPU map tokens, a ring whose fences retire when the test
// says, Busy answers, IOSurface imports. Only guamp code and hakios-metal's gpu.hpp (a header of structs) are built here.
//   g++ -std=c++17 -Wall -Wextra -Werror -I../../include -I.. native_adreno_transport_host.cpp ../native_adreno_transport.cpp
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <vector>

#include "NativeAdrenoABI.h"
#include "native_adreno.hpp"

using namespace hakios::metal;
using namespace hakios::metal::guamp;

static int failures = 0;
#define CHECK(c)                                                              \
    do {                                                                      \
        if (!(c)) {                                                           \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
            failures++;                                                       \
        }                                                                     \
    } while (0)

struct FakeKernel : NativeAdrenoPort {
    struct Bo { uint64_t bytes; uint64_t iova = 0; bool imported = false; bool mapped = false; uint32_t token = 0; };
    std::map<uint64_t, Bo> bos;
    std::set<uint64_t> freed;
    uint64_t nextHandle = 0x1000, fence = 100, retired = 100;
    uint32_t busyAnswers = 0, submits = 0;
    int64_t clock = 1000;
    std::vector<uint8_t> memory = std::vector<uint8_t>(1 << 20);
    NativeAdrenoAbiSubmit lastSubmit{};
    std::map<uint32_t, int> surfaceRefs;

    uint32_t method(uint32_t m, const void* in, size_t inSize, void* out, size_t outSize) override {
        switch (m) {
        case NativeAdrenoMethodQuery: {
            NativeAdrenoAbiParams p{NativeAdrenoAbiVersion, 36, 40, NativeAdrenoParamsHostImport, 256ull << 20};
            if (outSize != sizeof(p)) return kNaBadArgument;
            memcpy(out, &p, sizeof(p));
            return 0;
        }
        case NativeAdrenoMethodGetDeviceInfo: {
            NativeAdrenoAbiDeviceInfo i{0x06010000u, 0x21000u, 0x1000000ull, 0x1fffffffff000ull, 0x20000000ull, 0x10000000ull,
                                        14, 7, 0, 1, NativeAdrenoDeviceClientIova, 0};
            if (outSize != sizeof(i)) return kNaBadArgument;
            memcpy(out, &i, sizeof(i));
            return 0;
        }
        case NativeAdrenoMethodBoAlloc: {
            const auto* a = static_cast<const NativeAdrenoAbiBoAlloc*>(in);
            if (inSize != sizeof(*a) || a->bytes % 4096 != 0 || a->bytes == 0) return kNaBadArgument;
            const uint64_t h = nextHandle++;
            bos[h] = Bo{a->bytes};
            NativeAdrenoAbiBoAllocReply r{h};
            memcpy(out, &r, sizeof(r));
            return 0;
        }
        case NativeAdrenoMethodBoImport: {
            const auto* a = static_cast<const NativeAdrenoAbiBoImport*>(in);
            if (a->address % 4096 != 0 || a->bytes % 4096 != 0) return kNaBadArgument;
            const uint64_t h = nextHandle++;
            bos[h] = Bo{a->bytes};
            bos[h].imported = true;
            NativeAdrenoAbiBoAllocReply r{h};
            memcpy(out, &r, sizeof(r));
            return 0;
        }
        case NativeAdrenoMethodBoMap: {
            const auto* a = static_cast<const NativeAdrenoAbiBoMap*>(in);
            auto it = bos.find(a->handle);
            if (it == bos.end() || a->iova % 4096 != 0 || a->iova < 0x20000000ull || a->iova + it->second.bytes > 0x30000000ull) return kNaBadArgument;
            for (auto& b : bos) {   // no overlap with another live mapping
                if (b.first != a->handle && b.second.iova != 0 && a->iova < b.second.iova + b.second.bytes && b.second.iova < a->iova + it->second.bytes) {
                    return kNaBadArgument;
                }
            }
            it->second.iova = a->iova;
            NativeAdrenoAbiBoMapReply r{a->iova};
            memcpy(out, &r, sizeof(r));
            return 0;
        }
        case NativeAdrenoMethodBoCpuMap: {
            const auto* a = static_cast<const NativeAdrenoAbiBoCpuMap*>(in);
            auto it = bos.find(a->handle);
            if (it == bos.end() || it->second.imported) return kNaUnsupported;
            it->second.mapped = true;
            it->second.token = uint32_t(a->handle);
            NativeAdrenoAbiBoCpuMapReply r{it->second.token, 0, it->second.bytes};
            memcpy(out, &r, sizeof(r));
            return 0;
        }
        case NativeAdrenoMethodBoCpuUnmap: {
            const auto* a = static_cast<const NativeAdrenoAbiBoCpuUnmap*>(in);
            auto it = bos.find(a->handle);
            if (it == bos.end() || it->second.token != a->token) return kNaBadArgument;
            it->second.mapped = false;
            return 0;
        }
        case NativeAdrenoMethodBoFree: {
            const auto* a = static_cast<const NativeAdrenoAbiBoFree*>(in);
            auto it = bos.find(a->handle);
            if (it == bos.end()) return kNaBadArgument;
            CHECK(!it->second.mapped);
            freed.insert(a->handle);
            bos.erase(it);
            return 0;
        }
        case NativeAdrenoMethodSubmit: {
            const auto* a = static_cast<const NativeAdrenoAbiSubmit*>(in);
            if (inSize != sizeof(*a)) return kNaBadArgument;
            if (busyAnswers != 0) {
                busyAnswers--;
                return kNaBusy;
            }
            for (uint32_t i = 0; i < a->buffer_count; i++) {
                auto it = bos.find(a->buffers[i].handle);
                if (it == bos.end() || a->buffers[i].iova < it->second.iova || a->buffers[i].iova + a->buffers[i].bytes > it->second.iova + it->second.bytes) {
                    return kNaBadArgument;
                }
            }
            lastSubmit = *a;
            submits++;
            NativeAdrenoAbiSubmitReply r{++fence};
            memcpy(out, &r, sizeof(r));
            return 0;
        }
        case NativeAdrenoMethodWaitFence: {
            const auto* a = static_cast<const NativeAdrenoAbiWaitFence*>(in);
            if (a->fence <= retired) return 0;
            clock += int64_t(a->timeout_ns);
            return kNaTimeout;
        }
        case NativeAdrenoMethodGetStatus: {
            NativeAdrenoAbiStatus s{3, 1};
            memcpy(out, &s, sizeof(s));
            return 0;
        }
        case NativeAdrenoMethodGetTimestamp: {
            NativeAdrenoAbiTimestamp t{123456};
            memcpy(out, &t, sizeof(t));
            return 0;
        }
        default: return kNaUnsupported;
        }
    }
    void* mapToken(uint32_t, uint64_t) override { return memory.data(); }
    void unmapToken(uint32_t, void*) override {}
    int64_t nowNs() override { return clock; }
    bool surface(uint32_t id, PortSurface* out) override {
        if (id != 77) return false;
        surfaceRefs[id]++;
        out->address = 0x7000000;
        out->bytes = 720 * 1600 * 4;
        out->rowBytes = 2880;
        out->width = 720;
        out->height = 1600;
        out->pixelFormat = 0x42475241u;   // BGRA
        out->planes = 0;
        return true;
    }
    void releaseSurface(uint32_t id) override { surfaceRefs[id]--; }
    void pause(uint32_t us) override { clock += us * 1000; }
};

int main() {
    auto port = std::make_unique<FakeKernel>();
    FakeKernel* k = port.get();
    std::string why;
    std::unique_ptr<Transport> t = makeNativeAdrenoTransport(std::move(port), &why);
    CHECK(t != nullptr);
    if (t == nullptr) {
        fprintf(stderr, "%s\n", why.c_str());
        return 1;
    }

    // GET_PARAM
    MsmParam p{kPipe3D, kParamChipId, 0, 0, 0};
    CHECK(t->call(kGetParam, &p, sizeof(p)) == 0 && p.value == 0x06010000u);
    p.param = kParamGmemSize;
    CHECK(t->call(kGetParam, &p, sizeof(p)) == 0 && p.value == 0x21000u);
    p.param = kParamFaults;
    CHECK(t->call(kGetParam, &p, sizeof(p)) == 0 && p.value == 3);
    p.param = kParamGpuId;
    CHECK(t->call(kGetParam, &p, sizeof(p)) == 0 && p.value == 0);
    p.param = 0x77;
    CHECK(t->call(kGetParam, &p, sizeof(p)) == EINVAL);

    // two buffers: distinct, aligned addresses inside the aperture; a CPU mapping
    MsmGemNew a{0x4000, 0, 0}, b{0x2001, 0, 0};
    CHECK(t->call(kGemNew, &a, sizeof(a)) == 0 && a.handle != 0);
    CHECK(t->call(kGemNew, &b, sizeof(b)) == 0 && b.handle != 0 && b.handle != a.handle);
    MsmGemInfo ia{a.handle, kInfoGetIova, 0, 0, 0}, ib{b.handle, kInfoGetIova, 0, 0, 0};
    CHECK(t->call(kGemInfo, &ia, sizeof(ia)) == 0 && t->call(kGemInfo, &ib, sizeof(ib)) == 0);
    CHECK(ia.value >= 0x20000000ull && ib.value >= 0x20000000ull && ia.value % 4096 == 0 && ib.value % 4096 == 0);
    CHECK(ia.value + 0x4000 <= ib.value || ib.value + 0x3000 <= ia.value);
    void* cpu = t->map(a.handle, 0x4000);
    CHECK(cpu != nullptr && t->map(a.handle, 0x4000) == cpu);

    // a submission: the command buffer at its offset; both buffers take its fence
    MsmSubmitBo list[2] = {{kSubmitBoRead, a.handle, ia.value}, {kSubmitBoWrite, b.handle, ib.value}};
    MsmSubmitCmd cmd{kSubmitCmdBuf, 0, 0x100, 64, 0, 0, 0};
    MsmGemSubmit s{};
    s.flags = kPipe3D;
    s.nr_bos = 2;
    s.nr_cmds = 1;
    s.bos = uint64_t(uintptr_t(list));
    s.cmds = uint64_t(uintptr_t(&cmd));
    k->busyAnswers = 3;   // the slots full three times: retried
    CHECK(t->call(kGemSubmit, &s, sizeof(s)) == 0 && s.fence == 101);
    CHECK(k->lastSubmit.buffer_count == 1 && k->lastSubmit.buffers[0].iova == ia.value + 0x100 && k->lastSubmit.buffers[0].bytes == 64);

    // the wait: not retired -> times out at the deadline; retired -> 0
    MsmWaitFence w{s.fence, 0, {0, k->clock + 250000000}, 0};
    CHECK(t->call(kWaitFence, &w, sizeof(w)) == ETIMEDOUT);
    k->retired = 101;
    w.timeout = {0, k->clock + 1000};
    CHECK(t->call(kWaitFence, &w, sizeof(w)) == 0);

    // a close while the GPU still uses the buffer is deferred, then reaped once its fence retires
    CHECK(t->call(kGemSubmit, &s, sizeof(s)) == 0 && s.fence == 102);
    t->unmap(a.handle, cpu);
    DrmGemClose c{b.handle, 0};
    const size_t before = k->freed.size();
    CHECK(t->call(kGemClose, &c, sizeof(c)) == 0);
    CHECK(k->freed.size() == before);   // still the GPU's
    MsmGemCpuPrep prep{a.handle, 0, {0, k->clock + 1000}};
    CHECK(t->call(kGemCpuPrep, &prep, sizeof(prep)) == ETIMEDOUT);
    k->retired = 102;
    CHECK(t->call(kGemCpuPrep, &prep, sizeof(prep)) == 0);
    CHECK(k->freed.size() == before + 1);   // reaped by the next call
    CHECK(t->call(kGemInfo, &ib, sizeof(ib)) == ENOENT);
    // its address is reused
    MsmGemNew b2{0x3000, 0, 0};
    CHECK(t->call(kGemNew, &b2, sizeof(b2)) == 0);
    MsmGemInfo ib2{b2.handle, kInfoGetIova, 0, 0, 0};
    CHECK(t->call(kGemInfo, &ib2, sizeof(ib2)) == 0 && ib2.value == ib.value);

    // fences past 32 bits come back widened
    list[1].handle = b2.handle;
    list[1].presumed = ib2.value;
    k->fence = 0x1fffffffeull;
    k->retired = 0x1fffffffeull;
    CHECK(t->call(kGemSubmit, &s, sizeof(s)) == 0 && s.fence == 0xffffffffu);
    w.fence = s.fence;
    w.timeout = {0, k->clock + 1000};
    CHECK(t->call(kWaitFence, &w, sizeof(w)) == ETIMEDOUT);
    k->retired = 0x1ffffffffull;
    CHECK(t->call(kWaitFence, &w, sizeof(w)) == 0);

    // an IOSurface: imported once, the same handle while open, released with the buffer
    HakiosSurface sf{};
    sf.surface = 77;
    CHECK(t->call(kHakiosSurface, &sf, sizeof(sf)) == 0 && sf.handle != 0 && sf.width == 720 && sf.rowBytes == 2880);
    HakiosSurface sf2{};
    sf2.surface = 77;
    CHECK(t->call(kHakiosSurface, &sf2, sizeof(sf2)) == 0 && sf2.handle == sf.handle);
    CHECK(t->map(sf.handle, sf.size) == reinterpret_cast<void*>(uintptr_t(0x7000000)));
    HakiosSurface none{};
    none.surface = 5;
    CHECK(t->call(kHakiosSurface, &none, sizeof(none)) == ENOENT);
    DrmGemClose cs{sf.handle, 0};
    CHECK(t->call(kGemClose, &cs, sizeof(cs)) == 0);
    CHECK(k->surfaceRefs[77] == 0);

    // a submission naming a closed buffer is refused
    list[1].handle = b.handle;
    CHECK(t->call(kGemSubmit, &s, sizeof(s)) == ENOENT);
    // queues
    MsmSubmitQueue q{0, 0, 0};
    CHECK(t->call(kSubmitQueueNew, &q, sizeof(q)) == 0 && q.id != 0);

    printf("native_adreno_transport_host: %s (%d failures)\n", failures == 0 ? "ok" : "FAILED", failures);
    return failures == 0 ? 0 : 1;
}
