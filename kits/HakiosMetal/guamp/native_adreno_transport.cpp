// SPDX-License-Identifier: MIT
// guamp: hakios-metal's msm requests answered over NativeAdreno (native_adreno.hpp says what maps to what).
#include "native_adreno.hpp"

#include <cerrno>
#include <algorithm>
#include <cstring>
#include <map>
#include <mutex>
#include <vector>

#include "NativeAdrenoABI.h"

namespace hakios::metal::guamp {

namespace {

constexpr uint64_t kGpuPage = 0x1000;            // NativeAdreno's BO granule (BoAlloc: 4 KiB multiple)
constexpr int64_t kSliceNs = 100000000;           // one WaitFence call waits at most this long (tu_knl_darwin.cc dw_wait_fence_raw)
constexpr int64_t kBusyNs = 10000000000ll;        // a busy kernel is retried this long (patches/mesa-turnip/0003)

int errnoOf(uint32_t r) {
    switch (r) {
    case kNaSuccess: return 0;
    case kNaNoMemory: return ENOMEM;
    case kNaBadArgument: return EINVAL;
    case kNaTimeout: return ETIMEDOUT;
    case kNaBusy:
    case kNaNoResources: return EBUSY;
    case kNaNotFound: return ENOENT;
    case kNaUnsupported: return ENOSYS;
    default: return EIO;
    }
}

struct BoEntry {
    uint64_t na = 0;          // NativeAdreno's handle
    uint64_t iova = 0, size = 0;
    uint32_t token = 0;       // BoCpuMap's token, 0 when not mapped
    void* cpu = nullptr;
    uint64_t lastFence = 0;   // the newest submission naming it (64-bit), 0 if none
    uint32_t surface = 0;     // the IOSurface it imports, 0 for a buffer of its own
    bool closing = false;     // GEM_CLOSE asked, BoFree waiting for lastFence
    bool hostOwned = false;   // caller-owned no-copy pages: gemClose waits for lastFence before returning
};

class NativeAdrenoTransport : public Transport {
public:
    explicit NativeAdrenoTransport(std::unique_ptr<NativeAdrenoPort> port) : p_(std::move(port)) {}

    bool start(std::string* why) {
        NativeAdrenoAbiParams params{};
        uint32_t r = p_->method(NativeAdrenoMethodQuery, nullptr, 0, &params, sizeof(params));
        if (r != 0 || params.abi_version != NativeAdrenoAbiVersion) {
            *why = "NativeAdreno Query: " + std::to_string(r) + ", ABI " + std::to_string(params.abi_version);
            return false;
        }
        r = p_->method(NativeAdrenoMethodGetDeviceInfo, nullptr, 0, &info_, sizeof(info_));
        if (r != 0) {
            *why = "NativeAdreno GetDeviceInfo: " + std::to_string(r);
            return false;
        }
        if ((info_.flags & NativeAdrenoDeviceClientIova) == 0 || info_.va_size < kGpuPage) {
            *why = "NativeAdreno does not let the client choose GPU addresses";
            return false;
        }
        maxBo_ = params.max_bo_bytes;
        hostImport_ = (params.flags & NativeAdrenoParamsHostImport) != 0;
        free_[info_.va_start] = info_.va_size;
        return true;
    }

    ~NativeAdrenoTransport() override {
        std::lock_guard<std::mutex> g(lock_);
        for (auto& e : bos_) {
            if (e.second.lastFence != 0) waitLocked(e.second.lastFence, p_->nowNs() + 1000000000ll);
            freeLocked(e.second);
        }
    }

    int call(uint32_t request, void* data, size_t size) override {
        std::lock_guard<std::mutex> g(lock_);
        reapLocked();
        switch (request) {
        case kGetParam: return size == sizeof(MsmParam) ? getParam(*static_cast<MsmParam*>(data)) : EINVAL;
        case kGemNew: return size == sizeof(MsmGemNew) ? gemNew(*static_cast<MsmGemNew*>(data)) : EINVAL;
        case kGemInfo: return size == sizeof(MsmGemInfo) ? gemInfo(*static_cast<MsmGemInfo*>(data)) : EINVAL;
        case kGemClose: return size == sizeof(DrmGemClose) ? gemClose(static_cast<DrmGemClose*>(data)->handle) : EINVAL;
        case kGemCpuPrep: return size == sizeof(MsmGemCpuPrep) ? cpuPrep(*static_cast<MsmGemCpuPrep*>(data)) : EINVAL;
        case kGemCpuFini: return size == sizeof(MsmGemCpuFini) ? 0 : EINVAL;
        case kGemSubmit: return size == sizeof(MsmGemSubmit) ? submit(*static_cast<MsmGemSubmit*>(data)) : EINVAL;
        case kWaitFence: return size == sizeof(MsmWaitFence) ? waitFence(*static_cast<MsmWaitFence*>(data)) : EINVAL;
        case kSubmitQueueNew:
            if (size != sizeof(MsmSubmitQueue)) return EINVAL;
            static_cast<MsmSubmitQueue*>(data)->id = ++queues_;   // every queue is the kernel's queue 0: one ring, in order
            return 0;
        case kSubmitQueueClose: return 0;
        case kHakiosSurface: return size == sizeof(HakiosSurface) ? surface(*static_cast<HakiosSurface*>(data)) : EINVAL;
        case kHakiosHostImport: return size == sizeof(HakiosHostImport) ? importHost(*static_cast<HakiosHostImport*>(data)) : EINVAL;
        default: return ENOSYS;
        }
    }

    void* map(uint32_t handle, uint64_t) override {
        std::lock_guard<std::mutex> g(lock_);
        auto it = bos_.find(handle);
        if (it == bos_.end() || it->second.closing) return nullptr;
        BoEntry& e = it->second;
        if (e.cpu != nullptr) return e.cpu;
        if (e.surface != 0) return nullptr;   // (surface() set cpu to the surface's own pages)
        NativeAdrenoAbiBoCpuMap req{e.na};
        NativeAdrenoAbiBoCpuMapReply reply{};
        if (p_->method(NativeAdrenoMethodBoCpuMap, &req, sizeof(req), &reply, sizeof(reply)) != 0 || reply.bytes < e.size) {
            return nullptr;
        }
        void* cpu = p_->mapToken(reply.token, e.size);
        if (cpu == nullptr) {
            NativeAdrenoAbiBoCpuUnmap undo{e.na, reply.token, 0};
            p_->method(NativeAdrenoMethodBoCpuUnmap, &undo, sizeof(undo), nullptr, 0);
            return nullptr;
        }
        e.token = reply.token;
        e.cpu = cpu;
        return cpu;
    }

    void unmap(uint32_t handle, void* address) override {
        std::lock_guard<std::mutex> g(lock_);
        auto it = bos_.find(handle);
        if (it == bos_.end() || it->second.cpu != address) return;
        unmapLocked(it->second);
    }

    int64_t nowNs() override { return p_->nowNs(); }

    // (for the host test)
    size_t liveBuffers() {
        std::lock_guard<std::mutex> g(lock_);
        return bos_.size();
    }

private:
    // --- GPU addresses: first fit, coalescing on free ---
    uint64_t allocVa(uint64_t bytes) {
        for (auto it = free_.begin(); it != free_.end(); ++it) {
            if (it->second >= bytes) {
                const uint64_t at = it->first, left = it->second - bytes;
                free_.erase(it);
                if (left != 0) free_[at + bytes] = left;
                return at;
            }
        }
        return 0;
    }
    void freeVa(uint64_t at, uint64_t bytes) {
        auto next = free_.lower_bound(at);
        if (next != free_.end() && at + bytes == next->first) {
            bytes += next->second;
            next = free_.erase(next);
        }
        if (next != free_.begin()) {
            auto prev = std::prev(next);
            if (prev->first + prev->second == at) {
                prev->second += bytes;
                return;
            }
        }
        free_[at] = bytes;
    }

    // --- fences: hakios-metal's 32 bits widened against the newest 64-bit fence seen ---
    uint64_t widen(uint32_t f) const {
        uint64_t v = (newest_ & ~0xffffffffull) | f;
        if (v > newest_ && v >= 0x100000000ull) v -= 0x100000000ull;
        return v;
    }
    bool retiredLocked(uint64_t fence) {
        if (fence == 0 || fence <= retired_) return true;
        NativeAdrenoAbiWaitFence w{fence, 0};
        if (p_->method(NativeAdrenoMethodWaitFence, &w, sizeof(w), nullptr, 0) == 0) {
            if (fence > retired_) retired_ = fence;
            return true;
        }
        return false;
    }
    // until FENCE or the absolute DEADLINE (nowNs's clock): 0, ETIMEDOUT or another errno
    int waitLocked(uint64_t fence, int64_t deadline) {
        if (fence == 0 || fence <= retired_) return 0;
        for (;;) {
            const int64_t now = p_->nowNs();
            const int64_t slice = deadline > now ? std::min<int64_t>(deadline - now, kSliceNs) : 0;
            NativeAdrenoAbiWaitFence w{fence, uint64_t(slice)};
            const uint32_t r = p_->method(NativeAdrenoMethodWaitFence, &w, sizeof(w), nullptr, 0);
            if (r == 0) {
                if (fence > retired_) retired_ = fence;
                return 0;
            }
            if (r != kNaTimeout) return errnoOf(r);
            if (slice == 0 || p_->nowNs() >= deadline) return ETIMEDOUT;
        }
    }

    // --- buffers ---
    void unmapLocked(BoEntry& e) {
        if (e.cpu != nullptr && e.surface == 0 && e.token != 0) {
            p_->unmapToken(e.token, e.cpu);
            NativeAdrenoAbiBoCpuUnmap undo{e.na, e.token, 0};
            p_->method(NativeAdrenoMethodBoCpuUnmap, &undo, sizeof(undo), nullptr, 0);
        }
        e.cpu = nullptr;
        e.token = 0;
    }
    void freeLocked(BoEntry& e) {
        unmapLocked(e);
        NativeAdrenoAbiBoFree f{e.na};
        if (p_->method(NativeAdrenoMethodBoFree, &f, sizeof(f), nullptr, 0) == 0) {
            freeVa(e.iova, e.size);   // (a failed free keeps the address out of reuse, as tu_knl_darwin.cc retains it)
        }
        if (e.surface != 0) {
            surfaces_.erase(e.surface);
            p_->releaseSurface(e.surface);
        }
    }
    void reapLocked() {
        for (auto it = bos_.begin(); it != bos_.end();) {
            if (it->second.closing && retiredLocked(it->second.lastFence)) {
                freeLocked(it->second);
                it = bos_.erase(it);
            } else {
                ++it;
            }
        }
    }
    // a buffer of the kernel's or an import, made GPU-visible at an address of ours: the handle, or 0 with *error
    uint32_t mapNew(uint64_t na, uint64_t bytes, bool readOnly, uint32_t surfaceId, int* error) {
        const uint64_t iova = allocVa(bytes);
        if (iova == 0) {
            NativeAdrenoAbiBoFree f{na};
            p_->method(NativeAdrenoMethodBoFree, &f, sizeof(f), nullptr, 0);
            *error = ENOMEM;
            return 0;
        }
        NativeAdrenoAbiBoMap m{na, iova, readOnly ? 1u : 3u, 0, 2, 0};
        NativeAdrenoAbiBoMapReply mr{};
        const uint32_t r = p_->method(NativeAdrenoMethodBoMap, &m, sizeof(m), &mr, sizeof(mr));
        if (r != 0) {
            // a failed map may have touched the tables: the address stays out of reuse (tu_knl_darwin.cc darwin_map_failure)
            NativeAdrenoAbiBoFree f{na};
            p_->method(NativeAdrenoMethodBoFree, &f, sizeof(f), nullptr, 0);
            *error = errnoOf(r);
            return 0;
        }
        const uint32_t h = ++lastHandle_;
        BoEntry e;
        e.na = na;
        e.iova = mr.iova != 0 ? mr.iova : iova;
        e.size = bytes;
        e.surface = surfaceId;
        bos_[h] = e;
        return h;
    }

    int getParam(MsmParam& p) {
        switch (p.param) {
        case kParamGpuId: p.value = 0; return 0;                       // as hakios's kernel: the chip id names the GPU
        case kParamChipId: p.value = info_.chip_id; return 0;
        case kParamGmemSize: p.value = info_.gmem_bytes; return 0;
        case kParamGmemBase: p.value = info_.gmem_base; return 0;
        case kParamHighestBankBit: p.value = info_.highest_bank_bit; return 0;
        case kParamUbwcSwizzle: p.value = info_.ubwc_swizzle; return 0;
        case kParamMacrotileMode: p.value = info_.macrotile_mode; return 0;
        case kParamPriorities: p.value = 1; return 0;
        case kParamTimestamp: {
            NativeAdrenoAbiTimestamp t{};
            const uint32_t r = p_->method(NativeAdrenoMethodGetTimestamp, nullptr, 0, &t, sizeof(t));
            p.value = t.ticks;
            return errnoOf(r);
        }
        case kParamFaults:
        case kParamSuspends: {
            NativeAdrenoAbiStatus s{};
            const uint32_t r = p_->method(NativeAdrenoMethodGetStatus, nullptr, 0, &s, sizeof(s));
            p.value = p.param == kParamFaults ? s.faults : s.suspends;
            return errnoOf(r);
        }
        default: return EINVAL;
        }
    }

    int gemNew(MsmGemNew& n) {
        const uint64_t bytes = (n.size + kGpuPage - 1) & ~(kGpuPage - 1);
        if (bytes == 0 || bytes > maxBo_) return EINVAL;
        NativeAdrenoAbiBoAlloc a{bytes, 12, 0};
        NativeAdrenoAbiBoAllocReply ar{};
        const uint32_t r = p_->method(NativeAdrenoMethodBoAlloc, &a, sizeof(a), &ar, sizeof(ar));
        if (r != 0) return errnoOf(r);
        int error = 0;
        n.handle = mapNew(ar.handle, bytes, (n.flags & kBoGpuReadOnly) != 0, 0, &error);
        return n.handle != 0 ? 0 : error;
    }

    int gemInfo(MsmGemInfo& i) {
        auto it = bos_.find(i.handle);
        if (it == bos_.end() || it->second.closing) return ENOENT;
        if (i.info != kInfoGetIova) return EINVAL;
        i.value = it->second.iova;
        return 0;
    }

    int gemClose(uint32_t handle) {
        auto it = bos_.find(handle);
        if (it == bos_.end() || it->second.closing) return ENOENT;
        unmapLocked(it->second);
        if (it->second.hostOwned && !retiredLocked(it->second.lastFence)) {
            waitLocked(it->second.lastFence, p_->nowNs() + 1000000000ll);
        }
        if (it->second.hostOwned || retiredLocked(it->second.lastFence)) {
            freeLocked(it->second);
            bos_.erase(it);
        } else {
            it->second.closing = true;   // freed by reapLocked once its last use has retired
        }
        return 0;
    }

    int cpuPrep(const MsmGemCpuPrep& c) {
        auto it = bos_.find(c.handle);
        if (it == bos_.end()) return ENOENT;
        return waitLocked(it->second.lastFence, c.timeout.seconds * 1000000000ll + c.timeout.nanoseconds);
    }

    int submit(MsmGemSubmit& s) {
        if (s.nr_cmds != 1 || s.nr_bos == 0 || s.bos == 0 || s.cmds == 0) return EINVAL;
        const MsmSubmitBo* list = reinterpret_cast<const MsmSubmitBo*>(uintptr_t(s.bos));
        const MsmSubmitCmd& cmd = *reinterpret_cast<const MsmSubmitCmd*>(uintptr_t(s.cmds));
        if (cmd.submit_idx >= s.nr_bos || cmd.size == 0 || cmd.size % 4 != 0 || cmd.submit_offset % 4 != 0) return EINVAL;
        std::vector<BoEntry*> named;
        for (uint32_t i = 0; i < s.nr_bos; i++) {
            auto it = bos_.find(list[i].handle);
            if (it == bos_.end() || it->second.closing) return ENOENT;
            named.push_back(&it->second);
        }
        const BoEntry& c = *named[cmd.submit_idx];
        if (uint64_t(cmd.submit_offset) + cmd.size > c.size) return EINVAL;
        NativeAdrenoAbiSubmit req{};
        req.buffer_count = 1;
        req.queue = 0;
        req.buffers[0] = NativeAdrenoAbiSubmitBuffer{c.na, c.iova + cmd.submit_offset, cmd.size};
        const int64_t deadline = p_->nowNs() + kBusyNs;
        uint32_t pauseUs = 200;
        for (;;) {
            NativeAdrenoAbiSubmitReply reply{};
            const uint32_t r = p_->method(NativeAdrenoMethodSubmit, &req, sizeof(req), &reply, sizeof(reply));
            if (r == 0 && reply.fence != 0) {
                if (reply.fence > newest_) newest_ = reply.fence;
                for (BoEntry* e : named) e->lastFence = reply.fence;
                s.fence = uint32_t(reply.fence);
                return 0;
            }
            if (r != kNaBusy && r != kNaNoResources) return r == 0 ? EIO : errnoOf(r);
            if (p_->nowNs() >= deadline) return EBUSY;
            // the slots are other processes' jobs too: our own oldest first, then a pause that doubles to 4 ms
            if (newest_ > retired_) waitLocked(retired_ + 1, std::min<int64_t>(deadline, p_->nowNs() + 5000000000ll));
            p_->pause(pauseUs);
            if (pauseUs < 4000) pauseUs *= 2;
        }
    }

    int waitFence(const MsmWaitFence& w) {
        return waitLocked(widen(w.fence), w.timeout.seconds * 1000000000ll + w.timeout.nanoseconds);
    }

    int importHost(HakiosHostImport& hi) {
        if (!hostImport_) return ENOTSUP;
        if (hi.address == 0 || (hi.address % kGpuPage) != 0 || hi.size == 0) return EINVAL;
        const uint64_t mapBytes = (hi.size + kGpuPage - 1) & ~(kGpuPage - 1);
        if (mapBytes == 0 || mapBytes > maxBo_) return EINVAL;
        NativeAdrenoAbiBoImport imp{hi.address, mapBytes};
        NativeAdrenoAbiBoAllocReply ir{};
        const uint32_t r = p_->method(NativeAdrenoMethodBoImport, &imp, sizeof(imp), &ir, sizeof(ir));
        if (r != 0) return errnoOf(r);
        int error = 0;
        const uint32_t h = mapNew(ir.handle, mapBytes, false, 0, &error);
        if (h == 0) return error;
        bos_[h].cpu = reinterpret_cast<void*>(uintptr_t(hi.address));
        bos_[h].hostOwned = true;
        hi.handle = h;
        hi.size = mapBytes;
        return 0;
    }

    int surface(HakiosSurface& s) {
        if (!hostImport_) return ENOTSUP;
        PortSurface ps;
        auto known = surfaces_.find(s.surface);
        if (known != surfaces_.end()) {
            fill(s, s.handle == kHakiosDescribe ? kHakiosDescribe : known->second, bos_[known->second].size, surfaceInfo_[s.surface]);
            return 0;
        }
        if (!p_->surface(s.surface, &ps)) return ENOENT;
        if (ps.address % kGpuPage != 0 || ps.bytes == 0 || ps.bytes % kGpuPage != 0 || ps.bytes > maxBo_) {
            p_->releaseSurface(s.surface);
            return EINVAL;
        }
        if (s.handle == kHakiosDescribe) {
            fill(s, kHakiosDescribe, ps.bytes, ps);
            p_->releaseSurface(s.surface);
            return 0;
        }
        NativeAdrenoAbiBoImport imp{ps.address, ps.bytes};
        NativeAdrenoAbiBoAllocReply ir{};
        const uint32_t r = p_->method(NativeAdrenoMethodBoImport, &imp, sizeof(imp), &ir, sizeof(ir));
        if (r != 0) {
            p_->releaseSurface(s.surface);
            return errnoOf(r);
        }
        int error = 0;
        const uint32_t h = mapNew(ir.handle, ps.bytes, false, s.surface, &error);
        if (h == 0) {
            p_->releaseSurface(s.surface);
            return error;
        }
        bos_[h].cpu = reinterpret_cast<void*>(uintptr_t(ps.address));   // the caller's own pages are the CPU view
        surfaces_[s.surface] = h;
        surfaceInfo_[s.surface] = ps;
        fill(s, h, ps.bytes, ps);
        return 0;
    }
    static void fill(HakiosSurface& s, uint32_t handle, uint64_t bytes, const PortSurface& ps) {
        s.handle = handle;
        s.size = bytes;
        s.offset = ps.offset;
        s.rowBytes = ps.rowBytes;
        s.width = ps.width;
        s.height = ps.height;
        s.pixelFormat = ps.pixelFormat;
        s.planes = ps.planes;
    }

    std::unique_ptr<NativeAdrenoPort> p_;
    std::mutex lock_;
    NativeAdrenoAbiDeviceInfo info_{};
    uint64_t maxBo_ = 0;
    bool hostImport_ = false;
    std::map<uint64_t, uint64_t> free_;     // GPU address -> bytes
    std::map<uint32_t, BoEntry> bos_;       // hakios-metal's handle -> ours
    std::map<uint32_t, uint32_t> surfaces_; // IOSurface ID -> handle
    std::map<uint32_t, PortSurface> surfaceInfo_;
    uint32_t lastHandle_ = 0, queues_ = 0;
    uint64_t newest_ = 0, retired_ = 0;
};

}  // namespace

std::unique_ptr<Transport> makeNativeAdrenoTransport(std::unique_ptr<NativeAdrenoPort> port, std::string* why) {
    auto t = std::make_unique<NativeAdrenoTransport>(std::move(port));
    if (!t->start(why)) return nullptr;
    return t;
}

std::unique_ptr<Transport> openNativeAdreno(std::string* why) {
    std::unique_ptr<NativeAdrenoPort> port = openNativeAdrenoPort(why);
    if (port == nullptr) return nullptr;
    return makeNativeAdrenoTransport(std::move(port), why);
}

}  // namespace hakios::metal::guamp
