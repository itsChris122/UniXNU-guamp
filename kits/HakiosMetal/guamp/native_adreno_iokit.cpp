// SPDX-License-Identifier: MIT
// guamp: the phone's NativeAdrenoPort. The connection as tu_knl_darwin.cc dw_open_connection makes it (UniXNU-guamp's Turnip):
// HAKIOS_METAL_SERVICE (default IOAcceleratorES) opened with type HAKIOS_METAL_OPEN_TYPE (default 0x4147, the type the
// driver serves to the Metal plug-in) and every method through the tunnel (header {0x4e544e4c, method} on the first selector
// the sandbox admits); NativeAdrenoGpuPublished with type 0 is the direct form. Buffers are mapped write-combined
// (kIOMapWriteCombineCache: IOUserClient::mapClientMemory64 takes the cache mode from these flags). IOSurfaces are looked up
// by ID in this process and kept retained while their buffer lives; their pages are the process's own mapping.
//
// IOKit and IOSurfaceLookup are resolved dynamically via dlopen/dlsym so this file builds cleanly against stock Xcode
// iPhoneOS.sdk without private IOKit headers or API_UNAVAILABLE(ios) declarations (matching NativeAdrenoMetalPlugin.mm).
#include "native_adreno.hpp"

#if defined(__APPLE__)
#include <CoreFoundation/CoreFoundation.h>
#include <IOSurface/IOSurfaceRef.h>
#include <dlfcn.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <unistd.h>

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>

#include "NativeAdrenoABI.h"

namespace hakios::metal::guamp {

namespace {

constexpr uint32_t kTunnelMagic = 0x4e544e4cu;   // tu_knl_darwin.cc DW_TUNNEL_MAGIC
constexpr uint32_t kIOMapAnywhereFlag = 0x00000001u;
constexpr uint32_t kIOMapWriteCombineCacheFlag = 0x00000400u;

using IoMatchingFn = CFMutableDictionaryRef (*)(const char*);
using IoGetServiceFn = mach_port_t (*)(mach_port_t, CFDictionaryRef);
using IoServiceOpenFn = kern_return_t (*)(mach_port_t, task_port_t, uint32_t, mach_port_t*);
using IoServiceCloseFn = kern_return_t (*)(mach_port_t);
using IoObjectReleaseFn = kern_return_t (*)(mach_port_t);
using IoCallStructFn = kern_return_t (*)(mach_port_t, uint32_t, const void*, size_t, void*, size_t*);
using IoMapMemory64Fn = kern_return_t (*)(mach_port_t, uint32_t, task_port_t, uint64_t*, uint64_t*, uint32_t);
using IoUnmapMemory64Fn = kern_return_t (*)(mach_port_t, uint32_t, task_port_t, uint64_t);
using IoSurfaceLookupFn = IOSurfaceRef (*)(uint32_t);

class IOKitPort : public NativeAdrenoPort {
public:
    ~IOKitPort() override {
        for (auto& s : surfaces_) CFRelease(s.second);
        if (conn_ != 0 && closeFn_ != nullptr) closeFn_(conn_);
    }

    bool open(std::string* why) {
        mach_timebase_info(&timebase_);
        void* iokit = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW | RTLD_LOCAL);
        if (iokit == nullptr) {
            *why = "IOKit framework unavailable";
            return false;
        }
        auto matchingFn = reinterpret_cast<IoMatchingFn>(dlsym(iokit, "IOServiceMatching"));
        auto getServiceFn = reinterpret_cast<IoGetServiceFn>(dlsym(iokit, "IOServiceGetMatchingService"));
        auto openFn = reinterpret_cast<IoServiceOpenFn>(dlsym(iokit, "IOServiceOpen"));
        closeFn_ = reinterpret_cast<IoServiceCloseFn>(dlsym(iokit, "IOServiceClose"));
        auto releaseFn = reinterpret_cast<IoObjectReleaseFn>(dlsym(iokit, "IOObjectRelease"));
        callStructFn_ = reinterpret_cast<IoCallStructFn>(dlsym(iokit, "IOConnectCallStructMethod"));
        mapMemory64Fn_ = reinterpret_cast<IoMapMemory64Fn>(dlsym(iokit, "IOConnectMapMemory64"));
        unmapMemory64Fn_ = reinterpret_cast<IoUnmapMemory64Fn>(dlsym(iokit, "IOConnectUnmapMemory64"));
        if (!matchingFn || !getServiceFn || !openFn || !closeFn_ || !releaseFn || !callStructFn_ || !mapMemory64Fn_ ||
            !unmapMemory64Fn_) {
            *why = "IOKit symbols missing";
            return false;
        }

        surfaceLookupFn_ = reinterpret_cast<IoSurfaceLookupFn>(dlsym(RTLD_DEFAULT, "IOSurfaceLookup"));
        if (surfaceLookupFn_ == nullptr) {
            if (void* iosurf = dlopen("/System/Library/Frameworks/IOSurface.framework/IOSurface", RTLD_NOW | RTLD_LOCAL)) {
                surfaceLookupFn_ = reinterpret_cast<IoSurfaceLookupFn>(dlsym(iosurf, "IOSurfaceLookup"));
            }
        }

        const char* name = getenv("HAKIOS_METAL_SERVICE");
        if (name == nullptr || *name == 0) name = "IOAcceleratorES";
        const char* typeText = getenv("HAKIOS_METAL_OPEN_TYPE");
        const bool direct = strcmp(name, "NativeAdrenoGpuPublished") == 0;
        uint32_t type = typeText != nullptr && *typeText != 0 ? uint32_t(strtoul(typeText, nullptr, 0)) : (direct ? 0u : 0x4147u);
        mach_port_t s = getServiceFn(0, matchingFn(name));
        if (s == 0) {
            *why = std::string("no ") + name + " service";
            return false;
        }
        kern_return_t r = openFn(s, mach_task_self(), type, &conn_);
        releaseFn(s);
        if (r != KERN_SUCCESS) {
            *why = std::string(name) + " would not open with type " + std::to_string(type) + ": " + std::to_string(r);
            conn_ = 0;
            return false;
        }
        tunnel_ = !direct;
        if (tunnel_) {
            const uint32_t probe[2] = {kTunnelMagic, 0xffffffffu};
            bool found = false;
            for (uint32_t sel = 0; sel < 256 && !found; sel++) {
                if (callStructFn_(conn_, sel, probe, sizeof(probe), nullptr, nullptr) == KERN_SUCCESS) {
                    selector_ = sel;
                    found = true;
                }
            }
            if (!found) {
                *why = "no external-method selector is admitted for this process";
                return false;
            }
        }
        return true;
    }

    uint32_t method(uint32_t m, const void* in, size_t inSize, void* out, size_t outSize) override {
        size_t outBytes = outSize;
        if (!tunnel_) {
            return uint32_t(callStructFn_(conn_, m, in, inSize, outSize ? out : nullptr, outSize ? &outBytes : nullptr));
        }
        uint8_t buffer[8 + sizeof(NativeAdrenoAbiSubmit)];
        if (inSize > sizeof(NativeAdrenoAbiSubmit)) return kNaBadArgument;
        const uint32_t header[2] = {kTunnelMagic, m};
        memcpy(buffer, header, sizeof(header));
        if (inSize != 0) memcpy(buffer + sizeof(header), in, inSize);
        return uint32_t(callStructFn_(conn_, selector_, buffer, sizeof(header) + inSize, outSize ? out : nullptr,
                                      outSize ? &outBytes : nullptr));
    }

    void* mapToken(uint32_t token, uint64_t bytes) override {
        uint64_t address = 0;
        uint64_t length = 0;
        if (mapMemory64Fn_(conn_, token, mach_task_self(), &address, &length, kIOMapAnywhereFlag | kIOMapWriteCombineCacheFlag) !=
                KERN_SUCCESS ||
            address == 0 || length < bytes) {
            return nullptr;
        }
        return reinterpret_cast<void*>(uintptr_t(address));
    }

    void unmapToken(uint32_t token, void* address) override {
        unmapMemory64Fn_(conn_, token, mach_task_self(), uint64_t(uintptr_t(address)));
    }

    int64_t nowNs() override { return int64_t(mach_continuous_time() * timebase_.numer / timebase_.denom); }

    bool surface(uint32_t id, PortSurface* out) override {
        std::lock_guard<std::mutex> g(lock_);
        if (surfaceLookupFn_ == nullptr) return false;
        IOSurfaceRef s = surfaceLookupFn_(id);
        if (s == nullptr) return false;
        // the pages must be resident in this process: a read lock maps them without waiting for the GPU
        uint32_t seed = 0;
        IOSurfaceLock(s, kIOSurfaceLockReadOnly, &seed);
        void* base = IOSurfaceGetBaseAddress(s);
        IOSurfaceUnlock(s, kIOSurfaceLockReadOnly, &seed);
        const uint64_t page = uint64_t(getpagesize());
        const uint64_t alloc = (uint64_t(IOSurfaceGetAllocSize(s)) + page - 1) & ~(page - 1);
        if (base == nullptr || alloc == 0) {
            CFRelease(s);
            return false;
        }
        out->address = uint64_t(uintptr_t(base));
        out->bytes = alloc;
        out->offset = 0;
        out->rowBytes = uint32_t(IOSurfaceGetBytesPerRow(s));
        out->width = uint32_t(IOSurfaceGetWidth(s));
        out->height = uint32_t(IOSurfaceGetHeight(s));
        out->pixelFormat = IOSurfaceGetPixelFormat(s);
        out->planes = uint32_t(IOSurfaceGetPlaneCount(s));
        auto old = surfaces_.find(id);
        if (old != surfaces_.end()) CFRelease(old->second);
        surfaces_[id] = s;
        return true;
    }

    void releaseSurface(uint32_t id) override {
        std::lock_guard<std::mutex> g(lock_);
        auto it = surfaces_.find(id);
        if (it == surfaces_.end()) return;
        CFRelease(it->second);
        surfaces_.erase(it);
    }

    void pause(uint32_t microseconds) override { usleep(microseconds); }

private:
    mach_port_t conn_ = 0;
    bool tunnel_ = false;
    uint32_t selector_ = 0;
    mach_timebase_info_data_t timebase_{};
    IoServiceCloseFn closeFn_ = nullptr;
    IoCallStructFn callStructFn_ = nullptr;
    IoMapMemory64Fn mapMemory64Fn_ = nullptr;
    IoUnmapMemory64Fn unmapMemory64Fn_ = nullptr;
    IoSurfaceLookupFn surfaceLookupFn_ = nullptr;
    std::mutex lock_;
    std::map<uint32_t, IOSurfaceRef> surfaces_;
};

}  // namespace

std::unique_ptr<NativeAdrenoPort> openNativeAdrenoPort(std::string* why) {
    auto p = std::make_unique<IOKitPort>();
    if (!p->open(why)) return nullptr;
    return p;
}

}  // namespace hakios::metal::guamp

#else

namespace hakios::metal::guamp {
std::unique_ptr<NativeAdrenoPort> openNativeAdrenoPort(std::string* why) {
    *why = "NativeAdreno is the phone's: no IOKit here";
    return nullptr;
}
}  // namespace hakios::metal::guamp

#endif
