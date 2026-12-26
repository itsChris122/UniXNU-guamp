// SPDX-License-Identifier: MIT
// guamp (UniXNU-guamp kits/HakiosMetal, 2026-11-07): hakios-metal's Transport over OUR kernel's GPU, NativeAdreno (the ABI in
// NativeAdrenoABI.h, a copy of UniXNU drivers/NativeAdreno/NativeAdrenoABI.h at 245aca1, MIT, NativeAdreno contributors), the
// same one Turnip's tu_knl_darwin.cc uses. hakios-metal speaks Linux's msm DRM requests (gpu.hpp); this file answers them:
//
//   GET_PARAM          GetDeviceInfo (chip id 0x06010000, GMEM 0x21000), GetStatus (faults, suspends), GetTimestamp
//   GEM_NEW            BoAlloc + BoMap at a GPU address THIS side chooses (NativeAdrenoDeviceClientIova): a first-fit
//                      allocator over [va_start, va_start + va_size)
//   GEM_INFO (IOVA)    the address chosen above
//   map / unmap        BoCpuMap -> token -> the port maps it write-combined (as tu_knl_darwin.cc darwin_bo_map)
//   GEM_SUBMIT         Submit (the command buffer as the one indirect buffer, queue 0); Busy / NoResources retried for up to
//                      10 s as patches/mesa-turnip/0003 does (eight job slots shared by every process). Every buffer the
//                      submission names gets the submission's fence as its last use.
//   WAIT_FENCE         WaitFence, the absolute deadline turned into slices of at most 100 ms
//   GEM_CPU_PREP       a wait for the buffer's last use
//   GEM_CLOSE          BoFree, DEFERRED until the buffer's last use has retired: NativeAdreno keeps no reference for a job
//                      (tu_knl_darwin.cc keeps the same lease), and the GPU address goes back to the allocator only then
//   SUBMITQUEUE_*      ids handed out here; every queue is the kernel's queue 0 (one ring, in order)
//   0x7e (surface)     the IOSurface looked up IN THIS PROCESS by the port, its pages imported with BoImport and mapped like any
//                      buffer; the same surface twice gives the same handle while it is open (gpu.hpp surfaceBo's contract)
//
// The fences are the kernel's 64-bit CP timestamps; hakios-metal keeps 32 bits and they are widened back against the newest
// fence this client has seen. Thread safety: hakios-metal calls the transport from several threads; one lock here.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "hakios-metal/gpu.hpp"

namespace hakios::metal::guamp {

// What the port says of an IOSurface: its pages in this process (page aligned, whole pages) and its layout.
struct PortSurface {
    uint64_t address = 0, bytes = 0;
    uint32_t offset = 0, rowBytes = 0, width = 0, height = 0, pixelFormat = 0, planes = 0;
};

// The kernel side, abstract so that the transport is tested on a host against a fake (guamp/tests).
class NativeAdrenoPort {
public:
    virtual ~NativeAdrenoPort() = default;
    // one NativeAdreno ABI method with its fixed records; 0 or the IOReturn the kernel answered
    virtual uint32_t method(uint32_t m, const void* in, size_t inSize, void* out, size_t outSize) = 0;
    // the client memory of TOKEN mapped write-combined in this process (BYTES long), nullptr if not
    virtual void* mapToken(uint32_t token, uint64_t bytes) = 0;
    virtual void unmapToken(uint32_t token, void* address) = 0;
    // the clock hakios-metal's deadlines are in (mach_continuous_time in ns on the phone)
    virtual int64_t nowNs() = 0;
    // IOSurface ID in this process: retained until releaseSurface; false if there is none
    virtual bool surface(uint32_t id, PortSurface* out) = 0;
    virtual void releaseSurface(uint32_t id) = 0;
    virtual void pause(uint32_t microseconds) = 0;
};

// The IOReturn values the transport tells apart (IOKit/IOReturn.h)
enum : uint32_t {
    kNaSuccess = 0,
    kNaNoMemory = 0xe00002bd,
    kNaNoResources = 0xe00002be,
    kNaBadArgument = 0xe00002c2,
    kNaUnsupported = 0xe00002c7,
    kNaNotFound = 0xe00002f0,
    kNaBusy = 0xe00002d5,
    kNaTimeout = 0xe00002d6,
};

// The transport over a port; nullptr with *why when the kernel's answers are not those of a NativeAdreno of a known ABI.
std::unique_ptr<Transport> makeNativeAdrenoTransport(std::unique_ptr<NativeAdrenoPort> port, std::string* why);

// The phone's port: IOAcceleratorES opened with type 0x4147 and the NativeAdreno tunnel (as tu_knl_darwin.cc
// dw_open_connection), or NativeAdrenoGpuPublished with type 0 (direct). Darwin only; nullptr elsewhere.
std::unique_ptr<NativeAdrenoPort> openNativeAdrenoPort(std::string* why);

// For hakios_metal_open (c_api.cpp) with HAKIOS_METAL_NATIVE_ADRENO: the port and the transport together.
std::unique_ptr<Transport> openNativeAdreno(std::string* why);

}  // namespace hakios::metal::guamp
