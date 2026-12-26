# HakiosMetal in UniXNU-guamp

The core of **hakios-metal** (Metal's command model written straight as Adreno A6xx PM4 packets, with Mesa's ir3 compiler
fed by hakios's AIR front end), adapted to the Moto G9 Play's Adreno 610 and to this port's kernel GPU driver (NativeAdreno).

## Origin and licence

- `include/`, `src/`, `tests/`, `LICENSE`, `NOTICE`: from [oosexgang/hakios-xnu-kernel](https://github.com/oosexgang/hakios-xnu-kernel)
  `hakios-metal/` at commit `63fc2b4` (2026-11-06), **MIT**, Copyright (c) 2025-2026 the HakiOS authors. `NOTICE` also carries
  Mesa's MIT notice for the register values.
- `air/`: hakios's AIR to NIR front end and Mesa patches (`tools/mesa/air/`, `tools/mesa/air-frontend.patch`,
  `tools/mesa/air-ir3.patch`, `hakios-metal/tools/mesa/ir3-dump.patch`) from the same commit, **MIT** ("Darwin on redwood
  contributors" / HakiOS). Not built yet (phase F1b).
- `Makefile`, `tools/` (kernels.mk, compiler.mk, kernels/, sweep.cpp, ir3-kernel.cc, check-a6xx.py, mesa/ir3-dump.patch) and
  `air/ir3-*.patch`: from the same commit, MIT; reviewed before use (no network, no shell beyond the compilers, patch and
  llvm-as; files only under the tree and /tmp in one compiler test). Used by the isolated F1b CI workflow.
- `guamp/NativeAdrenoABI.h`: a copy of UniXNU `drivers/NativeAdreno/NativeAdrenoABI.h` at `245aca1`, MIT, NativeAdreno contributors.
- `guamp/*.cpp`, `guamp/*.hpp`, `guamp/tests/`: this port's, MIT.
- Nothing here comes from hakios's `userland/src/HakiosMetalCA.m` (origin without a licence): its ideas may be reimplemented,
  its code is not copied.

## What this port changed in hakios's files (each change is marked `guamp` in the source)

- `include/hakios-metal/a6xx.hpp`: `HAKIOS_METAL_A610` (default 0 = the original A635 tables, unchanged). With 1: chip id
  0x06010000, no LPAC copies, no double threadsize, instr cache 64, 1 SP / CCU, 8 KiB sysmem CCU caches, 132 KiB GMEM with half
  the colour cache, no GMEM fast clear, 16 VSC pipes, tile max 1024x1024, Mesa 25.0.7 / Turnip 26.2 A610 magic registers (no
  UCHE_CLIENT_PF; RB_RBP_CNTL = 1; PC/VFD_POWER_CNTL 0; VPC_DBG_ECO_CNTL 0; UCHE_UNKNOWN_0E12 0x10000000), no FS texture
  prefetch, no cubic filter, no legacy shading-rate registers, 16 vertex inputs, no UBWC.
- `include/hakios-metal/compute.hpp`: `hlsqCopies` defaults to `kHasLpac`.
- `src/command.cpp`: private memory sized by the chip's SP count and fibers.
- `src/compute.cpp`, `src/render.cpp`, `src/texture.cpp`, `src/fake_gpu.cpp`: refusals by name and fake-GPU guardrails for what
  the A610 lacks (LPAC copies, double threadsize, FS texture prefetch, more than 16 vertex inputs, bicubic, UBWC, legacy
  shading-rate registers); on `!kSupportsDoubleThreadsize`, compute sets `SP_CS_CTRL_REG0`/`HLSQ_CS_CNTL_1` to `THREAD128` and
  passes `THREAD64` through `HLSQ_FS_CNTL_0` (matching Mesa Turnip `tu_shader.cc` and Gallium `fd6_compute.cc`).
- `src/compiler.cpp`: keeps `IR3_SINGLE_ONLY` for fragment shaders when `!kSupportsDoubleThreadsize` (so ir3 never emits
  128-wide waves on A610); `lowerFbRead()` allocates framebuffer-fetch texture slots against live post-optimization NIR `tex`
  instructions instead of the stale declared-resource bitmask (unlocking iPadOS 17.7 CoreAnimation `fixed_frag_lph_cph` and
  `fixed_frag_lph_cpf`).
- `src/c_api.cpp`: `HAKIOS_METAL_NATIVE_ADRENO` opens NativeAdreno (`guamp/native_adreno.hpp`) instead of HakiosGPU; the A610
  build refuses a kernel that does not name its chip.
- `Makefile`, `tools/kernels.mk`, `tests/*_test.cpp`: `A610=1` and `guamp-test` targets, explicit fixture regeneration guard,
  and A610-aware host test suite + guardrail checks.

## Checks (2026-12-25)

- `make guamp-test` (`guamp/tests/native_adreno_transport_host.cpp`, ASan + UBSan): `ok (0 failures)`.
- `make test` (A635 default, no Mesa): `261 tests, 0 failed checks`.
- `make test MESA=1` (A635 default, host Mesa 25.0.7 + AIR + ir3): `262 tests, 0 failed checks`.
- `make test A610=1` (Adreno 610, no Mesa): `261 tests, 0 failed checks`.
- `make test MESA=1 A610=1` (Adreno 610 `0x06010000`, host Mesa 25.0.7 + AIR + ir3): `262 tests, 0 failed checks`.
- F1b host sweep on iPadOS 17.7.11 (`21H461`) `QuartzCore.framework/default.metallib` for Adreno 610 (`0x06010000`):
  41/41 vertex (100%), 111/111 fragment (100%), 4/4 non-tile compute kernels (100%; 11/15 compute kernels are Apple4+ `imageblock`
  tile shaders gated by `supportsTileShaders`).
