# factorio_alloc (AArch64 / Raspberry Pi 5 Edition)

A standalone, zero-dependency Linux AArch64 `LD_PRELOAD` memory allocator engineered specifically to maximize **Factorio UPS** on ARM64 Linux servers and single-board computers like the **Raspberry Pi 5** (BCM2712, Cortex-A76).

In large Factorio saves, steady-state simulation ticks spend very little time inside `malloc`/`free`—they are overwhelmingly **L2/L3/DRAM and TLB latency bound** (dropping to ~0.39–0.46 IPC during 10,000-tick runs while pointer-chasing across gigabytes of entities, fluid boxes, belts, and electric networks). On the Raspberry Pi 5's 2 MiB shared L3 and LPDDR4X memory subsystem, `factorio_alloc` beats both stock `glibc` and `mimalloc` 3.7 by keeping working sets compact, isolating hot entity types from passive map objects and load-time churn, aligning structures to 64-byte cache lines, and spreading slabs across Cortex-A76's 4-way 64 KiB L1d cache.

> **Disclaimer:** Everything in this repository has been "vibe coded" using **Google's Gemini** models. Treat this as an experimental prototype and proof of concept rather than battle-tested production software. This is a pure AArch64 port and Cortex-A76 optimization of the original x86_64 `factorio_alloc` prototype—there may still be plenty of room to push ARM64 performance even further.

## Benchmark Results

All benchmarks below were run in matched sessions comparing three configurations:
- **Stock `glibc`**
- **`mimalloc` 3.7** (`MIMALLOC_ALLOW_THP=1 MIMALLOC_USE_LARGE_OS_PAGES=1`)
- **`factorio_alloc`** (ARM64, THP)

---

### Raspberry Pi 5 (8 GB RAM, BCM2712 Cortex-A76, 4 Cores, 2 MiB L3, Raspberry Pi OS Trixie 64-bit)

#### Factorio 2.1.27 — Space Age Megabase (`Megabase 600 - after shipspeed.zip`)

**Short Run (`3 × 1000` ticks, `--benchmark-sanitize`, checksum `3124648086`):**

| Allocator | Run 1 / 2 / 3 (ms) | Mean / Tick | Mean UPS | Min Tick Avg | Wall Time | vs. `glibc` | vs. `mimalloc` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Stock `glibc`** | `39.14 / 39.05 / 39.01` | 39.065 ms | 25.60 UPS | 33.75 ms | 264.30 s | baseline | — |
| **`mimalloc` 3.7** | `36.42 / 37.25 / 36.78` | 36.819 ms | 27.16 UPS | 31.37 ms | 242.84 s | +6.1% UPS | baseline |
| **`factorio_alloc`** | **`34.45 / 34.49 / 34.53`** | **34.487 ms** | **29.00 UPS** | **29.45 ms** | **237.03 s** | **+13.3% UPS** | **+6.8% UPS** |

**Long Run (`1 × 10000` ticks, `--benchmark-sanitize`, checksum `308565211`):**

| Allocator | Mean / Tick | Mean UPS | Min Tick | Wall Time | vs. `glibc` | vs. `mimalloc` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Stock `glibc`** | 39.925 ms | 25.05 UPS | 33.01 ms | 448.41 s | baseline | — |
| **`mimalloc` 3.7** | 36.596 ms | 27.33 UPS | 29.84 ms | 411.92 s | +9.1% UPS | baseline |
| **`factorio_alloc`** | **34.907 ms** | **28.65 UPS** | **28.25 ms** | **394.83 s** | **+14.4% UPS** | **+4.8% UPS** |

*(Allocator diagnostics on the 10,000-tick run: `7,697.4 MiB` peak-live vs. `7,729.4 MiB` high-water—only `0.4%` external fragmentation—across `3,371` dedicated arenas, `7.6 MiB` metadata, and `0.0 MiB` leaked on exit. On the `3 × 1000` run: `8,006.9 MiB` peak-live vs. `8,039.1 MiB` high-water across `3,869` dedicated arenas.)*

#### Hardware PMU Counter Breakdown (`perf stat`)

**Short Run (`3 × 1000` ticks):**

| PMU Counter | Stock `glibc` | `mimalloc` 3.7 | `factorio_alloc` | vs. `glibc` | vs. `mimalloc` |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **User Cycles (`cycles:u`)** | 953.87 B | 861.13 B | **828.36 B** | **-13.2%** | **-3.8%** |
| **Instructions (`instructions:u`)** | 773.53 B | **714.96 B** | 763.94 B | -1.2% | +6.9% |
| **IPC (Instructions / Cycle)** | 0.81 | 0.83 | **0.92** | **+13.6%** | **+10.8%** |
| **L1d Load Misses (`L1-dcache-load-misses:u`)** | 8.42 B | 8.10 B | **7.93 B** | **-5.8%** | **-2.2%** |
| **L2d Cache Refills (`l2d_cache_refill:u`)** | 7.06 B | 6.57 B | **6.17 B** | **-12.6%** | **-6.1%** |
| **L1 dTLB Load Misses (`dTLB-load-misses:u`)** | 1.74 B | **1.47 B** | 1.48 B | -14.9% | +0.7% |

**Long Run (`1 × 10000` ticks):**

| PMU Counter | Stock `glibc` | `mimalloc` 3.7 | `factorio_alloc` | vs. `glibc` | vs. `mimalloc` |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **User Cycles (`cycles:u`)** | 2,160.59 B | 1,918.46 B | **1,802.20 B** | **-16.6%** | **-6.1%** |
| **Instructions (`instructions:u`)** | 836.99 B | **814.33 B** | 835.11 B | -0.2% | +2.6% |
| **IPC (Instructions / Cycle)** | 0.39 | 0.42 | **0.46** | **+17.9%** | **+9.5%** |
| **L1d Load Misses (`L1-dcache-load-misses:u`)** | 19.52 B | 18.84 B | **18.70 B** | **-4.2%** | **-0.7%** |
| **L2d Cache Refills (`l2d_cache_refill:u`)** | 19.62 B | 18.12 B | **17.22 B** | **-12.2%** | **-4.9%** |
| **L1 dTLB Load Misses (`dTLB-load-misses:u`)** | 4.09 B | 3.38 B | **3.17 B** | **-22.5%** | **-6.3%** |

## How It Works

1. **Unified 16 GiB Virtual Window + Multi-Size ARM64 HugeTLB & THP Fronting:**
   Reserves a contiguous 16 GiB virtual address range and automatically probes `/sys/kernel/mm/hugepages/` in descending order (**`1 GiB` → `32 MiB` → `2 MiB`**). Any available static HugeTLB pages are overlaid lazily at the front (`FA_LAZY=1`) via `MAP_FIXED`, spilling seamlessly into THP (`MADV_HUGEPAGE`) when exhausted. Small metadata tables (`meta_pool`, `page_metas`, `pc_table`) skip `MADV_HUGEPAGE` on larger-page kernels to avoid faulting oversized PMDs for a few megabytes of metadata.
2. **Pure AArch64 `operator new` Epilogue Unwrapper + 256 B L1d TLS Cache:**
   Linux Factorio binaries statically link `libstdc++`, funneling almost all C++ allocations through a single `operator new` address. `factorio_alloc` strips top-byte TBI/PAC bits and inspects the 32-bit AArch64 instruction stream at the return PC (`bl`/`blr` → `cbz`/`cbnz`/`cmp`+`b.eq`/`b.ne` → `ldp x29, x30` → `ret`) to safely walk the AAPCS64 `x29` frame-pointer chain (with stack-bounds and alignment validation) without hardcoded addresses or debug symbols. Results are cached in a 32-entry (`256 B`) `initial-exec` L1d TLS table backed by a `64 KiB` 4-way shared cache (`wrap_cache`).
3. **ARMv8.2-A LSE + `LDXR`/`WFE` Event-Driven Spinlocks:**
   Uncontended locks execute a single LSE `swpa` instruction (`__atomic_exchange_n`). Contended waiters arm the hardware exclusive monitor with `ldxr` and sleep in `wfe` until the unlocker's `stlr` invalidates the cache line—avoiding busy-spin coherency traffic and power burn across Cortex-A76 cores. Global locks (`pool_lock`, `meta_lock`, `pc_lock`, `os_lock`) sit in isolated 64-byte cache lines to eliminate false-sharing wakeups.
4. **Call-Site Promotion + 256 B PC Locality Bucketing (L3-Sized):**
   Cold singleton sites (`< 32` allocations) pack into per-class nursery arenas, while high-volume entity constructors promote into dedicated type-homogeneous arenas (up to `8,192`, each packed into a single 64-byte cache line). Shifting caller PCs by 8 bits (`FA_PC_SHIFT=8`) co-locates paired constructor allocations while keeping distinct entity loaders isolated. The shared `pc_table` is sized to `1 MiB` (`65,536` entries) to stay friendly to the Pi 5's `2 MiB` shared L3, fronted by a `2 KiB` L1d TLS cache.
5. **Compact 32-Byte `PageMeta` + Geometric Slabs + Recycle Hysteresis:**
   `PageMeta` is packed into `32 bytes` over a `64 KiB` base page quantum. Dedicated arenas grow slabs geometrically from `64 KiB` up to `2 MiB`, allocating from the lowest physical slab address (binary min-heap) and lowest free bitmap bit (`__builtin_ctzll`). Empty slabs recycle immediately back to the global pool, while single-slab recycle hysteresis (`FA_RECYCLE_HYST=1`) prevents `0→1→0` scratch arenas from thrashing `pool_lock`.
6. **Lock-Free Worker-Thread Per-Arena TLS Magazine (`FA_WTLS=1`):**
   Worker threads (`!tls_is_main`) get a lock-free `64 × 16` per-arena TLS magazine (up to `8,256 B`), eliminating cross-core `Arena` lock contention during multi-threaded ticks while keeping main-thread save-load spatial ordering intact.
7. **Cortex-A76 Cache-Line Alignment, Odd-64B Anti-Aliasing & 16 KiB L1d Way Coloring:**
   Size classes `>= 240 B` are 64-byte aligned (`FA_ALIGN64=1`), and classes `>= 512 B` use odd multiples of 64 bytes (`FA_ODD64=1`) to eliminate set aliasing. Even-64B and small (`<= 160 B`) `>= 512 KiB` slabs reserve `16 KiB` of coloring slack by default (`FA_COLOR_KB=16`, matching Cortex-A76's `64 KiB` 4-way L1d way size = 256 sets × 64 B) to spread slab bases across all 256 L1d sets.
8. **Wrapper-Process Safe:**
   Automatically skips HugeTLB reservation and `LD_PRELOAD` scrubbing inside wrapper tools (`perf`, `sh`, `bash`, `zsh`, `env`, `lsb_release`, `getopt`, `grep`), so `perf stat env LD_PRELOAD=./libfactorio_alloc_pi.so ./bin/arm64/factorio ...` works cleanly.

## Building

Requires only `gcc` and `glibc` on AArch64 Linux (`-mcpu=cortex-a76` enables ARMv8.2-A LSE atomics):

```bash
gcc -O3 -mcpu=cortex-a76 -shared -fPIC -fvisibility=hidden \
    -fno-omit-frame-pointer -Wall -Wextra -pthread \
    -o libfactorio_alloc_pi.so factorio_alloc.c
