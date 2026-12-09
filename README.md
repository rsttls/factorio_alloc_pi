# factorio_alloc (AArch64 / Raspberry Pi 5 Edition)

A standalone, zero-dependency Linux AArch64 `LD_PRELOAD` memory allocator engineered specifically to maximize **Factorio UPS** on ARM64 Linux servers and single-board computers like the **Raspberry Pi 5** (BCM2712, Cortex-A76).

In large Factorio saves, steady-state simulation ticks spend very little time inside `malloc`/`free`—they are overwhelmingly **L2/L3/DRAM and TLB latency bound** during pointer-chasing across gigabytes of entities, fluid boxes, belts, and electric networks. On the Raspberry Pi 5's 2 MiB shared L3 and LPDDR4X memory subsystem, `factorio_alloc` significantly outperforms stock `glibc` by keeping working sets compact, isolating hot entity types from passive map objects and load-time churn, aligning structures to 64-byte cache lines, and spreading slabs across Cortex-A76's 4-way 64 KiB L1d cache.

> **Disclaimer:** Everything in this repository has been "vibe coded" using **Google's Gemini** models. Treat this as an experimental prototype and proof of concept rather than battle-tested production software. This is a pure AArch64 port and Cortex-A76 optimization of the original x86_64 `factorio_alloc` prototype—there may still be plenty of room to push ARM64 performance even further with static 32 MiB HugeTLB tuning and 2 MiB mTHP.

## Benchmark Results

### Raspberry Pi 5 (8 GB RAM, BCM2712 Cortex-A76, 4 Cores, 2 MiB L3, Raspberry Pi OS Trixie 64-bit, 16 KiB OS Pages)

#### Factorio 2.0 Space Age — Megabase (`Megabase 600 - after shipspeed.zip`)

**Short Run (`3 × 1000` ticks, `--benchmark-sanitize`, checksum `3124648086`):**

| Allocator | Run 1 / 2 / 3 (ms) | Mean / Tick | Mean UPS | Min Tick Avg | Wall Time | vs. `glibc` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Stock `glibc`** | `39.14 / 39.05 / 39.01` | 39.065 ms | 25.60 UPS | 33.75 ms | 264.30 s | baseline |
| **`factorio_alloc` (ARM64, 32 MiB THP)** | **`34.45 / 34.49 / 34.53`** | **34.487 ms** | **29.00 UPS** | **29.45 ms** | **237.03 s** | **+13.3% UPS** (`-11.7%` tick time) |

**Hardware PMU Counter Breakdown (`perf stat`, 3 × 1000 ticks + load/teardown):**

| PMU Counter | Stock `glibc` | `factorio_alloc` (ARM64) | Delta |
| :--- | :---: | :---: | :---: |
| **User Cycles (`cycles:u`)** | 953.87 B | **828.36 B** | **-13.2%** |
| **Instructions (`instructions:u`)** | 773.53 B | **763.94 B** | **-1.2%** |
| **IPC (Instructions / Cycle)** | 0.81 | **0.92** | **+13.6%** |
| **L1d Load Misses (`L1-dcache-load-misses:u`)** | 8.42 B | **7.93 B** | **-5.8%** |
| **L2d Cache Refills (`l2d_cache_refill:u`)** | 7.06 B | **6.17 B** | **-12.6%** |
| **L1 dTLB Load Misses (`dTLB-load-misses:u`)** | 1.74 B | **1.48 B** | **-14.9%** |

*(Allocator diagnostics on `Megabase 600 - after shipspeed.zip`: `8,006.9 MiB` peak-live vs. `8,039.1 MiB` high-water—only `0.4%` external fragmentation—across `3,869` dedicated arenas, `17.3 MiB` metadata, and `0.0 MiB` leaked on exit.)*

## How It Works

1. **Unified 16 GiB Virtual Window + Multi-Size ARM64 HugeTLB & THP Fronting:**
   Reserves a contiguous 16 GiB virtual address range (headroom for 8 GB RAM + `zram`) and automatically probes `/sys/kernel/mm/hugepages/` in descending order (**`1 GiB` → `32 MiB`** for Pi 5's default 16 KiB kernel → **`2 MiB`** for 4 KiB kernels). Any available static HugeTLB pages are overlaid lazily at the front (`FA_LAZY=1`) via `MAP_FIXED`, spilling seamlessly into THP (`MADV_HUGEPAGE`) when exhausted. Small metadata tables (`meta_pool`, `page_metas`, `pc_table`) skip `MADV_HUGEPAGE` on 16 KiB kernels to avoid faulting 32 MiB PMDs for a few megabytes of metadata.
2. **Pure AArch64 `operator new` Epilogue Unwrapper + 256 B L1d TLS Cache:**
   Linux Factorio binaries statically link `libstdc++`, funneling almost all C++ allocations through a single `operator new` address. `factorio_alloc` strips top-byte TBI/PAC bits and inspects the 32-bit AArch64 instruction stream at the return PC (`bl`/`blr` → `cbz`/`cbnz`/`cmp`+`b.eq`/`b.ne` → `ldp x29, x30` → `ret`) to safely walk the AAPCS64 `x29` frame-pointer chain (with stack-bounds and alignment validation) without hardcoded addresses or debug symbols. Results are cached in a 32-entry (`256 B`) `initial-exec` L1d TLS table backed by a `64 KiB` 4-way shared cache (`wrap_cache`).
3. **ARMv8.2-A LSE + `LDXR`/`WFE` Event-Driven Spinlocks:**
   Uncontended locks execute a single LSE `swpa` instruction (`__atomic_exchange_n`). Contended waiters arm the hardware exclusive monitor with `ldxr` and sleep in `wfe` until the unlocker's `stlr` invalidates the cache line—avoiding busy-spin coherency traffic and power burn across Cortex-A76 cores. Global locks (`pool_lock`, `meta_lock`, `pc_lock`, `os_lock`) sit in isolated 64-byte cache lines to eliminate false-sharing wakeups.
4. **Call-Site Promotion + 256 B PC Locality Bucketing (L3-Sized):**
   Cold singleton sites (`< 32` allocations) pack into per-class nursery arenas, while high-volume entity constructors promote into dedicated type-homogeneous arenas (up to `8,192`, each packed into a single 64-byte cache line). Shifting caller PCs by 8 bits (`FA_PC_SHIFT=8`) co-locates paired constructor allocations while keeping distinct entity loaders isolated. The shared `pc_table` is sized to `1 MiB` (`65,536` entries) to stay friendly to the Pi 5's `2 MiB` shared L3, fronted by a `2 KiB` L1d TLS cache.
5. **Compact 32-Byte `PageMeta` + Geometric Slabs + Recycle Hysteresis:**
   `PageMeta` is packed into `32 bytes` over a `64 KiB` base page quantum (a clean multiple of both 4 KiB and 16 KiB ARM64 OS pages). Dedicated arenas grow slabs geometrically from `64 KiB` up to `2 MiB`, allocating from the lowest physical slab address (binary min-heap) and lowest free bitmap bit (`__builtin_ctzll`). Empty slabs recycle immediately back to the global pool, while single-slab recycle hysteresis (`FA_RECYCLE_HYST=1`) prevents `0→1→0` scratch arenas from thrashing `pool_lock`.
6. **Lock-Free Worker-Thread Per-Arena TLS Magazine (`FA_WTLS=1`):**
   Worker threads (`!tls_is_main`) get a lock-free `64 × 16` per-arena TLS magazine (up to `8,256 B`), eliminating cross-core `Arena` lock contention during multi-threaded ticks while keeping main-thread save-load spatial ordering intact.
7. **Cortex-A76 Cache-Line Alignment, Odd-64B Anti-Aliasing & 16 KiB L1d Way Coloring:**
   Size classes `>= 240 B` are 64-byte aligned (`FA_ALIGN64=1`), and classes `>= 512 B` use odd multiples of 64 bytes (`FA_ODD64=1`) to eliminate set aliasing. Even-64B and small (`<= 160 B`) `>= 512 KiB` slabs reserve `16 KiB` of coloring slack by default (`FA_COLOR_KB=16`, matching Cortex-A76's `64 KiB` 4-way L1d way size = 256 sets × 64 B) to spread slab bases across all 256 L1d sets.
8. **Wrapper-Process Safe:**
   Automatically skips HugeTLB reservation and `LD_PRELOAD` scrubbing inside wrapper tools (`perf`, `sh`, `bash`, `zsh`, `env`, `lsb_release`, `getopt`, `grep`), so `perf stat env LD_PRELOAD=./libfactorio_alloc_pi.so ./bin/arm64/factorio ...` works cleanly.
   
