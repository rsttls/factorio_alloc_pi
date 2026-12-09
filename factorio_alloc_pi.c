#define _GNU_SOURCE
#if !defined(__aarch64__)
#error "This build of factorio_alloc.c targets AArch64 (ARM64) Linux only."
#endif

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <elf.h>
#include <pthread.h>
#include <sys/auxv.h>
#include <sys/mman.h>
#include <linux/mman.h>

#ifndef MAP_HUGE_SHIFT
#define MAP_HUGE_SHIFT 26
#endif
#ifndef MAP_HUGE_2MB
#define MAP_HUGE_2MB  (21 << MAP_HUGE_SHIFT)
#endif
#ifndef MAP_HUGE_32MB
#define MAP_HUGE_32MB (25 << MAP_HUGE_SHIFT)
#endif
#ifndef MAP_HUGE_1GB
#define MAP_HUGE_1GB  (30 << MAP_HUGE_SHIFT)
#endif

#define EXPORT __attribute__((visibility("default")))

// ============================================================================
// factorio_alloc (AArch64 / Raspberry Pi 5 BCM2712 Cortex-A76 Edition)
// - Standalone unified 16 GiB virtual pool (8 GB RAM + zram headroom):
//     * Auto-claims free HugeTLB pages (1 GiB -> 32 MiB -> 2 MiB) via MAP_FIXED
//     * Seamless THP overflow (32 MiB PMD on 16K Pi 5 kernel, 2 MiB on 4K)
// - 64 KiB base page quantum (clean multiple of both 4K & 16K OS pages)
// - Pure AArch64 instruction-stream epilogue unwrapper for statically linked
//   C++ operator new / operator new[] / nothrow new + 256 B L1d TLS wrap cache
// - ARMv8.2-A LSE fast-path + LDXR/WFE sleep spinlocks in padded cache lines
// - Call-site promotion (up to 8192 arenas) with 256 B PC locality bucketing
// - Exact binary min-heap per arena + lowest-bit slab bitmap compaction +
//   single-slab recycle hysteresis + worker-only TLS magazine
// - 64 B cache-line alignment (>= 240 B) + odd-64B anti-aliasing (>= 512 B) +
//   16 KiB Cortex-A76 L1d way coloring (256 sets x 64 B)
// ============================================================================

#define PAGE_SHIFT        16ULL                        // 64 KiB base quantum
#define PAGE_SIZE         (1ULL << PAGE_SHIFT)         // 65,536 B
#define MED_SLAB_PAGES    4U                           // 256 KiB for > 1024 B classes
#define MAX_POOL_GB       16ULL                        // 16 GiB virtual pool
#define MAX_PAGES         ((MAX_POOL_GB << 30) >> PAGE_SHIFT) // 262,144 pages
#define PAGE_BM_WORDS     (MAX_PAGES / 64)             // 4,096 words (32 KiB)
#define PAGE_BM_L1_WORDS  (PAGE_BM_WORDS / 64)         // 64 words (512 B)

#define MAX_CLASSES       128
#define MAX_LUT_IDX       2053                         // (32832 + 15) >> 4
#define MAX_ARENAS        8192
#define PC_TABLE_SIZE     65536                        // 1 MiB (fits within Pi 5 2 MiB L3)
#define WRAP_CACHE_SIZE   8192                         // 64 KiB L2-resident shared cache
#define TLS_WRAP_SIZE     32                           // 256 B L1d per-thread wrap cache
#define TLS_PC_CACHE_SIZE 128                          // 2 KiB L1d per-thread arena cache
#define MAX_OS_FALLBACKS  16384
#define DEFAULT_COLOR_KB  16                           // Cortex-A76: 64 KiB 4-way L1d -> 16 KiB/way

#define KIND_FREE         0
#define KIND_SLAB_HEAD    1
#define KIND_SLAB_TAIL    2
#define KIND_LARGE_HEAD   3
#define KIND_LARGE_TAIL   4

typedef struct __attribute__((aligned(64))) {
    int lock;
} PadLock;

typedef struct {
    union {
        uint64_t *bm;           // KIND_SLAB_HEAD: bitmap storage (bm[-1] holds bm_cap)
        size_t    usable_bytes; // KIND_LARGE_HEAD: exact usable capacity
    };
    uint32_t  head_page;        // head page index for SLAB_TAIL / LARGE_TAIL
    uint32_t  free_count;       // KIND_SLAB_HEAD: free slots; KIND_LARGE_HEAD: span npages
    uint32_t  num_slots;        // KIND_SLAB_HEAD: total slots in slab
    uint32_t  heap_pos;         // index in Arena::avail_heap (0xFFFFFFFF if not in heap)
    uint16_t  base_bias;        // 64B-multiple cache-set color offset
    uint16_t  hint_word;        // first potentially non-zero bitmap word
    uint16_t  arena_id;         // owning Arena index
    uint8_t   slab_pages;       // 1..64 pages
    uint8_t   kind;             // KIND_FREE..KIND_LARGE_TAIL
} PageMeta;
_Static_assert(sizeof(PageMeta) == 32, "PageMeta must remain 32 bytes");

typedef struct __attribute__((aligned(64))) {
    int       lock;
    uint32_t  slot_size;
    uint64_t  magic_mul;
    uint32_t *avail_heap;       // binary min-heap of PageMeta indices ordered by physical page
    uint32_t  avail_len;
    uint32_t  avail_cap;
    uint32_t  live_pages;
    uint32_t  peak_pages;
    uint32_t  slabs_minted;
    uint32_t  color_seq;
    uintptr_t caller_pc;
    uint8_t   base_class;
    uint8_t   min_slab_pages;
    uint8_t   is_nursery;
} Arena;
_Static_assert(sizeof(Arena) == 64, "Arena must fit in one 64B Cortex-A76 cache line");

typedef struct {
    uint64_t key;               // ((uint64_t)(bclass + 1) << 48) | (pc & 0xFFFFFFFFFFFF)
    uint32_t hits;
    uint16_t arena_id;          // 0xFFFF until promoted
} PcSite;

typedef struct {
    uint64_t key;
    uint16_t arena_id;
} TlsPcEntry;

static __thread __attribute__((tls_model("initial-exec"))) TlsPcEntry tls_pc_cache[TLS_PC_CACHE_SIZE];
static __thread __attribute__((tls_model("initial-exec"))) uint64_t   tls_wrap_cache[TLS_WRAP_SIZE];

#define WTLS_BUCKETS 64
#define WTLS_DEPTH   16
typedef struct {
    uint16_t arena_id;
    uint16_t count;
    void    *ptrs[WTLS_DEPTH];
} WtlsBucket;
typedef struct {
    WtlsBucket b[WTLS_BUCKETS];
} WtlsCache;

static __thread __attribute__((tls_model("initial-exec"))) int        tls_is_main;
static __thread __attribute__((tls_model("initial-exec"))) WtlsCache *tls_wtls_ptr;
static pthread_key_t wtls_key;
static int           wtls_key_ready;

// Packed single-word atomic entry: bit 63 = valid, bit 48 = is_wrapper, bits [47:0] = canonical pc
static uint64_t       wrap_cache[WRAP_CACHE_SIZE] __attribute__((aligned(64)));
static uint32_t       stat_wrap_misses;

typedef struct {
    void  *base;
    void  *user_ptr;
    size_t map_size;
    size_t usable;
} OsAllocEntry;

static size_t         os_page_size = 4096ULL;
static uint8_t       *pool_base;
static size_t         pool_size;
static size_t         pool_huge_bytes;
static size_t         pool_huge_budget;
static size_t         pool_huge_off;
static size_t         pool_huge_slice;
static int            pool_huge_flag;
static const char    *pool_huge_label = "THP";
static int            pool_huge_failed;
static int            pool_is_hugetlb;
static uint32_t       pool_total_pages;
static uint32_t       pool_high_water;
static uint32_t       pool_live_pages;
static uint32_t       pool_peak_pages;
static uintptr_t      exe_load_bias;

// Isolated cache-line-aligned global spinlocks (prevents WFE false-sharing on Cortex-A76)
static PadLock        pool_lock;
static PadLock        meta_lock;
static PadLock        pc_lock;
static PadLock        os_lock;

// Global free 64 KiB page bitmap (bit 1 = free, bit 0 = allocated)
static uint64_t       page_bm_l2[PAGE_BM_WORDS] __attribute__((aligned(64)));
static uint64_t       page_bm_l1[PAGE_BM_L1_WORDS] __attribute__((aligned(64)));
static uint32_t       large_color_seq __attribute__((aligned(64)));

// Metadata bump pool (demand-paged for slab bitmaps, min-heaps, and worker TLS tables)
#define META_POOL_BYTES (128ULL << 20)
static uint8_t       *meta_pool;
static size_t         meta_bump;

static PageMeta      *page_metas;
static Arena          arenas[MAX_ARENAS];
static uint32_t       num_classes;
static uint32_t       class_slots[MAX_CLASSES];
static uint16_t       nursery_arena[MAX_CLASSES];
static uint16_t       next_arena;
static uint8_t        size_lut[MAX_LUT_IDX + 1] __attribute__((aligned(64)));
static uint8_t        class_8b = 0xFF;

static PcSite        *pc_table;

static OsAllocEntry   os_allocs[MAX_OS_FALLBACKS];
static uint32_t       os_alloc_count;

// Runtime configuration flags
static int            cfg_pool_gb      = 0;  // 0 = auto-claim free HugeTLB pages, -1 = THP/base only
static int            cfg_thp          = 1;  // 1 = MADV_HUGEPAGE on main pool, 0 = disable THP advice
static int            cfg_lazy         = 1;  // 1 = lazy HugeTLB slice commitment, 0 = upfront
static int            cfg_unwrap       = 1;
static int            cfg_promote      = 32;
static int            cfg_pc_shift     = 8;  // 256 B bucket to co-locate sibling constructor allocs
static int            cfg_geom_slab    = 2;
static int            cfg_full_recycle = 1;
static int            cfg_recycle_hyst = 1;
static int            cfg_wtls         = 1;
static int            cfg_color        = 1;
static int            cfg_odd64        = 1;  // odd-64B anti-aliasing for classes >= 512 B
static int            cfg_align64      = 1;  // 64B cache-line alignment for classes >= 240 B
static int            cfg_slack_col    = 1;
static int            cfg_color_kb     = DEFAULT_COLOR_KB;
static int            cfg_even_color   = 1;
static int            cfg_a48          = 0;
static int            cfg_a600         = 1;
static int            cfg_allow_8b     = 1;
static int            cfg_tight_big    = 0;
static int            cfg_stats        = 0;
static int            init_state __attribute__((aligned(64))) = 0;

// ============================================================================
// ARMv8.2-A LSE + LDXR/WFE Event-Driven Spinlock
// ============================================================================
static inline void spin_lock(int *lk) {
    if (__builtin_expect(__atomic_exchange_n(lk, 1, __ATOMIC_ACQUIRE) == 0, 1)) {
        return;
    }
    for (;;) {
        uint32_t tmp;
        __asm__ __volatile__(
            "sevl\n"
            "1:\n"
            "wfe\n"
            "ldxr %w0, [%1]\n"
            "cbnz %w0, 1b\n"
            "clrex\n"
            : "=&r"(tmp)
            : "r"(lk)
            : "memory"
        );
        if (__atomic_exchange_n(lk, 1, __ATOMIC_ACQUIRE) == 0) {
            return;
        }
    }
}

static inline void spin_unlock(int *lk) {
    __atomic_store_n(lk, 0, __ATOMIC_RELEASE);
}

static inline uintptr_t strip_va_tags(uintptr_t addr) {
    // Strip top-byte TBI / upper PAC bits to obtain canonical 48-bit Linux user VA
    return addr & 0x0000FFFFFFFFFFFFULL;
}

static inline uint64_t hash64(uint64_t k) {
    k ^= k >> 33;
    k *= 0xff51afd7ed558ccdULL;
    k ^= k >> 33;
    return k;
}

static int env_flag(const char *name, int def) {
    const char *v = getenv(name);
    if (!v || !*v) return def;
    return atoi(v);
}

static void *meta_alloc(size_t bytes) {
    bytes = (bytes + 63ULL) & ~63ULL;
    spin_lock(&meta_lock.lock);
    if (!meta_pool || meta_bump + bytes > META_POOL_BYTES) {
        spin_unlock(&meta_lock.lock);
        void *p = mmap(NULL, bytes, PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        return (p == MAP_FAILED) ? NULL : p;
    }
    void *p = meta_pool + meta_bump;
    meta_bump += bytes;
    spin_unlock(&meta_lock.lock);
    return p;
}

// ============================================================================
// AArch64 Machine-Code Epilogue Unwrapper for Statically-Linked operator new
// ============================================================================
// Inspects the 32-bit AArch64 instruction stream at `pc` after `bl`/`blr malloc`.
// Returns 1 iff `pc` is a thin wrapper epilogue that restores the AAPCS64 frame
// record (`ldp x29, x30, [sp...]`) and executes `ret`, guaranteeing `fp[0]`
// points to the wrapper's saved `{prev_fp, caller_lr}` frame record.
static int32_t decode_wrapper_arm64(uintptr_t pc) {
    pc = strip_va_tags(pc);
    if (pc < 0x10000ULL || (pc & 3ULL) != 0) return 0;
    const uint32_t *ins = (const uint32_t *)pc;

    uint32_t prev = ins[-1];
    int after_call = ((prev & 0xFC000000U) == 0x94000000U) || // `bl imm26`
    ((prev & 0xFFFFFC1FU) == 0xD63F0000U);   // `blr Xn`
    if (!after_call) return 0;

    const uint32_t *ep = NULL;
    uint32_t i0 = ins[0];
    if ((i0 & 0xFF00001FU) == 0xB4000000U) {
        // `cbz x0, <oom>` -> fallthrough is epilogue
        ep = ins + 1;
    } else if ((i0 & 0xFF00001FU) == 0xB5000000U) {
        // `cbnz x0, <epilogue>` -> forward branch to epilogue
        int32_t imm19 = (int32_t)((i0 >> 5) & 0x7FFFFU);
        if (imm19 & 0x40000) imm19 |= ~0x7FFFF;
        if (imm19 > 0 && imm19 <= 24) ep = ins + imm19;
    } else if (i0 == 0xF100001FU || i0 == 0xEA00001FU) {
        // `cmp x0, #0` or `tst x0, x0` followed by `b.eq` / `b.ne`
        uint32_t i1 = ins[1];
        if ((i1 & 0xFF00001FU) == 0x54000000U) {
            ep = ins + 2;
        } else if ((i1 & 0xFF00001FU) == 0x54000001U) {
            int32_t imm19 = (int32_t)((i1 >> 5) & 0x7FFFFU);
            if (imm19 & 0x40000) imm19 |= ~0x7FFFF;
            if (imm19 > 0 && imm19 <= 24) ep = ins + 1 + imm19;
        }
    } else if ((i0 & 0xFFC003E0U) == 0xA8C003E0U ||
        (i0 & 0xFFC003E0U) == 0xA94003E0U ||
        (i0 & 0xFFC003E0U) == 0xF94003E0U ||
        (i0 & 0xFFE00FE0U) == 0xF84007E0U ||
        (i0 & 0xFF8003FFU) == 0x910003FFU ||
        i0 == 0x910003BFU) {
        // Direct wrapper epilogue (e.g. nothrow new)
        ep = ins;
        }

        if (!ep) return 0;

        int saw_fp_restore = 0;
    int jumps = 0;
    for (int steps = 0; steps < 8; steps++) {
        uint32_t w = ep[steps];
        if (w == 0xD65F03C0U || w == 0xD65F0BFFU || w == 0xD65F0FFFU) {
            // `ret` / `retaa` / `retab`
            return saw_fp_restore ? 1 : 0;
        }
        if ((w & 0xFC000000U) == 0x14000000U) {
            // Short forward unconditional `b <epilogue>` over inline cold path
            int32_t imm26 = (int32_t)(w & 0x03FFFFFFU);
            if (imm26 & 0x02000000) imm26 |= ~0x03FFFFFF;
            if (imm26 > 0 && imm26 <= 32 && ++jumps <= 1) {
                ep += steps + imm26;
                steps = -1;
                continue;
            }
            return 0;
        }
        if ((w & 0xFFC07FFFU) == 0xA8C07BFDU || (w & 0xFFC07FFFU) == 0xA9407BFDU) {
            // `ldp x29, x30, [sp], #imm` or `ldp x29, x30, [sp, #imm]`
            saw_fp_restore = 1;
            continue;
        }
        if ((w & 0xFFC003E0U) == 0xA8C003E0U || // `ldp Xt, Xt2, [sp], #imm`
            (w & 0xFFC003E0U) == 0xA94003E0U || // `ldp Xt, Xt2, [sp, #imm]`
            (w & 0xFFC003E0U) == 0xF94003E0U || // `ldr Xt, [sp, #uimm]`
            (w & 0xFFE00FE0U) == 0xF84007E0U || // `ldr Xt, [sp], #simm`
            (w & 0xFF8003FFU) == 0x910003FFU || // `add sp, sp, #imm`
            w == 0x910003BFU                 || // `mov sp, x29`
            w == 0xD50323BFU                 || // `autiasp`
            w == 0xD503201FU) {                 // `nop`
                continue;
            }
            return 0;
    }
    return 0;
}

static inline int32_t is_wrapper_pc(uintptr_t pc) {
    uint64_t pc48 = (uint64_t)strip_va_tags(pc);
    // L1d direct-mapped TLS cache (256 B): AArch64 instructions are 4-byte aligned
    uint32_t tslot = (uint32_t)((pc48 >> 2) ^ (pc48 >> 10)) & (TLS_WRAP_SIZE - 1U);
    uint64_t tentry = tls_wrap_cache[tslot];
    if (__builtin_expect((tentry & 0x0000FFFFFFFFFFFFULL) == pc48 && tentry != 0, 1)) {
        return (int32_t)((tentry >> 48) & 1U);
    }

    uint64_t h    = hash64(pc48);
    uint32_t base = (uint32_t)(h & (WRAP_CACHE_SIZE - 4U));
    for (uint32_t w = 0; w < 4U; w++) {
        uint64_t entry = __atomic_load_n(&wrap_cache[base + w], __ATOMIC_RELAXED);
        if (__builtin_expect((entry & 0x0000FFFFFFFFFFFFULL) == pc48 && entry != 0, 1)) {
            tls_wrap_cache[tslot] = entry;
            return (int32_t)((entry >> 48) & 1U);
        }
        if (entry == 0) break;
    }

    __atomic_fetch_add(&stat_wrap_misses, 1U, __ATOMIC_RELAXED);
    int32_t d = decode_wrapper_arm64(pc48);
    uint64_t packed = (1ULL << 63) | ((uint64_t)(uint32_t)d << 48) | pc48;
    tls_wrap_cache[tslot] = packed;

    uint32_t victim = base + (uint32_t)((h >> 16) & 3U);
    int placed = 0;
    for (uint32_t w = 0; w < 4U; w++) {
        uint64_t entry = __atomic_load_n(&wrap_cache[base + w], __ATOMIC_RELAXED);
        if (entry == 0 || (entry & 0x0000FFFFFFFFFFFFULL) == pc48) {
            victim = base + w;
            placed = 1;
            break;
        }
    }
    if (!placed) {
        uint32_t rot = (uint32_t)((h >> 16) & 3U);
        for (uint32_t w = 0; w < 4U; w++) {
            uint32_t slot = base + ((rot + w) & 3U);
            uint64_t entry = __atomic_load_n(&wrap_cache[slot], __ATOMIC_RELAXED);
            if (((entry >> 48) & 1U) == 0) {
                victim = slot;
                break;
            }
        }
    }
    __atomic_store_n(&wrap_cache[victim], packed, __ATOMIC_RELAXED);
    return d;
}

static inline uintptr_t resolve_caller(uintptr_t *fp, uintptr_t ra) {
    uintptr_t pc = strip_va_tags(ra);
    if (!cfg_unwrap) return pc;
    if (is_wrapper_pc(pc)) {
        uintptr_t *fp1 = (uintptr_t *)fp[0];
        if ((uintptr_t)fp1 > (uintptr_t)fp &&
            ((uintptr_t)fp1 - (uintptr_t)fp) < (64ULL << 10) &&
            ((uintptr_t)fp1 & 7ULL) == 0) {
            pc = strip_va_tags(fp1[1]);
        // Unwrap 2nd chained wrapper (e.g. nothrow operator new -> operator new)
        if (is_wrapper_pc(pc)) {
            uintptr_t *fp2 = (uintptr_t *)fp1[0];
            if ((uintptr_t)fp2 > (uintptr_t)fp1 &&
                ((uintptr_t)fp2 - (uintptr_t)fp1) < (64ULL << 10) &&
                ((uintptr_t)fp2 & 7ULL) == 0) {
                pc = strip_va_tags(fp2[1]);
                }
        }
            }
    }
    return pc;
}

// ============================================================================
// Global 64 KiB Free-Page Bitmap (Lowest Physical Address First)
// ============================================================================
static inline void page_bm_set_free(uint32_t p) {
    uint32_t w = p >> 6;
    uint32_t b = p & 63;
    page_bm_l2[w] |= (1ULL << b);
    page_bm_l1[w >> 6] |= (1ULL << (w & 63));
}

static inline void page_bm_clear_free(uint32_t p) {
    uint32_t w = p >> 6;
    uint32_t b = p & 63;
    uint64_t nw = (page_bm_l2[w] &= ~(1ULL << b));
    if (nw == 0) {
        page_bm_l1[w >> 6] &= ~(1ULL << (w & 63));
    }
}

static inline int page_bm_is_free(uint32_t p) {
    return (int)((page_bm_l2[p >> 6] >> (p & 63)) & 1ULL);
}

// Must be called with pool_lock held (or during single-threaded ensure_init):
// overlays [pool_huge_off .. end_byte) in HugeTLB slices (1 GiB / 32 MiB / 2 MiB)
static void ensure_pool_huge_slices(uint32_t p, uint32_t npages) {
    if (__builtin_expect(pool_huge_failed || pool_huge_off >= pool_huge_budget || pool_huge_slice == 0, 1)) {
        return;
    }
    size_t end_byte = (size_t)(p + npages) << PAGE_SHIFT;
    const size_t slice = pool_huge_slice;
    while (pool_huge_off < end_byte && pool_huge_off < pool_huge_budget) {
        uint8_t *cur = pool_base + pool_huge_off;
        void *hp = mmap(cur, slice, PROT_READ | PROT_WRITE,
                        MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | pool_huge_flag | MAP_POPULATE | MAP_FIXED,
                        -1, 0);
        if (hp == MAP_FAILED) {
            // Restore demand-paged backing in case MAP_FIXED unmapped before failing
            void *rp = mmap(cur, slice, PROT_READ | PROT_WRITE,
                            MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE | MAP_FIXED, -1, 0);
            if (rp != MAP_FAILED && cfg_thp) madvise(cur, slice, MADV_HUGEPAGE);
            pool_huge_failed = 1;
            return;
        }
        pool_is_hugetlb  = 1;
        pool_huge_bytes += slice;
        pool_huge_off   += slice;
    }
}

// Allocate `npages` contiguous 64 KiB pages at the lowest available physical offset
static int32_t pool_alloc_pages(uint32_t npages) {
    if (pool_total_pages == 0) return -1;
    spin_lock(&pool_lock.lock);

    if (npages == 1) {
        uint32_t l1_cnt = (pool_total_pages + 4095U) >> 12;
        for (uint32_t g = 0; g < l1_cnt; g++) {
            uint64_t l1 = page_bm_l1[g];
            if (!l1) continue;
            uint32_t w = (g << 6) + (uint32_t)__builtin_ctzll(l1);
            uint32_t b = (uint32_t)__builtin_ctzll(page_bm_l2[w]);
            uint32_t p = (w << 6) + b;
            if (p >= pool_total_pages) break;
            ensure_pool_huge_slices(p, 1U);
            page_bm_clear_free(p);
            if (p + 1 > pool_high_water) pool_high_water = p + 1;
            pool_live_pages += 1U;
            if (pool_live_pages > pool_peak_pages) pool_peak_pages = pool_live_pages;
            spin_unlock(&pool_lock.lock);
            return (int32_t)p;
        }
        spin_unlock(&pool_lock.lock);
        return -1;
    }

    uint32_t limit = pool_total_pages;
    uint32_t p = 0;
    while (p + npages <= limit) {
        uint32_t g = p >> 12;
        if (page_bm_l1[g] == 0) {
            p = (g + 1U) << 12;
            continue;
        }
        uint32_t w = p >> 6;
        uint64_t word = page_bm_l2[w] >> (p & 63);
        if (word == 0) {
            p = (w + 1U) << 6;
            continue;
        }
        uint32_t skip = (uint32_t)__builtin_ctzll(word);
        p += skip;
        if (p + npages > limit) break;

        uint32_t ok = 1;
        for (uint32_t k = 1; k < npages; k++) {
            if (!page_bm_is_free(p + k)) {
                p = p + k + 1;
                ok = 0;
                break;
            }
        }
        if (ok) {
            ensure_pool_huge_slices(p, npages);
            for (uint32_t k = 0; k < npages; k++) {
                page_bm_clear_free(p + k);
            }
            if (p + npages > pool_high_water) pool_high_water = p + npages;
            pool_live_pages += npages;
            if (pool_live_pages > pool_peak_pages) pool_peak_pages = pool_live_pages;
            spin_unlock(&pool_lock.lock);
            return (int32_t)p;
        }
    }

    spin_unlock(&pool_lock.lock);
    return -1;
}

static void pool_free_pages(uint32_t start_page, uint32_t npages, int clear_bm) {
    spin_lock(&pool_lock.lock);
    if (clear_bm) {
        page_metas[start_page].bm = NULL;
    }
    for (uint32_t k = 0; k < npages; k++) {
        page_metas[start_page + k].kind = KIND_FREE;
        page_bm_set_free(start_page + k);
    }
    if (pool_live_pages >= npages) pool_live_pages -= npages;
    spin_unlock(&pool_lock.lock);
}

// ============================================================================
// Exact Per-Arena Binary Min-Heap of Partially-Free Slabs
// ============================================================================
static inline void arena_heap_push(Arena *a, uint32_t pidx) {
    if (a->avail_len >= a->avail_cap) {
        uint32_t ncap = (a->avail_cap == 0) ? 16U : (a->avail_cap << 1);
        uint32_t *nh = (uint32_t *)meta_alloc((size_t)ncap * sizeof(uint32_t));
        if (!nh) return;
        if (a->avail_len > 0) {
            memcpy(nh, a->avail_heap, (size_t)a->avail_len * sizeof(uint32_t));
        }
        a->avail_heap = nh;
        a->avail_cap = ncap;
    }
    uint32_t i = a->avail_len++;
    while (i > 0) {
        uint32_t parent = (i - 1U) >> 1;
        uint32_t pp = a->avail_heap[parent];
        if (pp <= pidx) break;
        a->avail_heap[i] = pp;
        page_metas[pp].heap_pos = i;
        i = parent;
    }
    a->avail_heap[i] = pidx;
    page_metas[pidx].heap_pos = i;
}

static inline void arena_heap_remove(Arena *a, uint32_t pidx) {
    uint32_t i = page_metas[pidx].heap_pos;
    if (i >= a->avail_len) return;
    page_metas[pidx].heap_pos = 0xFFFFFFFFU;
    uint32_t last = a->avail_heap[--a->avail_len];
    if (i == a->avail_len) return;

    while (i > 0) {
        uint32_t parent = (i - 1U) >> 1;
        uint32_t pp = a->avail_heap[parent];
        if (pp <= last) break;
        a->avail_heap[i] = pp;
        page_metas[pp].heap_pos = i;
        i = parent;
    }
    for (;;) {
        uint32_t l = (i << 1) + 1U;
        if (l >= a->avail_len) break;
        uint32_t r = l + 1U;
        uint32_t c = (r < a->avail_len && a->avail_heap[r] < a->avail_heap[l]) ? r : l;
        uint32_t cp = a->avail_heap[c];
        if (last <= cp) break;
        a->avail_heap[i] = cp;
        page_metas[cp].heap_pos = i;
        i = c;
    }
    a->avail_heap[i] = last;
    page_metas[last].heap_pos = i;
}

// ============================================================================
// Initialization & Size-Class Table Construction
// ============================================================================
static void init_arena(uint16_t aid, uint8_t bclass, uint32_t slot_size,
                       uintptr_t pc, uint8_t is_nursery) {
    Arena *a = &arenas[aid];
    a->lock           = 0;
    a->slot_size      = slot_size;
    a->magic_mul      = ((1ULL << 40) + slot_size - 1ULL) / slot_size;
    a->avail_heap     = NULL;
    a->avail_len      = 0;
    a->avail_cap      = 0;
    a->live_pages     = 0;
    a->peak_pages     = 0;
    a->slabs_minted   = 0;
    a->color_seq      = (uint32_t)aid * 17U;
    a->caller_pc      = pc;
    a->base_class     = bclass;
    a->min_slab_pages = (slot_size <= 1024U) ? 1U : (uint8_t)MED_SLAB_PAGES;
    a->is_nursery     = is_nursery;
                       }

                       static int is_target_process(void) {
                           if (env_flag("FA_FORCE_INIT", 0)) return 1;
                           const char *prog = program_invocation_short_name;
                           if (!prog) return 1;
                           if (strcmp(prog, "perf") == 0 || strcmp(prog, "sh") == 0 ||
                               strcmp(prog, "bash") == 0 || strcmp(prog, "zsh") == 0 ||
                               strcmp(prog, "env") == 0  || strcmp(prog, "lsb_release") == 0 ||
                               strcmp(prog, "getopt") == 0 || strcmp(prog, "grep") == 0) {
                               return 0;
                               }
                               return 1;
                       }

                       static size_t read_sysfs_ulong(const char *path) {
                           int fd = open(path, O_RDONLY);
                           if (fd < 0) return 0;
                           char buf[32];
                           ssize_t n = read(fd, buf, sizeof(buf) - 1);
                           close(fd);
                           if (n <= 0) return 0;
                           buf[n] = '\0';
                           long v = atol(buf);
                           return (v > 0) ? (size_t)v : 0;
                       }

                       // Auto-detects best available ARM64 HugeTLB pool: 1 GiB -> 32 MiB (Pi 5 16K) -> 2 MiB
                       static size_t detect_hugetlb_pool(size_t *out_slice, int *out_flag, const char **out_label) {
                           static const struct {
                               const char *path;
                               size_t      slice;
                               int         flag;
                               const char *label;
                           } candidates[] = {
                               { "/sys/kernel/mm/hugepages/hugepages-1048576kB/free_hugepages", 1ULL << 30,  MAP_HUGE_1GB,  "1GiB hugetlb"  },
                               { "/sys/kernel/mm/hugepages/hugepages-32768kB/free_hugepages",   32ULL << 20, MAP_HUGE_32MB, "32MiB hugetlb" },
                               { "/sys/kernel/mm/hugepages/hugepages-2048kB/free_hugepages",    2ULL << 20,  MAP_HUGE_2MB,  "2MiB hugetlb"  },
                           };
                           for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
                               size_t cnt = read_sysfs_ulong(candidates[i].path);
                               if (cnt > 0) {
                                   *out_slice = candidates[i].slice;
                                   *out_flag  = candidates[i].flag;
                                   *out_label = candidates[i].label;
                                   return cnt * candidates[i].slice;
                               }
                           }
                           *out_slice = 0;
                           *out_flag  = 0;
                           *out_label = cfg_thp ? ((os_page_size >= 16384ULL) ? "32MiB THP" : "2MiB THP") : "base pages";
                           return 0;
                       }

                       static void arena_free_direct(void *p);

                       static void wtls_flush_thread(void *arg) {
                           WtlsCache *c = (WtlsCache *)arg;
                           if (!c) return;
                           tls_wtls_ptr = NULL;
                           for (int i = 0; i < WTLS_BUCKETS; i++) {
                               uint16_t cnt = c->b[i].count;
                               c->b[i].count = 0;
                               for (uint16_t j = 0; j < cnt; j++) {
                                   arena_free_direct(c->b[i].ptrs[j]);
                               }
                           }
                       }

                       static WtlsCache *wtls_get_or_init(void) {
                           WtlsCache *c = tls_wtls_ptr;
                           if (__builtin_expect(c != NULL, 1)) return c;
                           c = (WtlsCache *)meta_alloc(sizeof(WtlsCache));
                           if (!c) return NULL;
                           memset(c, 0, sizeof(WtlsCache));
                           tls_wtls_ptr = c;
                           if (__atomic_load_n(&wtls_key_ready, __ATOMIC_ACQUIRE)) {
                               pthread_setspecific(wtls_key, c);
                           }
                           return c;
                       }

                       static void *mmap_meta_aligned(size_t size) {
                           const size_t align_2m = 2ULL << 20;
                           size_t rsz = (size + align_2m - 1ULL) & ~(align_2m - 1ULL);
                           void *raw = mmap(NULL, rsz + align_2m, PROT_READ | PROT_WRITE,
                                            MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
                           if (raw == MAP_FAILED) return NULL;
                           uintptr_t raw_addr = (uintptr_t)raw;
                           uintptr_t aligned  = (raw_addr + align_2m - 1ULL) & ~(align_2m - 1ULL);
                           size_t lead_trim   = aligned - raw_addr;
                           size_t trail_trim  = align_2m - lead_trim;
                           if (lead_trim > 0)  munmap((void *)raw_addr, lead_trim);
                           if (trail_trim > 0) munmap((void *)(aligned + rsz), trail_trim);
                           // Avoid faulting 32 MiB PMD THPs on small metadata tables under 16 KiB Pi 5 kernel
                           if (cfg_thp && os_page_size <= 4096ULL) {
                               madvise((void *)aligned, rsz, MADV_HUGEPAGE);
                           }
                           return (void *)aligned;
                       }

                       static void ensure_init(void) {
                           if (__builtin_expect(__atomic_load_n(&init_state, __ATOMIC_ACQUIRE) == 2, 1)) return;
                           int expected = 0;
                           if (__atomic_compare_exchange_n(&init_state, &expected, 1, 0,
                               __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                               tls_is_main = 1;
                           long ps = sysconf(_SC_PAGESIZE);
                           os_page_size = (ps > 0) ? (size_t)ps : 4096ULL;

                           int target_proc  = is_target_process();
                           cfg_pool_gb      = env_flag("FA_POOL_GB",      0);
                           cfg_thp          = env_flag("FA_THP",          1);
                           cfg_lazy         = env_flag("FA_LAZY",         1);
                           cfg_unwrap       = env_flag("FA_UNWRAP",       1);
                           cfg_promote      = env_flag("FA_PROMOTE",      32);
                           cfg_pc_shift     = env_flag("FA_PC_SHIFT",     8);
                           cfg_geom_slab    = env_flag("FA_GEOM_SLAB",    2);
                           cfg_full_recycle = env_flag("FA_FULL_RECYCLE", 1);
                           cfg_recycle_hyst = env_flag("FA_RECYCLE_HYST", 1);
                           cfg_wtls         = env_flag("FA_WTLS",         1);
                           cfg_color        = env_flag("FA_COLOR",        1);
                           cfg_odd64        = env_flag("FA_ODD64",        1);
                           cfg_align64      = env_flag("FA_ALIGN64",      1);
                           cfg_slack_col    = env_flag("FA_SLACK_COLOR",  1);
                           cfg_color_kb     = env_flag("FA_COLOR_KB",     DEFAULT_COLOR_KB);
                           cfg_even_color   = env_flag("FA_EVEN_COLOR",   1);
                           cfg_a48          = env_flag("FA_A48",          0);
                           cfg_a600         = env_flag("FA_A600",         1);
                           cfg_allow_8b     = env_flag("FA_ALLOW_8B",     1);
                           cfg_tight_big    = env_flag("FA_TIGHT",        0);
                           cfg_stats        = target_proc ? env_flag("FA_STATS", 0) : 0;

                           if (cfg_pc_shift < 0) cfg_pc_shift = 0;
                           if (cfg_pc_shift > 16) cfg_pc_shift = 16;
                           if (cfg_color_kb < 0) cfg_color_kb = 0;
                           if (cfg_color_kb > 60) cfg_color_kb = 60;

                           size_t huge_budget = 0;
                               if (target_proc && cfg_pool_gb >= 0) {
                                   size_t avail = detect_hugetlb_pool(&pool_huge_slice, &pool_huge_flag, &pool_huge_label);
                                   size_t max_bytes = (size_t)MAX_POOL_GB << 30;
                                   if (cfg_pool_gb == 0) {
                                       huge_budget = avail;
                                   } else {
                                       size_t req = (size_t)cfg_pool_gb << 30;
                                       huge_budget = (avail < req) ? avail : req;
                                   }
                                   if (huge_budget > max_bytes) huge_budget = max_bytes;
                                   if (pool_huge_slice > 0) {
                                       huge_budget &= ~(pool_huge_slice - 1ULL);
                                   }
                               } else {
                                   pool_huge_slice = 0;
                                   pool_huge_flag  = 0;
                                   pool_huge_label = cfg_thp ? ((os_page_size >= 16384ULL) ? "32MiB THP" : "2MiB THP") : "base pages";
                               }

                               meta_pool  = (uint8_t *)mmap_meta_aligned(META_POOL_BYTES);
                               page_metas = (PageMeta *)mmap_meta_aligned(MAX_PAGES * sizeof(PageMeta));
                               pc_table   = (PcSite *)mmap_meta_aligned(PC_TABLE_SIZE * sizeof(PcSite));
                               if (!pc_table) cfg_promote = 0;

                               // Detect PIE ASLR load bias from AT_PHDR so FA_STATS prints ELF-relative offsets
                               const Elf64_Phdr *phdr = (const Elf64_Phdr *)getauxval(AT_PHDR);
                               unsigned long phnum = getauxval(AT_PHNUM);
                               if (phdr && phnum > 0) {
                                   for (unsigned long i = 0; i < phnum; i++) {
                                       if (phdr[i].p_type == PT_PHDR) {
                                           exe_load_bias = (uintptr_t)phdr - (uintptr_t)phdr[i].p_vaddr;
                                           break;
                                       }
                                   }
                               }

                               uint8_t *base = NULL;
                               size_t mapped_sz = 0;
                               if (target_proc && page_metas) {
                                   // Reserve a 1 GiB-aligned 16 GiB virtual window (satisfies 2M, 32M, and 1G alignment)
                                   size_t total_sz = (size_t)MAX_POOL_GB << 30;
                                   size_t align_va = (pool_huge_slice >= (1ULL << 30)) ? (1ULL << 30) : (32ULL << 20);
                                   void *raw = mmap(NULL, total_sz + align_va, PROT_READ | PROT_WRITE,
                                                    MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
                                   if (raw != MAP_FAILED) {
                                       uintptr_t raw_addr = (uintptr_t)raw;
                                       uintptr_t aligned  = (raw_addr + align_va - 1ULL) & ~(align_va - 1ULL);
                                       size_t lead_trim   = aligned - raw_addr;
                                       size_t trail_trim  = align_va - lead_trim;
                                       if (lead_trim > 0)  munmap((void *)raw_addr, lead_trim);
                                       if (trail_trim > 0) munmap((void *)(aligned + total_sz), trail_trim);
                                       base = (uint8_t *)aligned;
                                       mapped_sz = total_sz;
                                       if (cfg_thp) madvise(base, mapped_sz, MADV_HUGEPAGE);

                                       pool_base        = base;
                                       pool_huge_budget = huge_budget;
                                       pool_huge_off    = 0;
                                       pool_huge_failed = 0;
                                       if (!cfg_lazy && pool_huge_budget > 0) {
                                           ensure_pool_huge_slices(0, (uint32_t)(pool_huge_budget >> PAGE_SHIFT));
                                       }
                                   }
                               }
                               if (!base && page_metas) {
                                   size_t sz = target_proc ? ((size_t)MAX_POOL_GB << 30) : (256ULL << 20);
                                   size_t align_p = (os_page_size >= 16384ULL) ? (32ULL << 20) : (2ULL << 20);
                                   void *raw = mmap(NULL, sz + align_p, PROT_READ | PROT_WRITE,
                                                    MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
                                   if (raw != MAP_FAILED) {
                                       uintptr_t aligned = ((uintptr_t)raw + align_p - 1ULL) & ~(align_p - 1ULL);
                                       base = (uint8_t *)aligned;
                                       mapped_sz = sz;
                                       if (target_proc && cfg_thp) madvise(base, mapped_sz, MADV_HUGEPAGE);
                                   }
                               }

                               pool_total_pages = (uint32_t)(mapped_sz >> PAGE_SHIFT);
                               for (uint32_t p = 0; p < pool_total_pages; p++) {
                                   page_bm_set_free(p);
                               }

                               // Exact-fit + Cortex-A76 cache-colored size-class table (strictly ascending, 16B multiples)
                               uint32_t raw_slots[] = {
                                   16,
                                   32,
                                   cfg_a48 ? 64 : 48,
                                   64,
                                   80,
                                   96,
                                   112,
                                   128,
                                   144,
                                   160,
                                   176,
                                   192,
                                   208,
                                   224,
                                   240,
                                   256,
                                   288,
                                   304,
                                   320,
                                   336,
                                   352,
                                   384,
                                   416,
                                   448,
                                   480,
                                   496,
                                   cfg_color ? 576 : 512,
                                   cfg_a600 ? 640 : 608,
                                   640,
                                   704,
                                   768,
                                   896,
                                   cfg_color ? 1088 : 1024,
                                   1216,
                                   1280,
                                   cfg_odd64 ? 1472 : 1280,
                                   1536,
                                   cfg_odd64 ? 1728 : 1536,
                                   1792,
                                   1920,
                                   cfg_color ? 2112 : 2048,
                                   cfg_tight_big ? 2128 : (cfg_color ? 2240 : 2176),
                                   2432,
                                   cfg_color ? 2624 : 2560,
                                   2880,
                                   3136,
                                   cfg_color ? 3648 : 3584,
                                   cfg_color ? 4160 : 4096,
                                   cfg_tight_big ? 4640 : 4672,
                                   4864,
                                   cfg_color ? 5184 : 5120,
                                   5696,
                                   6208,
                                   cfg_color ? 8256 : 8192,
                                   9792,
                                   12352,
                                   cfg_color ? 16448 : 16384,
                                   19520,
                                   24640,
                                   32832
                               };

                               uint32_t nraw = (uint32_t)(sizeof(raw_slots) / sizeof(raw_slots[0]));
                               num_classes = 0;

                               if (cfg_allow_8b) {
                                   class_8b = 0;
                                   class_slots[num_classes++] = 8;
                               }

                               for (uint32_t i = 0; i < nraw; i++) {
                                   uint32_t s = raw_slots[i];
                                   if (cfg_align64 >= 2 && s >= 192U && (s & 63U) != 0) {
                                       s = (s + 63U) & ~63U;
                                   } else if (cfg_align64 >= 1 && s >= 240U && (s & 63U) != 0) {
                                       s = (s + 63U) & ~63U;
                                   }
                                   if (cfg_color && (s == 512U || s == 1024U || s == 2048U || s == 4096U)) {
                                       s += 64U;
                                   }
                                   if (cfg_odd64 >= 2 && s >= 256U && (s & 63U) == 0 && ((s >> 6) & 1U) == 0) {
                                       s += 64U;
                                   } else if (cfg_odd64 >= 1 && s >= 512U && (s & 63U) == 0 && ((s >> 6) & 1U) == 0) {
                                       s += 64U;
                                   }
                                   if (num_classes > 0 && s <= class_slots[num_classes - 1]) continue;
                                   class_slots[num_classes++] = s;
                               }

                               for (uint32_t c = 0; c < num_classes; c++) {
                                   nursery_arena[c] = (uint16_t)c;
                                   init_arena((uint16_t)c, (uint8_t)c, class_slots[c], 0, 1);
                               }
                               next_arena = (uint16_t)num_classes;

                               uint32_t cur_c = (class_8b == 0) ? 1U : 0U;
                               size_lut[0] = (uint8_t)cur_c;
                               for (uint32_t q = 1; q <= MAX_LUT_IDX; q++) {
                                   uint32_t max_req = q << 4;
                                   while (cur_c < num_classes && class_slots[cur_c] < max_req) {
                                       cur_c++;
                                   }
                                   size_lut[q] = (cur_c < num_classes) ? (uint8_t)cur_c : 0xFF;
                               }

                               pool_base = base;
                               __atomic_store_n(&pool_size, mapped_sz, __ATOMIC_RELEASE);
                               __atomic_store_n(&init_state, 2, __ATOMIC_RELEASE);

                               if (target_proc) {
                                   unsetenv("LD_PRELOAD");
                               }
                               } else {
                                   uint32_t st;
                                   __asm__ __volatile__(
                                       "sevl\n"
                                       "1:\n"
                                       "wfe\n"
                                       "ldaxr %w0, [%1]\n"
                                       "cmp   %w0, #2\n"
                                       "b.ne  1b\n"
                                       "clrex\n"
                                       : "=&r"(st)
                                       : "r"(&init_state)
                                       : "cc", "memory"
                                   );
                               }
                       }

                       __attribute__((constructor))
                       static void on_load(void) {
                           tls_is_main = 1;
                           ensure_init();
                           if (cfg_wtls && pthread_key_create(&wtls_key, wtls_flush_thread) == 0) {
                               __atomic_store_n(&wtls_key_ready, 1, __ATOMIC_RELEASE);
                           }
                       }

                       __attribute__((destructor))
                       static void on_exit_stats(void) {
                           if (tls_wtls_ptr) wtls_flush_thread(tls_wtls_ptr);
                           if (!cfg_stats) return;
                           char buf[2560];
                           int pos = snprintf(buf, sizeof(buf),
                                              "\n[FA-ARM64] huge: %.2f GiB (%s, %zuK os-page) / %.1f GiB virtual | peak-live: %.1f MiB | high-water: %.1f MiB | meta: %.1f MiB | arenas: %u/%u | wrap-misses: %u | "
                                              "flags: thp=%d lazy=%d a64=%d odd64=%d pcsh=%d ckb=%d ecol=%d hyst=%d wtls=%d\n",
                                              (double)(pool_is_hugetlb ? pool_huge_bytes : pool_size) / (1024.0 * 1024.0 * 1024.0),
                                              pool_huge_label,
                                              os_page_size >> 10,
                                              (double)pool_size / (1024.0 * 1024.0 * 1024.0),
                                              (double)pool_peak_pages * 0.0625,
                                              (double)pool_high_water * 0.0625,
                                              (double)meta_bump / (1024.0 * 1024.0),
                                              next_arena, MAX_ARENAS,
                                              __atomic_load_n(&stat_wrap_misses, __ATOMIC_RELAXED),
                                              cfg_thp, cfg_lazy, cfg_align64, cfg_odd64, cfg_pc_shift, cfg_color_kb,
                                              cfg_even_color, cfg_recycle_hyst, cfg_wtls);

                           uint16_t top[15];
                           int top_n = 0;
                           for (uint16_t a = 0; a < next_arena; a++) {
                               uint32_t pk_pages = arenas[a].peak_pages;
                               if (pk_pages == 0) continue;
                               int ins;
                               if (top_n == 15) {
                                   if (pk_pages <= arenas[top[14]].peak_pages) continue;
                                   ins = 14;
                               } else {
                                   ins = top_n++;
                               }
                               while (ins > 0 && pk_pages > arenas[top[ins - 1]].peak_pages) {
                                   top[ins] = top[ins - 1];
                                   ins--;
                               }
                               top[ins] = a;
                           }
                           for (int i = 0; i < top_n && pos < (int)sizeof(buf) - 120; i++) {
                               Arena *a = &arenas[top[i]];
                               double pk_mib   = (double)a->peak_pages * 0.0625;
                               double live_mib = (double)a->live_pages * 0.0625;
                               uintptr_t rel_pc = a->caller_pc;
                               if (exe_load_bias && rel_pc >= exe_load_bias && rel_pc < exe_load_bias + (256ULL << 20)) {
                                   rel_pc -= exe_load_bias;
                               }
                               pos += snprintf(buf + pos, sizeof(buf) - (size_t)pos,
                                               "  #%2d slot=%5u B | peak=%6.1f MiB (end=%5.1f MiB) | %s pc=0x%lx\n",
                                               i + 1, a->slot_size, pk_mib, live_mib,
                                               a->is_nursery ? "nursery" : "dedic  ", (unsigned long)rel_pc);
                           }
                           if (pos > 0) (void)write(2, buf, (size_t)pos);
                       }

                       // ============================================================================
                       // Call-Site Lookup & Automatic Promotion
                       // ============================================================================
                       static inline uint16_t lookup_or_promote_arena(int bclass, uintptr_t caller) {
                           if (cfg_promote <= 0 || !pc_table) return nursery_arena[bclass];

                           uintptr_t bucket_pc = cfg_pc_shift ? (caller >> cfg_pc_shift) : caller;
                           uint64_t key = (((uint64_t)(uint32_t)(bclass + 1)) << 48) |
                           ((uint64_t)bucket_pc & 0x0000FFFFFFFFFFFFULL);
                           uint64_t h64 = hash64(key);
                           uint32_t tidx = (uint32_t)(h64 & (TLS_PC_CACHE_SIZE - 1));
                           if (__builtin_expect(tls_pc_cache[tidx].key == key, 1)) {
                               return tls_pc_cache[tidx].arena_id;
                           }

                           uint32_t thresh = (class_slots[bclass] > 1024U)
                           ? ((uint32_t)cfg_promote >> 2)
                           : (uint32_t)cfg_promote;
                           if (thresh < 2U) thresh = 2U;

                           uint32_t idx = (uint32_t)(h64 & (PC_TABLE_SIZE - 1));

                           for (uint32_t pr = 0; pr < 16; pr++) {
                               uint64_t k = __atomic_load_n(&pc_table[idx].key, __ATOMIC_ACQUIRE);
                               if (__builtin_expect(k == key, 1)) {
                                   uint16_t aid = __atomic_load_n(&pc_table[idx].arena_id, __ATOMIC_ACQUIRE);
                                   if (__builtin_expect(aid != 0xFFFFU, 1)) {
                                       tls_pc_cache[tidx].key = key;
                                       tls_pc_cache[tidx].arena_id = aid;
                                       return aid;
                                   }
                                   uint32_t h = __atomic_add_fetch(&pc_table[idx].hits, 1U, __ATOMIC_RELAXED);
                                   if (__builtin_expect(h < thresh, 1)) return nursery_arena[bclass];
                                   break;
                               }
                               if (k == 0) break;
                               idx = (idx + 1U) & (PC_TABLE_SIZE - 1);
                           }

                           spin_lock(&pc_lock.lock);
                           idx = (uint32_t)(h64 & (PC_TABLE_SIZE - 1));
                           for (uint32_t pr = 0; pr < 64; pr++) {
                               uint64_t k = pc_table[idx].key;
                               if (k == key) {
                                   if (pc_table[idx].arena_id != 0xFFFFU) {
                                       uint16_t aid = pc_table[idx].arena_id;
                                       spin_unlock(&pc_lock.lock);
                                       tls_pc_cache[tidx].key = key;
                                       tls_pc_cache[tidx].arena_id = aid;
                                       return aid;
                                   }
                                   if (pc_table[idx].hits >= thresh && next_arena < MAX_ARENAS) {
                                       uint16_t aid = next_arena++;
                                       init_arena(aid, (uint8_t)bclass, class_slots[bclass], caller, 0);
                                       __atomic_store_n(&pc_table[idx].arena_id, aid, __ATOMIC_RELEASE);
                                       spin_unlock(&pc_lock.lock);
                                       tls_pc_cache[tidx].key = key;
                                       tls_pc_cache[tidx].arena_id = aid;
                                       return aid;
                                   }
                                   if (next_arena >= MAX_ARENAS) {
                                       __atomic_store_n(&pc_table[idx].arena_id, nursery_arena[bclass], __ATOMIC_RELEASE);
                                       tls_pc_cache[tidx].key = key;
                                       tls_pc_cache[tidx].arena_id = nursery_arena[bclass];
                                   }
                                   spin_unlock(&pc_lock.lock);
                                   return nursery_arena[bclass];
                               }
                               if (k == 0) {
                                   pc_table[idx].hits = 1U;
                                   pc_table[idx].arena_id = (thresh <= 1U && next_arena < MAX_ARENAS)
                                   ? next_arena++ : 0xFFFFU;
                                   if (pc_table[idx].arena_id != 0xFFFFU) {
                                       init_arena(pc_table[idx].arena_id, (uint8_t)bclass, class_slots[bclass], caller, 0);
                                       tls_pc_cache[tidx].key = key;
                                       tls_pc_cache[tidx].arena_id = pc_table[idx].arena_id;
                                   }
                                   __atomic_store_n(&pc_table[idx].key, key, __ATOMIC_RELEASE);
                                   uint16_t ret = (pc_table[idx].arena_id != 0xFFFFU)
                                   ? pc_table[idx].arena_id : nursery_arena[bclass];
                                   spin_unlock(&pc_lock.lock);
                                   return ret;
                               }
                               idx = (idx + 1U) & (PC_TABLE_SIZE - 1);
                           }
                           spin_unlock(&pc_lock.lock);
                           return nursery_arena[bclass];
                       }

                       // ============================================================================
                       // Slab, Multi-Page Span, and OS Fallback Allocators
                       // ============================================================================
                       static void *os_fallback_alloc(size_t size, size_t align, int zero) {
                           size_t min_align = os_page_size ? os_page_size : 4096ULL;
                           if (align < min_align) align = min_align;
                           if (__builtin_expect(size > (1ULL << 46) || align > (1ULL << 30), 0)) return NULL;
                           size_t total = size + align;
                           void *raw = mmap(NULL, total, PROT_READ | PROT_WRITE,
                                            MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
                           if (raw == MAP_FAILED) return NULL;
                           uintptr_t up = ((uintptr_t)raw + align - 1ULL) & ~(align - 1ULL);
                           size_t usable = total - (up - (uintptr_t)raw);

                           spin_lock(&os_lock.lock);
                           uint32_t start = (uint32_t)(hash64((uint64_t)up) & (MAX_OS_FALLBACKS - 1));
                           for (uint32_t i = 0; i < MAX_OS_FALLBACKS; i++) {
                               uint32_t idx = (start + i) & (MAX_OS_FALLBACKS - 1);
                               if (!os_allocs[idx].user_ptr) {
                                   os_allocs[idx].base     = raw;
                                   os_allocs[idx].user_ptr = (void *)up;
                                   os_allocs[idx].map_size = total;
                                   os_allocs[idx].usable   = usable;
                                   __atomic_store_n(&os_alloc_count, os_alloc_count + 1U, __ATOMIC_RELEASE);
                                   spin_unlock(&os_lock.lock);
                                   (void)zero;
                                   return (void *)up;
                               }
                           }
                           spin_unlock(&os_lock.lock);
                           munmap(raw, total);
                           return NULL;
                       }

                       static int os_fallback_free(void *p) {
                           if (__builtin_expect(__atomic_load_n(&os_alloc_count, __ATOMIC_ACQUIRE) == 0, 1)) return 0;
                           spin_lock(&os_lock.lock);
                           uint32_t start = (uint32_t)(hash64((uint64_t)(uintptr_t)p) & (MAX_OS_FALLBACKS - 1));
                           for (uint32_t i = 0; i < MAX_OS_FALLBACKS; i++) {
                               uint32_t idx = (start + i) & (MAX_OS_FALLBACKS - 1);
                               if (os_allocs[idx].user_ptr == p) {
                                   void *base = os_allocs[idx].base;
                                   size_t msz = os_allocs[idx].map_size;
                                   os_allocs[idx].user_ptr = NULL;
                                   os_allocs[idx].base     = NULL;
                                   if (os_alloc_count > 0) {
                                       __atomic_store_n(&os_alloc_count, os_alloc_count - 1U, __ATOMIC_RELEASE);
                                   }
                                   spin_unlock(&os_lock.lock);
                                   munmap(base, msz);
                                   return 1;
                               }
                           }
                           spin_unlock(&os_lock.lock);
                           return 0;
                       }

                       static size_t os_fallback_usable(void *p) {
                           if (__builtin_expect(__atomic_load_n(&os_alloc_count, __ATOMIC_ACQUIRE) == 0, 1)) return 0;
                           spin_lock(&os_lock.lock);
                           uint32_t start = (uint32_t)(hash64((uint64_t)(uintptr_t)p) & (MAX_OS_FALLBACKS - 1));
                           for (uint32_t i = 0; i < MAX_OS_FALLBACKS; i++) {
                               uint32_t idx = (start + i) & (MAX_OS_FALLBACKS - 1);
                               if (os_allocs[idx].user_ptr == p) {
                                   size_t u = os_allocs[idx].usable;
                                   spin_unlock(&os_lock.lock);
                                   return u;
                               }
                           }
                           spin_unlock(&os_lock.lock);
                           return 0;
                       }

                       static void *large_span_alloc(size_t size, size_t align, int zero) {
                           if (__builtin_expect(size > (1ULL << 46), 0)) return NULL;
                           if (align > PAGE_SIZE) {
                               return os_fallback_alloc(size, align, zero);
                           }
                           size_t aligned_req = (size + 63ULL) & ~63ULL;
                           if (aligned_req == 0) aligned_req = 64ULL;
                           uint32_t npages = (uint32_t)((aligned_req + PAGE_SIZE - 1ULL) >> PAGE_SHIFT);
                           if (npages == 0) npages = 1U;

                           int32_t start = pool_alloc_pages(npages);
                           if (__builtin_expect(start < 0, 0)) {
                               return os_fallback_alloc(size, align, zero);
                           }

                           size_t span_bytes = (size_t)npages << PAGE_SHIFT;
                           size_t slack = span_bytes - aligned_req;
                           uint16_t bias = 0;
                           // Spread large arrays across Cortex-A76's 256 L1d sets (16 KiB way) within trailing page slack
                           if (cfg_slack_col && align <= 64ULL && slack >= 64ULL) {
                               uint32_t max_lines = (uint32_t)(slack >> 6);
                               if (max_lines > 255U) max_lines = 255U;
                               uint32_t seq = __atomic_fetch_add(&large_color_seq, 1U, __ATOMIC_RELAXED);
                               bias = (uint16_t)(((seq * 37U) % (max_lines + 1U)) << 6);
                           }

                           PageMeta *pm = &page_metas[start];
                           pm->usable_bytes = span_bytes - bias;
                           pm->head_page    = (uint32_t)start;
                           pm->free_count   = npages;
                           pm->base_bias    = bias;
                           pm->kind         = KIND_LARGE_HEAD;

                           for (uint32_t k = 1; k < npages; k++) {
                               page_metas[start + (int32_t)k].head_page = (uint32_t)start;
                               page_metas[start + (int32_t)k].kind      = KIND_LARGE_TAIL;
                           }

                           void *p = pool_base + ((size_t)(uint32_t)start << PAGE_SHIFT) + bias;
                           if (zero) memset(p, 0, size);
                           return p;
                       }

                       static void *arena_alloc(uint16_t aid, size_t req_size, int zero) {
                           if (__builtin_expect(cfg_wtls && !tls_is_main, 0)) {
                               WtlsCache *wc = tls_wtls_ptr;
                               if (wc) {
                                   WtlsBucket *bk = &wc->b[aid & (WTLS_BUCKETS - 1)];
                                   if (__builtin_expect(bk->count > 0 && bk->arena_id == aid, 1)) {
                                       void *p = bk->ptrs[--bk->count];
                                       if (zero) memset(p, 0, req_size);
                                       return p;
                                   }
                               }
                           }

                           Arena *a = &arenas[aid];
                           spin_lock(&a->lock);

                           uint32_t pidx;
                           if (__builtin_expect(a->avail_len == 0, 0)) {
                               uint32_t spages = a->min_slab_pages;
                               if (cfg_geom_slab > 0 && !a->is_nursery) {
                                   uint32_t max_p = (cfg_geom_slab >= 2) ? 32U : 16U;
                                   uint32_t shift = (a->slabs_minted < 5U) ? a->slabs_minted : 5U;
                                   spages <<= shift;
                                   if (spages > max_p) spages = max_p;
                               }
                               int32_t np = pool_alloc_pages(spages);
                               if (__builtin_expect(np < 0 && spages > a->min_slab_pages, 0)) {
                                   spages = a->min_slab_pages;
                                   np = pool_alloc_pages(spages);
                               }
                               if (__builtin_expect(np < 0, 0)) {
                                   spin_unlock(&a->lock);
                                   return os_fallback_alloc(req_size, 16, zero);
                               }
                               pidx = (uint32_t)np;
                               size_t slab_bytes = (size_t)spages << PAGE_SHIFT;
                               int want_ckb = (cfg_color_kb > 0 && spages >= 8U);
                               if (want_ckb && cfg_even_color) {
                                   uint32_t s = a->slot_size;
                                   int is_odd64 = (s >= 192U) && ((s & 63U) == 0) && (((s >> 6) & 1U) == 1U);
                                   if (is_odd64) want_ckb = 0;
                               }
                               size_t min_slack = want_ckb ? ((size_t)cfg_color_kb << 10) : 0ULL;
                               size_t max_slack = (slab_bytes >> 4) & ~63ULL;
                               if (min_slack > max_slack) min_slack = max_slack;

                               uint32_t nslots = (uint32_t)((slab_bytes - min_slack) / a->slot_size);
                               if (nslots == 0U) nslots = 1U;
                               size_t tail_slack = slab_bytes - (size_t)nslots * a->slot_size;

                               uint16_t bias = 0;
                               if (cfg_slack_col && tail_slack >= 64ULL) {
                                   uint32_t max_lines = (uint32_t)(tail_slack >> 6);
                                   if (max_lines > 1023U) max_lines = 1023U;
                                   uint32_t seq = a->color_seq++;
                                   bias = (uint16_t)(((seq * 29U) % (max_lines + 1U)) << 6);
                               }

                               uint32_t full_w = nslots >> 6;
                               uint32_t rem_b  = nslots & 63U;
                               uint32_t nwords = full_w + (rem_b ? 1U : 0U);

                               PageMeta *pm = &page_metas[pidx];
                               uint64_t bm_cap = pm->bm ? pm->bm[-1] : 0ULL;
                               if (!pm->bm || bm_cap < nwords) {
                                   uint64_t *raw = (uint64_t *)meta_alloc((size_t)(nwords + 1U) * sizeof(uint64_t));
                                   if (__builtin_expect(!raw, 0)) {
                                       spin_unlock(&a->lock);
                                       pool_free_pages(pidx, spages, 0);
                                       return os_fallback_alloc(req_size, 16, zero);
                                   }
                                   raw[0] = nwords;
                                   pm->bm = raw + 1;
                               }
                               for (uint32_t i = 0; i < full_w; i++) pm->bm[i] = ~0ULL;
                               if (rem_b) pm->bm[full_w] = (1ULL << rem_b) - 1ULL;

                               pm->head_page  = pidx;
                               pm->num_slots  = nslots;
                               pm->free_count = nslots;
                               pm->heap_pos   = 0xFFFFFFFFU;
                               pm->base_bias  = bias;
                               pm->hint_word  = 0;
                               pm->arena_id   = aid;
                               pm->slab_pages = (uint8_t)spages;
                               pm->kind       = KIND_SLAB_HEAD;

                               for (uint32_t k = 1; k < spages; k++) {
                                   page_metas[pidx + k].head_page = pidx;
                                   page_metas[pidx + k].kind      = KIND_SLAB_TAIL;
                               }

                               arena_heap_push(a, pidx);
                               a->slabs_minted++;
                               a->live_pages += spages;
                               if (a->live_pages > a->peak_pages) a->peak_pages = a->live_pages;
                           } else {
                               pidx = a->avail_heap[0];
                           }

                           PageMeta *pm = &page_metas[pidx];
                           uint64_t *bm = pm->bm;
                           uint32_t w = pm->hint_word;
                           uint32_t nw = (pm->num_slots + 63U) >> 6;
                           while (w < nw && bm[w] == 0) w++;
                           uint64_t bits = bm[w];
                           uint32_t b = (uint32_t)__builtin_ctzll(bits);
                           bm[w] = bits & (bits - 1ULL);
                           pm->hint_word = (uint16_t)(bm[w] ? w : (w + 1U));
                           if (--pm->free_count == 0) {
                               arena_heap_remove(a, pidx);
                           }

                           size_t ssz = a->slot_size;
                           size_t bias = pm->base_bias;
                           spin_unlock(&a->lock);

                           uint32_t slot = (w << 6) + b;
                           void *p = pool_base + ((size_t)pidx << PAGE_SHIFT) + bias + (size_t)slot * ssz;
                           if (zero) memset(p, 0, req_size);
                           return p;
                       }

                       static inline int pick_base_class(size_t size) {
                           if (__builtin_expect(size <= 32832ULL, 1)) {
                               if (class_8b == 0 && size <= 8ULL) return 0;
                               uint8_t c = size_lut[(size + 15ULL) >> 4];
                               return (c == 0xFF) ? -1 : (int)c;
                           }
                           return -1;
                       }

                       static inline void *dispatch_alloc(size_t size, int zero, uintptr_t caller) {
                           ensure_init();
                           if (__builtin_expect(size > (1ULL << 46), 0)) { errno = ENOMEM; return NULL; }
                           if (__builtin_expect(size == 0, 0)) size = 1;
                           int bclass = pick_base_class(size);
                           if (__builtin_expect(bclass < 0, 0)) {
                               return large_span_alloc(size, 16, zero);
                           }
                           uint16_t aid = lookup_or_promote_arena(bclass, caller);
                           return arena_alloc(aid, size, zero);
                       }

                       static inline void *dispatch_aligned_alloc(size_t align, size_t size, uintptr_t caller) {
                           ensure_init();
                           if (__builtin_expect(align == 0 || (align & (align - 1ULL)) != 0 || align > (1ULL << 30), 0)) {
                               errno = EINVAL;
                               return NULL;
                           }
                           if (__builtin_expect(size > (1ULL << 46), 0)) { errno = ENOMEM; return NULL; }
                           if (__builtin_expect(size == 0, 0)) size = 1;
                           if (align <= 16ULL) {
                               if (align > 8ULL && size <= 8ULL) size = 16ULL;
                               return dispatch_alloc(size, 0, caller);
                           }
                           if (align <= 64ULL && size <= 32832ULL) {
                               size_t rsz = (size + align - 1ULL) & ~(align - 1ULL);
                               int bclass = pick_base_class(rsz);
                               while (bclass >= 0 && (uint32_t)bclass < num_classes) {
                                   if ((class_slots[bclass] & (align - 1ULL)) == 0) {
                                       uint16_t aid = lookup_or_promote_arena(bclass, caller);
                                       return arena_alloc(aid, size, 0);
                                   }
                                   bclass++;
                               }
                           }
                           return large_span_alloc(size, align, 0);
                       }

                       static void arena_free_direct(void *p) {
                           uintptr_t off = (uintptr_t)p - (uintptr_t)pool_base;
                           uint32_t pidx = (uint32_t)(off >> PAGE_SHIFT);
                           uint32_t head = page_metas[pidx].head_page;
                           PageMeta *pm  = &page_metas[head];
                           Arena *a = &arenas[pm->arena_id];
                           int recycle = 0;
                           uint32_t spages = pm->slab_pages;

                           spin_lock(&a->lock);
                           uintptr_t coff = off - ((uintptr_t)head << PAGE_SHIFT) - pm->base_bias;
                           uint32_t slot = (uint32_t)(((uint64_t)coff * a->magic_mul) >> 40);
                           uint32_t w = slot >> 6;
                           uint32_t b = slot & 63U;
                           pm->bm[w] |= (1ULL << b);
                           if (w < pm->hint_word) pm->hint_word = (uint16_t)w;
                           uint32_t fc = ++pm->free_count;
                           if (fc == 1U) {
                               arena_heap_push(a, head);
                           }
                           int can_recycle_last = cfg_full_recycle && !a->is_nursery && pm->num_slots >= 32U &&
                           (!cfg_recycle_hyst || a->peak_pages > a->min_slab_pages);
                           if (fc == pm->num_slots && (a->avail_len > 1U || can_recycle_last)) {
                               arena_heap_remove(a, head);
                               a->live_pages -= spages;
                               if (a->live_pages == 0) a->slabs_minted = 0;
                               recycle = 1;
                           }
                           spin_unlock(&a->lock);

                           if (recycle) {
                               pool_free_pages(head, spages, 0);
                           }
                       }

                       static inline void dispatch_free(void *p) {
                           if (!p) return;
                           size_t psz = __atomic_load_n(&pool_size, __ATOMIC_ACQUIRE);
                           uintptr_t off = (uintptr_t)p - (uintptr_t)pool_base;
                           if (__builtin_expect(off < psz, 1)) {
                               uint32_t pidx = (uint32_t)(off >> PAGE_SHIFT);
                               uint32_t head = page_metas[pidx].head_page;
                               PageMeta *pm  = &page_metas[head];

                               if (__builtin_expect(pm->kind == KIND_SLAB_HEAD, 1)) {
                                   if (__builtin_expect(cfg_wtls && !tls_is_main, 0)) {
                                       uint16_t aid = pm->arena_id;
                                       if (arenas[aid].slot_size <= 8256U) {
                                           WtlsCache *wc = wtls_get_or_init();
                                           if (__builtin_expect(wc != NULL, 1)) {
                                               WtlsBucket *bk = &wc->b[aid & (WTLS_BUCKETS - 1)];
                                               if (bk->count == 0) {
                                                   bk->arena_id = aid;
                                                   bk->ptrs[0] = p;
                                                   bk->count = 1;
                                                   return;
                                               }
                                               if (bk->arena_id == aid && bk->count < WTLS_DEPTH) {
                                                   bk->ptrs[bk->count++] = p;
                                                   return;
                                               }
                                           }
                                       }
                                   }
                                   arena_free_direct(p);
                                   return;
                               }

                               if (pm->kind == KIND_LARGE_HEAD) {
                                   pool_free_pages(head, pm->free_count, 1);
                                   return;
                               }
                               return;
                           }
                           (void)os_fallback_free(p);
                       }

                       static inline size_t query_usable_size(void *p) {
                           if (!p) return 0;
                           size_t psz = __atomic_load_n(&pool_size, __ATOMIC_ACQUIRE);
                           uintptr_t off = (uintptr_t)p - (uintptr_t)pool_base;
                           if (__builtin_expect(off < psz, 1)) {
                               uint32_t head = page_metas[off >> PAGE_SHIFT].head_page;
                               PageMeta *pm  = &page_metas[head];
                               if (pm->kind == KIND_SLAB_HEAD)  return arenas[pm->arena_id].slot_size;
                               if (pm->kind == KIND_LARGE_HEAD) return pm->usable_bytes;
                               return 0;
                           }
                           return os_fallback_usable(p);
                       }

                       // ============================================================================
                       // Exported C & C++ (Itanium ABI) Allocation Entry Points
                       // ============================================================================
                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       void *malloc(size_t size) {
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           return dispatch_alloc(size, 0, resolve_caller(fp, ra));
                       }

                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       void *calloc(size_t n, size_t size) {
                           size_t total;
                           if (__builtin_mul_overflow(n, size, &total)) {
                               errno = ENOMEM;
                               return NULL;
                           }
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           return dispatch_alloc(total, 1, resolve_caller(fp, ra));
                       }

                       EXPORT void free(void *p) {
                           dispatch_free(p);
                       }

                       EXPORT void cfree(void *p) {
                           dispatch_free(p);
                       }

                       EXPORT size_t malloc_usable_size(void *p) {
                           return query_usable_size(p);
                       }

                       EXPORT int malloc_trim(size_t pad) {
                           (void)pad;
                           return 0;
                       }

                       EXPORT int mallopt(int param, int value) {
                           (void)param;
                           (void)value;
                           return 1;
                       }

                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       void *realloc(void *p, size_t size) {
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           uintptr_t caller = resolve_caller(fp, ra);
                           if (!p) return dispatch_alloc(size, 0, caller);
                           if (size == 0) {
                               dispatch_free(p);
                               return NULL;
                           }
                           size_t cap = query_usable_size(p);
                           if (size <= cap) return p;
                           void *np = dispatch_alloc(size, 0, caller);
                           if (np) {
                               if (cap > 0) memcpy(np, p, cap);
                               dispatch_free(p);
                           }
                           return np;
                       }

                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       void *reallocarray(void *p, size_t n, size_t size) {
                           size_t total;
                           if (__builtin_mul_overflow(n, size, &total)) {
                               errno = ENOMEM;
                               return NULL;
                           }
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           uintptr_t caller = resolve_caller(fp, ra);
                           if (!p) return dispatch_alloc(total, 0, caller);
                           if (total == 0) {
                               dispatch_free(p);
                               return NULL;
                           }
                           size_t cap = query_usable_size(p);
                           if (total <= cap) return p;
                           void *np = dispatch_alloc(total, 0, caller);
                           if (np) {
                               if (cap > 0) memcpy(np, p, cap);
                               dispatch_free(p);
                           }
                           return np;
                       }

                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       int posix_memalign(void **memptr, size_t align, size_t size) {
                           if (align < sizeof(void *) || (align & (align - 1ULL)) != 0) return EINVAL;
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           void *p = dispatch_aligned_alloc(align, size, resolve_caller(fp, ra));
                           if (!p) return ENOMEM;
                           *memptr = p;
                           return 0;
                       }

                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       void *aligned_alloc(size_t align, size_t size) {
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           return dispatch_aligned_alloc(align, size, resolve_caller(fp, ra));
                       }

                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       void *memalign(size_t align, size_t size) {
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           return dispatch_aligned_alloc(align, size, resolve_caller(fp, ra));
                       }

                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       void *valloc(size_t size) {
                           ensure_init();
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           return dispatch_aligned_alloc(os_page_size, size, resolve_caller(fp, ra));
                       }

                       EXPORT __attribute__((noinline, optimize("no-omit-frame-pointer")))
                       void *pvalloc(size_t size) {
                           ensure_init();
                           uintptr_t *fp = (uintptr_t *)__builtin_frame_address(0);
                           uintptr_t  ra = (uintptr_t)__builtin_return_address(0);
                           size_t ps = os_page_size;
                           size_t rsz = (size + ps - 1ULL) & ~(ps - 1ULL);
                           return dispatch_aligned_alloc(ps, rsz ? rsz : ps, resolve_caller(fp, ra));
                       }

                       // C++ operator new / delete (for dynamically linked libstdc++ binaries)
                       EXPORT void *_Znwm(size_t s) {
                           return dispatch_alloc(s, 0, strip_va_tags((uintptr_t)__builtin_return_address(0)));
                       }
                       EXPORT void *_Znam(size_t s) {
                           return dispatch_alloc(s, 0, strip_va_tags((uintptr_t)__builtin_return_address(0)));
                       }
                       EXPORT void *_ZnwmRKSt9nothrow_t(size_t s, void *nt) {
                           (void)nt;
                           return dispatch_alloc(s, 0, strip_va_tags((uintptr_t)__builtin_return_address(0)));
                       }
                       EXPORT void *_ZnamRKSt9nothrow_t(size_t s, void *nt) {
                           (void)nt;
                           return dispatch_alloc(s, 0, strip_va_tags((uintptr_t)__builtin_return_address(0)));
                       }
                       EXPORT void *_ZnwmSt11align_val_t(size_t s, size_t a) {
                           return dispatch_aligned_alloc(a, s, strip_va_tags((uintptr_t)__builtin_return_address(0)));
                       }
                       EXPORT void *_ZnamSt11align_val_t(size_t s, size_t a) {
                           return dispatch_aligned_alloc(a, s, strip_va_tags((uintptr_t)__builtin_return_address(0)));
                       }
                       EXPORT void *_ZnwmSt11align_val_tRKSt9nothrow_t(size_t s, size_t a, void *nt) {
                           (void)nt;
                           return dispatch_aligned_alloc(a, s, strip_va_tags((uintptr_t)__builtin_return_address(0)));
                       }
                       EXPORT void *_ZnamSt11align_val_tRKSt9nothrow_t(size_t s, size_t a, void *nt) {
                           (void)nt;
                           return dispatch_aligned_alloc(a, s, strip_va_tags((uintptr_t)__builtin_return_address(0)));
                       }

                       EXPORT void _ZdlPv(void *p)                                       { dispatch_free(p); }
                       EXPORT void _ZdaPv(void *p)                                       { dispatch_free(p); }
                       EXPORT void _ZdlPvm(void *p, size_t s)                            { (void)s; dispatch_free(p); }
                       EXPORT void _ZdaPvm(void *p, size_t s)                            { (void)s; dispatch_free(p); }
                       EXPORT void _ZdlPvRKSt9nothrow_t(void *p, void *nt)               { (void)nt; dispatch_free(p); }
                       EXPORT void _ZdaPvRKSt9nothrow_t(void *p, void *nt)               { (void)nt; dispatch_free(p); }
                       EXPORT void _ZdlPvSt11align_val_t(void *p, size_t a)              { (void)a; dispatch_free(p); }
                       EXPORT void _ZdaPvSt11align_val_t(void *p, size_t a)              { (void)a; dispatch_free(p); }
                       EXPORT void _ZdlPvmSt11align_val_t(void *p, size_t s, size_t a)   { (void)s; (void)a; dispatch_free(p); }
                       EXPORT void _ZdaPvmSt11align_val_t(void *p, size_t s, size_t a)   { (void)s; (void)a; dispatch_free(p); }
                       EXPORT void _ZdlPvSt11align_val_tRKSt9nothrow_t(void *p, size_t a, void *nt) { (void)a; (void)nt; dispatch_free(p); }
                       EXPORT void _ZdaPvSt11align_val_tRKSt9nothrow_t(void *p, size_t a, void *nt) { (void)a; (void)nt; dispatch_free(p); }
