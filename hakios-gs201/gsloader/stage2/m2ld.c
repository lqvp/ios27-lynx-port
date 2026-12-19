/*
 * m2ld.c — M2 XNU loader for the PE vehicle (Pixel 7 / gs201).
 *
 * Runs where ABL left us: at the stock kernel image's PE entry point, under
 * ABL's MMU (identity — silicon-proven for every block we've touched), with
 * ABL's x0/x1 in hand. Loads the real XNU kernel (Mach-O) from a GSPE blob
 * spliced into the same image, builds the Apple device tree and boot_args the
 * way mtkloader silicon-proved them on this kernel family (text 48 MiB above
 * boot_args.virtBase), arms a calibrated ~45 s watchdog window, and jumps.
 *
 * Observability contract (eyes-free): every step lands in the ramoops console
 * zone at 0xfd400000 (cleaned to DRAM so it survives the reset) plus a distinct
 * post-jump timing band. Fault vectors (m2ld.S) skip+log aborts, so probes of
 * unmapped space are recoverable and visible.
 *
 * Port sources: mtkloader.c run_xnu()/build_device_tree() (OSEXGANG
 * hakios-mt6768) — same kernel family as our DEVELOPMENT_ARM64_BCM2837 build
 * (first __TEXT at 0xfffffff007004000, KERNEL_VIRT_BASE 0xfffffff004000000).
 */
#include <stdint.h>
#include <stddef.h>

/* freestanding libc + strlen, defined at the bottom (declared for early use) */
void *memset(void *dst, int c, size_t n);
void *memcpy(void *dst, const void *src, size_t n);
void *memmove(void *dst, const void *src, size_t n);
int memcmp(const void *a, const void *b, size_t n);
static size_t strlen(const char *s);

/* ---- vehicle layout (offsets from image base; code itself at AEP) ---- */
#define AEP_OFF        0x1d2a458u   /* stock PE entry RVA == our blob */
#define GSPE_OFF       0x0800000u   /* GSPE manifest + raw Mach-O (~16.0 MiB) —
                                       the mkpe-image.sh splice point on the AVB
                                       vehicle (was 0x200000, the dead bare-v4
                                       big-vehicle offset) */
/* XNU panic-log target (pram), 512 KiB, in the tail of the ramoops pmsg
 * zone (0xfd600000..0xfd800000 — the plog mirror keeps its head 0x40000, so
 * no overlap). Post-reset it reads back as a pstore pmsg file. It can never
 * sit inside an XNU window: low-bank windows are capped at XNU_MEM_TOP
 * 0xf0000000 and the high-bank candidate ends at 0x8c0000000.
 * Layout provenance (2026-12-01, BP4A.251205.006): ABL patches the DT
 * ramoops node at boot, so the effective zones are console 0xfd400000 +
 * pmsg 0xfd600000 (2 MiB each, seen as OrangeFox's runtime ramoops params);
 * the stock DT source node (ramoops@95200000, vendor_kernel_boot) is the
 * pre-patch value. The old 0xfd3ff000/0xfd5ff000 bases were the previous
 * firmware's layout — logs written there are invisible to this firmware. */
#define PRAM_PA        0xfd780000ull
#define STACK_TOP_OFF  0x1c40000u
#define IMG_SIZE       0x22e7a00u   /* stock PE SizeOfImage — vehicle length */

/* ---- gs201 MMIO (identity under ABL's map) ---- */
#define PLOG_BASE      0xfd400000ull  /* ramoops console zone (2 MiB) */
#define PMSG_BASE      0xfd600000ull  /* ramoops pmsg zone (2 MiB) — the
                                         one whose pstore file recovery
                                         (OrangeFox/TWRP) reliably exposes */
#define PLOG_SIG       0x43474244u   /* "DBGC" */
#define PLOG_CAP       (256u * 1024u)
#define FB_BASE        0xfac00000ull
#define FB_W           1080u
#define FB_H           2400u
#define FB_PITCH       4320u
/* gs201 cluster watchdogs (gs201.dtsi: watchdog@10060000/@10070000 — the
   0x200c4xxx addresses from gs101 lore are NOT these IPs; every write there
   today was void, and all 30 s/104 s bands were ABL's own watchdogs) */
#define WDT_CL0        0x10060000ull
#define WDT_CL1        0x10070000ull
#define WDT_KEY        0xc0ffeeu
/* PMU counter-enables (s3c2410_wdt.c gs101 drv_data: GS_CLUSTERx_NONCPU_OUT) */
#define PMU_BASE       0x18060000ull
#define PMU_CL0_CNT_EN 0x1220u        /* bit 8 */
#define PMU_CL1_CNT_EN 0x1420u        /* bit 7 */

/* WTCON bits (Linux s3c2410_wdt.c + the gs DBGACK quirk at bit 20) */
#define WTCON_RSTEN       (1u << 0)
#define WTCON_ENABLE      (1u << 5)
#define WTCON_DBGACK      (1u << 20)
#define WTCON_PRE(x)      ((uint32_t)(x) << 8)
#define WTCON_ARMED       (WTCON_DBGACK | WTCON_PRE(0x20) | WTCON_ENABLE | WTCON_RSTEN)
#define WTCON_COUNT_ONLY  (WTCON_DBGACK | WTCON_PRE(0x20) | WTCON_ENABLE)

/* ---- XNU placement ---- */
#define KVB            0xfffffff004000000ull  /* boot_args.virtBase */
#define KTEXT_DELTA    0x3000000ull           /* __TEXT sits 48 MiB above it  */
#define PAGE16K        0x4000ull
#define XNU_MEM_TOP    0xf0000000ull          /* keep fb/ramoops out of XNU RAM */
#define XNU_WINDOW_TAIL 0x4400000ull          /* span + DT + boot_args + slack */

/* =====================================================================
 * plog — ramoops writer, MIRRORED into both the console zone (0xfd400000,
 * adopted by Android's kernel console) and the pmsg zone (0xfd600000 —
 * readable from recovery as pmsg-ramoops-0, the only zone it reliably
 * exposes). Writes a valid persistent_ram_buffer header so the next kernel
 * ADOPTS the ring and appends after our text instead of overwriting it.
 * ===================================================================== */
#define PROBE_SENT 0xa5a5deadbeef5a5aULL
static uint64_t fault_count(void);              /* defined below */
static uint64_t plog_zones[2] = { PLOG_BASE, PMSG_BASE };
static int plog_nzones = 2;

void m2ld_clean(uint64_t va, uint64_t len);

/* probe both zones once; keep only the mapped+writable one(s) — a store to
   unmapped device space can raise an async external abort (SError), and even
   with skip-vectors that is a loop we do not want */
static void plog_init(void)
{
    int n = 0;
    uint64_t keep[2];
    for (int z = 0; z < 2; z++) {
        uint64_t a = (z ? PMSG_BASE : PLOG_BASE);
        uint64_t c0 = fault_count();
        uint64_t v = PROBE_SENT;
        __asm__ volatile("ldr %0, [%1]" : "=r"(v) : "r"(a));
        __asm__ volatile("" ::: "memory");
        if (fault_count() != c0) continue;
        keep[n++] = a;
    }
    plog_zones[0] = keep[0];
    plog_zones[1] = keep[1];
    plog_nzones = n;
}

static void plog_reset(void)
{
    for (int z = 0; z < plog_nzones; z++) {
        volatile uint32_t *b = (volatile uint32_t *)(uintptr_t)plog_zones[z];
        b[0] = PLOG_SIG;      /* sig  */
        b[1] = 0;             /* start */
        b[2] = 0;             /* size  */
    }
    for (int z = 0; z < plog_nzones; z++)
        m2ld_clean(plog_zones[z], 0x1000);
}

static void plog_sync(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
    for (int z = 0; z < plog_nzones; z++)
        m2ld_clean(plog_zones[z], 0x40000);
}

static void plog_add(const char *s, uint32_t n)
{
    for (int z = 0; z < plog_nzones; z++) {
        volatile uint32_t *b = (volatile uint32_t *)(uintptr_t)plog_zones[z];
        volatile uint8_t *d = (volatile uint8_t *)(uintptr_t)(plog_zones[z] + 12);
        uint32_t st = b[1], sz = b[2];
        if (sz + n > PLOG_CAP) continue;
        /* append at data[start] and ADVANCE start: the kernel's writers take
           the start field as their append position, so leaving it behind (as
           v1-v3 did) made Android overwrite our head bytes immediately */
        for (uint32_t i = 0; i < n; i++) d[st + i] = (uint8_t)s[i];
        b[1] = st + n;
        b[2] = sz + n;
    }
}

static void plog_str(const char *s)
{
    uint32_t n = 0;
    while (s[n]) n++;
    plog_add(s, n);
}

static void plog_hex(uint64_t v)
{
    char t[19] = "0x";
    for (int i = 0; i < 16; i++) {
        int d = (int)((v >> ((15 - i) * 4)) & 0xf);
        t[2 + i] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
    }
    t[18] = '\n';
    plog_add(t, 19);
}

static void plog_dec(uint64_t v)
{
    char t[21];
    int i = 20;
    t[i] = 0;
    do { t[--i] = (char)('0' + v % 10); v /= 10; } while (v);
    plog_add(&t[i], (uint32_t)(20 - i));
    plog_add("\n", 1);
}

/* =====================================================================
 * fb panel trace — blit the plog tail into ABL's framebuffer (32bpp,
 * 1080x2400, plain DRAM). The ramoops region has never handed a record
 * back on this firmware ("no record has ever survived" — the stub's own
 * finding), but the panel is right there: draw the same text the rings
 * carry. Works under ABL's identity map and from the return stub with
 * the MMU off (every address used here is physical == virtual).
 * Guarded by a fault-tolerant probe: if the first pixel write faults,
 * drawing stays off and the wdt bands remain the only channel.
 * ===================================================================== */
#include "font8x8.h"

static int g_fb_state;                 /* 0 unprobed, 1 ok, -1 unusable */

static int fb_ready(void)
{
    if (g_fb_state) return g_fb_state > 0;
    uint64_t c0 = fault_count();
    *(volatile uint32_t *)(uintptr_t)FB_BASE = 0xff000000;
    uint32_t rb = *(volatile uint32_t *)(uintptr_t)FB_BASE;
    __asm__ volatile("" ::: "memory");
    g_fb_state = (fault_count() == c0 && rb == 0xff000000) ? 1 : -1;
    return g_fb_state > 0;
}

static uint32_t fb_cx, fb_cy;

static void fb_px(uint32_t x, uint32_t y, uint32_t c)
{
    if (x >= FB_W || y >= FB_H) return;
    *(volatile uint32_t *)(uintptr_t)(FB_BASE + (uint64_t)y * FB_PITCH
                                      + (uint64_t)x * 4) = c;
}

static void fb_clear(void)
{
    for (uint32_t y = 0; y < FB_H; y++)
        for (uint32_t x = 0; x < FB_W; x++)
            fb_px(x, y, 0xff000000);
}

static void fb_char(char c)
{
    if (c == '\n') { fb_cx = 0; fb_cy += 16; return; }
    const char *g = font8x8_basic[(unsigned char)c & 0x7f];
    for (uint32_t ry = 0; ry < 8; ry++) {
        uint8_t bits = (uint8_t)g[ry];
        for (uint32_t rx = 0; rx < 8; rx++)
            if (bits & (1u << rx))
                for (uint32_t sy = 0; sy < 2; sy++)
                    for (uint32_t sx = 0; sx < 2; sx++)
                        fb_px(fb_cx + rx * 2 + sx, fb_cy + ry * 2 + sy,
                              0xffffffff);
    }
    fb_cx += 16;
}

static void fb_text(const char *s)
{
    while (*s) fb_char(*s++);
}

static void fb_hex(uint64_t v)
{
    char t[19];
    t[0] = '0'; t[1] = 'x';
    for (int i = 0; i < 16; i++)
        t[2 + i] = "0123456789abcdef"[(v >> ((15 - i) * 4)) & 0xf];
    t[18] = 0;
    fb_text(t);
}

/* title line + last 24 lines of the plog ring (console zone copy) */
static void fb_frame_tail(const char *title)
{
    fb_clear();
    fb_cx = 0; fb_cy = 0;
    fb_text(title); fb_char('\n');
    uint64_t z = plog_zones[0] ? plog_zones[0] : PLOG_BASE;
    volatile uint32_t *b = (volatile uint32_t *)(uintptr_t)z;
    volatile uint8_t *d = (volatile uint8_t *)(uintptr_t)(z + 12);
    uint32_t sz = b[2];
    if (sz > PLOG_CAP) sz = PLOG_CAP;
    uint32_t nl = 0, cut = 0;
    for (uint32_t i = sz; i > 0; i--)
        if (d[i - 1] == '\n' && ++nl > 24) { cut = i; break; }
    for (uint32_t i = cut; i < sz; i++) {
        uint8_t c = d[i];
        fb_char((c >= 32 && c < 127) ? (char)c : '.');
        if (fb_cy >= FB_H - 16) break;
    }
    m2ld_clean(FB_BASE, (uint64_t)(fb_cy + 32) * FB_PITCH + 4096);
}

void fb_plog_frame(const char *title)
{
    if (!fb_ready()) return;
    fb_frame_tail(title);
}

/* called from m2ld_return_stub's delay window (asm bl): render the URET
   record the stub just wrote at plog+0x800 plus the loader log tail. The
   MMU may be off; every address here is physical. Callee-saved regs only
   on the asm side (x19-x28), so clobbering caller-saved is safe. */
void fb_plog_report(void)
{
    if (!fb_ready()) return;
    uint64_t z = plog_zones[0] ? plog_zones[0] : PLOG_BASE;
    volatile uint32_t *r32 = (volatile uint32_t *)(uintptr_t)(z + 0x800);
    volatile uint64_t *f = (volatile uint64_t *)(uintptr_t)(z + 0x808);
    uint32_t tag = r32[0];
    fb_clear();
    fb_cx = 0; fb_cy = 0;
    if (tag == 0x54555255u) {          /* the stub's URET tag constant */
        fb_text("XNU RETURN\nreason=");
        fb_hex(f[2]);
        fb_text(f[2] == 1 ? " early-exc\n" : f[2] == 2 ? " checkpoint\n"
                                                       : "\n");
        fb_text("esr="); fb_hex(f[3]); fb_char('\n');
        fb_text("elr="); fb_hex(f[4]); fb_char('\n');
        fb_text("far="); fb_hex(f[5]); fb_char('\n');
    } else {
        fb_text("no URET record (tag ");
        fb_hex(tag);
        fb_text(")\n");
    }
    uint64_t pz = plog_zones[0] ? plog_zones[0] : PLOG_BASE;
    volatile uint32_t *b = (volatile uint32_t *)(uintptr_t)pz;
    uint32_t sz = b[2];
    if (sz > PLOG_CAP) sz = PLOG_CAP;
    uint32_t nl = 0, cut = 0;
    volatile uint8_t *d = (volatile uint8_t *)(uintptr_t)(pz + 12);
    for (uint32_t i = sz; i > 0; i--)
        if (d[i - 1] == '\n' && ++nl > 14) { cut = i; break; }
    for (uint32_t i = cut; i < sz; i++) {
        uint8_t c = d[i];
        fb_char((c >= 32 && c < 127) ? (char)c : '.');
        if (fb_cy >= FB_H - 16) break;
    }
    m2ld_clean(FB_BASE, (uint64_t)(fb_cy + 32) * FB_PITCH + 4096);
}

/* =====================================================================
 * register helpers + watchdog
 * ===================================================================== */
static inline uint32_t rd32(uint64_t a) { return *(volatile uint32_t *)(uintptr_t)a; }
static inline void wr32(uint64_t a, uint32_t v) { *(volatile uint32_t *)(uintptr_t)a = v; }
static inline uint64_t rd_cntfrq(void) { uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0":"=r"(v)); return v; }
static inline uint64_t rd_cntpct(void) { uint64_t v; __asm__ volatile("isb; mrs %0, cntpct_el0":"=r"(v)); return v; }
static inline uint64_t rd_sctlr1(void) { uint64_t v; __asm__ volatile("mrs %0, sctlr_el1":"=r"(v)); return v; }
static inline uint64_t rd_ttbr0_1(void) { uint64_t v; __asm__ volatile("mrs %0, ttbr0_el1":"=r"(v)); return v; }
static inline uint64_t rd_tcr1(void) { uint64_t v; __asm__ volatile("mrs %0, tcr_el1":"=r"(v)); return v; }

static void delay_ms(uint64_t ms, uint64_t frq)
{
    (void)frq;
    /* NO generic timer: CNTPCT is frozen/trapped in ABL's fastboot handoff
       (v6 lesson: every timer-based wait hung and the run died on ABL's own
       ~80 s watchdog). Calibrated iteration loop instead: ~0.5-1 s per 100M
       simple iterations at the big cores' clocks. */
    uint64_t rounds = ms / 20;             /* ~20 ms per round */
    for (uint64_t r = 0; r <= rounds; r++) {
        uint64_t n = 2000000ull;
        __asm__ volatile("1: subs %0, %0, #1; b.ne 1b" : "+r"(n) :: "cc");
    }
}

/* fault log written by the vectors in m2ld.S: [count][16 x {esr,elr,far,slot}] */
extern uint64_t m2_fault_log[];
static uint64_t fault_count(void)
{
    __asm__ volatile("dmb ish" ::: "memory");
    return *(volatile uint64_t *)(uintptr_t)m2_fault_log;
}

/* Ask EL3 to preset the post-reset boot mode to recovery (PMU SYSIP_DAT0 =
 * 0xff). The direct EL1 write is filtered (v13 proved it ignored); an SMC
 * through TF-A is the documented owner of that register. If the FID is
 * unknown, EL3 just returns NOT_SUPPORTED in x0 — harmless to try. Landing
 * the post-run reset in recovery keeps Android's logd from wrapping the
 * ramoops rings, so the TWRP read is clean.
 */
/* v15 hands-off-policy keepers: never called on any path today, kept as the
 * documented recipes (the SMC itself resets fast — see WATCHDOG POLICY v15).
 * unused-attribute keeps the build warning-free so a NEW warning stands out. */
__attribute__((unused)) static void preset_recovery_mode(void)
{
    uint64_t x0 = 0x82000504ull, x1 = 0xffull, x2 = 0;
    __asm__ volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2)
                     :
                     : "x3", "x4", "x5", "x16", "x17", "memory");
    plog_str("smc-recovery="); plog_hex(x0);
    wr32(0x18060810ull, 0xffu);          /* belt and braces (usually ignored) */
    plog_str("pmu-write done\n");
    plog_sync();
}

static void plog_faults(const char *tag)
{
    uint64_t n = fault_count();
    plog_str(tag); plog_str(" faults="); plog_dec(n);
    if (n > 16) n = 16;
    volatile uint64_t *fl = (volatile uint64_t *)(uintptr_t)m2_fault_log;
    for (uint64_t i = 0; i < n; i++) {
        plog_str(" esr=");  plog_hex(fl[1 + i * 4 + 0]);
        plog_str(" elr=");  plog_hex(fl[1 + i * 4 + 1]);
        plog_str(" far=");  plog_hex(fl[1 + i * 4 + 2]);
        plog_str(" slot="); plog_hex(fl[1 + i * 4 + 3]);
    }
    plog_sync();
}

static void wdt_stop(uint64_t base)
{
    uint32_t wtcon = rd32(base) & ~(WTCON_ENABLE | WTCON_RSTEN);
    wr32(base, wtcon);
}

/* enable the PMU counter gates (s3c2410_wdt QUIRK_HAS_PMU_CNT_EN) */
__attribute__((unused)) static void wdt_pmu_enable(void)
{
    uint32_t v = rd32(PMU_BASE + PMU_CL0_CNT_EN);
    wr32(PMU_BASE + PMU_CL0_CNT_EN, v | (1u << 8));
    v = rd32(PMU_BASE + PMU_CL1_CNT_EN);
    wr32(PMU_BASE + PMU_CL1_CNT_EN, v | (1u << 7));
    __asm__ volatile("dsb sy" ::: "memory");
}

/* WATCHDOG POLICY v15: the SMC in preset_recovery_mode is ITSELF a fast
 * deterministic reset (every 29-31 s band of the day = that SMC; the
 * countdown tests were void — they ran on the never-executing big vehicle).
 * So: error paths PARK (ABL's own wdt reaps at ~104 s — unambiguous),
 * the XNULDRST stub resets FAST via the 0x200c4xxx instant recipe (30 s,
 * unambiguous "XNU crashed"), and the success path touches NOTHING
 * (ABL's wdt stays as the hang failsafe) and just jumps. */
static void wdt_arm_instant(uint64_t base)
{
    (void)base;                                    /* intentionally unused */
}

/* Count-only for ~1 s on CL0's counter at the fast tick to derive the real
 * PCLK; falls back to 24.576 MHz. WTCNT is 16-bit: start from 0xFFFF. */
__attribute__((unused)) static uint64_t wdt_calibrate(void)
{
    wdt_stop(WDT_CL0);
    wr32(WDT_CL0 + 0x04, 0xffff);
    wr32(WDT_CL0 + 0x08, 0xffff);
    wr32(WDT_CL0, WTCON_DBGACK | (3u << 3) | WTCON_ENABLE);
    __asm__ volatile("dsb sy" ::: "memory");
    delay_ms(1000, 0);
    uint32_t now = rd32(WDT_CL0 + 0x08);
    wdt_stop(WDT_CL0);
    uint64_t delta = 0xffffull - now;             /* ticks per ~1 s */
    /* 1 s at DIV128: PCLK/128 in [100k..400k] for 12.8-51.2 MHz PCLK */
    if (delta < 50000ull || delta > 400000ull) delta = 192000ull;
    return delta * 128ull;                        /* ~PCLK */
}

/* Windowed arm for seconds-scale windows. WTCNT is 16-bit on this IP
 * (m8wdt: a 2M-tick load fires instantly — truncated below MINCNT), so at
 * the fast prescale the cap is ~1.4 s. Slow the tick instead: prescale 0xFF
 * + CLKSEL DIV128 (bits[4:3]=11) -> 24.576 MHz / 32768 = 750 Hz, giving
 * 87 s of window in 16 bits. */
#define WDT_SLOW_TICKS_PER_SEC 750u
#define WTCON_SLOW_ARMED  (WTCON_DBGACK | WTCON_PRE(0xff) | (3u << 3) | \
                           WTCON_ENABLE | WTCON_RSTEN)
#define WTCON_SLOW_COUNT  (WTCON_DBGACK | WTCON_PRE(0xff) | (3u << 3) | \
                           WTCON_ENABLE)

static void wdt_arm_windowed(uint64_t base, uint64_t rate, uint64_t seconds)
{
    (void)base; (void)rate; (void)seconds;          /* hands-off: see above */
}

/* =====================================================================
 * probes (survive aborts via the skip-vectors)
 * ===================================================================== */
#define PROBE_SENT 0xa5a5deadbeef5a5aULL

static int try_map(uint64_t a)
{
    uint64_t c0 = fault_count();
    uint64_t v = PROBE_SENT;
    __asm__ volatile("ldr %0, [%1]" : "=r"(v) : "r"(a));
    __asm__ volatile("" ::: "memory");
    return v != PROBE_SENT && fault_count() == c0;
}

static int try_rw(uint64_t a)
{
    uint64_t c0 = fault_count();
    uint64_t v = PROBE_SENT;
    uint64_t w = 0x5aa51155aa551155ULL;
    __asm__ volatile("str %0, [%1]" :: "r"(w), "r"(a));
    __asm__ volatile("dsb sy" ::: "memory");
    __asm__ volatile("ldr %0, [%1]" : "=r"(v) : "r"(a));
    __asm__ volatile("" ::: "memory");
    return v == w && fault_count() == c0;
}

/* fault-tolerant MMIO read (same skip-vector contract as try_map): returns 0
 * on fault, with *out untouched — probes of unmapped space must not abort */
static int probe_rd32(uint64_t a, uint32_t *out)
{
    uint64_t c0 = fault_count();
    uint32_t v = 0;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(a));
    __asm__ volatile("" ::: "memory");
    if (fault_count() != c0) return 0;
    *out = v;
    return 1;
}

/* live GICD base: Apple's t8015 arm-io map hardcodes 0x10400000 (arm-io
 * +0x400000), but gs201's own DTB is interrupt-controller@5880000 (dtb/
 * FACTS.md). Trust silicon over both: probe GICD_PIDR2 (base+0xFE8, arch
 * revision in bits[7:4], 0x3 = GICv3) and GICD_PIDR4 (base+0xFD0, extra ID
 * bits). Faults skip via the vectors; a failed probe never aborts. */
static uint64_t gicd_base(void)
{
    static const uint64_t cands[2] = { 0x10400000ull, 0x5880000ull };
    uint32_t pidr2 = 0, pidr4 = 0;
    for (int i = 0; i < 2; i++) {
        uint64_t b = cands[i];
        int ok2 = probe_rd32(b + 0xFE8, &pidr2);
        int ok4 = probe_rd32(b + 0xFD0, &pidr4);
        /* GICv3 architecture revision in PIDR2[7:4]; PIDR4 low nibble is the
         * APGS/extra-ID field, logged not required (implementation-defined) */
        if (ok2 && (pidr2 >> 4) == 0x3) {
            plog_str("gic base="); plog_hex(b);
            plog_str(" pidr2=");   plog_hex(pidr2);
            if (ok4) { plog_str(" pidr4="); plog_hex(pidr4); }
            plog_str("\n");
            return b;
        }
    }
    plog_str("gic base=default pidr2="); plog_hex(pidr2);
    plog_str(" pidr4=");                 plog_hex(pidr4);
    plog_str("\n");
    return 0x10400000ull;                /* the map m2ld has always used */
}

/* =====================================================================
 * GSPE payload: manifest + raw kernel Mach-O, built by mkpe-image.py
 * ===================================================================== */
struct gspe_seg { uint64_t vmaddr, vmsize, fileoff, filesize; };
struct gspe_hdr {
    char     magic[8];        /* "GSPE01\0\0" (v1, 48) / "GSPE02\0\0" (v2, 64) */
    uint32_t hdr_size;        /* offsetof(segs): 48 (v1) or 64 (v2) */
    uint32_t nsegs;
    uint64_t kvb;             /* must equal KVB */
    uint64_t entry_va;        /* LC_UNIXTHREAD pc */
    uint32_t kernel_size;
    uint32_t reserved;
    uint64_t stub_slot_va;    /* XNULDRST slot ("XNULDRST" magic quad), 0 = none */
    uint64_t ramdisk_off;     /* v2: offset from blob start, 8-aligned, 0 = none */
    uint64_t ramdisk_size;    /* v2: raw length; the loader carries the 16K-
                                 aligned span up to the window */
    /* struct gspe_seg segs[nsegs]; */
    /* uint8_t kernel[kernel_size]; */
    /* uint8_t pad to 8; uint8_t ramdisk[ramdisk_size] at ramdisk_off (v2) */
};

/* =====================================================================
 * ABL FDT (informational: x0 may be a DTB — log banks if so)
 * ===================================================================== */
#define FDT_MAGIC 0xd00dfeed
#define FDT_BEGIN_NODE 1
#define FDT_END_NODE 2
#define FDT_PROP 3
#define FDT_NOP 4
#define FDT_END 9

static uint32_t ld32(const void *p) { uint32_t v; __builtin_memcpy(&v, p, 4); return __builtin_bswap32(v); }

#define MAXBANKS 8
struct banks { uint64_t base[MAXBANKS], size[MAXBANKS]; int n; };

static void walk_fdt(uint64_t dtb, struct banks *bk)
{
    const uint8_t *b = (const uint8_t *)(uintptr_t)dtb;
    const uint8_t *st = b + ld32(b + 8), *strs = b + ld32(b + 20);
    int ac = 2, sc = 2, depth = 0, in_mem = 0;
    const uint8_t *p = st;
    for (;;) {
        uint32_t tok = ld32(p); p += 4;
        if (tok == FDT_NOP) continue;
        if (tok == FDT_END) return;
        if (tok == FDT_BEGIN_NODE) {
            const char *nm = (const char *)p;
            int len = 0; while (nm[len]) len++;
            p += len + 1; p = (const uint8_t *)((uintptr_t)(p + 3) & ~3ull);
            depth++;
            in_mem = (depth == 2 && len > 7 && __builtin_memcmp(nm, "memory@", 7) == 0);
        } else if (tok == FDT_END_NODE) {
            if (depth == 2) in_mem = 0;
            if (--depth <= 0) return;
        } else if (tok == FDT_PROP) {
            uint32_t len = ld32(p), no = ld32(p + 4);
            const uint8_t *val = p + 8;
            p = (const uint8_t *)((uintptr_t)(p + 8 + len + 3) & ~3ull);
            const char *nm = (const char *)(strs + no);
            if (depth == 1 && len == 4) {
                if (!__builtin_memcmp(nm, "#address-cells", 15)) ac = (int)ld32(val);
                else if (!__builtin_memcmp(nm, "#size-cells", 12)) sc = (int)ld32(val);
            }
            if (in_mem && !__builtin_memcmp(nm, "reg", 4) && len >= (uint32_t)(ac + sc) * 4) {
                uint32_t step = (uint32_t)(ac + sc) * 4;
                for (uint32_t o = 0; o + step <= len && bk->n < MAXBANKS; o += step) {
                    uint64_t ba = 0, sz = 0;
                    for (int i = 0; i < ac; i++) ba = (ba << 32) | ld32(val + o + 4 * i);
                    for (int i = 0; i < sc; i++) sz = (sz << 32) | ld32(val + o + 4 * ac + 4 * i);
                    bk->base[bk->n] = ba; bk->size[bk->n] = sz; bk->n++;
                }
            }
        }
    }
}

static void log_abl_regs(uint64_t ax0, uint64_t ax1)
{
    struct banks bk = { .n = 0 };
    plog_str("ax0="); plog_hex(ax0);
    plog_str("ax1="); plog_hex(ax1);
    for (int which = 0; which < 2; which++) {
        uint64_t a = which ? ax1 : ax0;
        uint64_t c0 = fault_count();
        uint32_t m = 0;
        __asm__ volatile("ldr %w0, [%1]" : "=r"(m) : "r"(a));
        __asm__ volatile("" ::: "memory");
        if (fault_count() != c0) { plog_str(which ? "x1-unmapped\n" : "x0-unmapped\n"); continue; }
        if (m == FDT_MAGIC) {
            plog_str(which ? "x1=FDT\n" : "x0=FDT\n");
            walk_fdt(a, &bk);
        } else {
            plog_str(which ? "x1=" : "x0="); plog_hex(m); plog_str("\n");
        }
    }
    plog_str("fdt-banks="); plog_dec((uint64_t)bk.n);
    for (int i = 0; i < bk.n && i < 4; i++) {
        plog_str(" b"); plog_dec((uint64_t)i);
        plog_hex(bk.base[i]); plog_hex(bk.size[i]);
    }
    plog_sync();
}

/* =====================================================================
 * Apple device tree (mtkloader's writer; identity-free placeholder values)
 * ===================================================================== */
struct dt_writer { uint8_t *base, *cur; uint32_t *counts[16]; int depth; };

static void dt_prop(struct dt_writer *w, const char *name, const void *data, uint32_t len)
{
    memset(w->cur, 0, 32);
    memcpy(w->cur, name, strlen(name));
    *(volatile uint32_t *)(w->cur + 32) = len;
    memset(w->cur + 36, 0, (len + 3) & ~3u);
    memcpy(w->cur + 36, data, len);
    w->cur += 36 + ((len + 3) & ~3u);
    w->counts[w->depth - 1][0]++;
}
static void dt_prop_str(struct dt_writer *w, const char *name, const char *v)
{ dt_prop(w, name, v, (uint32_t)strlen(v) + 1); }
static void dt_prop_u32(struct dt_writer *w, const char *name, uint32_t v)
{ dt_prop(w, name, &v, sizeof(v)); }
static void dt_prop_u64(struct dt_writer *w, const char *name, uint64_t v)
{ dt_prop(w, name, &v, sizeof(v)); }
static void dt_prop_pad(struct dt_writer *w, const char *name, const char *v, uint32_t size)
{
    uint8_t f[64];
    memset(f, 0, sizeof(f));
    memcpy(f, v, strlen(v));
    dt_prop(w, name, f, size);
}
static void dt_begin(struct dt_writer *w, const char *name)
{
    if (w->depth > 0) w->counts[w->depth - 1][1]++;
    w->counts[w->depth++] = (uint32_t *)w->cur;
    memset(w->cur, 0, 8);
    w->cur += 8;
    dt_prop_str(w, "name", name);
}
static void dt_end(struct dt_writer *w) { w->depth--; }

/* empty CHRP NVRAM image (IOKit wants one) */
#define NVRAM_BANK_SIZE 0x2000u
static uint8_t nvram_image[NVRAM_BANK_SIZE];

static void nvram_chrp_header(uint8_t *h, uint8_t sig, uint32_t bytes, const char *name)
{
    uint16_t blocks = (uint16_t)(bytes / 16), sum;
    memset(h, 0, 16);
    h[0] = sig;
    h[2] = (uint8_t)blocks;
    h[3] = (uint8_t)(blocks >> 8);
    memcpy(h + 4, name, strlen(name));
    sum = h[0];
    for (int i = 2; i < 16; i++) sum += h[i];
    while (sum > 0xff) sum = (uint16_t)((sum & 0xff) + (sum >> 8));
    h[1] = (uint8_t)sum;
}

static void build_nvram_image(uint8_t *image)
{
    uint32_t lo = 1, hi = 0, generation = 1;
    memset(image, 0, NVRAM_BANK_SIZE);
    nvram_chrp_header(image, 0x5a, 0x20, "nvram");
    nvram_chrp_header(image + 0x20, 0x70, NVRAM_BANK_SIZE - 0x20, "common");
    memcpy(image + 20, &generation, 4);
    for (uint32_t i = 20; i < NVRAM_BANK_SIZE; i++) {
        lo = (lo + image[i]) % 65521;
        hi = (hi + lo) % 65521;
    }
    uint32_t adler = (hi << 16) | lo;
    memcpy(image + 16, &adler, 4);
}

static uint32_t build_apple_dt(uint64_t dt_pa, uint64_t pb, uint64_t memsize,
                               uint64_t mpidr, uint64_t cntfrq, uint64_t pram_pa,
                               uint64_t rd_pa, uint64_t rd_span, uint64_t gicd)
{
    struct dt_writer w = { .base = (uint8_t *)(uintptr_t)dt_pa,
                           .cur = (uint8_t *)(uintptr_t)dt_pa, .depth = 0 };
    uint8_t seed[64];
    for (unsigned i = 0; i < sizeof(seed); i++)
        seed[i] = (uint8_t)(rd_cntpct() >> (i & 7)) ^ (uint8_t)(i * 37);

    dt_begin(&w, "device-tree");
    dt_prop_str(&w, "platform-name", "t8015");
    dt_prop_pad(&w, "serial-number", "HAKIOS0000000000", 32);
    dt_prop_u32(&w, "#address-cells", 2);
    dt_prop_u32(&w, "#size-cells", 2);

    dt_begin(&w, "chosen");
    dt_prop_str(&w, "darwin-board", "panther");
    dt_prop(&w, "random-seed", seed, sizeof(seed));
    dt_prop_u64(&w, "dram-base", pb);
    dt_prop_u64(&w, "dram-size", memsize);
    dt_prop_u32(&w, "debug-enabled", 1);
    dt_prop_u32(&w, "display-scale", 2);
    dt_prop_u32(&w, "display-rotation", 0);
    dt_prop_str(&w, "psci-method", "smc");
    dt_prop_u64(&w, "unique-chip-id", 0x000052445730001ULL);
    dt_prop_u32(&w, "chip-id", 0x8015);
    dt_prop_u32(&w, "board-id", 0x06);
    static const uint8_t mac_wifi[6] = { 0x02, 0x48, 0x41, 0x4b, 0x00, 0x01 };
    static const uint8_t mac_bt[6]   = { 0x02, 0x48, 0x41, 0x4b, 0x00, 0x02 };
    static const uint8_t manifest_hash[48] = { 'h', 'a', 'k', 'i', 'o', 's' };
    static const uint8_t no_behavior[16];
    dt_prop(&w, "mac-address-wifi0", mac_wifi, sizeof(mac_wifi));
    dt_prop(&w, "mac-address-bluetooth0", mac_bt, sizeof(mac_bt));
    dt_prop(&w, "boot-manifest-hash", manifest_hash, sizeof(manifest_hash));
    dt_prop(&w, "software-behavior", no_behavior, sizeof(no_behavior));
    dt_prop_str(&w, "firmware-version", "iBoot-8796.121.2");
    dt_prop_u32(&w, "certificate-production-status", 1);
    dt_prop_u32(&w, "certificate-security-mode", 1);
    dt_prop_u32(&w, "effective-production-status-ap", 1);
    dt_prop_u32(&w, "effective-security-mode-ap", 1);
    dt_prop_u32(&w, "secure-boot", 1);
    dt_prop_u32(&w, "production-cert", 1);
    dt_prop_u32(&w, "development-cert", 0);
    dt_prop_u32(&w, "embedded-panic-log-size", 0x80000);
    build_nvram_image(nvram_image);
    dt_prop_u32(&w, "nvram-bank-size", NVRAM_BANK_SIZE);
    dt_prop_u32(&w, "nvram-bank-count", 1);
    dt_prop_u32(&w, "nvram-current-bank", 0);
    dt_prop(&w, "nvram-proxy-data", nvram_image, sizeof(nvram_image));
    dt_end(&w);

    /* the ramdisk as md0 (upstream loader.c l.3284-3298 shape): payload is
     * u64[2] {physical address, size}; only when one was carried */
    if (rd_span) {
        uint64_t rd_reg[2] = { rd_pa, rd_span };
        dt_begin(&w, "memory-map");
        dt_prop(&w, "RAMDisk", rd_reg, sizeof(rd_reg));
        dt_end(&w);
    }

    dt_begin(&w, "defaults");
    dt_prop_u32(&w, "kern.vm_compressor", 2);
    dt_end(&w);

    dt_begin(&w, "product");
    dt_end(&w);

    dt_begin(&w, "options");
    dt_end(&w);

    uint64_t pram_reg[2] = { pram_pa, 0x80000 };
    dt_begin(&w, "pram");
    dt_prop(&w, "reg", pram_reg, sizeof(pram_reg));
    dt_end(&w);

    dt_begin(&w, "cpus");
    dt_begin(&w, "cpu0");
    dt_prop_str(&w, "device_type", "cpu");
    dt_prop_str(&w, "state", "running");
    dt_prop_u32(&w, "reg", (uint32_t)(mpidr & 0xffffffu));
    dt_prop_u32(&w, "cpu-id", 0);
    dt_prop_u64(&w, "timebase-frequency", cntfrq);
    dt_prop_u64(&w, "fixed-frequency", cntfrq);
    dt_prop_u64(&w, "clock-frequency", 2304000000ull);
    dt_prop_u64(&w, "bus-frequency", 100000000ull);
    dt_prop_u64(&w, "memory-frequency", 100000000ull);
    dt_prop_u64(&w, "peripheral-frequency", 24000000ull);
    dt_end(&w);
    dt_end(&w);

    dt_begin(&w, "arm-io");
    dt_prop_str(&w, "device_type", "panther");
    /* identity child->parent map: gicd's reg is the absolute physical base
     * (both probe candidates live below 0x10000000, so the old +0x10000000
     * translation could never have reached the stock gs201 GICD anyway) */
    uint64_t ranges[3] = { 0, 0, 0x100000000 };
    dt_prop(&w, "ranges", ranges, sizeof(ranges));
    dt_prop_u32(&w, "#address-cells", 2);
    dt_prop_u32(&w, "#size-cells", 2);

    dt_begin(&w, "gic");
    dt_prop_str(&w, "device_type", "interrupt-controller");
    dt_prop_str(&w, "compatible", "arm,gic-v3");
    /* reg relative to the identity arm-io ranges, so the absolute address
     * equals the detected base; GICD 64K, GICR at +0x400000 as before */
    uint64_t gic_reg[4] = { gicd, 0x10000, gicd + 0x400000, 0x400000 };
    dt_prop(&w, "reg", gic_reg, sizeof(gic_reg));
    dt_end(&w);

    dt_end(&w);
    dt_end(&w);
    return (uint32_t)(w.cur - w.base);
}

/* =====================================================================
 * boot_args (pexpert/arm64/boot.h shape; mtkloader-asserted offsets)
 * ===================================================================== */
struct boot_video {
    uint64_t v_baseAddr, v_display, v_rowBytes, v_width, v_height, v_depth;
};
#define BOOT_LINE_LENGTH 608
struct boot_args {
    uint16_t revision;
    uint16_t version;
    uint64_t virtBase;
    uint64_t physBase;
    uint64_t memSize;
    uint64_t topOfKernelData;
    struct boot_video video;
    uint32_t machineType;
    uint64_t deviceTreeP;
    uint32_t deviceTreeLength;
    char commandLine[BOOT_LINE_LENGTH];
    uint64_t bootFlags;
    uint64_t memSizeActual;
};
_Static_assert(__builtin_offsetof(struct boot_args, virtBase) == 8, "ba");
_Static_assert(__builtin_offsetof(struct boot_args, physBase) == 16, "ba");
_Static_assert(__builtin_offsetof(struct boot_args, video) == 40, "ba");
_Static_assert(__builtin_offsetof(struct boot_args, deviceTreeP) == 96, "ba");
_Static_assert(__builtin_offsetof(struct boot_args, commandLine) == 108, "ba");
_Static_assert(__builtin_offsetof(struct boot_args, bootFlags) == 720, "ba");

/* =====================================================================
 * main
 * ===================================================================== */
void m2ld_jump(uint64_t entry_pa, uint64_t args_pa, uint64_t l1_pa);

static uint64_t g_img_base, g_self, g_pb;

/* Build the minimal EL1 identity L1 (1 GB blocks, mtkloader's proven
 * recipe): entry[2] = low bank (image, window, boot_args), entry[34] =
 * high-bank window candidate. Table at img+0x1c00000 (4 KB aligned, below
 * the stack region). Descriptor: AttrIdx=1 (MAIR 0xff00 attr1 = normal
 * WB), AF, SH inner. */
#define L1_TABLE_OFF  0x1c00000u
static uint64_t g_l1_pa;

static void build_el1_map(void)
{
    volatile uint64_t *l1 = (volatile uint64_t *)(uintptr_t)(g_img_base + L1_TABLE_OFF);
    for (int i = 0; i < 512; i++) l1[i] = 0;
    l1[2]  = 0x80000000ull | 0x705ull;   /* 1 GB block, normal WB */
    l1[34] = 0x880000000ull | 0x705ull;
    __asm__ volatile("dsb sy" ::: "memory");
    m2ld_clean(g_img_base + L1_TABLE_OFF, 0x1000);
    g_l1_pa = g_img_base + L1_TABLE_OFF;
}

/* bisection ladder: build with -DM2LD_EXIT_AT=n to arm the instant wdt at
   stage n (band ~30 s) instead of running on; 0 = full path */
#ifndef M2LD_EXIT_AT
#define M2LD_EXIT_AT 0
#endif
static void die_instant(void)
{
    fb_plog_frame("M2LD ABORT\n");
    wdt_arm_instant(WDT_CL0);
    wdt_arm_instant(WDT_CL1);
    for (;;) __asm__ volatile("wfe");
}
/* error paths carry DISTINCT wdt windows so the band alone names the error
   (no log channel in the fastboot environment): F3 = 20 s (~50 s band),
   everything else instant (~30 s band) */
static void die_window(uint64_t rate, uint64_t seconds)
{
    fb_plog_frame("M2LD ABORT (windowed)\n");
    wdt_arm_windowed(WDT_CL0, rate, seconds);
    wdt_arm_windowed(WDT_CL1, rate, seconds);
    for (;;) __asm__ volatile("wfe");
}
#define EXIT_AT(n) do { if (M2LD_EXIT_AT == (n)) { \
    plog_str("exit-at " #n "\n"); plog_sync(); die_instant(); } } while (0)
void fb_plog_frame(const char *title);
void fb_plog_report(void);
extern char m2ld_return_stub[];   /* asm; XNU's XNULDRST slot br's here */

static uint64_t g_img_base, g_self, g_pb;

/* memory ceiling for an XNU window: keep fb/ramoops out of low-bank windows */
static uint64_t mem_top_for(uint64_t pb)
{
    return pb >= 0x800000000ull ? pb + 0x40000000ull : XNU_MEM_TOP;
}

/* pick a phys window: probe 2 MiB steps over the USED span only (segments
 * sit at pb+(vm_lo-KVB) .. pb+(vm_hi-KVB); the 48 MB prelink gap below
 * vm_lo is never touched); rw-check the ends; never overlap the GSPE
 * source region (the download buffer's payload). */
static uint64_t g_gspe_lo, g_gspe_hi;
static uint64_t g_rd_start, g_rd_end;
static uint64_t vm_lo_g = KVB + 0x3004000ull;   /* defaults = real __TEXT */
static uint64_t vm_hi_g = KVB + 0x42d9b10ull;   /* ...and vm_hi from the build */

static int window_ok(uint64_t pb, uint64_t span)
{
    /* span = (vm_hi-KVB) + 2 MiB slack + rd_span: probe the whole thing,
     * the ramdisk tail included (arg unused before the ramdisk existed) */
    uint64_t lo = pb + (vm_lo_g - KVB);
    uint64_t hi = pb + span;
    if (pb & 0x1fffff) return 0;
    if (hi >= mem_top_for(pb)) return 0;
    if (g_gspe_hi > g_gspe_lo &&
        lo < g_gspe_hi && hi > g_gspe_lo) return 0;
    for (uint64_t a = lo; a < hi; a += 0x200000) {
        if (!try_map(a)) {
            plog_str("unmapped @"); plog_hex(a);
            return 0;
        }
    }
    if (!try_rw(lo + 0x1000)) { plog_str("rw-fail @lo\n"); return 0; }
    if (!try_rw(hi - 0x200000 + 0x1000)) { plog_str("rw-fail @end\n"); return 0; }
    return 1;
}

/* GSPE discovery: 1) spliced in-image, 2) FDT /chosen initrd pointers,
 * 3) DRAM scan for the magic (ramdisk delivery — the bare image ships the
 * kernel stream stock-exact plus only the AEP patch, sidestepping ABL's
 * modification-volume gate entirely). */
static const struct gspe_hdr *gspe_check(uint64_t a)
{
    uint64_t c0 = fault_count();
    uint32_t m0 = 0xa5a5a5a5u;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(m0) : "r"(a));
    __asm__ volatile("" ::: "memory");
    if (fault_count() != c0) return 0;
    if (m0 != 0x45505347u) return 0;                 /* "GSPE" LE */
    const struct gspe_hdr *h = (const struct gspe_hdr *)(uintptr_t)a;
    /* v1 ("GSPE01", 48-byte header) still parses so old committed images
     * boot; v2 ("GSPE02") carries the ramdisk record and must be 64. */
    int v2 = (h->magic[5] == '2');
    if (h->magic[4] != '0' || (h->magic[5] != '1' && !v2)) return 0;
    if (h->hdr_size != (uint32_t)(v2 ? 64 : 48)) return 0;
    if (h->kvb != KVB || h->nsegs == 0 || h->nsegs > 32 ||
        h->kernel_size == 0 || h->kernel_size > 0x1200000u) return 0;
    if (v2) {
        uint64_t body = 64ull + h->nsegs * 32ull + h->kernel_size;
        if (h->ramdisk_size > 0x10000000ull) return 0;
        if (h->ramdisk_off == 0) {
            if (h->ramdisk_size != 0) return 0;      /* 0 off => 0 size */
        } else {
            /* ramdisk must start at/after the kernel body and end inside a
             * sane blob span (512 MiB cap, mirroring the kernel cap) */
            if (h->ramdisk_off < body) return 0;
            if (h->ramdisk_off + h->ramdisk_size > 0x20000000ull) return 0;
        }
    }
    return h;
}

static const struct gspe_hdr *gspe_find(uint64_t dtb_pa)
{
    const struct gspe_hdr *h;

    /* 1) in-image splice (AVB-container vehicles) */
    h = gspe_check(g_img_base + GSPE_OFF);
    if (h) { plog_str("gspe=in-image\n"); g_gspe_lo = g_img_base + GSPE_OFF; }

    /* 2) FDT /chosen/linux,initrd-start + -end (ABL passes the DTB in x0) */
    if (!h && dtb_pa) {
        const uint8_t *b = (const uint8_t *)(uintptr_t)dtb_pa;
        uint64_t c0 = fault_count();
        uint32_t m = 0xa5a5a5a5u;
        __asm__ volatile("ldr %w0, [%1]" : "=r"(m) : "r"(dtb_pa));
        __asm__ volatile("" ::: "memory");
        if (fault_count() == c0 && m == FDT_MAGIC) {
            const uint8_t *st = b + ld32(b + 8), *strs = b + ld32(b + 20);
            int depth = 0, in_chosen = 0;
            const uint8_t *p = st;
            uint64_t rd_start = 0, rd_end = 0;
            for (;;) {
                uint32_t tok = ld32(p); p += 4;
                if (tok == FDT_NOP) continue;
                if (tok == FDT_END) break;
                if (tok == FDT_BEGIN_NODE) {
                    const char *nm = (const char *)p;
                    int len = 0; while (nm[len]) len++;
                    p += len + 1; p = (const uint8_t *)((uintptr_t)(p + 3) & ~3ull);
                    depth++;
                    in_chosen = (depth == 2 && !__builtin_memcmp(nm, "chosen", 6));
                } else if (tok == FDT_END_NODE) {
                    if (depth == 2) in_chosen = 0;
                    if (--depth <= 0) break;
                } else if (tok == FDT_PROP && in_chosen) {
                    uint32_t len = ld32(p), no = ld32(p + 4);
                    const uint8_t *val = p + 8;
                    p = (const uint8_t *)((uintptr_t)(p + 8 + len + 3) & ~3ull);
                    const char *nm = (const char *)(strs + no);
                    if (len == 8 && !__builtin_memcmp(nm, "linux,initrd-start", 18))
                        rd_start = ((uint64_t)ld32(val) << 32) | ld32(val + 4);
                    if (len == 8 && !__builtin_memcmp(nm, "linux,initrd-end", 16))
                        rd_end = ((uint64_t)ld32(val) << 32) | ld32(val + 4);
                    if (len == 4 && !__builtin_memcmp(nm, "linux,initrd-start", 18))
                        rd_start = ld32(val);
                    if (len == 4 && !__builtin_memcmp(nm, "linux,initrd-end", 16))
                        rd_end = ld32(val);
                } else if (tok == FDT_PROP) {
                    uint32_t len = ld32(p);
                    p = (const uint8_t *)((uintptr_t)(p + 8 + len + 3) & ~3ull);
                }
            }
            plog_str("initrd="); plog_hex(rd_start);
            plog_str("-"); plog_hex(rd_end);
            g_rd_start = rd_start; g_rd_end = rd_end;
            if (rd_start && rd_end > rd_start) {
                h = gspe_check(rd_start);            /* exact, may be unaligned */
                if (!h) h = gspe_check(rd_start & ~0xfffull);
                if (h) { plog_str("gspe=initrd\n"); }
            }
        }
    }

    /* 3) DRAM scan, 4 KiB steps: the FULL low bank (the 64MB download
       buffer — which carries our GSPE in the container at +0x2000000 —
       can sit anywhere) then the high bank. Faults skip cheaply. */
    if (!h) {
        for (uint64_t a = 0x80000000ull; a < 0x100000000ull; a += 0x1000) {
            h = gspe_check(a);
            if (h) { plog_str("gspe=scan "); plog_hex(a); break; }
        }
    }
    if (!h) {
        for (uint64_t a = 0x880000000ull; a < 0x900000000ull; a += 0x1000) {
            h = gspe_check(a);
            if (h) { plog_str("gspe=scan-hi "); plog_hex(a); break; }
        }
    }
    if (h) {
        /* span must cover the ramdisk too (v2) so the window picker keeps
         * excluding the whole GSPE source region. Gate on hdr_size: on a v1
         * blob these offsets hold segs[0], not the ramdisk record. */
        uint64_t body = (uint64_t)h->hdr_size + h->nsegs * 32ull + h->kernel_size;
        if (h->hdr_size == 64 && h->ramdisk_size)
            body = h->ramdisk_off + h->ramdisk_size;
        g_gspe_lo = (uint64_t)(uintptr_t)h;
        g_gspe_hi = g_gspe_lo + body;
    }
    return h;
}

void m2ld_main(uint64_t ax0, uint64_t ax1, uint64_t self, uint64_t mpidr,
               uint64_t el, uint64_t midr)
{
    uint64_t frq = rd_cntfrq();
    g_self = self;
    g_img_base = self - AEP_OFF;

    plog_init();
    plog_reset();
    EXIT_AT(1);
    fb_plog_frame("M2LD v1 enter\n");
    plog_str("M2LD v1\n");
    plog_str("self=");      plog_hex(self);
    plog_str("imgbase=");   plog_hex(g_img_base);
    plog_str("el=");        plog_dec(el);
    plog_str("mpidr=");     plog_hex(mpidr);
    plog_str("midr=");      plog_hex(midr);
    plog_str("cntfrq=");    plog_dec(frq);
    plog_str("sctlr_el1="); plog_hex(rd_sctlr1());
    plog_str("tcr_el1=");   plog_hex(rd_tcr1());
    plog_str("ttbr0_el1="); plog_hex(rd_ttbr0_1());
    plog_sync();
    log_abl_regs(ax0, ax1);
    plog_faults("post-regs");
    EXIT_AT(2);

    /* ---- GSPE manifest (in-image splice, FDT initrd, or DRAM scan) ---- */
    const struct gspe_hdr *h = gspe_find(ax0);
    if (!h) {
        plog_str("err B1 no-gspe\n"); plog_sync();
        /* band-encoded ABI report (no log channel in this environment):
           +1s x0 readable, +2s x0 is FDT, +4s DT has initrd-start,
           +8s initrd size > 1MiB, +16s x1 readable */
        uint64_t rep = 0;
        for (int which = 0; which < 2; which++) {
            uint64_t a = which ? ax1 : ax0;
            if (!a) continue;
            uint64_t c0 = fault_count();
            uint32_t m0 = 0xa5a5a5a5u;
            __asm__ volatile("ldr %w0, [%1]" : "=r"(m0) : "r"(a));
            __asm__ volatile("" ::: "memory");
            if (fault_count() != c0) continue;
            rep |= which ? 16 : 1;
            if (!which && m0 == FDT_MAGIC) rep |= 2;
        }
        if (g_rd_start) rep |= 4;
        if (g_rd_end > g_rd_start + 0x100000ull) rep |= 8;
        die_window(46545ull, rep);       /* band = ~30s + rep seconds */
    }
    const struct gspe_seg *segs = (const struct gspe_seg *)(uintptr_t)((uint64_t)h + h->hdr_size);
    const uint8_t *kfile = (const uint8_t *)(uintptr_t)((uint64_t)segs + h->nsegs * sizeof(*segs));

    uint64_t vm_lo = ~0ull, vm_hi = 0;
    for (uint32_t i = 0; i < h->nsegs; i++) {
        if (!segs[i].vmsize) continue;
        if (segs[i].vmaddr < vm_lo) vm_lo = segs[i].vmaddr;
        if (segs[i].vmaddr + segs[i].vmsize > vm_hi) vm_hi = segs[i].vmaddr + segs[i].vmsize;
    }
    vm_lo_g = vm_lo;
    vm_hi_g = vm_hi;
    plog_str("gspe nsegs="); plog_dec(h->nsegs);
    plog_str(" ksize=");     plog_dec(h->kernel_size);
    plog_str(" entry_va=");  plog_hex(h->entry_va);
    plog_str(" vmlo=");      plog_hex(vm_lo);
    plog_str(" vmhi=");      plog_hex(vm_hi);
    plog_sync();
    EXIT_AT(3);
    if (h->entry_va < vm_lo || h->entry_va >= vm_hi) {
        plog_str("err B4 entry-outside\n"); plog_sync();
        wdt_arm_instant(WDT_CL0); wdt_arm_instant(WDT_CL1);
        for (;;) __asm__ volatile("wfe");
    }

    /* ---- XNU phys window (ladder; everything is probed, nothing assumed) ---- */
    /* ramdisk span must be known BEFORE the window pick so the probe covers
     * it; v1 images have no record (offsets hold segs[0] there) */
    uint64_t rd_span = (h->hdr_size == 64 && h->ramdisk_size)
                       ? (h->ramdisk_size + 0x3fff) & ~0x3fffull : 0;
    uint64_t span = (vm_hi - KVB) + 0x200000 + rd_span;  /* kernel + rd + DT + args + slack */
    /* Big vehicle (128 MiB image): the whole XNU window fits INSIDE the
       decompressed buffer — mapped by construction, probe as a formality.
       pb = img+0x2400000 puts the 48 MiB prelink gap over filler and the
       kernel segments at img+0x5404000..0x66d9b10, clear of GSPE/stack. */
    uint64_t pb0 = g_img_base + 0x2400000ull;
    uint64_t cands[3] = { pb0, g_img_base + 0x6000000ull, 0x880000000ull };
    uint64_t pb = 0;
    for (int i = 0; i < 3; i++) {
        plog_str("try pb="); plog_hex(cands[i]); plog_sync();
        if (window_ok(cands[i], span)) { pb = cands[i]; break; }
    }
    if (!pb) {
        plog_str("err F3 no-window\n"); plog_sync();
        die_window(46545ull, 20);           /* ~50 s band = F3 signature */
    }
    g_pb = pb;
    uint64_t slide = pb - KVB;
    uint64_t memsize = mem_top_for(pb) - pb;
    plog_str("pb="); plog_hex(pb);
    plog_str("span="); plog_hex(span);
    plog_str("memsize="); plog_hex(memsize);
    plog_sync();
    EXIT_AT(4);

    /* ---- copy segments (memset vmsize, memcpy filesize) ---- */
    for (uint32_t i = 0; i < h->nsegs; i++) {
        if (!segs[i].vmsize) continue;
        uint64_t fc0 = fault_count();
        uint64_t dst = segs[i].vmaddr + slide;
        memset((void *)(uintptr_t)dst, 0, segs[i].vmsize);
        memcpy((void *)(uintptr_t)dst, kfile + segs[i].fileoff, segs[i].filesize);
        if (fault_count() != fc0) { plog_str("fault-in-copy seg="); plog_dec(i); plog_sync(); }
        plog_str("seg ");  plog_dec(i);
        plog_str(" -> ");  plog_hex(dst);
        plog_str(" +");    plog_dec(segs[i].vmsize);
        plog_str(" f=");   plog_dec(segs[i].filesize);
        plog_str("\n");
    }
    plog_faults("post-copy");
    plog_sync();
    EXIT_AT(5);

    /* verify the first 8 bytes of __TEXT actually landed (MH magic there) */
    {
        uint64_t t = segs[0].vmaddr + slide;   /* first seg = __TEXT at fileoff 0 */
        uint32_t m0 = rd32(t), m1 = rd32(t + 4);
        plog_str("text@"); plog_hex(t);
        plog_str(" =");    plog_hex(((uint64_t)m1 << 32) | m0);
        plog_sync();
    }

    /* ---- Apple DT + boot_args after the kernel (+ ramdisk) ---- */
    uint64_t kern_hi = (vm_hi + slide + PAGE16K - 1) & ~(PAGE16K - 1);
    uint64_t rd_pa = 0;
    if (rd_span) {
        /* carry the ramdisk into the window: first 16K-aligned space above
         * the kernel, below the DT/boot_args/topOfKernelData (the static-
         * mapping rule every upstream loader follows) */
        rd_pa = kern_hi;
        memset((void *)(uintptr_t)rd_pa, 0, rd_span);
        memcpy((void *)(uintptr_t)rd_pa, kfile + h->ramdisk_off, h->ramdisk_size);
        plog_str("ramdisk "); plog_hex(rd_pa);
        plog_str(" +");       plog_hex(rd_span);
    }
    uint64_t pram_pa = PRAM_PA;
    memset((void *)(uintptr_t)pram_pa, 0, 0x80000);
    uint64_t dt_pa = kern_hi + rd_span;
    uint64_t gicd = gicd_base();   /* probe before any DT bytes are written */
    uint32_t dt_len = build_apple_dt(dt_pa, pb, memsize, mpidr, frq, pram_pa,
                                     rd_pa, rd_span, gicd);
    uint64_t ba_pa = (dt_pa + dt_len + PAGE16K - 1) & ~(PAGE16K - 1);
    uint64_t top = ba_pa + PAGE16K;

    struct boot_args *ba = (struct boot_args *)(uintptr_t)ba_pa;
    memset(ba, 0, sizeof(*ba));
    ba->revision = 2;
    ba->version = 2;
    ba->virtBase = KVB;
    ba->physBase = pb;
    ba->memSize = memsize;
    ba->memSizeActual = memsize;
    ba->topOfKernelData = top;
    ba->deviceTreeP = dt_pa - slide;          /* kernel-virtual address */
    ba->deviceTreeLength = dt_len;
    ba->video.v_baseAddr = FB_BASE;
    ba->video.v_display = 1;
    ba->video.v_rowBytes = FB_PITCH;
    ba->video.v_width = FB_W;
    ba->video.v_height = FB_H;
    ba->video.v_depth = 32;
    /* rd=md0 only when a ramdisk was carried (IOFindBSDRoot: rd=mdN roots on
     * the memory device, no filesystem-kext wait); bare literal otherwise so
     * old GSPE01 images boot exactly as before */
    static const char cmdline_rd[] = "debug=0x8 cpus=1 rd=md0 ";
    static const char cmdline[]    = "debug=0x8 cpus=1 ";
    const char *cl = rd_span ? cmdline_rd : cmdline;
    memcpy(ba->commandLine, cl, strlen(cl) + 1);

    plog_str("dt@");    plog_hex(dt_pa);
    plog_str(" len=");  plog_dec(dt_len);
    plog_str(" ba@");   plog_hex(ba_pa);
    plog_str(" top=");  plog_hex(top);
    plog_str(" entry=");plog_hex(h->entry_va + slide);
    plog_sync();

    /* ---- clean everything we wrote that XNU will read ---- */
    m2ld_clean(pb, top - pb);                 /* kernel + ramdisk + DT + boot_args */
    m2ld_clean(g_img_base + GSPE_OFF, 0x1000);
    m2ld_clean(pram_pa, 0x80000);
    /* used to be [pram-0x80000, stack_top): the in-image pram went away, but
     * the range also covered the EL1 L1 table and our stack — keep those */
    m2ld_clean(g_img_base + L1_TABLE_OFF, STACK_TOP_OFF - L1_TABLE_OFF);
    m2ld_clean(PLOG_BASE, 0x40000);
    m2ld_clean(PMSG_BASE, 0x40000);
    plog_faults("post-clean");
    EXIT_AT(6);

    /* ---- XNULDRST: register our return stub so an early exception or a
     * checkpoint in the kernel jumps back to m2ld_return_stub (with the MMU
     * off) instead of dying in place — the report lands at plog+0x800 ---- */
    if (h->stub_slot_va) {
        volatile uint64_t *slot = (volatile uint64_t *)(uintptr_t)(h->stub_slot_va + slide);
        if (slot[0] == 0x545352444c554e58ULL) {     /* "XNULDRST" */
            slot[1] = (uint64_t)(uintptr_t)m2ld_return_stub;
            slot[2] = 1;                            /* return at checkpoint 1:
                                                       band ~55-65 s = XNU ran */
            slot[3] = slide;
            __asm__ volatile("dsb sy" ::: "memory");
            m2ld_clean((uint64_t)slot, 64);
            plog_str("stub reg @"); plog_hex((uint64_t)slot);
            plog_str(" -> ");        plog_hex(slot[1]);
            plog_sync();
        } else {
            plog_str("stub magic mismatch @"); plog_hex((uint64_t)slot);
            plog_str(" ="); plog_hex(slot[0]);
            plog_sync();
        }
    }

    /* ---- success path: touch NOTHING (ABL's own wdt = the hang failsafe;
     * the SMC would reset before the jump) and jump. If XNU crashes, its
     * XNULDRST early-exception path br's to the stub: URET record (MMU off =
     * physical write works) + SMC recovery preset + instant 0x200c4xxx arm
     * -> fast reset into TWRP with the report. ~104 s back = an error path
     * parked; silence = XNU alive (or ABL's wdt reaping a later hang). ---- */
    EXIT_AT(7);

    plog_str("JUMP\n"); plog_sync();
    fb_plog_frame("M2LD -> XNU\n");
    build_el1_map();
    m2ld_jump(h->entry_va + slide, ba_pa, g_l1_pa);

    /* never reached; belt and braces */
    plog_str("err B5 jump-returned\n"); plog_sync();
    for (;;) __asm__ volatile("wfe");
}

/* =====================================================================
 * freestanding libc (clang lowers builtins to these)
 * ===================================================================== */
static size_t strlen(const char *s) { size_t n = 0; while (s[n]) n++; return n; }
void *memset(void *dst, int c, size_t n)
{
    uint8_t *d = dst;
    for (size_t i = 0; i < n; i++) d[i] = (uint8_t)c;
    return dst;
}
void *memcpy(void *dst, const void *src, size_t n)
{
    uint8_t *d = dst; const uint8_t *s = src;
    for (size_t i = 0; i < n; i++) d[i] = s[i];
    return dst;
}
void *memmove(void *dst, const void *src, size_t n)
{
    uint8_t *d = dst; const uint8_t *s = src;
    if (d < s) { for (size_t i = 0; i < n; i++) d[i] = s[i]; }
    else { for (size_t i = n; i > 0; i--) d[i - 1] = s[i - 1]; }
    return dst;
}
int memcmp(const void *a, const void *b, size_t n)
{
    const uint8_t *x = a, *y = b;
    for (size_t i = 0; i < n; i++) if (x[i] != y[i]) return x[i] < y[i] ? -1 : 1;
    return 0;
}
