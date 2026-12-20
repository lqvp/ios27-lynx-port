/*
 * The Wi-Fi of the Pixel 7a (lynx): the Qualcomm WCN6740 on PCIe root-complex channel 1 (pcie@14520000,
 * 17cb:1103, link 5.0 GT/s x1), brought up step by step, exactly as the loader probe that found it
 * (probes/pcieprobe.c) does, but in the kernel and with the one piece the probe left out: the chip's DMA
 * to our memory is made to pass the two gates in front of it -- the S2MPU of HSI2 (0x145e0000) and the
 * PCIe System MMU (0x145c0000) -- before the firmware is offered. Nothing here is touched unless a
 * boot-arg asks for it, and a step that does not find what it needs ends the sequence instead of going on
 * blind; what was switched on is switched back off.
 *
 *   wifi=N    perform steps 1 to N and stop (0: nothing). Each step says what it is about to touch before
 *             it touches it, and what it found after, through lynx_tlog (the ramoops console).
 *      1      the rails, the clocks, the PHY, the pins: the link trained to L0, the chip's configuration
 *             space read, its bar0 assigned and the outbound ATU viewport programmed
 *      2      the MHI registers read and said (MHIREGLEN .. MHISTATUS, the BHI and BHIE offsets)
 *      3      the S2MPU opened (all gigabytes, read-write) and the PCIe SysMMU given a 1:1 first-level
 *             table, the WLAN domain released (WLAON_QFPROM_PWR_CTRL's shutdown / low-rail bits cleared,
 *             which is what the v7 probe showed was missing), then the SBL (the first 512 KiB of
 *             fw/amss20.bin) handed to the chip over BHI and BHI_EXECENV awaited (0 PBL -> 1 SBL)
 *      4      after the SBL has put the chip into MHI READY, the MHI context arrays and event rings
 *             built as upstream MHI does, the MMIO registers programmed and M0 entered
 *      5      the rest of the firmware (the full amss20.bin, fw/ of the small image or
 *             /usr/local/share/hakios/fw/amss20.bin of the system image) sent over BHIe, then the
 *             mission-mode execution environment awaited through the control event ring
 *
 * More boot-args: wifi_delay=SECONDS (10) before step 1 (the small image has to be there for the
 * firmware); wifi_dl_s=SECONDS (4) how long step 3 awaits the SBL; wifi_iatu=N read (1) or write (2) the
 * inbound iATU region 0 for diagnosis; wifi_keep=1 the chip and the link stay up while the system runs
 * (they are stopped when the run ends in order).
 *
 * What the hardware is, and where each value comes from: Google's kernel for this phone (SOURCES.md in
 * probes/, read for how the hardware behaves -- that code is GPL and none of it is here; the register
 * offsets, bit values and order are facts and are written again in this file's own words). The one source
 * that is ours is probes/pcieprobe.c: every sequence below was already run on the phone there (PMIC rails
 * through ACPM, the PHY-isolation SMC, the link training, the ATU, the MHI reads, the BHI doorbell), so
 * this driver is that probe moved into the kernel, plus the S2MPU / SysMMU stage that Android's pKVM and
 * PCIe-iommu drivers do for every buffer before the chip may touch it.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/startup.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>  /* xnu-12377: the KMA flags and kmem_alloc moved here */

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern void clean_dcache(vm_offset_t addr, unsigned count, int phys);
extern void flush_dcache(vm_offset_t addr, unsigned count, int phys);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
/* Every lynx driver logs through the touch driver's lynx_tlog (printf and the ramoops console). */
extern void lynx_tlog(const char *fmt, ...) __printflike(1, 2);

/* ---- the PCIe root complex channel 1, as the FDT /pcie@14520000 lays it out ---- */
#define ELBI            0x14520000ull
#define PHY             0x14550000ull
#define DBI             0x14800000ull
#define PCS             0x14540000ull
#define CFG_PA          0x60ffe000ull   /* the "config" window (cfg0_base / cfg0_size) */
#define CFG_SIZE        0x2000u
#define CMU             0x14400000ull   /* CMU_HSI2 */
#define CMUTOP          0x1e080000ull   /* CMU_TOP */
#define PMU             0x18060000ull   /* /system-controller@18060000 */
#define GPH2            0x14440000ull   /* PERST 0, CLKREQ 1, WLAN_EN 4, buck 5 */
#define MAP_SIZE        0x10000u

/* ---- the two DMA gates in front of the chip's reads of our memory ---- */
#define S2MPU           0x145e0000ull
#define SYSMMU          0x145c0000ull

/* the chip's bar0, where Android puts it, and the outbound window the probe programs for it */
#define BAR0_PA         0x60200000ull
#define BAR0_SIZE       0x200000u       /* 2 MiB */

/* the chip's remap window (cnss2's cnss_pci_select_window): on-chip registers at 0x80000 and above are
 * reached by writing the window number (offset >> 19) | enable into bar+0x310C, then reading
 * bar+0x80000 + (offset & 0x7ffff). The probe's winrd() does the same; this adds the write side. */
#define REMAP_BAR_CTRL  0x310C
#define WINDOW_ENABLE    0x40000000u
#define WINDOW_START     0x80000u
#define WINDOW_SHIFT     19u
#define WINDOW_MASK      0x7ffffu

/* WLAON_QFPROM_PWR_CTRL: the chip's own WLAN power control. Before the firmware, the two "keep the WLAN
 * domain down" bits must be cleared -- cnss2's cnss_pci_set_wlaon_pwr_ctrl(false, false, false) right
 * before cnss_pci_start_mhi (ref/cnss2/pci.c:2566). VDD4BLOW holds the WLAN/BT rail low, SHUTDOWN holds
 * the WLAN core in shutdown; with them set the PBL takes the BHI doorbell (it latches IMGADDR/IMGSIZE
 * into ERRDGB, which is what v7 saw) but never issues a DMA read of the image. */
#define WLAON_QFPROM_PWR_CTRL_REG           0x1F8031C
#define QFPROM_PWR_CTRL_VDD4BLOW_SW_EN_MASK 0x4
#define QFPROM_PWR_CTRL_SHUTDOWN_EN_MASK    0x1

/* the DesignWare inbound iATU, region 0, in the same unrolled space the probe's ATU0 (0x300000) uses for
 * the outbound viewports: direction = bit 8 of the region base (pcie-designware.h PCIE_ATU_UNROLL_BASE). */
#define ATU_INBOUND0    0x300100u       /* DBI + this: inbound region 0 (CTRL1 +0, CTRL2 +4, ... TARGET +0x14) */

/* ---- rc.h offsets (the probe used them all) ---- */
#define PCIE_APP_LTSSM_ENABLE           0x054
#define PCIE_ELBI_RDLH_LINKUP           0x2C8
#define PCIE_PM_DSTATE                  0x2E8
#define PCIE_LINKDOWN_RST_CTRL_SEL      0x3A0
#define PCIE_SOFT_RESET                 0x3A4
#define SOFT_PWR_RESET                  (0x1 << 1)
#define SOFT_NON_STICKY_RESET           (0x1 << 3)
#define PCIE_QCH_SEL                    0x3A8
#define PCIE_APP_REQ_EXIT_L1_MODE       0x3BC
#define PCIE_MSTR_PEND_SEL_NAK          0x474
#define PCIE_DBI_L1_EXIT_DISABLE        0x1078
#define PCIE_MISC_CONTROL               0x8BC
#define PCIE_AUX_CLK_FREQ_OFF           0xB40
#define PCIE_L1_SUBSTATES_OFF           0xB44
#define PCIE_CAP_OFFSET                 0x70
#define PM_CAP_OFFSET                   0x40
#define ATU0                            0x300000        /* viewport 0 at +0, viewport 1 at +0x200 */
#define S_L0                            0x11            /* the link state we wait for */

/* ---- MHI and BHI registers at bar0 (drivers/bus/mhi/common.h, kept as ref/mhi/common.h) ---- */
#define MHIREGLEN       0x00
#define MHIVER          0x08
#define MHICFG          0x10
#define CHDBOFF         0x18
#define ERDBOFF         0x20
#define BHIOFF          0x28
#define BHIEOFF         0x2c
#define MHICTRL         0x38
#define MHISTATUS       0x48
#define CCABAP_LOWER    0x58
#define CCABAP_HIGHER   0x5c
#define ECABAP_LOWER    0x60
#define ECABAP_HIGHER   0x64
#define CRCBAP_LOWER    0x68
#define CRCBAP_HIGHER   0x6c
#define CRDB_LOWER      0x70
#define MHICTRLBASE_LOWER 0x80
#define MHICTRLBASE_HIGHER 0x84
#define MHICTRLLIMIT_LOWER 0x88
#define MHICTRLLIMIT_HIGHER 0x8c
#define MHIDATABASE_LOWER 0x98
#define MHIDATABASE_HIGHER 0x9c
#define MHIDATALIMIT_LOWER 0xa0
#define MHIDATALIMIT_HIGHER 0xa4

#define BHI_BHIVERSION_MINOR    0x00
#define BHI_IMGADDR_LOW         0x08
#define BHI_IMGADDR_HIGH        0x0c
#define BHI_IMGSIZE             0x10
#define BHI_IMGTXDB             0x18
#define BHI_INTVEC              0x20
#define BHI_EXECENV             0x28
#define BHI_STATUS              0x2c
#define BHI_ERRCODE             0x30
#define BHI_ERRDBG1             0x34
#define BHI_ERRDBG2             0x38
#define BHI_ERRDBG3             0x3c
#define BHI_SERIALNU            0x40

/* BHIe, the vector-table DMA download used in the SBL for the firmware proper */
#define BHIE_TXVECADDR_LOW      0x2c
#define BHIE_TXVECADDR_HIGH     0x30
#define BHIE_TXVECSIZE          0x34
#define BHIE_TXVECDB            0x3c
#define BHIE_TXVECSTATUS        0x44
#define BHIE_STATUS_SUCCESS     0x2u
#define BHIE_STATUS_ERROR       0x3u

#define BHI_STATUS_MASK         0xc0000000u     /* bits 31:30: 0 reset, 2 taken, 3 error */
#define BHI_STATUS_SUCCESS      0x2u
#define BHI_STATUS_ERROR        0x3u
#define MHICTRL_RESET           (1u << 1)
#define MHICTRL_MHISTATE_MASK   0x0000ff00u
#define MHISTATUS_READY         0x1u
#define MHISTATUS_MHISTATE_MASK 0x0000ff00u
#define MHI_STATE_M0            0x2u
#define MHI_EE_SBL              1u
#define MHI_EE_AMSS             2u
#define MHI_EE_WFW              4u
#define MHI_PKT_TYPE_EE_EVENT   0x40u
#define WIFI_FW_DISK_PATH       "/usr/local/share/hakios/fw/amss20.bin"

/* ---- the S2MPU (arch/arm64/kvm/s2mpu.c + kvm_s2mpu.h: same offsets, v8 = 0x11000000) ---- */
#define S2MPU_CTRL0             0x0
#define S2MPU_CTRL1             0x4
#define S2MPU_CFG               0x10
#define S2MPU_VERSION           0x60
#define S2MPU_STATUS            0x68
#define S2MPU_NUM_CONTEXT       0x100
#define S2MPU_CONTEXT_CFG       0x104
#define S2MPU_ALL_INVALIDATION  0x1000
#define S2MPU_L1ENTRY_ATTR(vid, gb)     (0x4004 + (vid) * 0x200 + (gb) * 8)
#define S2MPU_FAULT_STATUS      0x2000
#define S2MPU_CTRL0_ENABLE      (1u << 0)
#define S2MPU_CTRL0_FAULT_SLVERR (1u << 2)     /* v8's fault response (v9 uses the same bit for DECERR) */
#define S2MPU_STATUS_BUSY       (1u << 0)
#define S2MPU_STATUS_INVALIDATING (1u << 1)
#define S2MPU_VER_MASK          0xffff0000u
#define S2MPU_VER_8             0x11000000u
#define S2MPU_VER_9             0x20000000u
#define S2MPU_L1ENTRY_1G_RW     (3u << 1)      /* L1ENTRY_ATTR_1G(MPT_PROT_RW): bits 2:1 = 3 */

/* ---- the PCIe System MMU (exynos-pcie-iommu.h: SysMMU v8, VID 0) ---- */
#define SYSMMU_CTRL             0x000
#define SYSMMU_CFG              0x004
#define SYSMMU_CTRL_ENABLE      (1u << 0)
#define SYSMMU_CTRL_BLOCK       (1u << 1)
#define SYSMMU_CTRL_DISABLE     0x0
#define SYSMMU_VM_CTRL          0x8000          /* VID 0 (REG_MMU_CTRL_VID(0)) */
#define SYSMMU_VM_FLPT_BASE     0x800c          /* the first-level page-table base (PPN) */
#define SYSMMU_VM_ALL_INV       0x8010          /* invalidate all, VID 0 */
#define SYSMMU_VID_ENABLE       (1u << 0)
#define SYSMMU_VID_STALL        (1u << 3)
#define SYSMMU_SECT             2               /* a first-level 1 MiB section descriptor */
#define SYSMMU_SHAREABLE        (1u << 6)
#define SYSMMU_LV1_ENTRIES      65536           /* 64 GiB of 1 MiB sections */
#define SYSMMU_LV1_SIZE         (SYSMMU_LV1_ENTRIES * 4)

/* the first part of the firmware handed to the chip's first loader (sbl_size = SZ_512K in cnss2) */
#define FW_NAME                 "amss20.bin"
#define SBL_SIZE                (0x80000u)

/* CMU gates and QCHs of the block, as tspi.c / the probe switch them: bit 20 MANUAL, bit 21 CG_VAL */
static const uint16_t gates[] = {
	0x2008,         /* PCIE_003 PHY_REFCLK_IN */
	0x2050, 0x2054, 0x2058, 0x205c,     /* G4X2 DBI / MSTR / SLV ACLK, SUB_CTRL APB */
	0x2070, 0x2074, 0x2078,     /* PCS_PMA UDBG / PIPE_PAL / PHY APB */
	0x202c,         /* AS_APB_PCIEPHY */
	0x2094, 0x2098,         /* QE_PCIE_GEN4A */
	0x20c8, 0x20cc, 0x20d0, 0x20d4,     /* UASC_PCIE_GEN4A DBI / SLV */
};
static const uint16_t qchs[] = { 0x3000, 0x3040, 0x3048, 0x3050, 0x3058, 0x305c, 0x3060, 0x3074, 0x309c, 0x30a0 };

/* the DMA gates' own clocks (the probe gates these before touching S2MPU/SysMMU) */
static const uint16_t dma_gates[] = { 0x20c0, 0x2028, 0x20b8, 0x20bc };
static const uint16_t dma_qchs[] = { 0x3090, 0x3094, 0x3084 };

static uint32_t steps, step;
static vm_offset_t elbi, phy, dbi, pcs, cmu, cmutop, pmu, gph2, s2mpu, sysmmu, CFG, BAR0;
static bool link_up;            /* set by step 1; steps 2..5 touch the chip's bar only if it is */
static bool sbl_running;        /* set by step 3: BHI_EXECENV became SBL */
/* what step 1 found and changed, to be put back by teardown (the probe restores all of it) */
static uint32_t saved_con, saved_dat, saved_pud, saved_opt;
static bool saved_bypassed;

static inline uint32_t rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void wr(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; __asm__ volatile ("dsb sy" ::: "memory"); }
static inline void wr16(vm_offset_t a, uint16_t v) { *(volatile uint16_t *)a = v; __asm__ volatile ("dsb sy" ::: "memory"); }
static inline void rmw(vm_offset_t a, uint32_t clr, uint32_t set) { wr(a, (rd(a) & ~clr) | set); }
static inline uint32_t r32(vm_offset_t b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static inline void w32(vm_offset_t b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; __asm__ volatile ("dsb sy" ::: "memory"); }

/* the chip's remap window, read and write (cnss_pci_reg_read/write in cnss2, via bar + 0x310C) */
static uint32_t
winrd(vm_offset_t bar, uint32_t offset)
{
	wr(bar + REMAP_BAR_CTRL, WINDOW_ENABLE | ((offset >> WINDOW_SHIFT) & 0x3fu));
	(void)rd(bar + REMAP_BAR_CTRL);         /* make sure the window switch took effect */
	return rd(bar + WINDOW_START + (offset & WINDOW_MASK));
}

static void
winwr(vm_offset_t bar, uint32_t offset, uint32_t val)
{
	wr(bar + REMAP_BAR_CTRL, WINDOW_ENABLE | ((offset >> WINDOW_SHIFT) & 0x3fu));
	(void)rd(bar + REMAP_BAR_CTRL);
	wr(bar + WINDOW_START + (offset & WINDOW_MASK), val);
}

static uint64_t
now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000;
}

/* waits up to max_ms for (reg & mask) == want; true if it came */
static bool
wait_for(vm_offset_t a, uint32_t mask, uint32_t want, uint32_t max_ms)
{
	uint64_t until = now_ms() + max_ms;

	do {
		if ((rd(a) & mask) == want) {
			return true;
		}
		delay(1000);
	} while (now_ms() < until);
	return (rd(a) & mask) == want;
}

static bool
announce(unsigned int n, const char *what)
{
	if (n > steps) {
		return false;
	}
	step = n;
	lynx_tlog("lynx_wifi: %u: %s\n", n, what);
	return true;
}

/*
 * The PHY-isolation bypass: rc.c's rmw_priv_reg() is an SMC into EL3 (SMC_CMD_PRIV_REG 0x82000504,
 * exynos-pd_el3.c / exynos-smc.h): x1 the register, x2 PRIV_REG_OPTION_RMW (2), x3 the mask, x4 the
 * value. The probe calls it at EL2; the kernel calls it at EL1 and EL3 answers the same way. Returns the
 * SMC's x0 (0 or an EXYNOS_ERROR_*), and the register is re-read by the caller.
 */
static int
smc_priv_reg(uint64_t reg, uint32_t mask, uint32_t val)
{
	register uint64_t x0 __asm__("x0") = 0x82000504ull;
	register uint64_t x1 __asm__("x1") = reg;
	register uint64_t x2 __asm__("x2") = 2;        /* PRIV_REG_OPTION_RMW */
	register uint64_t x3 __asm__("x3") = mask;
	register uint64_t x4 __asm__("x4") = val;
	register uint64_t x5 __asm__("x5") = 0;
	register uint64_t x6 __asm__("x6") = 0;
	register uint64_t x7 __asm__("x7") = 0;

	__asm__ volatile ("smc #0"
	    : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6), "+r" (x7)
	    :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return (int)x0;
}

/* ---- the sub-PMIC, through the shared minimal ACPM client (hakios.lynx_acpm.c) ---- */
extern int lynx_acpm_pmic13_read(uint8_t reg, uint32_t *value);
extern int lynx_acpm_pmic13_update(uint8_t reg, uint32_t bits, uint32_t mask, uint32_t *value);

/* the S2MPG13's LDO3S (0x2e, code 10 = 0.85 V) and LDO18S (0x3d, code 44 = 1.8 V): enable bits 7:6 */
static int
acpm_rail_on(uint32_t reg, uint32_t vsel, const char *name)
{
	uint32_t v = 0;
	int e;

	e = lynx_acpm_pmic13_read((uint8_t)reg, &v);
	lynx_tlog("lynx_wifi: 1: %s: read err %d ctrl 0x%02x\n", name, e, v);
	if (e != 0) {
		return 0;
	}
	if (v & 0xc0u) {
		return 1;
	}
	if ((v & 0x3fu) != vsel) {
		lynx_tlog("lynx_wifi: 1: %s: off, and its voltage code is not Android's (0x%02x)\n", name, v & 0x3fu);
		return 0;
	}
	e = lynx_acpm_pmic13_update((uint8_t)reg, 0xc0, 0xc0, &v);
	(void)lynx_acpm_pmic13_read((uint8_t)reg, &v);
	lynx_tlog("lynx_wifi: 1: %s: switched on: err %d ctrl now 0x%02x\n", name, e, v);
	return e == 0 && (v & 0xc0u) != 0;
}

/* ---- the PHY calibration (gs201's pcie-exynos-gs201-rc-cal.c, the probe's gs201_cal.h, rewritten) ---- */

static void
phy_all_pwrdn(void)
{
	const struct { uint32_t o, v; } w[] = {
		{ 0x404, 0xA8 }, { 0x408, 0x20 }, { 0x40C, 0x0A },
		{ 0x800, 0x0A }, { 0x804, 0xBF }, { 0xA40, 0x02 }, { 0xA44, 0x2A }, { 0xA48, 0xAA }, { 0xA4C, 0xA8 }, { 0xA50, 0x80 },
		{ 0x1000, 0x0A }, { 0x1004, 0xBF }, { 0x1240, 0x02 }, { 0x1244, 0x2A }, { 0x1248, 0xAA }, { 0x124C, 0xA8 }, { 0x1250, 0x80 },
	};

	for (unsigned i = 0; i < sizeof(w) / sizeof(w[0]); i++) {
		wr(phy + w[i].o, w[i].v);
	}
	rmw(phy + 0x400, 0x1 << 7, 0);         /* disable PHY PMA */
	rmw(pcs + 0x184, 0xB0, 0);             /* disable rate switching */
}

static void
phy_all_pwrdn_clear(void)
{
	const struct { uint32_t o, v; } w[] = {
		{ 0x404, 0x00 }, { 0x408, 0x00 }, { 0x40C, 0x00 },
		{ 0x800, 0x00 }, { 0x804, 0x00 }, { 0xA40, 0x00 }, { 0xA44, 0x00 }, { 0xA48, 0x00 }, { 0xA4C, 0x00 }, { 0xA50, 0x00 },
		{ 0x1000, 0x00 }, { 0x1004, 0x00 }, { 0x1240, 0x00 }, { 0x1244, 0x00 }, { 0x1248, 0x00 }, { 0x124C, 0x00 }, { 0x1250, 0x00 },
	};

	wr(phy + 0xD8, 0x28);
	delay(1000);                            /* mdelay(1) */
	for (unsigned i = 0; i < sizeof(w) / sizeof(w[0]); i++) {
		wr(phy + w[i].o, w[i].v);
	}
	wr(pcs + 0x184, 0x0);                   /* reset rate change and powerdown value */
}

/* one lane's PMA and RX tuning words; the second set of RX-tune writes is the same array replayed */
static void
phy_lane(uint64_t lane)
{
	static const struct { uint32_t o, v; } pma[] = {
		{ 0x82C, 0x08 }, { 0x830, 0x24 }, { 0x878, 0x80 }, { 0x894, 0x40 }, { 0x8C0, 0x00 }, { 0x8F4, 0x30 },
		{ 0x908, 0x05 }, { 0x90C, 0xE0 }, { 0x914, 0xD4 }, { 0x91C, 0xD3 }, { 0x920, 0xCE }, { 0x924, 0x01 },
		{ 0x928, 0x35 }, { 0x92C, 0xBA }, { 0x930, 0x41 }, { 0x934, 0x15 }, { 0x938, 0x13 }, { 0x93C, 0x4E },
		{ 0x948, 0x43 }, { 0x94C, 0xFC }, { 0x954, 0x10 }, { 0x958, 0x69 }, { 0x964, 0x40 }, { 0x9B4, 0xF6 },
		{ 0x9C0, 0x2D }, { 0x9C4, 0xB7 }, { 0x9CC, 0x3C }, { 0x9DC, 0x7E }, { 0xA40, 0x02 }, { 0xA70, 0x26 },
		{ 0xA74, 0x00 }, { 0xB40, 0x06 }, { 0xB44, 0x06 }, { 0xB48, 0x04 }, { 0xB4C, 0x03 }, { 0xB50, 0x03 },
		{ 0xB54, 0x03 }, { 0xB58, 0x03 }, { 0xB5C, 0x03 }, { 0xC10, 0x1B }, { 0xC44, 0x10 }, { 0xC48, 0x10 },
		{ 0xC4C, 0x10 }, { 0xC50, 0x10 }, { 0xC54, 0x02 }, { 0xC58, 0x02 }, { 0xC5C, 0x02 }, { 0xC60, 0x02 },
		{ 0xC6C, 0x02 }, { 0xC70, 0x02 }, { 0xCA8, 0xE7 }, { 0xCAC, 0x00 }, { 0xCB0, 0x0E }, { 0xCCC, 0x1C },
		{ 0xCD4, 0x05 }, { 0xCD8, 0x77 }, { 0xCDC, 0x7A }, { 0xDB4, 0x2F },
		{ 0x8FC, 0x80 }, { 0x914, 0xF4 }, { 0x91C, 0xD3 }, { 0x920, 0xCA }, { 0x928, 0x3D }, { 0x92C, 0xB8 },
		{ 0x930, 0x41 }, { 0x934, 0x17 }, { 0x93C, 0x4C }, { 0x948, 0x73 }, { 0x94C, 0xFC }, { 0x96C, 0x55 },
		{ 0x988, 0x78 }, { 0x994, 0x3B }, { 0x9B4, 0xF6 }, { 0x9C4, 0xFF }, { 0x9C8, 0x20 }, { 0xA08, 0x2F },
		{ 0xB9C, 0x3F }, { 0x9CC, 0x00 }, { 0xCD8, 0xFF }, { 0xCDC, 0x6E },
		{ 0x82C, 0x0F }, { 0x830, 0x60 }, { 0x834, 0x7E },
		{ 0xC08, 0x00 }, { 0xC10, 0x09 }, { 0xC40, 0x04 }, { 0xC70, 0x00 }, { 0x9B4, 0x76 },
	};

	for (unsigned i = 0; i < sizeof(pma) / sizeof(pma[0]); i++) {
		wr(lane + pma[i].o, pma[i].v);
	}
}

static void
phy_config(void)
{
	static const struct { uint32_t o, v; } common[] = {
		{ 0x018, 0x50 }, { 0x048, 0x33 }, { 0x068, 0x01 }, { 0x070, 0x12 }, { 0x08C, 0x00 }, { 0x090, 0x21 },
		{ 0x0B0, 0x14 }, { 0x0B8, 0x50 }, { 0x0E0, 0x51 }, { 0x100, 0x00 }, { 0x104, 0x80 }, { 0x140, 0x38 },
		{ 0x180, 0xA4 }, { 0x188, 0x03 }, { 0x2A8, 0x38 }, { 0x2E4, 0x12 },
		{ 0x400, 0x80 }, { 0x408, 0x20 }, { 0x550, 0x00 }, { 0x5A8, 0x00 }, { 0x5EC, 0xFF },
		{ 0x458, 0x02 }, { 0x5B0, 0x34 }, { 0x450, 0x20 },
		{ 0xAC, 0x34 }, { 0xB4, 0x34 }, { 0xE0, 0x50 }, { 0xF4, 0x00 }, { 0xF8, 0x08 }, { 0x104, 0xA0 },
		{ 0x11C, 0x19 }, { 0x124, 0x17 }, { 0x220, 0x41 },
	};
	static const struct { uint32_t o, v; } clk38[] = {      /* both lanes: PHY INPUT CLK 38.4 */
		{ 0xBCC, 0x41 }, { 0xBD4, 0x41 }, { 0xBDC, 0x68 }, { 0xBE0, 0x00 }, { 0xBE4, 0xD0 },
	};
	uint32_t val;

	wr(phy + 0xD8, 0x28);                   /* init input clk path */

	val = rd(pcs + 0x008);
	val |= (1 << 7);
	wr(pcs + 0x008, val);                   /* PCS MUX glitch W/A (num-lanes 1) */

	/* PHY CMN_RST, INIT_RST, PORT_RST asserted then deasserted */
	wr(elbi + 0x1404, 0x1);
	wr(elbi + 0x1408, 0x1);
	wr(elbi + 0x1400, 0x1);
	wr(elbi + 0x1404, 0x0);
	wr(elbi + 0x1408, 0x0);
	wr(elbi + 0x1400, 0x0);
	delay(10);
	wr(elbi + 0x1404, 0x1);
	delay(10);

	for (unsigned i = 0; i < sizeof(common) / sizeof(common[0]); i++) {
		wr(phy + common[i].o, common[i].v);
	}
	phy_lane(phy);                          /* lane 0 (num-lanes 1) */
	for (unsigned i = 0; i < sizeof(clk38) / sizeof(clk38[0]); i++) {
		wr(phy + clk38[i].o, clk38[i].v);
		wr(phy + 0x800 + clk38[i].o, clk38[i].v);
	}

	/* PCS setting (num-lanes 1): aggregation off, the RC / L2-entry / L1.2 / PLL-BIAS words */
	wr(pcs + 0x004, 0x00);
	wr(pcs + 0x154, 0x700D5);
	wr(pcs + 0x150, 0x300FF);
	wr(pcs + 0x170, 0x40);
	val = rd(pcs + 0x008);
	val |= (1 << 4) | (1 << 5);
	wr(pcs + 0x008, val);
	wr(pcs + 0x190, 0x100B0808);

	/* PHY CMN_RST, PORT_RST released */
	wr(elbi + 0x1400, 0x1);
	wr(elbi + 0x1408, 0x1);

	/* additional PMA configuration: the XO clock, then AFC cal from an initial value (a CDR workaround) */
	val = rd(phy + 0x5D0);
	val |= (0x1 << 4);
	val &= ~(0x1 << 3);
	wr(phy + 0x5D0, val);
	wr(phy + 0xBF4, 0x4);
}

/* ---- the DBI (root complex) setup, dw_pcie_setup_rc + exynos_pcie_setup_rc ---- */
static void
dbi_setup(void)
{
	uint32_t val;

	rmw(dbi + PCIE_MISC_CONTROL, 0, 1u);    /* dw_pcie_dbi_ro_wr_en */
	val = rd(dbi + 0x710);
	val &= ~(1u << 7);
	val |= 1u << 5;
	wr(dbi + 0x710, val);
	val &= ~(0x3fu << 16);
	val |= 0x1u << 16;
	wr(dbi + 0x710, val);
	val = rd(dbi + 0x80C);
	val &= ~(0x1fu << 8);
	val |= 0x1u << 8;
	wr(dbi + 0x80C, val);
	wr(dbi + 0x10, 0x00000004);
	wr(dbi + 0x14, 0);
	val = rd(dbi + 0x3C);
	val &= 0xffff00ff;
	val |= 0x00000100;
	wr(dbi + 0x3C, val);
	val = rd(dbi + 0x18);
	val &= 0xff000000;
	val |= 0x00ff0100;
	wr(dbi + 0x18, val);
	val = rd(dbi + 0x04);
	val &= 0xffff0000;
	val |= 0x1 | 0x2 | 0x4 | 0x100;
	wr(dbi + 0x04, val);
	wr(dbi + 0x10, 0);
	wr16(dbi + 0x0A, 0x0604);              /* PCI_CLASS_BRIDGE_PCI */
	val = rd(dbi + 0x80C);
	val |= 1u << 17;
	wr(dbi + 0x80C, val);
	rmw(dbi + PCIE_MISC_CONTROL, 1u, 0);

	/* exynos_pcie_setup_rc() */
	wr(dbi + PCIE_MISC_CONTROL, 1u);
	wr16(dbi + 0x00, 0x144d);              /* PCI_VENDOR_ID_SAMSUNG */
	wr16(dbi + 0x02, 0xecec + 1);          /* PCI_DEVICE_ID_EXYNOS + ch_num */
	val = rd(dbi + PCIE_CAP_OFFSET + 0x0C);
	val &= ~(0x00038000u | 0x0000000fu);
	val |= 0x7u << 15;
	val |= 0x3;
	wr(dbi + PCIE_CAP_OFFSET + 0x0C, val);
	wr(dbi + PCIE_AUX_CLK_FREQ_OFF, 0x1A);
	wr(dbi + PCIE_L1_SUBSTATES_OFF, 0xEA);
	wr(dbi + PM_CAP_OFFSET + 0x04, 0);
	val = rd(dbi + PCIE_CAP_OFFSET + 0x30);
	val &= ~0xfu;
	val |= 2;                              /* FDT max-link-speed */
	wr(dbi + PCIE_CAP_OFFSET + 0x30, val);
	val = rd(dbi + PCIE_CAP_OFFSET + 0x28);
	val &= ~0xfu;
	wr(dbi + PCIE_CAP_OFFSET + 0x28, val);
}

/* up to 10 ms looking a microsecond apart; true when (reg & mask) == want */
static bool
wait_bits(vm_offset_t a, uint32_t mask, uint32_t want)
{
	uint32_t v = 0;
	int i;

	for (i = 0; i < 10000; i++) {
		delay(1);
		v = rd(a);
		if ((v & mask) == want) {
			break;
		}
	}
	lynx_tlog("lynx_wifi: 1: waiting %s: %d looks, value 0x%x\n", i < 10000 ? "done" : "TIMED OUT", i, v);
	return i < 10000;
}

static bool
establish_link(void)
{
	uint32_t val, last = 0xff;
	uint64_t t0;

	phy_config();
	lynx_tlog("lynx_wifi: 1: phy config written\n");
	wait_bits(phy + 0x03F0, 1u << 3, 1u << 3);      /* pll lock */
	wait_bits(phy + 0x0E0C, 1u << 2, 1u << 2);      /* cdr lock */
	wait_bits(phy + 0x0DE8, 0xf, 0xf);              /* offset cal */

	val = rd(elbi + PCIE_SOFT_RESET);
	val &= ~SOFT_PWR_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);
	delay(1000);
	val |= SOFT_PWR_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);
	wr(elbi + 0x80, 0x04);                          /* device type */
	val = rd(elbi + PCIE_SOFT_RESET);
	val |= SOFT_NON_STICKY_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);
	delay(11);
	val &= ~SOFT_NON_STICKY_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);
	delay(1000);
	val |= SOFT_NON_STICKY_RESET;
	wr(elbi + PCIE_SOFT_RESET, val);

	wr(dbi + 0x890, 0x12000);                       /* EQ off */
	rmw(gph2 + 4, 0, 1u << 0);                      /* PERST high */
	delay(19000);
	val = rd(elbi + PCIE_APP_REQ_EXIT_L1_MODE);
	val |= 0x1;
	val |= 0x1 << 4;
	wr(elbi + PCIE_APP_REQ_EXIT_L1_MODE, val);
	wr(elbi + PCIE_LINKDOWN_RST_CTRL_SEL, 0x1 << 1);
	val = rd(elbi + PCIE_QCH_SEL);
	val &= ~((0xFu << 8) | (0xFu << 4) | 0xFu);
	wr(elbi + PCIE_QCH_SEL, val);
	wr(elbi + PCIE_MSTR_PEND_SEL_NAK, 0x1);
	wr(elbi + PCIE_DBI_L1_EXIT_DISABLE, 0x1);
	dbi_setup();
	lynx_tlog("lynx_wifi: 1: D state 0x%x, LTSSM before 0x%x\n", rd(elbi + PCIE_PM_DSTATE) & 0x3,
	    rd(elbi + PCIE_ELBI_RDLH_LINKUP) & 0x3f);

	wr(elbi + PCIE_APP_LTSSM_ENABLE, 0x1);
	t0 = now_ms();
	for (;;) {                                      /* 100 ms, 10 us apart */
		val = rd(elbi + PCIE_ELBI_RDLH_LINKUP) & 0x3f;
		if (val != last) {
			lynx_tlog("lynx_wifi: 1: ltssm %u\n", val);
			last = val;
		}
		if (val == S_L0) {
			break;
		}
		if (now_ms() - t0 > 100) {
			break;
		}
		delay(10);
	}
	lynx_tlog("lynx_wifi: 1: ltssm final 0x%x\n", val);
	return val == S_L0;
}

/* ---- step 1: rails, clocks, SMC bypass, pins, link, bar0 and the outbound viewport ---- */
static void
lynx_wifi_step1(void)
{
	uint32_t opt, con, dat, pud;

	if (!announce(1, "the rails, clocks, PHY and link")) {
		return;
	}
	/* as ABL left it, reads only */
	lynx_tlog("lynx_wifi: 1: pmu+0x3ec4 (phy isolation) 0x%x, pmu+0x3c10 (TCXO) 0x%x\n", rd(pmu + 0x3ec4), rd(pmu + 0x3C10));
	con = rd(gph2);
	dat = rd(gph2 + 4);
	pud = rd(gph2 + 8);
	opt = rd(cmu + 0x800);
	saved_con = con;
	saved_dat = dat;
	saved_pud = pud;
	saved_opt = opt;
	saved_bypassed = false;
	lynx_tlog("lynx_wifi: 1: gph2 con 0x%x dat 0x%x pud 0x%x\n", con, dat, pud);

	/* the PHY's rails: LDO3S 0.85 V (code 10) and LDO18S 1.8 V (code 44) */
	if (!acpm_rail_on(0x2e, 10, "LDO3S") || !acpm_rail_on(0x3d, 44, "LDO18S")) {
		lynx_tlog("lynx_wifi: 1: a PHY rail is off and was not switched on: stopping\n");
		return;
	}
	delay(5000);

	/* the TCXO always-on bits, then the automatic gating of OSCCLK off while the link comes up */
	if ((rd(pmu + 0x3C10) & 0x40cu) != 0x40cu) {
		lynx_tlog("lynx_wifi: 1: TCXO always-on bits missing: writing them as the driver does\n");
		wr(pmu + 0x3C10, rd(pmu + 0x3C10) | 0x40cu);
	}
	wr(cmu + 0x800, opt & ~(1u << 28));
	if (!(rd(cmutop + 0x20c8) & (1u << 21))) {
		rmw(cmutop + 0x20c8, 0, 3u << 20);
	}
	if (!(rd(cmu + 0x620) & (1u << 4))) {           /* user mux to CLKCMU_HSI2_PCIE (99.84 MHz) */
		rmw(cmu + 0x620, 0, 1u << 4);
		for (int i = 0; i < 1000 && (rd(cmu + 0x620) & (1u << 16)); i++) {
			delay(1);
		}
	}
	for (unsigned i = 0; i < sizeof(gates) / sizeof(gates[0]); i++) {
		rmw(cmu + gates[i], 0, 3u << 20);
	}
	for (unsigned i = 1; i < sizeof(qchs) / sizeof(qchs[0]); i++) {
		rmw(cmu + qchs[i], 1u, 2u);
	}
	delay(200);
	lynx_tlog("lynx_wifi: 1: clocks forced on\n");

	/* the PHY isolation: if bit 0 is clear, EL3 must set it (the driver's write is an SMC) */
	if (!(rd(pmu + 0x3ec4) & 1u)) {
		lynx_tlog("lynx_wifi: 1: PHY isolation is on: asking EL3 for bypass\n");
		lynx_tlog("lynx_wifi: 1: smc returns %d\n", smc_priv_reg(PMU + 0x3ec4, 0x1, 0x1));
		delay(1000);
		saved_bypassed = (rd(pmu + 0x3ec4) & 1u) != 0;
		lynx_tlog("lynx_wifi: 1: pmu+0x3ec4 now 0x%x\n", rd(pmu + 0x3ec4));
	}

	/* the pins (FDT pinctrl "active"): PERST out, CLKREQ function 2 pull-up, buck then WLAN_EN high */
	rmw(gph2 + 4, 1u << 0, 0);
	rmw(gph2, 0xffu, 0x21u);
	rmw(gph2 + 8, 0xfu << 4, 0x3u << 4);
	rmw(gph2 + 4, 0, 1u << 5);
	rmw(gph2, 0xfu << 20, 0x1u << 20);             /* buck high */
	delay(100000);
	rmw(gph2 + 4, 0, 1u << 4);
	rmw(gph2, 0xfu << 16, 0x1u << 16);             /* WLAN_EN high */
	delay(10000);
	lynx_tlog("lynx_wifi: 1: gph2 con 0x%x dat 0x%x\n", rd(gph2), rd(gph2 + 4));

	/* exynos_pcie_rc_poweron: the PHY's power-down cleared, then up to three link tries */
	phy_all_pwrdn_clear();
	lynx_tlog("lynx_wifi: 1: phy power-down cleared\n");
	for (int tryn = 0; tryn < 3 && !link_up; tryn++) {
		lynx_tlog("lynx_wifi: 1: link try %d\n", tryn);
		if (establish_link()) {
			link_up = true;
			break;
		}
		rmw(gph2 + 4, 1u << 0, 0);
		wr(elbi + PCIE_APP_LTSSM_ENABLE, 0);
		delay(2000);
	}
	if (!link_up) {
		lynx_tlog("lynx_wifi: 1: THE LINK DID NOT COME UP\n");
		return;
	}
	lynx_tlog("lynx_wifi: 1: LINK UP (L0); rc ids 0x%x, lnkctl/lnksta 0x%x\n", rd(dbi + 0x0), rd(dbi + PCIE_CAP_OFFSET + 0x10));
	delay(100000);                                  /* the wait before the first configuration request */

	/* The PCIe apertures are not the SoC's own blocks: map them only once the link is there. */
	if (CFG == 0) {
		CFG = ml_io_map(CFG_PA, CFG_SIZE);
	}
	if (BAR0 == 0) {
		BAR0 = ml_io_map(BAR0_PA, BAR0_SIZE);
	}
	if (CFG == 0 || BAR0 == 0) {
		lynx_tlog("lynx_wifi: 1: the config/BAR apertures could not be mapped\n");
		return;
	}
	lynx_tlog("lynx_wifi: 1: config/BAR apertures mapped\n");


	/* the config viewport (bus 1, device 0, function 0) and the chip's configuration space */
	wr(dbi + ATU0 + 0x08, (uint32_t)CFG_PA);
	wr(dbi + ATU0 + 0x0C, 0);
	wr(dbi + ATU0 + 0x10, (uint32_t)CFG_PA + CFG_SIZE - 1);
	wr(dbi + ATU0 + 0x14, 1u << 24);
	wr(dbi + ATU0 + 0x18, 0);
	wr(dbi + ATU0 + 0x00, 0x4);                     /* PCIE_ATU_TYPE_CFG0 */
	wr(dbi + ATU0 + 0x04, 1u << 31);
	delay(1000);
	lynx_tlog("lynx_wifi: 1: wifi vendor/device 0x%x (want 0x110317cb), command/status 0x%x, bar0 0x%x\n", rd(CFG + 0x00),
	    rd(CFG + 0x04), rd(CFG + 0x10));

	/* bar0 where Android puts it, the bridge's memory window, then the outbound viewport for it */
	wr(CFG + 0x10, 0x60200000u);
	wr(CFG + 0x14, 0);
	wr(dbi + 0x20, 0x6020u | (0x6030u << 16));
	wr(dbi + ATU0 + 0x200 + 0x00, 0x0);
	wr(dbi + ATU0 + 0x200 + 0x08, (uint32_t)BAR0_PA);
	wr(dbi + ATU0 + 0x200 + 0x0C, 0);
	wr(dbi + ATU0 + 0x200 + 0x10, (uint32_t)BAR0_PA + BAR0_SIZE - 1);
	wr(dbi + ATU0 + 0x200 + 0x14, (uint32_t)BAR0_PA);
	wr(dbi + ATU0 + 0x200 + 0x18, 0);
	wr(dbi + ATU0 + 0x200 + 0x04, 1u << 31);
	rmw(CFG + 0x04, 0, 0x2u | 0x4u);                /* memory space, bus master */
	delay(1000);
	lynx_tlog("lynx_wifi: 1: wifi bar0 now 0x%x, command now 0x%x, rc mem window 0x%x\n", rd(CFG + 0x10), rd(CFG + 0x04),
	    rd(dbi + 0x20));
}

/* ---- step 2: the MHI registers ---- */
static void
lynx_wifi_step2(void)
{
	vm_offset_t bar = BAR0;
	uint32_t bhi, bhie;

	if (!announce(2, "the MHI registers")) {
		return;
	}
	if (!link_up) {
		lynx_tlog("lynx_wifi: 2: no link: nothing is read\n");
		return;
	}
	lynx_tlog("lynx_wifi: 2: MHIREGLEN 0x%x MHIVER 0x%x MHICFG 0x%x CHDBOFF 0x%x ERDBOFF 0x%x\n", rd(bar + MHIREGLEN),
	    rd(bar + MHIVER), rd(bar + MHICFG), rd(bar + CHDBOFF), rd(bar + ERDBOFF));
	lynx_tlog("lynx_wifi: 2: BHIOFF 0x%x BHIEOFF 0x%x MHICTRL 0x%x MHISTATUS 0x%x\n", rd(bar + BHIOFF), rd(bar + BHIEOFF),
	    rd(bar + MHICTRL), rd(bar + MHISTATUS));
	bhi = rd(bar + BHIOFF);
	bhie = rd(bar + BHIEOFF);
	if (bhi && bhi < 0x100000 && !(bhi & 3)) {
		lynx_tlog("lynx_wifi: 2: BHI version %u.%u EXECENV 0x%x STATUS 0x%x ERRCODE 0x%x SERIALNU 0x%x\n",
		    rd(bar + bhi + 0x04), rd(bar + bhi + 0x00), rd(bar + bhi + BHI_EXECENV), rd(bar + bhi + BHI_STATUS),
		    rd(bar + bhi + BHI_ERRCODE), rd(bar + bhi + BHI_SERIALNU));
	}
	if (bhie && bhie < 0x100000 && !(bhie & 3)) {
		lynx_tlog("lynx_wifi: 2: BHIE_MSMSOCID 0x%x\n", rd(bar + bhie + 0x00));
	}
}

/* ---- step 3: open the DMA gates, then the BHI download of the SBL ---- */

static void
s2mpu_open(void)
{
	uint32_t ver = rd(s2mpu + S2MPU_VERSION), n = 0, level = 1;
	uint64_t until;

	/* pKVM owns these registers on production Pixels. As with the GPU block, direct
	 * protection-table writes from EL1 are a diagnostic only: they can abort the bus.
	 * Read-only is the default; wifi_s2mpu=2 is the old unreviewed write attempt.
	 */
	PE_parse_boot_argn("wifi_s2mpu", &level, sizeof(level));
	lynx_tlog("lynx_wifi: 3: s2mpu: VERSION 0x%x, FAULT_STATUS 0x%x%s\n", ver, rd(s2mpu + S2MPU_FAULT_STATUS),
	    level < 2 ? " (read-only)" : "");
	if (level < 2) {
		return;
	}
	if ((ver & S2MPU_VER_MASK) == S2MPU_VER_9) {    /* v9: contexts first, before the L1ENTRY writes mean anything */
		uint32_t num = rd(s2mpu + S2MPU_NUM_CONTEXT) & 0xf, cfg = 0;

		for (uint32_t ctx = 0; ctx < 8 && ctx < num; ctx++) {
			cfg |= (ctx << (4 * ctx)) | (1u << (4 * ctx + 3));     /* context n = VID n */
		}
		if (!cfg) {
			lynx_tlog("lynx_wifi: 3: s2mpu: no contexts\n");
			return;
		}
		wr(s2mpu + S2MPU_CONTEXT_CFG, cfg);
	} else if ((ver & S2MPU_VER_MASK) != S2MPU_VER_8) {
		lynx_tlog("lynx_wifi: 3: s2mpu: a version the driver does not know (0x%x)\n", ver);
		return;
	}
	/* every gigabyte, every VID, read-write; 4..33 are read-only in hardware, leave them */
	for (uint32_t vid = 0; vid < 8; vid++) {
		for (uint32_t gb = 0; gb < 64; gb++) {
			if (gb >= 4 && gb <= 33) {
				continue;
			}
			wr(s2mpu + S2MPU_L1ENTRY_ATTR(vid, gb), S2MPU_L1ENTRY_1G_RW);
			n++;
		}
	}
	wr(s2mpu + S2MPU_ALL_INVALIDATION, 1u);         /* then wait for the invalidation to finish */
	until = now_ms() + 100;
	while ((rd(s2mpu + S2MPU_STATUS) & (S2MPU_STATUS_BUSY | S2MPU_STATUS_INVALIDATING)) ==
	    (S2MPU_STATUS_BUSY | S2MPU_STATUS_INVALIDATING) && now_ms() < until) {
		delay(1000);
	}
	wr(s2mpu + S2MPU_CFG, 0);
	wr(s2mpu + S2MPU_CTRL1, 0);
	wr(s2mpu + S2MPU_CTRL0, S2MPU_CTRL0_ENABLE | S2MPU_CTRL0_FAULT_SLVERR);
	lynx_tlog("lynx_wifi: 3: s2mpu: %u L1 entries opened, CTRL0 now 0x%x\n", n, rd(s2mpu + S2MPU_CTRL0));
}

/*
 * The PCIe System MMU: a 256 KiB first-level table of 1 MiB sections, every one identity-mapped (the chip
 * is handed physical addresses in BHI_IMGADDR, and the MMU translates them 1:1), VID 0 enabled. This is what
 * Android's pcie_iommu_map(dma, dma, ...) ends up as, and the AoC driver's sysmmu_install() on the same
 * SysMMU-v8 hardware does for the AoC. The table is cleaned to memory: the MMU walks it through its own bus
 * master, not through the processors' caches.
 */
static void
sysmmu_identity(void)
{
	vm_offset_t table = 0;

	if (kmem_alloc_contig(kernel_map, &table, SYSMMU_LV1_SIZE * 2, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		lynx_tlog("lynx_wifi: 3: no memory for the System MMU's first-level table\n");
		return;
	}
	{
		uint64_t raw = kvtophys(table);
		uint64_t aligned = (raw + SYSMMU_LV1_SIZE - 1) & ~(uint64_t)(SYSMMU_LV1_SIZE - 1);

		table += aligned - raw;         /* the 256 KiB table must be aligned to its own size */
	}
	for (uint32_t i = 0; i < SYSMMU_LV1_ENTRIES; i++) {
		*(volatile uint32_t *)(table + 4 * i) = (i << 16) | SYSMMU_SECT | SYSMMU_SHAREABLE;
	}
	clean_dcache(table, SYSMMU_LV1_SIZE, FALSE);

	{
		uint32_t before = rd(sysmmu + SYSMMU_CTRL);

		wr(sysmmu + SYSMMU_CTRL, before | SYSMMU_CTRL_BLOCK);    /* block while the table goes in */
		for (uint32_t vid = 0; vid < 8; vid++) {
			vm_offset_t v = sysmmu + SYSMMU_VM_CTRL + vid * 0x1000;

			wr(v + 0x0c, (uint32_t)(kvtophys(table) >> 12));
			wr(v + 0x10, 1);
			wr(v, SYSMMU_VID_STALL | SYSMMU_VID_ENABLE);       /* every VID 1:1: the chip's VID is not proven */
		}
		wr(sysmmu + SYSMMU_CTRL, before | SYSMMU_CTRL_ENABLE);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	lynx_tlog("lynx_wifi: 3: the System MMU: 1:1 table at 0x%llx for VIDs 0-7, CTRL 0x%x\n", kvtophys(table), rd(sysmmu + SYSMMU_CTRL));
}

/* the DMA gates' own clocks, then the gates themselves (the probe gates these before touching S2MPU/SysMMU) */
static void
dma_gates_on(void)
{
	for (unsigned i = 0; i < sizeof(dma_gates) / sizeof(dma_gates[0]); i++) {
		rmw(cmu + dma_gates[i], 0, 3u << 20);
	}
	for (unsigned i = 0; i < sizeof(dma_qchs) / sizeof(dma_qchs[0]); i++) {
		rmw(cmu + dma_qchs[i], 1u, 2u);
	}
	delay(200);
}

/* the SBL (the first 512 KiB of fw/amss20.bin) into a contiguous buffer of ours, cleaned to memory */
static vm_offset_t
sbl_buffer(uint64_t *phys)
{
	uint64_t size = 0;
	const uint8_t *fw = hakios_image_file("fw", FW_NAME, &size, NULL);
	vm_offset_t buf = 0;

	if (fw == NULL || size < SBL_SIZE) {
		lynx_tlog("lynx_wifi: 3: no fw/%s in the small image (or it is short): put the phone's /vendor/firmware/%s into "
		    "fw-lynx and build the user space again\n", FW_NAME, FW_NAME);
		return 0;
	}
	if (kmem_alloc_contig(kernel_map, &buf, SBL_SIZE, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
	    KERN_SUCCESS) {
		lynx_tlog("lynx_wifi: 3: no 512 KiB for the SBL buffer\n");
		return 0;
	}
	memcpy((void *)buf, fw, SBL_SIZE);
	clean_dcache(buf, SBL_SIZE, FALSE);
	*phys = kvtophys(buf);
	lynx_tlog("lynx_wifi: 3: fw/%s: %llu bytes, the first %u handed to the chip at 0x%llx\n", FW_NAME, size, SBL_SIZE, *phys);
	return buf;
}

/*
 * cnss2's cnss_pci_set_wlaon_pwr_ctrl(false, false, false), right before cnss_pci_start_mhi: the WLAN
 * domain is released from its shutdown / low-rail state. Without it the PBL takes the BHI doorbell (the
 * address and size are latched into ERRDGB) but never issues a DMA read of the image -- exactly what the
 * v7 probe saw (BHI_ERRDBG1/2/3 held the address and size, BHI_STATUS/EXECENV stayed 0, AER stayed clean).
 */
static void
wlaon_pwr_ctrl(void)
{
	vm_offset_t bar = BAR0;
	uint32_t before = winrd(bar, WLAON_QFPROM_PWR_CTRL_REG);
	uint32_t after;

	lynx_tlog("lynx_wifi: 3: WLAON_QFPROM_PWR_CTRL before 0x%x\n", before);
	winwr(bar, WLAON_QFPROM_PWR_CTRL_REG,
	    before & ~(QFPROM_PWR_CTRL_VDD4BLOW_SW_EN_MASK | QFPROM_PWR_CTRL_SHUTDOWN_EN_MASK));
	after = winrd(bar, WLAON_QFPROM_PWR_CTRL_REG);
	lynx_tlog("lynx_wifi: 3: WLAON_QFPROM_PWR_CTRL after 0x%x (the 0x1|0x4 bits cleared)\n", after);
}

/*
 * The DesignWare inbound iATU, region 0, read for diagnosis (wifi_iatu=1) and, only when asked for
 * (wifi_iatu=2), programmed as an identity window (dw_pcie_prog_inbound_atu semantics: LOWER/UPPER
 * TARGET = the host address, CTRL1 = type, CTRL2 = ENABLE | BAR_MODE | FUNC_MATCH | bar). Exynos does
 * not program it (it relies on the reset default), and v7's clean AER says the default already covers
 * our addresses, so by default nothing is written: a blind write is riskier than the missing piece.
 */
static void
inbound_atu(unsigned int level)
{
	vm_offset_t a = dbi + ATU_INBOUND0;
	uint32_t ctrl1, ctrl2, lower, limit, target;

	if (level < 1) {
		return;
	}
	ctrl1 = rd(a + 0x00);
	ctrl2 = rd(a + 0x04);
	lower = rd(a + 0x08);
	limit = rd(a + 0x10);
	target = rd(a + 0x14);
	lynx_tlog("lynx_wifi: 3: inbound ATU r0: CTRL1 0x%x CTRL2 0x%x BASE 0x%x LIMIT 0x%x TARGET 0x%x\n",
	    ctrl1, ctrl2, lower, limit, target);
	if (level < 2) {
		return;
	}
	wr(a + 0x14, 0x00000000u);      /* LOWER_TARGET = 0 (identity) */
	wr(a + 0x18, 0);                /* UPPER_TARGET */
	wr(a + 0x00, 0x0);              /* CTRL1: MEM, func 0 */
	wr(a + 0x04, (1u << 31) | (1u << 30) | (1u << 19));  /* CTRL2: ENABLE | BAR_MODE | FUNC_MATCH, bar 0 */
	__asm__ volatile ("dsb sy" ::: "memory");
	lynx_tlog("lynx_wifi: 3: inbound ATU r0 written: CTRL1 0x%x CTRL2 0x%x TARGET 0x%x\n", rd(a + 0x00),
	    rd(a + 0x04), rd(a + 0x14));
}

/* mhi_fw_load_bhi(): STATUS 0, the image's address and size, the doorbell, then EXECENV awaited */
static void
bhi_download(uint64_t img)
{
	vm_offset_t bar = BAR0, bhi = rd(bar + BHIOFF);
	uint32_t st = 0, ee = 0, lastst = 0xffffffffu, lastee = 0xffffffffu;
	uint32_t dl_s = 4;
	uint64_t until;

	if (bhi == 0 || bhi >= 0x100000 || (bhi & 3)) {
		lynx_tlog("lynx_wifi: 3: no usable BHI (BHIOFF 0x%x): the download is not attempted\n", bhi);
		return;
	}
	PE_parse_boot_argn("wifi_dl_s", &dl_s, sizeof(dl_s));
	if (dl_s > 120) {
		dl_s = 120;
	}
	until = now_ms() + dl_s * 1000ull;
	wr(bar + bhi + BHI_INTVEC, 0);
	wr(bar + bhi + BHI_STATUS, 0);
	wr(bar + bhi + BHI_IMGADDR_HIGH, (uint32_t)(img >> 32));
	wr(bar + bhi + BHI_IMGADDR_LOW, (uint32_t)img);
	wr(bar + bhi + BHI_IMGSIZE, SBL_SIZE);
	wr(bar + bhi + BHI_IMGTXDB, 0x1234567u);        /* a session id, any non-zero 30 bits */
	lynx_tlog("lynx_wifi: 3: BHI doorbell rung for 0x%llx\n", img);
	for (;;) {
		st = rd(bar + bhi + BHI_STATUS);
		ee = rd(bar + bhi + BHI_EXECENV);
		if (st != lastst || ee != lastee) {
			lynx_tlog("lynx_wifi: 3: BHI_STATUS 0x%x BHI_EXECENV 0x%x\n", st, ee);
			lastst = st;
			lastee = ee;
		}
		if (((st >> 30) & 3u) == BHI_STATUS_ERROR || ee == 1) {
			break;
		}
		if (now_ms() >= until) {
			break;
		}
		delay(200);
	}
	lynx_tlog("lynx_wifi: 3: ERRCODE 0x%x ERRDGB1..3 0x%x 0x%x 0x%x; MHISTATUS 0x%x MHICTRL 0x%x MHIVER 0x%x\n",
	    rd(bar + bhi + BHI_ERRCODE), rd(bar + bhi + BHI_ERRDBG1), rd(bar + bhi + BHI_ERRDBG2), rd(bar + bhi + BHI_ERRDBG3),
	    rd(bar + MHISTATUS), rd(bar + MHICTRL), rd(bar + MHIVER));
	if (ee == 1) {
		sbl_running = true;
		lynx_tlog("lynx_wifi: 3: WIFI FIRST LOADER (SBL) RUNNING: the chip read our memory\n");
	} else if (((st >> 30) & 3u) == BHI_STATUS_SUCCESS) {
		lynx_tlog("lynx_wifi: 3: image taken, but no SBL yet\n");
	} else if (((st >> 30) & 3u) == BHI_STATUS_ERROR) {
		lynx_tlog("lynx_wifi: 3: THE CHIP REPORTED AN ERROR over BHI\n");
	} else {
		lynx_tlog("lynx_wifi: 3: BHI DOWNLOAD DID NOT COMPLETE (no SBL within the bound)\n");
	}
}

static void
lynx_wifi_step3(void)
{
	vm_offset_t buf;
	uint64_t phys = 0;

	if (!announce(3, "the S2MPU and the System MMU opened, the WLAN domain released, then the SBL over BHI")) {
		return;
	}
	if (!link_up) {
		lynx_tlog("lynx_wifi: 3: no link: nothing is done\n");
		return;
	}
	buf = sbl_buffer(&phys);
	if (buf == 0) {
		return;
	}
	dma_gates_on();
	s2mpu_open();
	{
		uint32_t use_sysmmu = 0;

		PE_parse_boot_argn("wifi_sysmmu", &use_sysmmu, sizeof(use_sysmmu));
		if (use_sysmmu) {
			sysmmu_identity();
		} else {
			lynx_tlog("lynx_wifi: 3: the System MMU is left bypassed (the working lynx Linux shape; wifi_sysmmu=1 translates 1:1)\n");
		}
	}
	wlaon_pwr_ctrl();               /* release the WLAN domain before the doorbell (the v7 finding) */
	{
		uint32_t iatu = 0;

		PE_parse_boot_argn("wifi_iatu", &iatu, sizeof(iatu));
		inbound_atu(iatu);
	}
	bhi_download(phys);
}

/* ---- step 4: MHI READY, the context arrays and event rings, then M0 ---- */

/*
 * Every MHI context -- channel, event, command -- is the same shape (struct mhi_chan_ctxt /
 * mhi_event_ctxt / mhi_cmd_ctxt in common.h): three 32-bit words, then four 64-bit ring words
 * (base, len, read ptr, write ptr), all packed at 4-byte alignment: 44 bytes. The rings themselves
 * are separate memory. An earlier draft pointed rbase at the context memory and promised a 1024-byte
 * ring there, which would have let the chip write past the allocation; never do that.
 */
struct mhi_ctxt { uint32_t w[11]; };
#define MHI_CTX_SIZE    sizeof(struct mhi_ctxt)
#define MHI_RING_ELEMENT_SIZE   16u
#define MHI_ER0_ELEMENTS        32u             /* ath11k_mhi_events_qca6390[0]: control */
#define MHI_ER1_ELEMENTS        256u            /* [1]: the IPCR channels' data events */
#define MHI_CMD_ELEMENTS        128u            /* upstream CMD_EL_PER_RING */
#define MHI_ER0_LEN             (MHI_ER0_ELEMENTS * MHI_RING_ELEMENT_SIZE)
#define MHI_ER1_LEN             (MHI_ER1_ELEMENTS * MHI_RING_ELEMENT_SIZE)
#define MHI_CMD_LEN             (MHI_CMD_ELEMENTS * MHI_RING_ELEMENT_SIZE)
#define MHI_EVENT_RINGS         2u
#define MHI_MAX_CHANNELS      128u            /* ath11k qca6390 controller config */

static vm_offset_t mhi_chan_ctx, mhi_event_ctx, mhi_cmd_ctx, mhi_cmd_ring;
static vm_offset_t mhi_event_ring[MHI_EVENT_RINGS];
static uint64_t mhi_event_ring_pa[MHI_EVENT_RINGS], mhi_cmd_ring_pa;
static const uint32_t mhi_event_ring_len[MHI_EVENT_RINGS] = { MHI_ER0_LEN, MHI_ER1_LEN };
static uint32_t mhi_event_rp[MHI_EVENT_RINGS], mhi_event_wp[MHI_EVENT_RINGS];
static bool mhi_contexts_ready;

static uint64_t
ctxt_q(vm_offset_t ctx, unsigned int word)
{
	return *(volatile uint32_t *)(ctx + 4 * word) | ((uint64_t)*(volatile uint32_t *)(ctx + 4 * (word + 1)) << 32);
}

static void
ctxt_set_q(vm_offset_t ctx, unsigned int word, uint64_t value)
{
	*(volatile uint32_t *)(ctx + 4 * word) = (uint32_t)value;
	*(volatile uint32_t *)(ctx + 4 * (word + 1)) = (uint32_t)(value >> 32);
}

static void
mhi_write_db(vm_offset_t db, uint64_t value)
{
	wr(db + 4, (uint32_t)(value >> 32));
	wr(db, (uint32_t)value);
}

static void
event_ring_db(unsigned int ring)
{
	vm_offset_t bar = BAR0;
	uint32_t off = rd(bar + ERDBOFF);

	if (off != 0 && off < BAR0_SIZE - 8 * MHI_EVENT_RINGS) {
		mhi_write_db(bar + off + 8 * ring, mhi_event_ring_pa[ring] + mhi_event_wp[ring]);
	}
}

/* consume new events of a ring; returns a bit mask of execution environments whose EE events were seen */
static uint32_t
scan_events(unsigned int ring, const char *when)
{
	vm_offset_t ctx, base;
	uint64_t dev_rp, rp;
	uint32_t seen = 0, count = 0, len;

	if (!mhi_contexts_ready || ring >= MHI_EVENT_RINGS || mhi_event_ring[ring] == 0) {
		return 0;
	}
	ctx = mhi_event_ctx + ring * MHI_CTX_SIZE;
	base = mhi_event_ring[ring];
	len = mhi_event_ring_len[ring];
	flush_dcache(mhi_event_ctx, MHI_EVENT_RINGS * MHI_CTX_SIZE, FALSE);
	dev_rp = ctxt_q(ctx, 7);                        /* rp is the device's producer pointer */
	if (dev_rp < mhi_event_ring_pa[ring] || dev_rp >= mhi_event_ring_pa[ring] + len ||
	    ((dev_rp - mhi_event_ring_pa[ring]) & (MHI_RING_ELEMENT_SIZE - 1)) != 0) {
		lynx_tlog("lynx_wifi: er%u: bad device rp 0x%llx (%s)\n", ring, dev_rp, when);
		return 0;
	}
	flush_dcache(base, len, FALSE);
	for (;;) {
		uint64_t want = mhi_event_ring_pa[ring] + mhi_event_rp[ring];
		volatile uint32_t *e;
		uint32_t d0, d1, type;

		if (want == dev_rp || count > len / MHI_RING_ELEMENT_SIZE + 1) {
			break;
		}
		e = (volatile uint32_t *)(base + mhi_event_rp[ring]);
		rp = *(volatile uint64_t *)e;
		d0 = e[2];
		d1 = e[3];
		type = (d1 >> 16) & 0xff;
		if (type == MHI_PKT_TYPE_EE_EVENT) {
			uint32_t ee = (d0 >> 24) & 0xff;

			seen |= 1u << ee;
			lynx_tlog("lynx_wifi: er%u: execution environment %u (%s)\n", ring, ee, when);
		} else {
			lynx_tlog("lynx_wifi: er%u: event type 0x%x, dword0 0x%x, ptr 0x%llx (%s)\n", ring, type, d0,
			    (unsigned long long)rp, when);
		}
		mhi_event_rp[ring] = (mhi_event_rp[ring] + MHI_RING_ELEMENT_SIZE) % len;
		mhi_event_wp[ring] = (mhi_event_wp[ring] + MHI_RING_ELEMENT_SIZE) % len;
		count++;
	}
	if (count != 0) {
		ctxt_set_q(ctx, 9, mhi_event_ring_pa[ring] + mhi_event_wp[ring]);
		clean_dcache(ctx, MHI_CTX_SIZE, FALSE);
		event_ring_db(ring);
	}
	return seen;
}

static void
lynx_wifi_step4(void)
{
	vm_offset_t bar = BAR0;
	uint32_t cfg, nch, ner;
	vm_offset_t chan = 0, ev = 0, cmd = 0, cmdring = 0;
	uint64_t chan_pa, ev_pa, cmd_pa, cmdring_pa;

	if (!announce(4, "the MHI contexts, event rings and the move into M0")) {
		return;
	}
	if (!link_up) {
		lynx_tlog("lynx_wifi: 4: no link: nothing is done\n");
		return;
	}
	if (!sbl_running) {
		lynx_tlog("lynx_wifi: 4: the SBL did not run: the contexts are not offered\n");
		return;
	}
	cfg = rd(bar + MHICFG);
	nch = cfg & 0xff;
	ner = (cfg >> 16) & 0xff;
	lynx_tlog("lynx_wifi: 4: MHICFG 0x%x: %u channels, %u event rings\n", cfg, nch, ner);
	if (nch == 0 || ner == 0) {
		lynx_tlog("lynx_wifi: 4: the chip has no channels or event rings yet: not READY\n");
		return;
	}
	if (kmem_alloc_contig(kernel_map, &chan, MHI_MAX_CHANNELS * MHI_CTX_SIZE, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS ||
	    kmem_alloc_contig(kernel_map, &ev, MHI_EVENT_RINGS * MHI_CTX_SIZE, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS ||
	    kmem_alloc_contig(kernel_map, &cmd, MHI_CTX_SIZE, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS ||
	    kmem_alloc_contig(kernel_map, &cmdring, MHI_CMD_LEN, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS ||
	    kmem_alloc_contig(kernel_map, &mhi_event_ring[0], MHI_ER0_LEN, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS ||
	    kmem_alloc_contig(kernel_map, &mhi_event_ring[1], MHI_ER1_LEN, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		lynx_tlog("lynx_wifi: 4: no memory for the MHI context arrays and rings\n");
		return;
	}

	/* upstream order: RESET clears and the SBL puts the chip into READY; only then are the context addresses written */
	if (!wait_for(bar + MHICTRL, MHICTRL_RESET, 0, 2000)) {
		lynx_tlog("lynx_wifi: 4: MHI reset did not clear (MHICTRL 0x%x)\n", rd(bar + MHICTRL));
		return;
	}
	if (!wait_for(bar + MHISTATUS, MHISTATUS_READY, MHISTATUS_READY, 2000)) {
		lynx_tlog("lynx_wifi: 4: the chip did not enter MHI Ready (MHISTATUS 0x%x)\n", rd(bar + MHISTATUS));
		return;
	}
	lynx_tlog("lynx_wifi: 4: MHI READY before the contexts (MHISTATUS 0x%x, MHICTRL 0x%x)\n", rd(bar + MHISTATUS),
	    rd(bar + MHICTRL));

	mhi_event_ring_pa[0] = kvtophys(mhi_event_ring[0]);
	mhi_event_ring_pa[1] = kvtophys(mhi_event_ring[1]);
	cmdring_pa = kvtophys(cmdring);
	ev_pa = kvtophys(ev);
	for (unsigned int i = 0; i < MHI_EVENT_RINGS; i++) {
		vm_offset_t e = ev + i * MHI_CTX_SIZE;

		*(volatile uint32_t *)(e + 0) = i == 1 ? 1u << 16 : 0;  /* ring 1: one ms irq moderation */
		*(volatile uint32_t *)(e + 4) = 1;              /* ertype = MHI_ER_TYPE_VALID */
		*(volatile uint32_t *)(e + 8) = i + 1;           /* ath11k's event irq indices 1 and 2 */
		ctxt_set_q(e, 3, mhi_event_ring_pa[i]);
		ctxt_set_q(e, 5, mhi_event_ring_len[i]);
		ctxt_set_q(e, 7, mhi_event_ring_pa[i]);
		ctxt_set_q(e, 9, mhi_event_ring_pa[i]);
	}
	/* channels 20 and 21 are ath11k's two IPCR channels: disabled, burst doorbells off, event ring 1 */
	for (unsigned int i = 0; i < 2; i++) {
		vm_offset_t c = chan + (20 + i) * MHI_CTX_SIZE;

		*(volatile uint32_t *)(c + 0) = 2u << 8;        /* CHCFG: disabled, MHI_DB_BRST_DISABLE, pollcfg 0 */
		*(volatile uint32_t *)(c + 4) = i == 0 ? 1u : 2u; /* outbound to the device / inbound from it */
		*(volatile uint32_t *)(c + 8) = 1;
	}
	clean_dcache(chan, MHI_MAX_CHANNELS * MHI_CTX_SIZE, FALSE);
	cmd_pa = kvtophys(cmd);
	ctxt_set_q(cmd, 3, cmdring_pa);
	ctxt_set_q(cmd, 5, MHI_CMD_LEN);
	ctxt_set_q(cmd, 7, cmdring_pa);
	ctxt_set_q(cmd, 9, cmdring_pa);
	clean_dcache(ev, MHI_EVENT_RINGS * MHI_CTX_SIZE, FALSE);
	clean_dcache(cmd, MHI_CTX_SIZE, FALSE);
	clean_dcache(mhi_event_ring[0], MHI_ER0_LEN, FALSE);
	clean_dcache(mhi_event_ring[1], MHI_ER1_LEN, FALSE);
	clean_dcache(cmdring, MHI_CMD_LEN, FALSE);
	chan_pa = kvtophys(chan);

	wr(bar + CCABAP_LOWER, (uint32_t)chan_pa);
	wr(bar + CCABAP_HIGHER, (uint32_t)(chan_pa >> 32));
	wr(bar + ECABAP_LOWER, (uint32_t)ev_pa);
	wr(bar + ECABAP_HIGHER, (uint32_t)(ev_pa >> 32));
	wr(bar + CRCBAP_LOWER, (uint32_t)cmd_pa);
	wr(bar + CRCBAP_HIGHER, (uint32_t)(cmd_pa >> 32));
	wr(bar + MHICFG, (cfg & ~0xffff0000u) | (MHI_EVENT_RINGS << 16));       /* two software event rings, no hardware rings */
	wr(bar + MHICTRLBASE_LOWER, 0);
	wr(bar + MHICTRLBASE_HIGHER, 0);
	wr(bar + MHICTRLLIMIT_LOWER, 0xffffffffu);
	wr(bar + MHICTRLLIMIT_HIGHER, 0xf);
	wr(bar + MHIDATABASE_LOWER, 0);
	wr(bar + MHIDATABASE_HIGHER, 0);
	wr(bar + MHIDATALIMIT_LOWER, 0xffffffffu);
	wr(bar + MHIDATALIMIT_HIGHER, 0xf);

	mhi_chan_ctx = chan;
	mhi_event_ctx = ev;
	mhi_cmd_ctx = cmd;
	mhi_cmd_ring = cmdring;
	mhi_cmd_ring_pa = cmdring_pa;
	mhi_contexts_ready = true;

	/* all elements of both software event rings are free space for the device (upstream's READY transition) */
	for (unsigned int i = 0; i < MHI_EVENT_RINGS; i++) {
		mhi_event_rp[i] = 0;
		mhi_event_wp[i] = mhi_event_ring_len[i] - MHI_RING_ELEMENT_SIZE;
		ctxt_set_q(ev + i * MHI_CTX_SIZE, 9, mhi_event_ring_pa[i] + mhi_event_wp[i]);
	}
	clean_dcache(ev, MHI_EVENT_RINGS * MHI_CTX_SIZE, FALSE);
	event_ring_db(0);
	event_ring_db(1);

	/* M0: the SBL now reports itself through the control event ring and accepts the BHIe firmware download */
	rmw(bar + MHICTRL, MHICTRL_MHISTATE_MASK, MHI_STATE_M0 << 8);
	if (!wait_for(bar + MHISTATUS, MHISTATUS_MHISTATE_MASK, MHI_STATE_M0 << 8, 1000)) {
		lynx_tlog("lynx_wifi: 4: M0 not reflected yet: MHISTATUS 0x%x MHICTRL 0x%x\n", rd(bar + MHISTATUS),
		    rd(bar + MHICTRL));
	} else {
		lynx_tlog("lynx_wifi: 4: THE CHIP IS IN M0 (MHISTATUS 0x%x, MHICTRL 0x%x)\n", rd(bar + MHISTATUS),
		    rd(bar + MHICTRL));
	}
	(void)scan_events(0, "after M0");
}

/* ---- step 5: the firmware proper over BHIe, then mission mode ---- */

/* read the full firmware from the system image, as the AoC driver does (fw/ of the RAM image only has the SBL slice) */
static uint8_t *
wifi_disk_file(uint64_t *size)
{
	char path[128] = WIFI_FW_DISK_PATH;
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint8_t *data;
	int left = 0, error;

	PE_parse_boot_argn("wifi_fw", path, sizeof(path));
	if (rootvnode == NULLVP || vnode_lookup(path, 0, &vnode, context) != 0) {
		lynx_tlog("lynx_wifi: 5: no %s on the disk\n", path);
		return NULL;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_data_size);
	if (vnode_getattr(vnode, &attributes, context) != 0 || attributes.va_data_size <= SBL_SIZE ||
	    attributes.va_data_size > (16u << 20)) {
		vnode_put(vnode);
		lynx_tlog("lynx_wifi: 5: %s: not a size an amss image has (%llu)\n", path,
		    (uint64_t)attributes.va_data_size);
		return NULL;
	}
	data = kalloc_data(attributes.va_data_size, Z_WAITOK);
	if (data == NULL) {
		vnode_put(vnode);
		return NULL;
	}
	error = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attributes.va_data_size, 0, UIO_SYSSPACE, 0,
	    vfs_context_ucred(context), &left, vfs_context_proc(context));
	vnode_put(vnode);
	if (error != 0 || left != 0) {
		lynx_tlog("lynx_wifi: 5: %s: read error %d, %d bytes left\n", path, error, left);
		kfree_data(data, attributes.va_data_size);
		return NULL;
	}
	*size = attributes.va_data_size;
	lynx_tlog("lynx_wifi: 5: the full firmware from the disk: %s (%llu bytes)\n", path, *size);
	return data;
}

struct bhi_vec_entry { uint64_t dma_addr, size; };
#define BHIE_SEGMENT            0x80000u
#define BHIE_MAX_SEGMENTS       20u

static bool
bhie_download(const uint8_t *fw, uint64_t size)
{
	vm_offset_t bar = BAR0, bhie = rd(bar + BHIEOFF);
	vm_offset_t segs[BHIE_MAX_SEGMENTS];
	vm_offset_t table = 0;
	uint64_t table_pa = 0;
	uint32_t pieces, status = 0;
	uint64_t until, left = size;
	const uint8_t *from = fw;

	if (bhie == 0 || bhie >= 0x100000 || (bhie & 3)) {
		lynx_tlog("lynx_wifi: 5: no usable BHIe (BHIEOFF 0x%x)\n", bhie);
		return false;
	}
	memset(segs, 0, sizeof(segs));
	pieces = (uint32_t)((size + BHIE_SEGMENT - 1) / BHIE_SEGMENT);
	if (pieces == 0 || pieces + 1 > BHIE_MAX_SEGMENTS) {
		lynx_tlog("lynx_wifi: 5: %llu bytes need too many BHIe segments\n", size);
		return false;
	}
	for (uint32_t i = 0; i < pieces; i++) {
		if (kmem_alloc_contig(kernel_map, &segs[i], BHIE_SEGMENT, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			lynx_tlog("lynx_wifi: 5: no 512 KiB for BHIe segment %u\n", i);
			return false;
		}
	}
	/* the vector table is the last entry's memory, as mhi_alloc_bhie_table() makes it */
	{
		uint32_t table_bytes = pieces * sizeof(struct bhi_vec_entry);

		if (kmem_alloc_contig(kernel_map, &table, table_bytes, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			lynx_tlog("lynx_wifi: 5: no memory for the BHIe vector table\n");
			return false;
		}
		table_pa = kvtophys(table);
		for (uint32_t i = 0; i < pieces; i++) {
			uint32_t n = left > BHIE_SEGMENT ? BHIE_SEGMENT : (uint32_t)left;
			struct bhi_vec_entry *e = (struct bhi_vec_entry *)table + i;

			memcpy((void *)segs[i], from, n);
			clean_dcache(segs[i], BHIE_SEGMENT, FALSE);
			e->dma_addr = kvtophys(segs[i]);
			e->size = n;
			from += n;
			left -= n;
		}
		clean_dcache(table, table_bytes, FALSE);
		lynx_tlog("lynx_wifi: 5: BHIe: %u segments, the vector table at 0x%llx (%u bytes)\n", pieces, table_pa,
		    table_bytes);
		wr(bar + bhie + BHIE_TXVECADDR_HIGH, (uint32_t)(table_pa >> 32));
		wr(bar + bhie + BHIE_TXVECADDR_LOW, (uint32_t)table_pa);
		wr(bar + bhie + BHIE_TXVECSIZE, table_bytes);
		wr(bar + bhie + BHIE_TXVECDB, 0x12345u);          /* a nonzero sequence number */
	}
	until = now_ms() + 20000;
	for (;;) {
		uint32_t v = rd(bar + bhie + BHIE_TXVECSTATUS);

		status = (v >> 30) & 3u;
		if (status != 0 || now_ms() >= until) {
			lynx_tlog("lynx_wifi: 5: BHIE_TXVECSTATUS 0x%x (status %u)\n", v, status);
			break;
		}
		delay(1000);
	}
	if (status == BHIE_STATUS_SUCCESS) {
		lynx_tlog("lynx_wifi: 5: THE FIRMWARE PROPER WAS TAKEN over BHIe\n");
		return true;
	}
	lynx_tlog("lynx_wifi: 5: BHIe DOWNLOAD DID NOT COMPLETE%s\n", status == BHIE_STATUS_ERROR ? " (the chip reports an error)" : "");
	return false;
}

static void
lynx_wifi_step5(void)
{
	vm_offset_t bar = BAR0;
	uint64_t size = 0;
	const uint8_t *fw;
	uint8_t *disk = NULL;
	uint32_t seen = 0;
	uint64_t until;

	if (!announce(5, "the firmware proper over BHIe, then mission mode")) {
		return;
	}
	if (!mhi_contexts_ready) {
		lynx_tlog("lynx_wifi: 5: no MHI contexts: nothing is done\n");
		return;
	}
	until = now_ms() + 5000;
	while (!(seen & (1u << MHI_EE_SBL)) && now_ms() < until) {
		seen |= scan_events(0, "waiting for the SBL");
		if (!(seen & (1u << MHI_EE_SBL))) {
			delay(20000);
		}
	}
	if (!(seen & (1u << MHI_EE_SBL))) {
		lynx_tlog("lynx_wifi: 5: no SBL event in the control ring (BHI_EXECENV 0x%x): the download is not attempted\n",
		    rd(bar + rd(bar + BHIOFF) + BHI_EXECENV));
		return;
	}

	fw = hakios_image_file("fw", FW_NAME, &size, NULL);
	if (fw == NULL || size <= SBL_SIZE) {
		size = 0;
		fw = NULL;
	}
	if (fw == NULL && (disk = wifi_disk_file(&size)) != NULL) {
		fw = disk;
	}
	if (fw == NULL) {
		lynx_tlog("lynx_wifi: 5: no full amss20.bin: only the first 512 KiB is in fw/ of the RAM image\n");
		return;
	}
	/* upstream's fbc rule: when a second ELF begins after the SBL, it alone is sent; otherwise the whole image is */
	if (size > SBL_SIZE + 4 && memcmp(fw + SBL_SIZE, "\177" "ELF", 4) == 0) {
		fw += SBL_SIZE;
		size -= SBL_SIZE;
	}
	lynx_tlog("lynx_wifi: 5: sending %llu bytes of firmware over BHIe\n", size);
	if (!bhie_download(fw, size)) {
		if (disk != NULL) {
			kfree_data(disk, disk == fw ? size : size + SBL_SIZE);
		}
		return;
	}
	if (disk != NULL) {
		kfree_data(disk, disk == fw ? size : size + SBL_SIZE);
	}

	seen = 0;
	until = now_ms() + 20000;
	while (!(seen & ((1u << MHI_EE_AMSS) | (1u << MHI_EE_WFW))) && now_ms() < until) {
		seen |= scan_events(0, "waiting for mission mode");
		delay(20000);
	}
	if (seen & (1u << MHI_EE_AMSS)) {
		lynx_tlog("lynx_wifi: 5: MISSION MODE (AMSS): the full Wi-Fi firmware is running\n");
	} else if (seen & (1u << MHI_EE_WFW)) {
		lynx_tlog("lynx_wifi: 5: MISSION MODE (WFW): the full Wi-Fi firmware is running\n");
	} else {
		lynx_tlog("lynx_wifi: 5: no mission-mode event within 20 seconds (MHISTATUS 0x%x MHICTRL 0x%x)\n",
		    rd(bar + MHISTATUS), rd(bar + MHICTRL));
	}
}

/* ---- off again, in the reverse order, only what was turned on ---- */
static void
lynx_wifi_teardown(void)
{
	uint32_t v;

	if (!link_up) {
		return;
	}
	lynx_tlog("lynx_wifi: the chip and the link are switched back off\n");
	rmw(CFG + 0x04, 0x6u, 0);                       /* memory space, bus master off */
	wr(dbi + ATU0 + 0x200 + 0x04, 0);               /* outbound viewport off */
	rmw(gph2 + 4, 1u << 0, 0);                      /* PERST low */
	wr(elbi + PCIE_APP_LTSSM_ENABLE, 0);
	v = rd(elbi + PCIE_SOFT_RESET);
	v &= ~SOFT_PWR_RESET;
	wr(elbi + PCIE_SOFT_RESET, v);
	delay(20);
	v |= SOFT_PWR_RESET;
	wr(elbi + PCIE_SOFT_RESET, v);
	phy_all_pwrdn();
	rmw(gph2 + 4, 1u << 4, 0);                      /* WLAN_EN low */
	delay(5000);
	rmw(gph2 + 4, 1u << 5, 0);                      /* buck low */
	/* the state step 1 found, put back */
	wr(gph2 + 8, saved_pud);
	wr(gph2, saved_con);
	rmw(gph2 + 4, 0x33u, saved_dat & 0x33u);
	if (saved_bypassed) {
		smc_priv_reg(PMU + 0x3ec4, 0x1, 0x0);   /* the PHY isolation back on, as ABL had it */
	}
	wr(cmu + 0x800, saved_opt);
	link_up = false;
}

static void
lynx_wifi_run(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t keep = 0;

	lynx_tlog("lynx_wifi: probe thread alive\n");

	elbi = ml_io_map(ELBI, MAP_SIZE);
	phy = ml_io_map(PHY, MAP_SIZE);
	dbi = ml_io_map(DBI, 0x301000);
	pcs = ml_io_map(PCS, MAP_SIZE);
	cmu = ml_io_map(CMU, MAP_SIZE);
	cmutop = ml_io_map(CMUTOP, MAP_SIZE);
	pmu = ml_io_map(PMU, MAP_SIZE);
	gph2 = ml_io_map(GPH2, MAP_SIZE);
	s2mpu = ml_io_map(S2MPU, MAP_SIZE);
	sysmmu = ml_io_map(SYSMMU, MAP_SIZE);
	if (!elbi || !phy || !dbi || !pcs || !cmu || !cmutop || !pmu || !gph2 || !s2mpu || !sysmmu) {
		lynx_tlog("lynx_wifi: a block could not be mapped: nothing is done\n");
		return;
	}
	lynx_wifi_step1();
	lynx_wifi_step2();
	lynx_wifi_step3();
	lynx_wifi_step4();
	lynx_wifi_step5();
	PE_parse_boot_argn("wifi_keep", &keep, sizeof(keep));
	if (!keep) {
		lynx_wifi_teardown();
	}
}

static void
lynx_wifi_call(thread_call_param_t which, __unused thread_call_param_t p1)
{
	(void)which;
	(void)p1;
	thread_t thread;

	kern_return_t kr = kernel_thread_start(lynx_wifi_run, NULL, &thread);

	lynx_tlog("lynx_wifi: probe thread start %d\n", kr);
	if (kr == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

void
lynx_wifi_init(void)
{
	static thread_call_t start;
	uint32_t delay_s = 10;
	uint64_t deadline;

	if (!PE_parse_boot_argn("wifi", &steps, sizeof(steps)) || steps == 0) {
		return;
	}
	if (steps > 5) {
		steps = 5;
	}
	PE_parse_boot_argn("wifi_delay", &delay_s, sizeof(delay_s));
	if (delay_s > 120) {
		delay_s = 120;
	}
	start = thread_call_allocate(lynx_wifi_call, NULL);
	clock_interval_to_deadline(delay_s, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(start, deadline);
	lynx_tlog("lynx_wifi: probe scheduled, %u steps after %u s\n", steps, delay_s);
}

