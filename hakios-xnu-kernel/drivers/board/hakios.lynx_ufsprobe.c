/*
 * ufsprobe: a first look at the gs201 exynos-ufs controller (0x14700000), boot-arg ufs_probe=1.
 *
 * Read only. Tells whether the controller the bootloader used is still alive when this kernel
 * runs -- registers sane, link up, a transfer list in place or not -- which decides how the
 * flash-boot driver (hakios.lynx_ufs.c) takes it over. Nothing is written; the standard
 * register offsets are the JEDEC UFSHCI ones (Linux drivers/ufs, ufs-exynos.c for the vendor
 * window at 0x0..0x80 of the same page).
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <kern/debug.h>
#include <kern/machine.h>
#include <pexpert/pexpert.h>

#include "kernel.h"

#define UFS_PHYS        0x14700000ULL
#define UFS_MAP_SIZE    0x10000

/* standard UFSHCI offsets */
#define REG_CAP         0x00
#define REG_VER         0x08
#define REG_HCPID       0x10
#define REG_HCMID       0x14
#define REG_IS          0x20
#define REG_IE          0x24
#define REG_HCS         0x34
#define REG_HCE         0x34     /* same dword: HCE bit 0, plus status */
#define REG_UTRLBA      0x50
#define REG_UTRLBAU     0x54
#define REG_UTRLDBR     0x58
#define REG_UTRLCLR     0x5c
#define REG_UTRLRSR     0x60
#define REG_UTRLCNR     0x64
/* DME link state reads need UIC commands -- not in a read-only probe; the HCS bits say enough first */

extern void lynx_tlog(const char *format, ...) __printflike(1, 2);

void
lynx_ufs_probe(void)
{
	uint32_t probe = 0;
	if (!PE_parse_boot_argn("ufs_probe", &probe, sizeof(probe)) || probe == 0) {
		return;
	}
	vm_offset_t base = ml_io_map(UFS_PHYS, UFS_MAP_SIZE);
	if (base == 0) {
		lynx_tlog("ufsprobe: could not map 0x%llx\n", (unsigned long long)UFS_PHYS);
		return;
	}
	volatile uint32_t *r = (volatile uint32_t *)base;
	uint32_t cap = r[REG_CAP / 4], ver = r[REG_VER / 4], hcs = r[REG_HCS / 4], is = r[REG_IS / 4];
	uint32_t ba = r[REG_UTRLBA / 4], bau = r[REG_UTRLBAU / 4], dbr = r[REG_UTRLDBR / 4];
	uint32_t rsr = r[REG_UTRLRSR / 4], cnr = r[REG_UTRLCNR / 4], pid = r[REG_HCPID / 4], mid = r[REG_HCMID / 4];

	lynx_tlog("ufsprobe: ver %02x.%02x cap %08x pid %08x mid %08x\n",
	    ver & 0xff, (ver >> 8) & 0xff, cap, pid, mid);
	lynx_tlog("ufsprobe: HCS %08x (DP %u UTRLRDY %u UTMRLRDY %u HCE %u) IS %08x\n",
	    hcs, hcs & 1 ? 1u : 0u, hcs & 2 ? 1u : 0u, hcs & 4 ? 1u : 0u, (hcs >> 3) & 1 ? 0u : 1u, is);
	lynx_tlog("ufsprobe: list at %08x%08x doorbell %08x runstop %u cnr %08x\n",
	    bau, ba, dbr, rsr & 1, cnr);
}
