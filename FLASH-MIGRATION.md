# Flash migration plan (darwin partition boot)

Goal: boot iOS 27.3 with the system image on flash instead of in RAM, freeing
~4.7GB of the 5.9GB memory window — the systemic fix for the memory pressure
that kills widgets (runningboardd namespace 20 code 0x3e9 kills), causes
resprings, and dies at the 600-700s mark of long runs.

User decision 2026-12-21: "次の検証から専用パーティションで焼いていくようにしてくれ"
— dedicated partition only, stock ROM on slot A / userdata content unharmed.

## Layout facts (phone, read-only, 2026-12-21)
- LUNs sda..sdd; userdata is dm-51, ~110GiB (115251284 KiB blocks)
- A/B slots for boot/vendor/dtbo; userdata and super are single
- Never touched per omarchy AGENTS.md + user constraint: bootloader/modem/
  persist/efs/vbmeta/dtbo/boot*/super contents

## Plan
1. GPT analysis (read-only): dump both copies of the GPT, record exact
   layout. Identify tail of userdata as the carve site.
2. Exynos UFS read driver in xnu (the big piece):
   - arch copied from drivers/board/ufshc.c (Qualcomm): do NOT reinitialize
     the controller — the bootloader leaves it running; take over the
     transfer-request list only, restore on the way out.
   - UTRL/UTRD/PRDT and the doorbell/clear registers are JEDEC-standard
     (UTRLBA 0x50, UTRLBAU 0x54, UTRLDBR 0x58, UTRLCLR 0x5C, UTRLRSR 0x60),
     so most of ufshc.c's machinery ports.
   - exynos vendor registers (HCI_* at 0x00-0x80 of the vendor window) are
     init-time only — skip; the bootloader's values persist.
   - References: Linux v6.6 drivers/ufs/host/ufs-exynos.c + core/ufshcd.c
     (copies in /tmp/ufsref, mirrored nowhere — refetch as needed).
   - OPEN RISK: DMA addressing — whether the controller's memory path is
     physical or sysmmu-translated on gs201, and whether kernel-window DRAM
     is reachable. smu-id property exists (=0); no iommus phandle in the
     live dt. Empirical first test: write a known pattern in memory, READ(10)
     a few known blocks of a readonly partition, compare.
   - First commands whitelisted read-only, as ufshc_permitted does.
3. Test reads against a readonly partition (boot_a), compare with known
   content. Then reads against the future darwin area.
4. Carve: shrink userdata tail by ~10GiB, add GPT entry "darwin" (both GPT
   copies, CRCs). Requires: full GPT backup off-device first; user present;
   f2fs inside userdata must not reach the tail — verify usage first
   (`df` inside android). Backup of the first/last 34 sectors minimum.
5. Write the system image into darwin from Android with darwin-write.py
   (identity-checked dd; no kernel driver involvement).
6. Boot args: apfs_volume=ufs_darwin ufs=<mode> bootcpu=7 — details per
   upstream boot-args.md. Kernel mounts root from flash; RAM disk carries
   only the small hakios image. Boot time drops to seconds (no 4.7GB
   transfer) and memory pressure disappears.

## Safety
- darwin-write.py's checks: GPT CRCs valid, entry named darwin with the
  board-file GUIDs/LBAs, no other entry overlapping, sysfs agreement, sha256
  readback. Anything else: no write.
- Kernel/loader write paths stay off until the driver is proven (ufs_write=0).
