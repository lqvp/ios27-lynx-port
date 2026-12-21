# REPRODUCE — Pixel 7a (lynx) iOS 27.3 RAM-only port

This document is written so that a fresh LLM session or a human can reproduce
everything in this repository from scratch. Read it top to bottom once before
running anything.

## 0. What this is

A RAM-only experimental boot of a Darwin/XNU 27.x kernel with iOS 27.3
userspace on a Google Pixel 7a (`lynx`, Tensor G2 / gs201). Nothing is ever
flashed: `fastboot boot` loads a custom boot image into RAM, the root
filesystem is transferred over USB into RAM, and a reboot returns the phone
to stock Android untouched.

Working at the time of the snapshot: GPU/Metal compositor, panel display,
touch, Wi-Fi (scan, WPA2, DHCP/DNS/TCP/HTTPS), Bluetooth scan, IMU sensors
(via AoC/USF), backlight, battery reporting. Camera: receive chain is
bit-exact with stock but the sensor produces no MIPI output — see
CAMERA-INVESTIGATION.md for the full forensic record and the omamobile
reference.

## 1. What you need

Hardware:
- A Google Pixel 7a, bootloader unlocked, with an **already-rooted stock
  Android** (Magisk/KernelSU) on it. The rooted Android is only needed for
  stock-side analysis hooks (frida/kprobe captures); the port itself never
  touches the Android install.
- A Linux x86_64 machine (the "build VM") with USB access to the phone,
  directly or through a relay machine.

Software on the build machine:
- LLVM/Clang 20 (for the kernel: `XNU_CLANG_DIR=/usr/lib/llvm-20/bin`)
- Python 3, lz4, standard binutils
- `adb` and `fastboot` (Android platform tools)
- The original Pixel 7a factory firmware images (boot/init_boot/dtbo/etc.)
  for the exact build on the phone — from
  https://developers.google.com/android/images — these are inputs, not
  redistributable, so they are NOT in this repo.
- The iOS 27.3 root/system images (`root26-fwcur.apfs`,
  `system27-metal*.apfs`) — also inputs, not redistributable.

Repos in this snapshot:
- `hakios-xnu-kernel/` — the kernel source (squashed). Full driver set in
  `drivers/board/` (116 files: gpu/mali, wifi, bt, camera, sensors, touch…)
- `hakios-devices-lynx/` — `lynxld/` bootloader, `tools/mkimg-lynx.py` image
  packer, `tools/lynxrun.c` USB transfer tool, `tools/check-gspe.py`
- `hakios-gs201/` — GSPE packaging (`gsloader/mkpe-manifest.py`)
- `re/` — reverse-engineering notes and captures (frida scripts, kprobe
  capture tooling, omamobile reference notes)

## 2. Build pipeline (build machine)

```sh
# 1. Kernel — produces ../xnu-12377-hakios/BUILD/obj/mach.development.bcm2837
#    (the assembled tree is a sibling directory made by kernel/assemble.sh)
cd hakios-xnu-kernel
XNU_CLANG_DIR=/usr/lib/llvm-20/bin make kernel
# NOTE: kernel/assemble.sh auto-fetches Apple's xnu source (public:
# github.com/apple-oss-distributions/xnu tag xnu-12377.121.6) and applies
# the in-tree patches — no other kernel inputs are needed. Network required
# on first build.

# 2. GSPE package — wraps the kernel for the loader
python3 ../hakios-gs201/gsloader/mkpe-manifest.py \
    < ../xnu-12377-hakios/BUILD/obj/mach.development.bcm2837 > kernel-hwNNN.gspe

# 3. lynxld bootloader
cd ../hakios-devices-lynx/lynxld && ./build.sh   # produces lynxld-15-current.bin

# 4. Boot image packing (in a staging dir with the firmware inputs):
python3 ../hakios-devices-lynx/tools/mkimg-lynx.py \
    boot_b-current.img \          # stock boot_b.img as the container
    /path/to/pixel7a-firmware/Image \  # stock kernel Image (for DTB etc.)
    lynxld-15-current.bin \
    my-output.img \
    --gspe kernel-hwNNN.gspe \
    --rd root26-fwcur.apfs \
    --cmd "hakios_kver=2.3.4-hakios-darwin27.3-gs201-lynx epoch=$(date +%s) \
gpu=1 wifi=1 adsp=1 battmgr=1 sound=0 cam=0 backlight=1 lynx_touch=1 \
lynx_battery=1 lynx_bt=1 lynx_camcap=0 cam_sensor=1 keep_words=lynx,cam" \
    --extend
```

Notes:
- `mkimg-lynx.py` refuses to overwrite an existing output file — remove or
  rename first.
- The boot flags control which subsystems initialize. `cam=0`/`lynx_camcap=0`
  disable camera capture; `cam_sensor=1` keeps the sensor probe diagnostics.
- ALWAYS use `rsync` (not `scp`) to copy the ~69 MB image to the machine
  attached to the phone — `scp` truncated a transfer once and the failure
  mode was silent corruption.

### The root filesystem images (honest limitation)

`root26-fwcur.apfs` (the small md0 ramdisk) and `system27-metal*.apfs` (the
big system image transferred to RAM) contain Apple-proprietary content
extracted from the iOS 27.3 IPSW, so they cannot be committed anywhere.
Rebuilding them needs: the IPSW (Apple's servers / ipsw.me), the
`darwin-renoir` and `darwin26` working trees, and the scripts in
`hakios-xnu-kernel/darwin/userland/` (`root26.sh`, `mesa26e.sh`, `inj26.sh`).
This userspace assembly is the least self-contained part of the project —
the kernel/loader/image tooling in this repo is fully reproducible, the
userspace images are reproducible only with those inputs. For continuing
the camera/kernel work specifically, the existing images on the original
build machine can be reused as-is.

## 2.5 Boot-args reference (hard-won — do not guess these)

The kernel drivers key off these boot-args. Getting them wrong silently
disables subsystems (a wrong value cost a full verification cycle once):

| Subsystem | Working values | Notes |
|---|---|---|
| Wi-Fi | `wifi=7 wifi_keep=1 wifi_delay=27 wifi_aspm=1 wifi_sysmmu=0 wifi_lowmem=2 wifi_fullcopy=1 wifi_rddm=0 wifi_lx=2 wifi_join=1` | `wifi` is a step count clamped at 7 — `wifi=1` powers the chip up and straight back off. **`wifi_join=1` is what actually drives the association — without it the firmware runs but no scan/join is ever issued** (cost a full verification cycle). Do NOT pass `wifi_direct_pa=0xfa800000` with the GPU on — it overlaps the panel framebuffer and the display writes corrupt the firmware memory (the historic ~400-frame stall); the driver defaults are the safe region. |
| GPU (Mali) | `mali_keep=1 mali_hctl=1 starbite=1` | The GPU driver keys off `mali*` args, NOT `gpu=` (that one is the adreno/msm arg and does nothing on lynx). `mali_keep=1` runs the bring-up to step 6 and starts the LynxMaliGPU service. |
| Sensors/AoC | `aoc=3` | Full AoC + USF sensor path |
| Bluetooth | `lynx_bt=1` | H4BC transport + scan |
| Touch/battery/backlight | `lynx_touch=1 lynx_battery=1 backlight=1 battmgr=1` | |
| Camera (diagnostic only) | `lynx_camcap=1 cam_sensor=0` with `cam=0` | capture does not work — see CAMERA-INVESTIGATION.md |
| CPU performance | `cpu_boost=1` | Votes the clusters to 1803/1999/2252 MHz out of the bootloader's ~1 GHz — without it the UI is unusably slow. SET-only fire-and-forget, no MIF vote (response-channel transactions that early can hang boot). |
| Run length | `loader_return_after=600` | seconds of userspace before the kernel hands the phone back to the loader/Android. The lynxld binary bakes a small default (15 s) — far too short for Wi-Fi, which needs minutes for firmware load + join + net tests. |

The loader (lynxld) prepends its own baked-in defaults
(`debug=0x8 cpus=7 rd=md0 gpu=0 launchd_unsecure_cache=1 lynx_touch=1
loader_return_after=15`) before the user cmdline, so duplicate keys happen.
Treat the user-cmdline copy as the one that matters, but if a boot behaves
as if an arg was ignored, check for a collision there first. Total user
cmdline budget: 400 bytes.

The canonical full-feature cmdline (used for the final verification image):

```
hakios_kver=2.3.4-hakios-darwin27.3-gs201-lynx epoch=<unixtime> aoc=3 adsp=0 battmgr=0 sound=0 cam=0 backlight=1 lynx_battery=1 lynx_bt=1 lynx_bt_scan=8 lynx_touch=1 wifi=7 wifi_keep=1 wifi_delay=27 wifi_aspm=1 wifi_sysmmu=0 wifi_lowmem=2 wifi_fullcopy=1 wifi_rddm=0 wifi_lx=2 wifi_join=1 mali_keep=1 mali_hctl=1 starbite=1 loader_return_after=600 keep_words=lynx,wifi,aoc
```

## 3. Running a test boot (machine attached to the phone)

```sh
adb reboot bootloader
./run-hw-test.sh ./my-output.img out-mytest    # ~5-6 minutes total
```

`run-hw-test.sh` (lives next to the images on the relay, sources in
`hakios-devices-lynx/tools/lynxrun.c`) does: `fastboot boot` the image, then
stream the ~4.5 GB system image over the USB gadget into RAM at ~37 MB/s,
then collect `kernel.log` and `fb.raw` after the run. Never kill the transfer
mid-stream — the loader state machine wedges and you get to long-press power.

Afterwards the phone reboots into stock Android by itself (or with
`loader_return_after=0` images you long-press power).

## 4. Verifying each feature — what "working" means and what to grep

All verification is from `out-*/kernel.log` lines. Quick reference:

- **Kernel boot**: `xnu` version banner, root filesystem mount, `init` start
- **Display**: compositor frame counts; `fb.raw` is a raw framebuffer dump
  you can view with any raw-image viewer (1080x2400 RGBA)
- **GPU/Metal**: `mtl27test` PASS lines, compositor GPU-wait averages,
  "frames" counters with zero deadline misses
- **Wi-Fi**: `net_test:` lines (DNS/TCP/HTTPS results),
  `the network is joined`, TX/RX frame counters, absence of tx stalls
- **Bluetooth**: advertising report counts after a passive scan
- **IMU/sensors**: compact sample counts (14k+ in a minutes-long run),
  face-up/face-down accelerometer classification, proximity events
- **Touch**: input event lines when the screen is touched during the run
- **Camera**: see CAMERA-INVESTIGATION.md — the grep patterns and their
  meanings are documented there (fc counter, lane activity, sysreg bits)

## 5. Stock-side analysis (rooted Android hooks)

The stock Android on the phone is a measurement instrument. Techniques used,
all documented with scripts in `re/`:

- **kprobe mmio/i2c capture**: the kernel's built-in tracepoints
  (`i2c_write`/`i2c_read`) plus a custom kprobe on
  `lwis_ioreg_register_io` capture every camera register write. Correct
  kprobe syntax and the capture scripts are in CAMERA-INVESTIGATION.md.
- **Boot-time capture**: a KernelSU `post-fs-data.d` script starts tracing
  before the camera HAL initializes — this is how the first-ever-boot link
  configuration question was answered (it is written once and retained).
- **Live register readback**: `/dev/lwis-*` ioctls from userspace (the
  `lwprobe`/`sensscan` tools) read camera block registers while stock is
  streaming — this is how bit-exactness of our implementation was proven.
- **frida hooks**: `re/lwiscap.js` hooks the camera HAL's io submission.

CRITICAL gotcha learned the hard way: after each phone reboot, `adb` on the
host often needs `adb kill-server; adb start-server` and up to ~2 minutes
before the device reappears.

## 6. Key documents to read before modifying anything

1. `CAMERA-INVESTIGATION.md` — the full camera forensic record, including
   every dead end (so you don't re-test them), the omamobile reference
   analysis, and the final software-limit conclusion.
2. `README.md` — image inventory, run commands, verified feature list,
   the Wi-Fi DMA-pool overlap warning.
3. `SNAPSHOT.md` — repo layout and state summary.
4. `re/CAMERA-RE-SOURCES.md` — index of reverse-engineering source material.

## 7. Hard safety rules (learned from painful wedges)

- NEVER `fastboot flash` anything. RAM-only.
- NEVER kill `lynxrun` during a transfer.
- NEVER touch shared PLLs or clear `CMU_TOP_CONTROLLER_OPTION` bits the
  wrong direction at runtime — instant kernel wedge, power-button recovery.
- NEVER clear the phy isolation bit — same.
- The camera QCH value must be 0x6 (CLOCK_REQ | IGNORE_FORCE_PM_EN) with
  rmw mask 7, and the clock chain needs ~200 ms to settle before sensor
  power-up. These two facts cost days to find; they are in the driver.
- Read camera-block registers only when the block is powered and clocked,
  one register per access on first probe — reading an unpowered gs201
  block aborts the SoC.

## Relay operations gotchas (2026-12-21)

- USB device node permissions on the relay vary per enumeration (group
  `adbusers` vs acl): passwordless sudo exists — use `sudo -n fastboot` /
  run the whole test as root when user-mode tools come up empty.
- `adb devices` can be empty while lsusb shows the phone in MTP+debug:
  restart the adb server; if the phone shows "charging+debug" (4ee7) it
  may actually be powered off charging — check the screen.
- `autofire.sh` on the relay waits for fastboot and fires a test once.

## 2026-12-21 afternoon — wifi key layout, ramoops mirror, memory wall

**Wi-Fi IPv4 root cause found.** Darwin 27's assoc ioctl struct is 656 bytes
(auth_lower/upper widened to 32-bit, key at 0x4c); the tree carried the Darwin
16.5 layout (592 bytes, key at 0x48). Every join misread the WPA2 key by 4
bytes — association succeeds but the 4-way handshake dies after message 2,
which is exactly what the logs showed ("2 messages of the handshake", 71 tx /
4 rx). Fixed by adopting qkuz/hackios-lynx-27.2's patch; that repo is a
differential reference port of the same upstream and most of its kernel patch
applies cleanly (see memory note for what does not).

**ramoops mirror.** osfmk/arm64/loader_return.c now mirrors every kernel log
character into the reserved ramoops console buffer (0xfd3ff000) continuously,
ring after 256KB, header+cache flushed every hv_wdt_pet (10s). A run that
hangs or dies before loader_return still leaves its log in
/sys/fs/pstore/console-ramoops-0 after the next Android boot — verified on
hardware (273KB recovered). Caveat: survives warm resets; a long power-press
cold boot may lose DRAM.

**Memory is the systemic wall.** wired ~4.9GB of the 5.9GB window is the
resident system image itself; available declines 522→294MB over 415s.
Widgets killed by runningboardd (namespace 20 code 0x3e9), resprings, and the
600s-run death are all consistent with exhaustion. Paths: Documentation/
ram-budget.md scenario D pruning (~3.1GB image → 2.8GB free), or flash boot
(root_apfs=ufs_darwin ufs=2 bootcpu=7, needs a 'darwin' GPT partition —
darwin-write.py refuses to create it, writes only after heavy identity
checks).

**backlight=2** drives the panel brightness for real (Exynos DSIM DCS path
adopted from the reference); backlight=1 is read-only observe — that was the
dim screen.

**lynxrun progress**: tools/lynxrun.c prints MB-sent progress now.

## wifi=N meaning on lynx (2026-12-21)
`wifi=N` in hakios.lynx_wifi.c is the number of bring-up steps to run — wifi=7
for the full sequence. The upstream `wifi=1`/`wifi_step` messages in wifi.c
apply to the redwood/WCN6750 AHB shape only; on lynx `hakios_wifi_init` always
returns early ("for a phone whose board.dts lists wifi-wcn6750") and the radio
is driven entirely by the lynx driver. wifi=1 on lynx runs only step 1 — the
radio never comes up.

## 2026-12-21 — reference-port adoption (hackios-lynx-27.2)

The reference port is a complete apply-and-build package, not just patches:
`scripts/apply-to-hakios.sh` onto a clean `oosexgang/hakios-xnu-kernel`
checkout at commit e72c3ed (branch common; needs full history, shallow clones
lack it). Their kernel builds at /tmp/xnu-12377-hakios (XNU_SRC), deps at
xnu-12377-hakios-deps. Gotchas hit: host tool `replacecontents.c` needs a
strlcat shim on glibc<2.38 (inline shim added to the assembled copy); the lx
objects in a copied deps directory are STALE for the new tree (delete
build/ath11k/{out,obj,gen} before rebuilding or kernel link fails on phantom
symbols); their mkimg-lynx.py allows a 900-byte cmdline (ours capped at 400 —
patched copy in use) but has no `--extend` (ours does — needed when the lz4
blob overruns the stock boot kernel area). BT firmware for lynxld:
hpbtfw21.tlv + hpnv21.bin from the phone's factory firmware into FW dir.

Their verified args: configs/lynx-darwin27.args (wifi=5!, metal=1, fb_hz=90,
backlight=2 bl_level=500, no cpus=, no loader_return_after — RETURN_AFTER is
compiled into lynxld at build time instead).

## 2026-12-21 — lynxld cmdline hard limit is 400 bytes (the ERR cmdline failure)

`lynxld.c` line ~333: `if (p->cmd_len == 0 || p->cmd_len > 400 || ...) fail("cmdline")` —
the loader REFUSES TO BOOT with cmdlines over 400 bytes, printing only
`ERR cmdline` to ramoops before dying. This is why fastboot boot produced a
dead-black phone with no USB: the loader ran (its banner is in ramoops) but
never reached usb_up. The reference port's verified args are 458 chars — too
long for OUR lynxld (theirs may differ). Do NOT relax the check in mkimg; trim
the args instead. Diagnostic method: after any dead boot, boot android and read
`/sys/fs/pstore/console-ramoops-0` IMMEDIATELY (before a cold powercycle wipes
DRAM) — the loader log is there. Also: a boot that looks dead may be running —
fastboot boot → phone vanishes from USB for the whole kernel run (minutes);
judge failure only after lynxrun's own timeout or 5+ minutes.

## 2026-12-21 — reference wifi needs real bdwlan.elf + USB2 PHY wake in lynxld

Two reference-port fixes found by ramoops triage: (1) the reference lynxld is
built USB3 by default; USB3 does not enumerate on the relay host — it needs the
USB2 PHY wake fix (clear GUSB2PHYCFG.SUSPHY/ENBLSLPM before every endpoint
command, CMD timeout 100ms — commit da17fc7 in hakios-devices-lynx) plus
USB_GADGET_HS_ONLY (`USB2=1 sh build.sh --usb2`). (2) ath11k's board.bin maps
to `/fw/bdwlan.elf` in the reference driver — the phone's real bdwlan.elf
(60016 bytes, sha256 b53d73d7...) differs from the board.bin we had been using
(same length, different hash) and MUST be pulled from /vendor/firmware into the
small image. Without it the firmware exchange never completes ("HAS NOT GOT
THROUGH", no scan). bdwlan.elf must never be committed — it lives in
out-lynx27/fw-real/ and inside the generated root26 images only.

## UFS native driver (2026-12-21, lynx)

- `drivers/hakios.lynx_ufs.c` — the gs201 exynos-ufs read path: the controller the
  bootloader leaves at 0x14700000 (HCE on, DP=1, its transfer list still registered) is
  taken over the way ufshc.c does on Qualcomm, but the list/descriptors live in the
  kernel's own memory (gs201 UFS is dma-coherent, no sysmmu in its path; cache upkeep is
  explicit around every descriptor touch). `ufs_native=1` enables it; at boot it reads the
  GPT of LUN 0 as proof and says the last partition's name.
- The probe: `drivers/hakios.lynx_ufsprobe.c`, boot-arg `ufs_probe=1` — dumps
  CAP/VER/HCS/UTRLBA — showed the controller intact.
- `tools/usb_net_linux.py` — usb_net=1/usb_blk=1 host bridge for Linux: usbdevfs direct
  (no cdc_acm needed): SLIP NAT (phone 10.0.2.15) + HBLK block backing
  (HAKIOS_BLK_IMAGE, e.g. /dev/sdb1 raw). Ported from tools/usb_net_win.py.

## UFS native driver — status as of the nexus experiment (2026-12-21 evening)

Reached: takeover completes, the list switches in at low memory (the ABL carve at
0xf8c10000, reserved-memory `abl@f8800000`), all 31 slot buffers map, and then the proof
TEST UNIT READY never completes: doorbell stays 1 for 10 s, IS stays 0, no error anywhere.
Ruled out: DMA address width (same failure at low memory), descriptor format (decoded the
bootloader's own UTRD at 0xf8c02000 — same layout), cache maintenance, the IS sticky bits
(cleared), and the exynos UTRL_NEXUS_TYPE per-tag SCSI bit (written before every ring,
no change). The controller accepts the list but never executes: everything now points at
the UniPro link layer — the link is up enough for DP=1 but commands never reach the device,
so either hibern8 or a link state the bootloader left that needs a DME-level wake. Next
step: study what ufs-exynos does for link startup (hibern8 exit) and replicate the minimal
subset.
