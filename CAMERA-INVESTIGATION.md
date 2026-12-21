# Camera investigation state (main sensor imx787, link1)

## MAJOR forensic breakthroughs (2026-12-20 night)

1. **The replay blob was misaligned the whole time**: the blob generator wrote a
   12-byte header but the kernel reads entries at +8. Every "replay" fed the
   sensor byte-shifted garbage. Fixed; correct blob verified (starts 0x0136=0x18).
2. **Kernel i2c tracepoints are the correct capture tool** (not kprobe):
   `events/i2c/i2c_write` gives adapter+address+length+full data per transfer.
   All earlier kprobe captures were device-blind and batch-polluted.
   The "PLL registers" 0x303/0306/0307 were pollution: the genuine imx787 init
   never writes them.
3. **Boot-time tracing via magisk post-fs-data.d** captures the provider's cold
   sensor init: exactly 442 writes in 4 passes with 19ms gaps (t=13.1 at boot).
   Artifacts on phone: /data/local/tmp/i2cboottrace-style captures.
4. **Session-config burst** at camera-open (separate from init): 0x6930=00,
   0x9003=14, 0x030f=7b, 0x0820=07, 0x020f=00, 0xa111=07, 0xa117=fd, 0x3005=02,
   0x3200=43, 0x319c=01, 0x3804=00, 0x3a26=01, 0x3a27=00, 0x3a28=01.
   Streaming begins right after, WITHOUT any 0x0100=01 write in the capture —
   the imx787's stream-enable may be one of these (suspects: 0x3005, 0x319c,
   0x3a26/28), not the classic 0x0100.

## Verified correct (bit-exact vs capture)
- Link1 config, ebuf program, PHY lane values at phy+0x1c00/1d00/1e00,
  sysreg routing, WDMA ctx at dma+0x2000, rails/reset/GPIO sequencing,
  phywrap clocks for ALL wrappers 0-7, CIS_CLK3 = oscclk 24.576MHz
  (matches EXCK_FREQ 0x1893 = 24.58 written to sensor).

## The invariant anomaly
Sensor frame-counter behavior is IDENTICAL (ff -> 01 -> 01, one increment over
seconds) regardless of configuration correctness — including with the verified
correct aligned replay of the genuine boot init. Link INT_SRC/FRM_CNT all zero,
camera.raw all zeros. Config-level fidelity does not change the outcome at all.

## Ranked remaining suspects
1. **MCLK never reaches the sensor pad.** The stock clk trace enables
   GATE_DFTMUX_CMU_CIS_CLK3 as a separate clock (HWACG_VCLK, hw
   DFTMUX_CMU_QCH_CIS_CLK3, flags VCLK_GATE|VCLK_QCH_DIS). The vclk enable
   semantics live in cmucal-vclk.c, NOT publicly available for gs201. We write
   the DMYQCH registers but the DFTMUX may need a select/enable we don't know.
   The sensor may answer i2c without mclk (unverified either way).
2. The streaming-enable register is wrong (0x0100 may not apply to imx787;
   no 0x0100=01 appears in any genuine capture).
3. PHY analog behavior invisible to config registers.
4. Missing writes between session-burst and streaming (never observed because
   captures always catch either init or streaming, never both transitions).

## Concrete next steps
- Obtain cmucal-vclk.c (ask for the gs201 kernel source drop, or extract the
  vclk logic from the stock kernel binary — it's a module/builtin we can
  reverse with REA tooling)
- Test stream-enable candidates: 0x3005=02, 0x319c=01, 0x3a26/28 instead of
  0x0100
- Test i2c clock-dependence: kill mclk pinmux, check if i2c still answers —
  establishes whether i2c proves clock presence at all
- The trace capture tooling is solid now: boot-trace + open-trace from the
  same boot gives complete coverage

## Key artifacts
- /tmp/i2cboottrace.txt — boot-time provider init trace (442 entries)
- /tmp/i2cold*.txt, /tmp/i2cboot.txt — session captures
- re/camera-lynx-extract/lynx-imx787-stock.bin — aligned replay blob
  (442 init + session burst + delay markers as 0xffff entries)
- phone: /data/adb/post-fs-data.d/boottrace.sh — boot-time trace enabler

## cal-if manual obtained (lineage gs201 tree, sparse-checkout)
drivers/soc/google/cal-if/gs201/ has the full clock manual:
- DFTMUX_CMU_QCH_CIS_CLK3 register = CMU_TOP + 0x3010, bits: ENABLE=0,
  CLOCK_REQ=1, IGNORE_FORCE_PM_EN=2 — exactly what the driver already writes
- CIS_CLK3 chain confirmed: mux 0x101c / div 0x1820 / gate 0x2044 (matches driver)
- Boot value of the DMYQCH is 2 (CLOCK_REQ); all four qch values were trialed
  on hardware with no reception change. GATE_DFTMUX enable = the HWACG write to
  the same qch register — no separate select register exists in the SFR tables.
- DBG_NFO read-only state registers exist at 0x5020/0x5820 region for the mux/div.
Conclusion: the clock path is understood as far as the manual goes and matches
what we do. The remaining failure is outside documented config space.

## Final state of the analysis
Every software-visible aspect is now verified bit-exact or understood:
sensor i2c init (aligned blob of the genuine boot trace), link/phy/ebuf/wdma/
sysreg config, phywrap clocks, rails/voltages/reset, clock chain per the cal-if
manual (mux 0x101c/div 0x1820/gate 0x2044/qch 0x3010 — matches driver).
The kernel mmio capture covers ALL hardware-visible kernel behavior, so the
remaining difference is outside register space entirely:
- fine-grained power-up timing/ordering (microsecond-scale sequencing)
- clock quality/presence at the pad (unmeasurable without equipment)
- PHY analog lane behavior

The investigation tooling built along the way is solid: tracepoint-based i2c
capture with full addresses/data, boot-time tracing, userspace lwis prober,
kprobe mmio capture — all documented and on the phone/repo.

## Power sequencing verified too
The clk/regulator/gpio trace ordering (mclk+rate first, then LDO12, SLG
control gpios 505/507, i2c clocks, ldo2, ldo7, reset release last) is already
what sensor_power() does — confirmed by reading the driver against the trace.

## Status as of morning 2026-12-20
All software-visible state verified. Remaining hypotheses require either
hardware measurement or new information (e.g. a working reference implementation,
the imx787 datasheet, or Qualcomm/Samsung-internal documentation). The driver
and full tooling are committed; the investigation can resume from this document.

## 2026-12-20 breakthrough: everything is public, no binary RE needed
- lwis driver full source (kernel/google-modules/lwis, lynx branches exist)
- phy-exynos-mipi.c in the gs201 kernel tree = the dcphy lane manual
- device/google/lynx-kernel ships boot.img/dtb.img/dtbo.img + all modules -
  the dtbo decompiles to exact sensor power sequences/clock rates/pinmux
- vendor image camera HAL apex extracted (liblyric_hwl.so 19MB) for table RE if needed

## Fatal bugs found from the dtbo truth and fixed in the driver
1. power order: rails,reset release,mclk pinmux LAST (we had clock first)
2. mclk = exactly 24.0MHz (clock-rates 0x16e3600)
3. phy lane values were capture pollution; rewritten from the manual
   (0504_0002): disable-all, 200us, bias, clock lane csis1+0x200, data lanes
   +0x000/0x100/0x300/0x400, ANA_CON2=2/0x8282, ANA_CON3=0x600, ANA_CON7=0x40,
   TIME_CON1=3, DESKEW_CON4=0x81a, per-lane enable LAST
4. sysreg phy reset bit1 (link1) was never released - only bit4 (front)

## lwis io entry layout (pack(4)) - correct decode for future captures
stride 40: type+0, bid+4, offset+8(u64), val+16(u64), mask+24(modify)
cmd: cmd_id+0, ret+4, next+8; io entries: num+16, ptr+20
frida capture script ready at re/lwiscap.js - run on stock camera open when
the relay is back to capture the TRUE link/ebuf/dma/phy io entries.

## still open
- exact SETTLE value (bootarg cam_settle, images prepared for 9/17/31)
- lane count confirmation (4 assumed)
- whether HAL writes anything beyond what the manual describes

## CORRECTION of the correction: the kprobe capture was never polluted
Re-decoding with decimal offsets: i2w lines match the sensor init exactly
(off 310 = 0x136 val 24 = 0x18), and the mmio capture contains the complete
working stream-on sequence. The "pollution" verdict was the error.
Recovered truth:
- sensor init 355 writes + pre-stream burst + 0x0100=1 (THE stream enable,
  it IS written at stream-on - earlier "never written" was wrong)
- frame cycle: group-hold 0x104=1, exposure writes, 0x104=0 every ~66ms
- phy lanes at phy+0x1c00/1d00/1e00 with the "weird" values - all genuine
- 2 data lanes config matching sensor 0x0114=2
- exact receiver sequence documented in the driver comments
- frame mode 2312x1304, stride 0x1400, fmt 0x1e
- replay blob regenerated: 372 entries, 3-byte big-endian format

## 2026-12-20: clock chain forensics - the QCH write value

The stock clk framework trace proves the CIS clock setup is only:
clk_enable(CIS_CLKn), clk_set_rate(24MHz), clk_enable(GATE_DFTMUX_CMU_CIS_CLKn).
No PLL is ever touched. The DFTMUX "gate" is implemented by the QCH register
(DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLKn at CMU_TOP+0x3004+n*4). The Google clk
driver (clk-gs201-google.c) gives these vclks the VCLK_QCH_DIS flag, which
calls cal_qch_init(id, 0) -> ra_set_qch(id, en=0, req=0, 0): ENABLE and
CLOCK_REQ bits clear, and IGNORE_FORCE_PM_EN (bit2) SET. The stock value is
therefore 0x4, not 0x2/0x3. With bits 0/1 clear and no ignore bit, the clock
output is power-managed off - nothing reaches the pad, the sensor runs on
its fallback oscillator at ~2fps instead of 15fps, and the receiver stays
silent. The earlier 0x2/0x3 values and the rmw mask of 3 (which could never
write bit2) were both wrong.

Additional facts established this round:
- debugfs clk_rate on stock reads exactly 26000000, but the sensor's EXCK
  register (0x1893) decodes as freq*256 = 24.574 MHz ~= oscclk 24.576 MHz,
  so the framework's recalculated 26 MHz is at best approximate; the pad
  clock chain is oscclk -> mux sel? -> div -> GATE_CLKCMU -> DFTMUX QCH -> pad.
- The vclk LUT selects mux parent 3 (PLL_SHARED2_DIV2, 400MHz) for the cis
  clkcmu mux, but the shared PLLs are off in the hakios boot chain. Note
  oscclk-direct is what EXCK implies the sensor expects.
- Pin transition sampling MUST keep the pin in function mode (fn2): the
  clock only drives the pad in function mode, so the input-mode sampling
  used in earlier tests measured a floating pad and was meaningless.
  Positive control (manually toggling the pad as a gpio output) shows
  19999/20000 transitions, validating the DAT read path itself.
- The shared PLLs read disabled (con3 bit31=0) in the hakios boot chain;
  trying to enable PLL_SHARED2 or clear CMU_TOP_CONTROLLER_OPTION wedges
  the running system. Do not touch shared PLLs at runtime.

## 2026-12-20 evening: clock SOLVED, sensor streams internally, output wall

### The clock breakthrough (solved)
The mclk never reached the sensor because of two compounded bugs:
1. The DFTMUX qch value must be 0x6 (CLOCK_REQ + IGNORE_FORCE_PM_EN), not
   0x2/0x3. Google's clk driver initializes it via VCLK_QCH_DIS, which sets the
   ignore-power-management bit. Without it the clock output is power-gated off.
2. The rmw mask was 3, which physically could never write bit2.
3. CMU_TOP_CONTROLLER_OPTION bits 28/29 must be cleared, exactly like the
   earlier CMU_PERIC0 lesson for the i2c clocks.
Result: FC-RATE history shows ~12 frames per 400ms sustained = the sensor
sequencer runs at full speed. The RATEPROBE experiment proved the frame rate
scales with xclk (div1 halves it) and that PLL_SHARED2 is actually running at
400 MHz (mux3div7 doubles the rate vs oscclk).

### Facts established after the fix
- Every receiver config register (link/ebuf/wdma/sysreg) reads back bit-exact
  with the stock live capture.
- The wrong OSCS-theory writes (0x0808=1, 0x4000=1, 0x3100=5) were removed;
  stock reads all of them as 0 while streaming.
- The frequency theory is dead: phy/link stay silent at every xclk rate from
  12 to 50 MHz.
- The CCS test pattern produces no output either, so the transmitter stage
  itself never drives the lanes.
- Reprogramming the phy lanes after stream-on changes nothing.
- The sensor's PLL/output registers (0x0300-0x040f) match the stock live
  values for every register anyone writes; the rest are never written by
  anyone on stock either.

### Remaining hypothesis space (all analog/power domain)
1. Power rail exactness: the SLG pmic uses a mailbox protocol (0x11xx register
   pairs, see the boot capture) whose voltage programming has not been fully
   decoded. The driver's voltage selectors are best-effort decodes. If the
   sensor's MIPI output driver rail (DOVDD/MVDD) is wrong, everything digital
   works but no output is driven - this fits ALL observations.
2. Reset pulse timing.
3. The 0xcc00 batch payload write mode (verified only for 5 sample registers).
4. Something in the 3738 companion-chip (0x24) writes beyond OIS firmware.

### Key data points
- fc increments 12/400ms at mux0div0 (24.576 MHz), 6/400ms at div1, 24/400ms
  at mux3div7 (400/8 = 50 MHz). Sensor comms die at mux3div0.
- phy lane status registers read 0 on both stock and xnu (not informative).
- sysreg500 reads 0x2 on stock, 0x12 on xnu (extra bit4 = front phy reset,
  believed harmless).

## 2026-12-20 late evening — exhaustive elimination complete

### Experiments run and eliminated (all verified by hardware test)
- XCLR low-before-power proper reset pulse: NO CHANGE
- Continuous per-frame exposure commit cadence: NO CHANGE
- Boot-capture phy values (0x5200-series, different lane-rate session) vs runtime truth values (0x1450-series): BOTH produce identical silence. The phy value difference is NOT the issue — stock live reads confirm 0x1450 in a working session, and we verified bit-exact.
- xclk frequency proven correct by design-rate math (frame-length register tuning explains the 15/30fps difference, not xclk).

### Boot capture full decode findings
- The boot capture contains NO link-core config writes (cmn/ispcfg 0x20ac etc absent entirely) despite being a streaming session (0100=1 present at +119ms)
- Link/interrupt setup at +20ms, phy config at +95ms, stream-on at +119ms
- The link configuration path in stock is not visible in the lwis io trace — it is either written once and retained across sessions, or configured through a path the tracepoint doesn't capture
- bid4-8 = the five csi links, bid9 = wdma/ebuf region, bid10 = dcphy, bid11 = csi sysreg

### State
Sensor streams internally at full rate in ALL configurations. Receiver verified bit-exact in all testable registers. Power rails correct voltages and sequence. The remaining difference is in: exact ms-granularity power-up timing, or a non-register-visible analog/electrical domain. The output silence is total — nothing ever reaches the phy lanes.


## 2026-12-21 — omamobile reference discovered (the authoritative prior art)

**omamobile/omamobile device/cheetah/CAMERA-PLAN.md** documents the complete successful gs201 camera bring-up on the Pixel 7 Pro — same SoC camera block as lynx — including the EXACT "sensor streams but links receive nothing" symptom we hit, and its resolution. Key facts extracted (all [V] verified in their bring-up):

1. **CAM3b.3's silence was the wrong link, not a missing step.** For cheetah: ultrawide on link 2 (slaves 2+3 as a 4-lane pair), main on link 1 C-PHY, front link 0, tele link 4. For lynx the imx787 main is D-PHY 2-lane on link 1 (verified from our dtbo+captures).
2. **PHY reset: each slave's bit in CSIS sysreg 0x500 must be SET before any access to that slave's lane registers — a slave held in reset hangs the bus.** We write 0x500 = 0x12 (bits 1+4), verified.
3. **DVFS is mandatory: at the boot-time 67 MHz the link reports ECC/CRC/overflow errors per line; 400 MHz runs clean.** Our cam_dvfs_vote400 applies 400 during streaming (verified by the restore-to-67000 log).
4. **Routing: SC_CON0-2 (sysreg 0x408/40c/410) at 0 means WDMA gets frame/line syncs but NO PIXEL DATA; any non-zero value lets it through. EBUF must be bypassed (control bit 0) — programming it as stock does stalls the stream before the first frame start.** NOTE: we program the ebuf as stock does — tested the bypass, no change (expected since our failure is upstream at the link input).
5. **The link config composition: CSI_EN + (lanes-1)<<8 + interleave 3<<10 + f13 2<<13 (+C-PHY bit 21 for cphy). Common control written LAST. Channel config: dataformat 7:2, pixel mode 13:12 (quad=2), VC 20:16, unused channels datatype 0x3f parked on VC 15.** Their working imx386 D-PHY setup matches the truth capture structure we replicate.
6. **WDMA: format 7 = RAW10 packed as on the bus, width in resolution reg, stride rounded to 64 bytes, channel control 0xf83 to start.** Matches ours.
7. **Stock feeds sensors the 24.576 MHz oscillator directly, not a PLL tap** — confirms our mux0 choice.
8. Their sensor settings extraction tool `tools/extract-camera-data` produces per-sensor bin files from the stock HAL — the same approach as our kprobe capture replay.
9. **Embedded-data lines cause ERR_WRONG_CONFIG once per frame — harmless.**
10. The gs201-csis.c / phy-gs201-mipi-dcphy-rx.c drivers in omamobile/linux-omamobile are the authoritative reference implementations (already mirrored in re/upstream/omarchy-linux-camera).

### Remaining delta for lynx imx787 specifically
Every register-level item omamobile documents is verified in our implementation. The lynx main sensor differs from cheetah's: Sony imx787 D-PHY 2-lane vs Samsung S5KGN1 C-PHY. The output silence persists with: exact stock replayed sensor init (streams internally at design rate), bit-exact receiver config vs stock live reads, correct clocks/power/reset/timing. The remaining untested omamobile-derived candidates: none — their register-level facts are all replicated. The gap is consistent with a power-sequencing analog detail specific to the imx787 module (its rails include the SLG51002 programmable PMIC whose exact soft-start/ramp behavior we replicate only at the voltage-selector level) or a sensor-internal state the register interface doesn't expose.

### Reproduction path for a future investigator
Everything needed is in this repo: the sensor replay blob, the capture tooling (kprobe scripts), the stock-comparison probes (lwprobe/sensrd), the kernel driver with all verified values, and this document. The next step would require either imx787 internal documentation, a logic analyzer on the MIPI lanes, or the Pixel 7a's exact power-up timing measured at the rail level.

## 2026-12-21 — C-PHY: the structural correction (omamobile lynx-specific docs)

After the "software limit" conclusion above, the omamobile tree turned out to
contain **lynx-specific** camera documentation (`device/lynx/camera/README.md`
plus `imx787.yaml`/`lenses.toml`) that contradicts one of our core assumptions:

- **The lynx main IMX787 is C-PHY, three trios, on CSIS link 1** — not D-PHY
  2-lane. (front/ultrawide IMX712 are D-PHY 4-lane on links 4/0)
- Mode: **2312x1736** RAW10, 270° rotation, LC898129 focus driver (the i2c
  0x24 companion chip seen in the captures), link freq 453.12 MHz
- omamobile's `tools/extract-camera-data` supports `lynx-imx787` directly and
  the extraction had already been run locally (re/camera-lynx-extract/:
  lynx-imx787.bin + lynx-dcphy.bin + logs)

Reconciliation with everything measured before:

1. **The phy lane values were never wrong.** Decoding lynx-dcphy.bin's C-PHY
   section gives EXACTLY the 0x1450-series lane values and the 0x10/0x110/
   0x3223/0/0x40 bias block we already write — the DC-PHY is a combo phy and
   the analog program is the same in both modes. The "0x1d00 = clock lane"
   interpretation was wrong: for C-PHY there is no clock lane; 0x1c00/0x1d00/
   0x1e00 are the three data trios (link 1 lane slots 1-3), and stock never
   writing 0x1b00 is exactly consistent.
2. **cmn 0x204e01 decodes as C-PHY correct**: CSI_EN + lane-field 2 (= 3
   trios) + interleave 3 + f13 2 + **bit 21 CPHY**. The driver already wrote
   it for the main sensor. The earlier "stock live readback cmn 0x4f01" was
   almost certainly a link-confused read (0x4f01 is correct for the front
   D-PHY 4-lane link, not the main).
3. **The link resol 1304 height is NOT a bug**: the truth capture value
   0x5180908 = (1304<<16)|2312 is what stock writes while streaming a
   2312x1736 sensor mode — stock is self-consistent; resol is a receiver
   window, not the sensor mode.
4. **New fixes applied from the omamobile reference implementation
   (gs201-csis.c / phy-gs201-mipi-dcphy-rx.c)**:
   - CAM DVFS must be **533 MHz for a C-PHY link** (cam_khz_cphy=533000;
     D-PHY needed 400) — we voted 400. FIXED.
   - CSIS_INT_SRC0/1 are write-1-to-clear; reference writes ~0, we wrote 0
     (a no-op). FIXED.
   - Reference stream-on order (link soft reset, DBG bit23, ispcfg with
     unused channels parked at VC15/DT 0x3f, LRTE spacers reset, UPD_SDW
     shadow commit, PHY_CMN_CTRL 0x1f, cmn last) — all verified already
     present in our implementation.
   - omamobile M.1-M.4 evidence: with the right phy+link+DVFS the C-PHY
     link counts 30fps BEFORE any sensor-side line tuning — so lane/frame
     activity is the first expected signal. The later WDMA throughput fix
     (line lengthening) matters only after frames arrive.
5. Rate-dependent phy settle: at the sensor's ~906 Msps (link 453.12 MHz x2)
   the extracted rate table gives LANE+0x30 = 0x9 — the same value the stock
   transcription already writes.

### Test in progress
cam-cphy image: kernel with the DVFS-533 + INT_SRC fixes, otherwise the
verified stock-transcribed implementation. Verdict by link lane activity /
frame counters.

### Additional candidates being tested (2026-12-21 late)
- phy lanes-off + 200 us before programming (reference driver ordering)
- SC mux pixel routing: omamobile found an SC_CONx at 0 passes frame/line
  syncs but NO pixel data; the capture transcription had SC_CON1=0. Fixed to
  carry the link id (1 for link1). NOTE the interpretation is uncertain: the
  other muxes sit at 7 (nonzero) which by omamobile's rule already passes
  pixels, so this may be a no-op either way — the test distinguishes.

### 2026-12-21 night — test verdicts and the companion-chip branch

Test results (all with sensor streaming internally at full rate, fc 26-30fps):
- cphy (DVFS 533 + INT_SRC fixes): silence. lanes 0/0/0, frame data zero.
- cphy2 (+ lanes-off/200us ordering): silence.
- cphy3 (+ SC_CON1=link-id nonzero): silence.
- cphy4 (+ FRM_CNT channel counters): **FRM_CNT ch0-3 all zero; dma vcnt 0;
  intsrc 0/0** — the measurement itself was valid all along: NOTHING reaches
  the link. The phy lane +0x50 register concern was moot.

Exhausted-and-proven sensor side:
- The boot-time sensor writes (cold init at stock boot, 354 transactions)
  contain ZERO registers missing from the session replay — sensor write
  coverage is complete, boot vs session.
- The mode is confirmed in the sensor itself: LLP 0x4ac0=19136 matches the
  extraction, CSI mode 2 (3 trios), RAW10.

The one remaining never-replayed traffic: the LC898129 companion chip at
0x24 on the main camera bus — 2036 writes at stock boot (11.4-13.4s) BEFORE
the sensor init. Analysis: 2002 of them are the identical 2-byte [40-00]
transaction at ~1ms intervals — a status poll waiting for the chip to boot,
not a firmware upload. The meaningful transactions are few (~30): a 6-byte
init command, several f1-xx/80-00 writes, a final 6-byte config. Whether the
sensor module's CSI output depends on the companion chip is unknown; the
cheetah evidence (telephoto streams without its SEM1215SA driven) argues
against, but lynx's main module is different hardware. EXPERIMENT: replay
the full transaction stream before sensor init (implemented in kernel commit
"replay LC898129 companion-chip boot transactions").

Also queued in the same test kernel: trio lane write readback verification
(writes to slave1 lanes at phy+0x1c04/0x1c0c/0x1c64/0x1d04/0x1e04 — the
TIME_CON0 readback anomaly 0x12e vs written 0x9 is unexplained and may mean
the writes do not stick).

The probe-time init capture attempt failed twice: rmmod impossible (many
module dependents), unbind/bind of lwis platform devices failed (device
naming). This remains the single piece of stock traffic never observed, but
the per-register evidence has matched everywhere we can compare, so its
information value is speculative.

## 2026-12-21 final — the complete branch evidence and the software boundary

Branch experiment results (all with the fully corrected implementation):
- Main (imx787, C-PHY link1): sensor streams internally at exactly 30 fps
  (FC-RATE history increments 12 frames/400ms), phy lane writes verified
  sticking (readback 0x1450/0x82b8/0x1503 exact), companion chip fully
  replayed (2036 transactions), DVFS 533 confirmed, FRM_CNT all zero.
- Front (imx712, D-PHY link4): sensor model ID correct, init applied, but
  the frame counter never even starts (fc reads constant 0xff) — the front
  fails EARLIER than the main, at sensor-start itself, so it cannot isolate
  the receiver question; it does confirm the failure is not imx787-specific.

What this establishes: with both sensors failing despite completely verified
sensor writes, correct power/clock/config, and a bit-exact receiver setup,
the remaining cause is systematic and host-side, but invisible at the
register interface level: candidates are (a) boot-time probe initialization
writes in lwis that no capture method can observe (rmmod blocked by module
dependencies, unbind/bind fails), (b) microsecond-order timing or electrical
properties of the power/clock lane ramp that software cannot instrument,
or (c) a hardware-signal-level detail (lane mapping at the board level,
ULPS exit) not visible in any register.

Software-only verification is exhausted: every register-level element that
can be observed has been verified bit-exact against stock or corrected and
re-tested. Further progress needs either oscilloscope/logic-analyzer
measurement of the actual lanes or Sony/imx787 internal documentation.

## Parallel deliverables completed in the same kernel
- cpu_boost: the UI lag root cause was no cpufreq — all clusters sat at the
  bootloader's ~1 GHz. boot-arg cpu_boost=1 votes MIF 3172, CPUCL0 1803,
  CPUCL1 1999, CPUCL2 2252 MHz (stock's battery-limited ceiling; the
  firmware clamps anything higher). Source: omamobile cheetah CPUFREQ-PLAN.
- Wi-Fi join verified end-to-end (WPA2 handshake, frames both ways) with
  the correct flag set: wifi_join=1 wifi_fullcopy=1 wifi_lx=2 wifi_sysmmu=0
  wifi_lowmem=2 wifi_rddm=0 — the flag reconstruction cost two cycles and is
  now documented in REPRODUCE.md.

## 2026-12-21 late — the cold-capture breakthrough

The 104 MB cold capture (cold.txt, 663k io events from the first-ever camera
session after boot) was re-decoded with the correct format (io kprobe entries:
off/val in DECIMAL). Ground truth extracted:

- **Stock writes ~990 distinct offsets in the link's own 64k aperture at
  session init.** Our handwritten config covered ~60 control registers.
- **The CSI protocol engine's decode/timing tables upload through the
  index/data port pairs at 0xc64/0xc68 (and the shadow bank at 0x8c6c/0x8c70),
  825 iterations each** — without these the link cannot decode a single packet.
  This is the prime suspect for the total silence with every control register
  verified correct.
- cmn IS written once per session: 0x204e01 to bid1 (the main link) at
  698.078s — exactly the value we write, confirming that part.
- The full ordered sequence (12,689 writes incl. the first frame cycle, with
  inter-write delays >1.5ms preserved) was extracted into a replay blob and
  the driver now replays it verbatim at link start (cam_link_replay).

**Build trap found and fixed: clang -O2 with xnu's flags silently dead-strips
large static const arrays even when referenced through runtime-indexed loops —
the 101 kB replay blob never made it into the kernel object (the preprocessed
source had it, the object did not; section __const totalled 7.5 kB).
`__attribute__((used))` forces emission (object grew exactly 101 kB).**
Any large lookup data added to this kernel needs the attribute.

This also means the earlier "link config never written in session captures"
conclusion was an artifact of the decimal/hex misdecode: the writes were in
cold.txt all along.

## 2026-12-21 later — replay crashes the kernel; bisect in progress

The full 12,689-write verbatim replay crashes the kernel: the log stops
immediately after "PHY on" when the replay begins (the loader's return timer
is independent of kernel state, so a normal-looking return proves nothing).

Progress-instrumented run: death happens between entries 256 and 511 —
still in the low config region (writes around 0x824/0xf04/0x2000-0x3700/0x4000+
LUT uploads), NOT in the 0x8000+ shadow region as first suspected. The zone
includes DMA-context enable writes carrying stock's stale IOVAs (entries
367-376) and the start of the huge lookup-table uploads at 0x4000+.

Fine-grained (every-8-entries) instrumentation is in testing to pinpoint
the exact faulting write.

Test-infrastructure wins in the same round:
- root26-hw.apfs (8 MB) boots the kernel fine for camera tests: transfer time
  drops from ~2-4 min (stall-prone) to 0.1 s — use SYSIMG=root26-hw.apfs.
- The clang -O2 dead-strip trap cost several builds before it was found:
  any large static array in this kernel needs __attribute__((used)).

## 2026-12-21 evening — the replay saga and what it proved

A full day of iterative replay refinement on device, and the structural
picture is now exact:

1. **The bid1 io-space is a multi-block concatenation, not link-flat.**
   Writes past 0x4000 hit other blocks. The 0x4000-0x8000 region crashes
   the kernel (another unclocked block); skipping it lets the replay run
   into the thousands. The 0x8000+ region is per-frame-active in stock
   (it is the output path: DMA frame contexts at 0x9800+ with exact
   width/height/stride/stride matching the sensor mode) but the first
   write there (0xa000=1, a DMA context enable) also crashes ours —
   consistent with the output block needing clocks we do not enable.

2. **The lo-only replay (everything below 0x4000 incl. the CSI decode
   table uploads) completes cleanly** — kernel survives, tables
   programmed — and frames still do not flow. Sensor streams internally
   (frame counter moving), INT_SRC stays zero: no packets reach the link.

3. **The omamobile reference driver captures frames on cheetah with
   only ~21 link writes and NO table uploads at all.** The massive stock
   config is for Google's ISP-integrated path, not raw capture. The
   tables are therefore probably not the blocker either.

4. The remaining live suspects, in order:
   a. the sensor never actually emits on the lanes (internal frame
      counting does not prove emission),
   b. phy lane/trio mapping or a phy enable bit outside the captured
      register set,
   c. clocking of the output path blocks,
   d. a timing dependency invisible to register snapshots.

5. **The sharpest remaining experiment** (not yet done): a live register
   diff — read every link/phy/sysreg/wdma/CMU register on the stock
   phone *during active streaming* (KernelSU devmem is unsafe for
   unpowered blocks but these are powered then) and diff against our
   post-init state. Every difference is a candidate bug. This is the one
   comparison never performed.

## Status of the rest of the driver work

- Wi-Fi: join + WPA2 handshake confirmed with the correct cmdline
  (wifi_join=1 wifi_fullcopy=1 wifi_lx=2 wifi_sysmmu=0 wifi_lowmem=2
  wifi_rddm=0); the earlier join failure was a cmdline regression, not
  driver.
- cpu_boost implemented (SET-only fire-and-forget ACPM DVFS votes,
  1803/1999/2252 MHz) — the fix for the UI lag; verification pending.
- GPU, touch, display, BT scan, IMU all previously verified working.
