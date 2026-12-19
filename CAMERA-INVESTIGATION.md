# Camera investigation state (main sensor imx787, link1)

## Verified correct (bit-exact vs stock kprobe capture /tmp/cold.txt style)
- Sensor i2c full sequence: replayed from capture, 367 entries (lynx-imx787-stock.bin)
- Link1 config: cmn 0x204e01, ispcfg ch0 0x40=0x20ac 0x44=(1304<<16)|2312, ch1 0x50=0x120ac 0x54 same, ch2 0x60=0x2048 0x64=2312, 0x70=0x320fc, 0x74=0, 0x600=0x7fff7fff, 0x0c=0xf, 0x704=0x1f, 0x690=0x800000, 0x14/0x1c=0, 0x18=0x7f
- Ebuf program: 0x00/0x04=2, 0x24/0x28=(H<<16)|0x242, 0x18=0x2c, 0x14=1, 0x1c=0x42, 0x20=0
- PHY lanes at phy+0x1c00/1d00/1e00 (clk+2data), values transcribed exactly
- sysreg: 0x408/40c/410=7 then 40c=0, 0x414=0, 0x430=1, 0x488 |= 0x200|2, 0x500 |= bit1 (+bit4 legacy)
- WDMA streaming ctx at dma+0x2000 for link1: ctrl 0xf83, fmt 0x1e, stride 0x1400, ctx regs 0x2420/2440/2444/24c4
- Rails: S2MPG13 LDO12=0xac, SLG ldo2=2.8V ldo7=1.2V VOUT_OK, gpios, reset sequencing
- Clock: CIS_CLK3 oscclk/1=24.576MHz matches EXCK_FREQ 0x1893(24.58) written to sensor
- phywrap clocks for ALL wrappers 0-7 enabled (was the bug dropping slave1 lane writes)

## The anomaly
- Sensor answers i2c, accepts all writes, streaming bit reads back 1
- Frame counter 0x0005: reads ff then 01, increments by ~1 total across 2s (barely moves)
- Link INT_SRC0/1 = 0 (no packets, no errors), FRM_CNT = 0, camera.raw all zeros
- PHY lane analog regs (+0x50) read 0 on xnu — no valid stock reference yet

## Ranked remaining suspects
1. Sensor internally inconsistent: runs ~1 frame then stalls. The capture sequence
   has duplicate-register writes (two sub-configs); final values applied. Something
   about the mode is internally wrong, or a dependency (batch tables?) is missing.
2. MCLK pad drive: stock pinmux uses drv=1, we write drv=0 (fn only) — UNTESTED fix
3. Timing subtleties in power-up/config ordering
4. PHY analog behavior invisible to config registers

## Untried experiments
- drv=1 pinmux write
- valid stock streaming-state register dump (lwprobe1 built at /tmp/lwprobe1.c —
  reads zeros because probe open resets/​conflicts; needs a non-invasive read path)
- checking whether the CSI output actually toggles (impossible without test equipment)
- replaying first-pass-only vs second-pass-only subsets of the sequence
- verifying 0x0005 semantics on imx787 specifically

## Key artifacts
- /tmp/cold.txt — 664k-line kprobe capture (on relay + local)
- re/camera-lynx-extract/lynx-imx787-stock.bin — replay blob (367 entries)
- /tmp/lwprobe1.c — userspace register prober for stock (needs streaming-valid run)

## Late-night addition: bus/address blindness
The i2w kprobe logs only (off, val), not the device address. All captured writes
are from lwis_I2C_Bus_1, but that bus carries BOTH the sensor (0x1a) and the
eeprom (0x50). Some replay entries may be eeprom writes that legitimately NACK
on the sensor (we ignore nacks). Next capture must include the i2c address in
the probe (fetch the client pointer or msg addr) so sensor writes can be
isolated cleanly.

## Probe progress (late night)
Address-aware kprobe works: dev=%x0 distinguishes devices. Findings:
- The mode-table writes go through i2c_write_batch (NOT hooked in the
  singles-only capture); per-frame exposure updates (0202-0205/0340-0341)
  go through i2c_write singles.
- Batch probe signature: x1=reg-offset x2=buf x3=size — need memory-fetch
  decoding of the batch buffer, or hook the batch expansion helper instead.
- Next capture plan: hook both i2c_write AND the batch path, start the trace
  BEFORE open-cam2, use a longer open, and isolate the sensor device pointer.
  Then the replay blob can be built address-clean.
