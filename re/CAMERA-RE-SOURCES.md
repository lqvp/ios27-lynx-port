# Camera RE sources (2026-12-20)

The stock camera stack is fully public - no binary RE needed:

- lwis driver source: android.googlesource.com/kernel/google-modules/lwis
  branch android-gs-lynx-5.10-android15-qpr1 (cloned in re/gsk-src/lwis)
- gs201 kernel: android.googlesource.com/kernel/gs same branch
  (sparse checkout in re/gsk-src/gs) - drivers/phy/samsung/phy-exynos-mipi.c
  is the dcphy lane programming manual
- SHIPPING KERNEL ARTIFACTS: android.googlesource.com/device/google/lynx-kernel
  has boot.img, dtb.img, dtbo.img, all .ko modules, System.map - the dtbo
  decompiles to the exact sensor power sequences, clocks, pinmux truth

## Key facts from the dtbo (ov0.dts)
- imx787 = sensor0, hsi2c1 addr 0x1a, reset gpp2-2, CIS_CLK3+mclk4_fn(gpp9)
- clock-rates 0x16e3600 = exactly 24.0 MHz
- power-up: ldo12,ldo5,ldo4,ldo1,ldo3,ldo8,reset(gpio=1),mclk_on(pinctrl) LAST
  each step 1ms (ldo4 0ms)
- power-down reverse: mclk_off,reset,ldo8,ldo3,ldo1,ldo4,ldo5,ldo12
- csis lane windows: csis0@0x1A4F1300 csis1@0x1A4F1B00(4lane,0x500) csis2@0x1A4F2300...
- sysreg_csis_reset @0x1A420500, per-phy reset bit = link index
- phy isolation: PMU offset 0x3ebc bit0 = bypass (shared for all)
- lwis_csi reg-names: csis-link0..7@0x1a440000+0x10000*n, ebuf@0x1a4c0000,
  dma@0x1a4d0000, phy@0x1a4f0000, sysreg@0x1a420000

## phy-exynos-mipi.c manual (0504_0002 variant)
- lanes disabled first, 200us, bias(0x1000=0x10,0x1004=0x110,0x1008=0x3223),
  clock lane config then enable, per-data-lane config then enable, 200us
- values: GNR_CON1=0x1450, clock ANA_CON2=2, data ANA_CON2=0x8082|skew<<8,
  ANA_CON3=0x600, ANA_CON7=0x40(dc), TIME_CON0 bits0-7=settle bit8=sel,
  TIME_CON1=3, DESKEW_CON0 bit0=1(speed>=1500), DESKEW_CON4=0x81a
- nothing touches +0x08/+0x0c/+0x64/+0x68 in dcphy mode (our transcribed
  capture values there were pollution)
