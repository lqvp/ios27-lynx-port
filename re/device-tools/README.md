# device-tools — stock-side measurement instruments

These run on the rooted stock Android (adb shell, some need root/KernelSU)
and are how every stock-truth measurement in CAMERA-INVESTIGATION.md was taken.

## Userspace probes (compile for aarch64, push to /data/local/tmp)

- `lwprobe.c` / `lwprobe1.c` — open `/dev/lwis-*` camera device nodes and
  read/write camera-block registers through the lwis ioctls while stock is
  streaming. This is how the bit-exact live readback verification was done.
- `sensscan.c` / `sensprobe.c` — sensor register scan over the lwis i2c
  interface: read any imx787/imx712 register while stock streams.
- `open-cam.sh` / `open-cam2.sh` / `open-camera-probe.sh` — start the stock
  camera pipeline in a controlled way (open the camera device, trigger a
  streaming session) so the probes have a live stream to measure.
- `lvphycheck.sh` — phy lane live readback helper.

## Kernel tracing capture (kprobe/tracepoint based)

- `boottrace.sh` — i2c tracepoint capture of the boot-time sensor init.
- `boottrace-io.sh` — KernelSU `post-fs-data.d` version: starts tracing at
  the earliest possible boot moment (install into
  `/data/adb/post-fs-data.d/`). Captures the first-ever-boot link
  configuration writes. NOTE: the io kprobe on `lwis_ioreg_register_io`
  cannot register this early (module not loaded yet) — the i2c tracepoint
  is built-in and works. Register the io kprobe later for runtime capture.
- `firststream.sh` — full mmio+i2c capture of the first streaming session
  with correct kprobe syntax:
  `p:ior lwis_ioreg_register_io ty=+0(%x1):x32 bid=+4(%x1):x32 off=+8(%x1):u64 val=+16(%x1):u64 dev=%x0:u64`
  (x1 is a pointer to the io entry struct — dereference, don't read directly)
- `bigcap.sh` / `bigcap2.sh` / `bigcap3.sh` — long-running capture variants
  (camera service restart capture, 700k+ lines).

## Usage notes

After every phone reboot the host adb usually needs
`adb kill-server; adb start-server` and up to ~2 minutes before the device
reappears.

Raw captures produced by these are in the snapshot root
(`camera-i2c-boottrace.txt`, `camera-i2c-session.txt`) and the analysis of
all of them is in `CAMERA-INVESTIGATION.md`.
