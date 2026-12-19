#!/usr/bin/env bash
# mkpe-image.sh — M2: PE-vehicle boot image carrying the real XNU kernel.
#
# Vehicle (silicon-proven shape): stock kernel bytes 0x0..0x10000 verbatim
# (classic Image header + PE32+ headers for ABL's parser), zeros to the stock
# PE SizeOfImage, plus:
#   +0x0800000  GSPE blob   (mkpe-manifest.py: manifest + raw Mach-O
#                           + optional ramdisk record, GSPE02)
#   +0x1c40000  stack top   (256 KiB down)
#   +0x1d2a458  m2ld.bin    (our loader, at the stock AddressOfEntryPoint)
# pram (XNU panic log, 512 KiB) is NOT in the image: m2ld places it at DRAM
# 0xfd780000, in the tail of the ramoops pmsg zone, so it survives reset.
# then lz4-legacy compress and splice into the stock 64MB AVB container
# (same recipe as mkboot-gs201.sh) and verify the chain end to end.
#
# usage: mkpe-image.sh <kernel-macho> <stock-boot.img> [RD=<ramdisk-file>]
#   RD may also come from the environment; it is appended to the GSPE blob
#   as the v2 ramdisk record (0 = none).
#   kernel default: /tmp/panther-kernel-bcm2837
#   stock default:  the decoded rango boot.img
set -euo pipefail
cd "$(dirname "$0")"

KERN="${1:-/tmp/panther-kernel-bcm2837}"
STOCK="${2:-/mnt/hdd2/stock/extract/rango-bp4a.251205.006/boot.img}"
RD="${3:-${RD:-}}"
LZ4="${LZ4:-$HOME/.local/bin/lz4}"
NM="${NM:-nm}"

AEP=0x1d2a458
SIZEOFIMG=0x22e7a00
GSPE_OFF=0x0800000
VBMETA_OFF_EXPECT=$((0x1068000))

[ -f "$KERN" ]  || { echo "kernel not found: $KERN"; exit 1; }
[ -f "$STOCK" ] || { echo "stock boot.img not found: $STOCK"; exit 1; }
[ -x "$LZ4" ]   || { echo "lz4 missing at $LZ4"; exit 1; }
[ -f stage2/m2ld.bin ] || { echo "stage2/m2ld.bin missing — run build-m2ld.sh"; exit 1; }

T=$(mktemp -d /tmp/mkpe-XXXXXX)
trap 'rm -rf "$T"' EXIT

# ---- 1) GSPE blob (manifest + raw kernel + optional ramdisk) ----
[ -z "$RD" ] || [ -f "$RD" ] || { echo "RD not found: $RD"; exit 1; }
export MKPE_RD_ALLOW="${MKPE_RD_ALLOW:-$([ -n "$RD" ] && dirname -- "$RD")}"
if [ -n "$RD" ]; then
  python3 mkpe-manifest.py "$RD" < "$KERN" > "$T/gspe.bin" 2>"$T/gspe.info"
else
  python3 mkpe-manifest.py < "$KERN" > "$T/gspe.bin" 2>"$T/gspe.info"
fi
cat "$T/gspe.info"
grep -q "entry=0x" "$T/gspe.info" || { echo "manifest build failed"; exit 1; }
RD_OFF_HEX=$(sed -n 's/.*rd=0x\([0-9a-f]*\) +0x\([0-9a-f]*\).*/\1/p' "$T/gspe.info" | head -1)
RD_SZ_HEX=$(sed -n 's/.*rd=0x\([0-9a-f]*\) +0x\([0-9a-f]*\).*/\2/p' "$T/gspe.info" | head -1)
[ -n "$RD_OFF_HEX" ] || { echo "manifest rd line missing"; exit 1; }
RD_OFF=$((16#$RD_OFF_HEX))
RD_SZ=$((16#$RD_SZ_HEX))
if [ -n "$RD" ]; then
  [ "$RD_SZ" -eq "$(wc -c < "$RD")" ] || { echo "manifest rd size $RD_SZ != $(wc -c < "$RD") B of $RD"; exit 1; }
else
  [ "$RD_SZ" -eq 0 ] || { echo "manifest carried rd +$RD_SZ without RD"; exit 1; }
fi
GSPE_SZ=$(wc -c < "$T/gspe.bin")
GSPE_END=$((GSPE_OFF + GSPE_SZ))
# pram no longer lives in the image (m2ld puts it at DRAM 0xfd780000); the
# GSPE blob must still stay clear of the EL1 L1 table / stack region
[ "$GSPE_END" -le $((0x1c00000)) ] || { echo "GSPE ($GSPE_SZ B) overruns L1/stack region at 0x1c00000"; exit 1; }
ENTRY=$(sed -n 's/.*entry=0x\([0-9a-f]*\).*/\1/p' "$T/gspe.info" | head -1)
STUB=$(sed -n 's/.*stub_slot=0x\([0-9a-f]*\).*/\1/p' "$T/gspe.info" | head -1)

# ---- 2) stock kernel headers (decompress the stock lz4 stream) ----
STOCK_KS=$(od -An -tu4 -j8 -N4 "$STOCK" | tr -d ' ')
VBMETA_OFF=$(((4096 + STOCK_KS + 4095) / 4096 * 4096))
[ "$VBMETA_OFF" -eq "$VBMETA_OFF_EXPECT" ] || echo "NOTE: stock vbmeta at $VBMETA_OFF (expected $VBMETA_OFF_EXPECT)"
dd if="$STOCK" of="$T/stock-k.lz4" bs=1 skip=4096 count="$STOCK_KS" status=none
"$LZ4" -d -q -f "$T/stock-k.lz4" "$T/stock-k.bin"
STOCK_KSZ=$(wc -c < "$T/stock-k.bin")
# stock stream ends ~12KB below PE SizeOfImage; we only need its headers
[ "$STOCK_KSZ" -ge $((0x10000)) ] || { echo "stock kernel decompressed short: $STOCK_KSZ"; exit 1; }

# ---- 3) vehicle: the FULL stock kernel (proven shape — v13's decompressed
# kernel is the entire stock content, not headers+zeros; a zeros vehicle is
# never executed by ABL), GSPE and m2ld patched over it.
# SIZE GATE (empirical, 12 runs): ABL executes only when compressed
# kernel_size lands in ~[17.16M .. 17.195M] — the stream must nearly fill the
# header->vbmeta span (z64k 17,159,067 works; V12 16,843,000 floors). Pad
# with incompressible bytes until comfortably inside, under the budget.
# Zero-run breaker: ABL's lz4 decoder chokes on contiguous zero runs longer
# than ~64KB (stock images only carry scattered 4KB zero pages; a 1MB zeroed
# region or the Mach-O payload's internal padding floors the boot). Fill every
# zero run >= 0x2000 with a repeating 4KB pseudorandom block: stock-style
# short match chains, ~4KB total compression cost.
fill_zero_runs() {  # $1 = file, $2 = exempt start, $3 = exempt end
  python3 - "$1" "$2" "$3" <<'PYZ'
import sys, os
path = sys.argv[1]
ex_a, ex_b = int(sys.argv[2]), int(sys.argv[3])
d = bytearray(open(path, 'rb').read())
pat = os.urandom(4096)
i, n, runs = 0x10000, len(d), 0    # never touch the Image/PE header region
MIN = 0x2000
def fill(i, j):
    off = i
    while off < j:
        chunk = pat[:min(4096, j - off)]
        d[off:off + len(chunk)] = chunk
        off += len(chunk)
while i < n:
    if d[i] == 0:
        j = i
        while j < n and d[j] == 0:
            j += 1
        if j - i >= MIN and not (i >= ex_a and j <= ex_b):
            fill(i, j)
            runs += 1
        i = j
    else:
        i += 1
open(path, 'wb').write(d)
sys.stderr.write("fill_zero_runs: %d runs filled\n" % runs)
PYZ
}

build_veh() {  # $1 = pad size (0 = none)
  cp "$T/stock-k.bin" "$T/veh.bin"
  truncate -s $((SIZEOFIMG)) "$T/veh.bin"
  dd if="$T/gspe.bin" of="$T/veh.bin" bs=4096 seek=$((GSPE_OFF/4096)) status=none conv=notrunc
  M2LD_SZ=$(wc -c < stage2/m2ld.bin)
  dd if=stage2/m2ld.bin of="$T/veh.bin" bs=1 seek=$((AEP)) status=none conv=notrunc
  if [ "$1" -gt 0 ]; then
    dd if=/dev/urandom of="$T/veh.bin" bs=4096 seek=$((0x1e00000/4096)) count=$(($1/4096)) status=none conv=notrunc
  fi
  fill_zero_runs "$T/veh.bin" "$AEP" "$((AEP + M2LD_SZ))"
  "$LZ4" -l -9 -q -f "$T/veh.bin" "$T/veh.lz4"
  wc -c < "$T/veh.lz4"
}

PAD=0
KSZ=$(build_veh 0)
while [ "$KSZ" -le 17000000 ]; do
  PAD=$((PAD + 0x40000))
  KSZ=$(build_veh "$PAD")
done
while [ "$KSZ" -le 17150000 ] && [ "$KSZ" -le $((VBMETA_OFF - 4096 - 0x8000)) ]; do
  PAD=$((PAD + 0x8000))
  KSZ=$(build_veh "$PAD")
done
echo "vehicle pad: $PAD bytes -> kernel $KSZ (size gate passed)"

# ---- 4) lz4 legacy + splice into the AVB container ----
"$LZ4" -l -9 -q -f "$T/veh.bin" "$T/veh.lz4"
[ "$(xxd -p -l 4 "$T/veh.lz4")" = "02214c18" ] || { echo "not lz4-legacy"; exit 1; }
KSZ=$(wc -c < "$T/veh.lz4")
BUDGET=$((VBMETA_OFF - 4096))
[ "$((4096 + KSZ))" -le "$VBMETA_OFF" ] || { echo "compressed $KSZ overruns vbmeta (budget $BUDGET)"; exit 1; }
echo "compressed vehicle: $KSZ bytes (budget $BUDGET)"

cp "$STOCK" panther-boot-avb-xnu.img
le32() { n=$1; printf "$(printf '\\x%02x\\x%02x\\x%02x\\x%02x' $((n%256)) $((n/256%256)) $((n/65536%256)) $((n/16777216%256)))"; }
{
  printf 'ANDROID!'
  le32 "$KSZ"; le32 0; le32 0; le32 1584
  le32 0; le32 0; le32 0; le32 0
  le32 4
  dd if=/dev/zero bs=1536 count=1 status=none
  le32 0
  dd if=/dev/zero bs=1 count=$((4096-1584)) status=none
} > "$T/hdr"
dd if="$T/hdr" of=panther-boot-avb-xnu.img bs=1 seek=0 conv=notrunc status=none
dd if="$T/veh.lz4" of=panther-boot-avb-xnu.img bs=1 seek=4096 conv=notrunc status=none
dd if=/dev/zero of=panther-boot-avb-xnu.img bs=1 seek=$((4096+KSZ)) count=$((VBMETA_OFF-4096-KSZ)) conv=notrunc status=none

# ---- 5) chain verify ----
dd if=panther-boot-avb-xnu.img of="$T/v.lz4" bs=1 skip=4096 count="$KSZ" status=none
"$LZ4" -d -q -f "$T/v.lz4" "$T/v.bin"
V=$(wc -c < "$T/v.bin")
[ "$V" -eq $((SIZEOFIMG)) ] || { echo "CHAIN BROKEN: decompressed $V != $((SIZEOFIMG))"; exit 1; }
[ "$(dd if="$T/v.bin" bs=1 skip=0 count=4 status=none | xxd -p)" = "$(dd if="$T/stock-k.bin" bs=1 skip=0 count=4 status=none | xxd -p)" ] \
  || { echo "CHAIN BROKEN: header magic mismatch"; exit 1; }
[ "$(dd if="$T/v.bin" bs=1 skip=$((GSPE_OFF)) count=6 status=none)" = "GSPE02" ] \
  || { echo "CHAIN BROKEN: no GSPE02 magic in vehicle"; exit 1; }
VENTRY=$(od -An -tx8 -j $((GSPE_OFF+24)) -N8 "$T/v.bin" | tr -d ' ')
[ "0x$VENTRY" = "0x$ENTRY" ] || { echo "CHAIN BROKEN: entry $VENTRY != $ENTRY"; exit 1; }
VRD_OFF=$(od -An -tx8 -j $((GSPE_OFF+48)) -N8 "$T/v.bin" | tr -d ' ')
VRD_SZ=$(od -An -tx8 -j $((GSPE_OFF+56)) -N8 "$T/v.bin" | tr -d ' ')
[ "$((16#$VRD_OFF))" -eq "$((16#$RD_OFF_HEX))" ] || { echo "CHAIN BROKEN: ramdisk_off $VRD_OFF != $RD_OFF_HEX"; exit 1; }
[ "$((16#$VRD_SZ))" -eq "$((16#$RD_SZ_HEX))" ] || { echo "CHAIN BROKEN: ramdisk_size $VRD_SZ != $RD_SZ_HEX"; exit 1; }
if [ -n "$RD" ]; then
  dd if="$T/v.bin" bs=1 skip=$((GSPE_OFF+RD_OFF)) count="$RD_SZ" status=none | cmp -s - "$RD" \
    || { echo "CHAIN BROKEN: ramdisk bytes at GSPE_OFF+ramdisk_off differ from $RD"; exit 1; }
  echo "rd OK +$RD_SZ"
fi
VOFF=$("$NM" stage2/m2ld.elf | awk '$3=="m2_vectors"{print $1}' | head -1)
if [ -n "$VOFF" ]; then
  RUNT=$((AEP + 0x$VOFF))
  [ $((RUNT % 0x80)) -eq 0 ] || { echo "CHAIN BROKEN: m2_vectors runtime misaligned ($RUNT % 0x80 != 0)"; exit 1; }
  echo "m2_vectors blob+0x$VOFF -> runtime 0x$(printf %x $((0x80000000+RUNT))) (0x80-aligned)"
else
  echo "NOTE: m2_vectors offset unchecked (nm)"
fi
diff <(dd if="$T/v.bin" bs=1 skip=$((AEP)) count=$(wc -c < stage2/m2ld.bin) status=none) stage2/m2ld.bin >/dev/null \
  || { echo "CHAIN BROKEN: m2ld blob mismatch"; exit 1; }

echo "gspe: $GSPE_SZ B at +0x$(printf %x $GSPE_OFF) (ends 0x$(printf %x $GSPE_END)) entry=0x$ENTRY stub=0x${STUB:-0} rd=0x$RD_OFF_HEX +0x$RD_SZ_HEX"
echo "CHAIN OK -> panther-boot-avb-xnu.img ($(wc -c < panther-boot-avb-xnu.img) B, kernel $KSZ B lz4)"
