#!/usr/bin/env bash
# recover-kernel.sh — pull the raw XNU Mach-O back out of any packed
# panther-boot-avb-xnu.img (or mkpe-bare vehicle image).
#
# The vehicle is lz4-legacy compressed inside the AVB container; the GSPE
# blob sits at +0x800000 in the DECOMPRESSED vehicle and carries the raw
# kernel after its header + segment table. Works for GSPE01 (48-byte
# header) and GSPE02 (64-byte header, ramdisk record) alike.
#
# usage: recover-kernel.sh <packed-boot.img> [out.macho]
#   out default: /tmp/kernel-recovered.macho
#
# Needs: lz4 (LZ4 env or ~/.local/bin/lz4), od, dd.
set -euo pipefail
IMG="${1:?usage: recover-kernel.sh <packed-boot.img> [out.macho]}"
OUT="${2:-/tmp/kernel-recovered.macho}"
LZ4="${LZ4:-$HOME/.local/bin/lz4}"

[ -f "$IMG" ] || { echo "not found: $IMG"; exit 1; }
[ -x "$LZ4" ] || { echo "lz4 missing at $LZ4"; exit 1; }

T=$(mktemp -d /tmp/recover-XXXXXX)
trap 'rm -rf "$T"' EXIT

# 1) Android boot header: kernel_size at +8; the lz4-legacy stream follows
#    the 4 KB page header.
KSZ=$(od -An -tu4 -j8 -N4 "$IMG" | tr -d ' ')
dd if="$IMG" of="$T/v.lz4" bs=1 skip=4096 count="$KSZ" status=none
"$LZ4" -d -q -f "$T/v.lz4" "$T/v.bin"

# 2) GSPE blob at +0x800000 in the decompressed vehicle.
GSPE_OFF=$((0x800000))
MAGIC=$(dd if="$T/v.bin" bs=1 skip=$GSPE_OFF count=6 status=none)
case "$MAGIC" in
  GSPE01) HDR=48 ;;
  GSPE02) HDR=64 ;;
  *) echo "no GSPE magic at +0x800000 (got '$MAGIC')"; exit 1 ;;
esac

# 3) header fields: nsegs@12, kernel_size@32; kernel bytes at
#    hdr_size + nsegs*32. koff is only 16-aligned in general (48-byte
#    GSPE01 header + 32*nsegs), so slice with bs=16.
NSEGS=$(od -An -tu4 -j$((GSPE_OFF+12)) -N4 "$T/v.bin" | tr -d ' ')
KSZ2=$(od -An -tu4 -j$((GSPE_OFF+32)) -N4 "$T/v.bin" | tr -d ' ')
KOFF=$((GSPE_OFF + HDR + NSEGS*32))
dd if="$T/v.bin" of="$OUT" bs=16 skip=$((KOFF/16)) \
     count=$(((KSZ2+15)/16)) status=none
truncate -s "$KSZ2" "$OUT"

echo "recovered: $OUT"
echo "  magic=$MAGIC nsegs=$NSEGS kernel_size=$KSZ2 kernel_off=0x$(printf %x $KOFF)"
