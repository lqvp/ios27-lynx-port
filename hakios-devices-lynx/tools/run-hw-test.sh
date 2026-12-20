#!/bin/sh
# RAM-only hardware diagnostic boot. Nothing is flashed; the 45-second loader returns to Android by itself.
# usage: ./run-hw-test.sh [lynx-ios27-*-test.img] [output-directory]
set -eu
cd "$(dirname "$0")"
img=${1:-lynx-ios27-metal2-test.img}
img=${img#./}
case $img in lynx-ios27-*-test.img) tag=${img#lynx-ios27-}; tag=${tag%-test.img};; *) tag=hw;; esac
out=${2:-out-$tag}
mkdir -p "$out"
# The phone re-enumerates USB after every RAM boot; a stale adb server often misses it.
adb kill-server >/dev/null 2>&1 || true
adb start-server >/dev/null 2>&1 || true
sleep 1
if adb devices 2>/dev/null | awk '$2 ~ /^(device|recovery|sideload)$/ { ok=1 } END { exit !ok }'; then
    adb reboot bootloader || true
fi
n=0
until fastboot devices 2>/dev/null | grep -q fastboot; do
    n=$((n + 1))
    if [ "$n" -ge 60 ]; then
        echo "run-hw-test: no fastboot device after 60 s" >&2
        exit 1
    fi
    # adb can re-enumerate only after the first fastboot check. Keep asking it
    # while waiting, or consecutive unattended boots wait here forever.
    if [ $((n % 10)) -eq 0 ] && adb devices 2>/dev/null | awk '$2 ~ /^(device|recovery|sideload)$/ { ok=1 } END { exit !ok }'; then
        adb reboot bootloader || true
    fi
    sleep 1
done
fastboot boot "./$img"
exec ./lynxrun "./${SYSIMG:-system27-metal.apfs}" "$out"
