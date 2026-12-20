#!/system/bin/sh
mount -t debugfs debugfs /sys/kernel/debug 2>/dev/null
probe() {
  echo "-- $1"
  for c in CIS_CLK0 CIS_CLK1 CIS_CLK3 GATE_DFTMUX_CMU_CIS_CLK0 GATE_DFTMUX_CMU_CIS_CLK1 GATE_DFTMUX_CMU_CIS_CLK3; do
    printf '%s e=' "$c";cat "/sys/kernel/debug/clk/$c/clk_enable_count" 2>/dev/null | tr -d '\n'
    printf ' p=';cat "/sys/kernel/debug/clk/$c/clk_prepare_count" 2>/dev/null | tr -d '\n'
    printf ' r=';cat "/sys/kernel/debug/clk/$c/clk_rate" 2>/dev/null | tr -d '\n';echo
  done
}
probe pre
input keyevent KEYCODE_WAKEUP >/dev/null 2>&1
input swipe 500 1800 500 500 >/dev/null 2>&1
am start -n com.google.android.GoogleCamera/com.android.camera.CameraLauncher >/dev/null 2>&1
sleep 8
probe post
echo '-- camera clients'
dumpsys media.camera 2>/dev/null | grep -Ei -A4 -B2 'active.*client|camera id|device.*open' | head -80
