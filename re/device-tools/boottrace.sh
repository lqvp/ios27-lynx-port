#!/system/bin/sh
# enable i2c tracing as early as possible at boot
(
sleep 1
echo nop > /sys/kernel/tracing/current_tracer 2>/dev/null
echo 1 > /sys/kernel/tracing/events/i2c/i2c_write/enable 2>/dev/null
echo 1 > /sys/kernel/tracing/tracing_on 2>/dev/null
echo > /sys/kernel/tracing/trace 2>/dev/null
) &
