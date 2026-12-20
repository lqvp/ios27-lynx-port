#!/system/bin/sh
# enable io+i2c tracing as early as possible at boot - capture first camera init
T=/sys/kernel/tracing
(
sleep 0.5
echo 0 > $T/tracing_on 2>/dev/null
echo nop > $T/current_tracer 2>/dev/null
echo > $T/kprobe_events 2>/dev/null
echo 'p:ior lwis_ioreg_register_io ty=+0(%x1):x32 bid=+4(%x1):x32 off=+8(%x1):u64 val=+16(%x1):u64 dev=%x0:u64' > $T/kprobe_events 2>/dev/null
echo 'p:i2w i2c_write off=%x1:u64 val=%x2:u64' >> $T/kprobe_events 2>/dev/null
echo 1 > $T/events/kprobes/enable 2>/dev/null
echo 1 > $T/events/i2c/i2c_write/enable 2>/dev/null
echo 200000 > $T/buffer_size_kb 2>/dev/null
echo > $T/trace 2>/dev/null
echo 1 > $T/tracing_on 2>/dev/null
) &
