T=/sys/kernel/tracing
echo 0 > $T/tracing_on 2>/dev/null
echo > $T/trace 2>/dev/null
echo 'p:ior lwis_ioreg_register_io ty=+0(%x1):x32 bid=+4(%x1):x32 off=+8(%x1):u64 val=+16(%x1):u64 dev=%x0:u64' > $T/kprobe_events 2>/dev/null
cat $T/kprobe_events 2>/dev/null
echo 1 > $T/events/kprobes/enable 2>/dev/null
echo 200000 > $T/buffer_size_kb 2>/dev/null
echo 1 > $T/tracing_on
/data/local/tmp/open-cam2.sh 0 8 >/dev/null 2>&1
echo 0 > $T/tracing_on
cp $T/trace /data/local/tmp/firststream.txt 2>/dev/null
wc -l /data/local/tmp/firststream.txt
