T=/sys/kernel/tracing
echo 0 > $T/tracing_on
echo > $T/kprobe_events
cat /data/local/tmp/bigprobe.txt > $T/kprobe_events && echo probes-ok
echo 32768 > $T/buffer_size_kb
stop android.hardware.camera.provider@2.7-service-google 2>/dev/null
sleep 1
echo > $T/trace
echo 1 > $T/events/kprobes/enable
echo 1 > $T/tracing_on
sleep 0.5
start android.hardware.camera.provider@2.7-service-google
sleep 4
nohup /data/local/tmp/open-cam2.sh 0 10 >/dev/null 2>&1 &
sleep 8
echo 0 > $T/tracing_on
cp $T/trace /data/local/tmp/bigcap.txt
chmod 644 /data/local/tmp/bigcap.txt
grep -ac 'l=4034' /data/local/tmp/bigcap.txt
