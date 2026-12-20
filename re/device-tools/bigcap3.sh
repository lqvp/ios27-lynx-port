T=/sys/kernel/tracing
echo 0 > $T/tracing_on
echo 0 > $T/events/kprobes/enable
sleep 0.3
echo > $T/kprobe_events
cat $T/kprobe_events
cat /data/local/tmp/bigprobe2.txt > $T/kprobe_events && echo probes-ok
grep -c big $T/kprobe_events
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
cp $T/trace /data/local/tmp/bigcap3.txt
chmod 644 /data/local/tmp/bigcap3.txt
grep -ac 'l=4034' /data/local/tmp/bigcap3.txt
