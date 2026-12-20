/data/local/tmp/open-cam2.sh 0 8 >/dev/null 2>&1 &
sleep 3
/data/local/tmp/lwprobe2 2>/dev/null | grep -E 'p1c_04|p1c_14|p1c_30|p1c_34|p1c_64|p1c_24' | head -8
wait
