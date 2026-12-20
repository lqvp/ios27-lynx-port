# verify the camera actually opens+streams: run open-cam2 and watch logcat
logcat -c 2>/dev/null
/data/local/tmp/open-cam2.sh 0 6 >/tmp/camo.log 2>&1 &
sleep 3
logcat -d 2>/dev/null | grep -iE 'CameraDeviceClient|openCamera|configure_streams|onFirstFrame' | tail -8
cat /tmp/camo.log | head -10
wait
