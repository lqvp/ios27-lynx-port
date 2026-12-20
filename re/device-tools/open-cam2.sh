#!/system/bin/sh
export CLASSPATH=/data/local/tmp/classes2.dex
exec app_process /system/bin CamOpen2 "$@"
