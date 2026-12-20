#!/system/bin/sh
export CLASSPATH=/data/local/tmp/classes.dex
exec app_process /system/bin CamOpen "$@"
