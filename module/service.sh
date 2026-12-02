#!/system/bin/sh
MODDIR=${0%/*}
sleep 30
chmod 0755 "$MODDIR/walt_tuner"
exec "$MODDIR/walt_tuner" -d
