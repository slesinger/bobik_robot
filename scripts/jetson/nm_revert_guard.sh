#!/bin/sh
# Safety net for NetworkManager config changes on the Jetson (no monitor/keyboard).
# Usage (as root): nm_revert_guard.sh <backup_dir> [delay_s=300]
# Waits <delay_s>; unless /tmp/nm_ok exists by then, restores the connection
# files from <backup_dir>, restarts NetworkManager, and if the gateway is still
# unreachable 90 s later, reboots. Create /tmp/nm_ok to cancel.
B="$1"; D="${2:-300}"; GW=192.168.1.1
L=/var/log/nm_revert_guard.log
echo "$(date) armed, backup $B, delay $D" >> $L
sleep "$D"
if [ -f /tmp/nm_ok ]; then echo "$(date) cancelled (nm_ok)" >> $L; exit 0; fi
echo "$(date) no nm_ok: restoring" >> $L
cp -p "$B"/* /etc/NetworkManager/system-connections/
restart network-manager >> $L 2>&1
sleep 90
if ping -c 3 -W 2 $GW > /dev/null 2>&1; then
  echo "$(date) gateway reachable after restore" >> $L
else
  echo "$(date) gateway unreachable: reboot" >> $L
  sync; reboot
fi
