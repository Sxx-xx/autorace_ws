#!/bin/bash
# pi_set_clock.sh [ROBOT] : set the Pi's clock from this PC's, then print how far apart they are.
#
# For a network with no internet (the ipTIME router): the Pi cannot reach an NTP server and
# its clock is off after every boot (149 s on 2026-11-13); the offset must be under 0.05 s
# (tools/check_robot.sh). Starts tools/pc_time_server.py here if it is not running (it stays
# up until this PC reboots), has the Pi read the time from it and set its clock (the Pi asks
# for its sudo password once), and measures the offset three times. Run it after every boot
# of the Pi. If this PC's own clock is off, set that first (tools/ntp_now.py).
#   tools/pi_set_clock.sh                      # dd@turtlebot1.local
#   tools/pi_set_clock.sh dd@192.168.0.33
set -u
ROBOT=${1:-${ROBOT:-dd@turtlebot1.local}}
PORT=5123
HERE=$(cd "$(dirname "$0")" && pwd)
HOST=${ROBOT#*@}
PI_IP=$(getent ahostsv4 "$HOST" | awk 'NR==1{print $1}')
[ -n "$PI_IP" ] || { echo "cannot resolve $HOST (give the address: $0 dd@192.168.0.x)"; exit 1; }
# This PC's address on the network the Pi is on.
PC_IP=$(ip -4 route get "$PI_IP" | sed -n 's/.* src \([0-9.]*\).*/\1/p')
[ -n "$PC_IP" ] || { echo "no route to $PI_IP"; exit 1; }
if ! ss -ltn | grep -q ":$PORT "; then
  setsid nohup /usr/bin/python3 "$HERE/pc_time_server.py" $PORT > /dev/null 2>&1 < /dev/null &
  sleep 1
  ss -ltn | grep -q ":$PORT " || { echo "the time server did not start"; exit 1; }
  echo "time server started on $PC_IP:$PORT"
fi
ssh -t "$ROBOT" "sudo bash -c 'exec 3</dev/tcp/$PC_IP/$PORT && read -r t <&3 && date -s @\$t'" \
  || { echo "the Pi's clock was not set"; exit 1; }
echo "offset (Pi - PC, keep under 0.05 s):"
ssh -o BatchMode=yes "$ROBOT" "for k in 1 2 3; do exec 3</dev/tcp/$PC_IP/$PORT && read -r t <&3 && \
  awk -v p=\$(date +%s.%N) -v t=\$t 'BEGIN{printf \"  %+.3f s\\n\", p - t}'; exec 3<&-; sleep 0.3; done"
