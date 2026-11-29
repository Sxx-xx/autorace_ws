#!/bin/bash
# Network comparison: run once per network (phone tethering, router wired, router Wi-Fi) with the
# Pi's nodes running, then compare the outputs with `diff -y -W 170 a.txt b.txt`.
#   tools/wifi_compare.sh <label> <pi_ip> | tee /tmp/cmp_<label>.txt
# Needs the Pi's start_all.sh running. Reads topics for 14 s and pings 200 times; records
# nothing to disk. Takes about 40 s. Run it from a terminal with conda deactivated.
LABEL=${1:?label (tether | router-wired | router-wifi)}
PI=${2:?pi ip}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
source /opt/ros/jazzy/setup.bash 2>/dev/null
SSH="ssh -o BatchMode=yes -o ConnectTimeout=5 dd@$PI"

echo "===== $LABEL  $(date +%H:%M:%S) ====="
echo "--- laptop link"
IF=$(ip route get "$PI" | grep -o 'dev [^ ]*' | cut -d' ' -f2)
echo "interface: $IF"
if [ -d /sys/class/net/$IF/wireless ]; then
  iw dev "$IF" link 2>/dev/null | grep -E "SSID|freq|signal|bitrate"
else
  echo "wired, link $(cat /sys/class/net/$IF/speed 2>/dev/null) Mbit/s"
fi
echo "other interfaces up with an address (DDS would use them too; wired test: turn Wi-Fi off):"
ip -4 -br addr | grep -v -E "^(lo|$IF|virbr|docker)" | grep " UP " || echo "  none"

echo "--- Pi link"
$SSH '/usr/sbin/iw dev wlan0 link | grep -E "SSID|freq|signal|bitrate"' 2>&1
R0=$($SSH '/usr/sbin/iw dev wlan0 station dump | grep -E "tx retries|tx failed"' 2>/dev/null | tr -s ' \t' ' ' | tr '\n' ' ')

echo "--- ping Pi (200 x 20 ms): loss and latency"
ping -c 200 -i 0.02 -q "$PI" | tail -2

echo "--- topics (14 s; frame gap = time between frames, p95/max show stalls)"
ros2 daemon stop >/dev/null 2>&1
/usr/bin/python3 - <<'EOF'
import time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan
from nav_msgs.msg import Odometry
topics = [('/camera/image_raw/compressed', CompressedImage),
          ('/camera_lane/image_raw/compressed', CompressedImage),
          ('/scan', LaserScan), ('/odom', Odometry)]
rclpy.init(); n = Node('wifi_compare')
st = {t: ([], []) for t, _ in topics}
def cb(t):
    def f(m):
        st[t][0].append(time.time())
        st[t][1].append(len(m.data) if isinstance(m, CompressedImage) else 0)
    return f
for t, ty in topics:
    n.create_subscription(ty, t, cb(t), qos_profile_sensor_data)
end = time.time() + 14
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
for t, _ in topics:
    ts, sz = st[t]
    if len(ts) < 3:
        print(f'{t}: {len(ts)} frames (no data)'); continue
    gaps = sorted(b - a for a, b in zip(ts, ts[1:]))
    dur = ts[-1] - ts[0]
    line = (f'{t}: {len(ts)/dur:.1f} Hz, gap median {gaps[len(gaps)//2]*1000:.0f} ms, '
            f'p95 {gaps[int(len(gaps)*.95)]*1000:.0f} ms, max {gaps[-1]*1000:.0f} ms')
    if t.endswith('compressed'):
        line += f', {sum(sz)/len(ts)/1024:.1f} KB/frame, {sum(sz)/dur/1024:.0f} KB/s'
    print(line)
EOF

R1=$($SSH '/usr/sbin/iw dev wlan0 station dump | grep -E "tx retries|tx failed"' 2>/dev/null | tr -s ' \t' ' ' | tr '\n' ' ')
echo "--- Pi radio counters before -> after this run (more retries = worse air)"
echo "before: $R0"
echo "after:  $R1"

echo "--- clock offset (Pi minus laptop, s; ssh round trip included, so about +-0.05)"
T0=$(date +%s.%N); TP=$($SSH 'date +%s.%N'); T1=$(date +%s.%N)
python3 -c "print(round($TP - ($T0 + $T1) / 2, 3))"
