#!/usr/bin/env bash
# Test 4.7 helper: one reliability trial over Wi-Fi (CENTAURUS).
# Copy of trial47.sh for the router network: VM gets 192.168.4.x by DHCP, robot is 192.168.4.2.
# Usage: bash ~/trial47_wifi.sh <trial number 1-10>
# Odd trials drive forward, even trials drive back, so the robot stays in the box.
source /opt/ros/jazzy/setup.bash
N=${1:?usage: bash ~/trial47_wifi.sh <trial number>}
ROBOT_IP=192.168.4.2
LOG=~/trials_47_wifi.csv
[ -f "$LOG" ] || echo "trial,time,ping_ok,wait_s,rtt_avg_ms,robot_topics,direction,moved,stopped_alone,result,notes" > "$LOG"

echo "=== Wi-Fi trial $N ==="
echo "VM address: $(ip -4 -br addr show enp0s3 | awk '{print $3}')"
# Wait up to 120 s for the robot to appear on the Wi-Fi after power-on (no manual action)
PING=no; START=$SECONDS
while [ $((SECONDS - START)) -lt 120 ]; do
  if ping -c 1 -W 1 "$ROBOT_IP" > /dev/null 2>&1; then PING=yes; break; fi
  sleep 1
done
WAIT=$((SECONDS - START))
RTT=""
[ "$PING" = yes ] && RTT=$(ping -c 5 -W 1 "$ROBOT_IP" | awk -F'/' '/^rtt/ {print $5}')
echo "Ping robot: $PING (waited ${WAIT} s, avg RTT ${RTT:-n/a} ms)"
ros2 daemon stop > /dev/null 2>&1; ros2 daemon start > /dev/null 2>&1
TOPICS=$(ros2 topic list --no-daemon --spin-time 5 | grep -c '^/r100_0135/')
echo "Robot topics seen from the VM: $TOPICS (56 in the Ethernet series)"
if [ "$PING" != yes ] || [ "$TOPICS" -eq 0 ]; then
  echo "No connection to the robot: trial $N FAILS. Keep the emergency stop engaged."
  read -r -p "Notes (Enter for none): " NOTES
  echo "$N,$(date +%H:%M:%S),$PING,$WAIT,$RTT,$TOPICS,none,n,n,Fail,\"$NOTES\"" >> "$LOG"
  exit 0
fi
echo "Release the emergency stop and press the RESET button on the robot."
read -r -p "Press Enter when done... " _
echo "needs_reset: $(timeout 10 ros2 topic echo --once /r100_0135/platform/mcu/status/stop --field needs_reset | head -n1)"
if [ $((N % 2)) -eq 1 ]; then DIR=forward; VX=0.1; else DIR=backward; VX=-0.1; fi
echo "Next: drive $DIR about 20 cm. Two-person check, hand on the emergency stop."
read -r -p "Type GO and press Enter to move (anything else skips): " ans
if [ "${ans^^}" != "GO" ]; then
  echo "Motion skipped: NO command was sent. Engage the emergency stop. Logged as NotRun."
  echo "$N,$(date +%H:%M:%S),$PING,$WAIT,$RTT,$TOPICS,$DIR,-,-,NotRun,\"skipped at GO prompt\"" >> "$LOG"
  exit 0
fi
timeout 15 ros2 topic pub -w 1 -r 10 -t 20 /r100_0135/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {x: $VX, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}}" > /dev/null
echo "Command finished. PRESS THE EMERGENCY STOP NOW."
read -r -p "Did the robot move $DIR? (y/n) " MOVED
read -r -p "Did it stop by itself? (y/n) " STOPPED
read -r -p "Notes (Enter for none): " NOTES
if [ "${MOVED,,}" = y ] && [ "${STOPPED,,}" = y ]; then RES=Pass; else RES=Fail; fi
echo "$N,$(date +%H:%M:%S),$PING,$WAIT,$RTT,$TOPICS,$DIR,$MOVED,$STOPPED,$RES,\"$NOTES\"" >> "$LOG"
echo "Trial $N: $RES (saved in $LOG)"
