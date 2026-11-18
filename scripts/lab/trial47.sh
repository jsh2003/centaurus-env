#!/usr/bin/env bash
# Test 4.7 helper: one reliability trial over Ethernet (CENTAURUS).
# Usage: bash ~/trial47.sh <trial number 1-10>
# Odd trials drive forward, even trials drive back, so the robot stays in the box.
source /opt/ros/jazzy/setup.bash
N=${1:?usage: bash ~/trial47.sh <trial number>}
LOG=~/trials_47.csv
[ -f "$LOG" ] || echo "trial,time,ping_ok,robot_topics,direction,moved,stopped_alone,result,notes" > "$LOG"

echo "=== Trial $N ==="
if ! ip -4 addr show enp0s3 | grep -q 192.168.131.5; then
  sudo nmcli device set enp0s3 managed no
  sudo ip addr add 192.168.131.5/24 dev enp0s3
  sudo ip link set enp0s3 up
fi
if ping -c 3 -W 1 192.168.131.1 > /dev/null; then PING=yes; else PING=no; fi
echo "Ping robot: $PING"
ros2 daemon stop > /dev/null 2>&1; ros2 daemon start > /dev/null 2>&1
TOPICS=$(ros2 topic list --no-daemon --spin-time 5 | grep -c '^/r100_0135/')
echo "Robot topics seen from the VM: $TOPICS"
echo "Release the emergency stop and press the RESET button on the robot."
read -r -p "Press Enter when done... " _
echo "needs_reset: $(ros2 topic echo --once /r100_0135/platform/mcu/status/stop --field needs_reset | head -n1)"
if [ $((N % 2)) -eq 1 ]; then DIR=forward; VX=0.1; else DIR=backward; VX=-0.1; fi
echo "Next: drive $DIR about 20 cm. Two-person check, hand on the emergency stop."
read -r -p "Type GO and press Enter to move (anything else skips): " ans
if [ "${ans^^}" = "GO" ]; then
  timeout 15 ros2 topic pub -w 1 -r 10 -t 20 /r100_0135/cmd_vel geometry_msgs/msg/TwistStamped \
    "{header: {frame_id: base_link}, twist: {linear: {x: $VX, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}}" > /dev/null
  echo "Command finished. PRESS THE EMERGENCY STOP NOW."
else
  echo "Motion skipped."
fi
read -r -p "Did the robot move $DIR? (y/n) " MOVED
read -r -p "Did it stop by itself? (y/n) " STOPPED
read -r -p "Notes (Enter for none): " NOTES
if [ "$PING" = yes ] && [ "$TOPICS" -gt 0 ] && [ "${MOVED,,}" = y ] && [ "${STOPPED,,}" = y ]; then RES=Pass; else RES=Fail; fi
echo "$N,$(date +%H:%M:%S),$PING,$TOPICS,$DIR,$MOVED,$STOPPED,$RES,\"$NOTES\"" >> "$LOG"
echo "Trial $N: $RES (saved in $LOG)"
