#!/bin/bash
# Read-only checks for the RViz digital shadow (D4, AP-S1, FR-1): TF frames, QoS, real rates (laptop vs
# robot), clock offset, Wi-Fi link. Nothing is published and nothing moves.
#
# Run on the laptop VM on the lab router, workspace sourced, ROS_DOMAIN_ID=0:
#   bash scripts/lab/shadow_checks.sh            # writes ~/shadow_checks.txt
# Needs: ssh access robot@192.168.4.2 (key or password).
# Get it without copy-paste (copy-paste can eat the dollar signs):
#   git fetch origin d4-shadow-checks && git show origin/d4-shadow-checks:scripts/lab/shadow_checks.sh > ~/shadow_checks.sh
set -u
OUT="${HOME}/shadow_checks.txt"
ROBOT=robot@192.168.4.2
NS=/r100_0135
RB=(-r "/tf:=${NS}/tf" -r "/tf_static:=${NS}/tf_static")
RA=(-r "/tf:=${NS}/manipulators/tf" -r "/tf_static:=${NS}/manipulators/tf_static")
ON_ROBOT='source /opt/ros/jazzy/setup.bash;'

# Preflight: stop with a clear message instead of an empty report.
if ! command -v ros2 >/dev/null 2>&1; then
  echo "STOP: ros2 not found in this shell. Run: source /opt/ros/jazzy/setup.bash (and the workspace), then again."
  exit 1
fi
if [ "${ROS_DOMAIN_ID:-0}" != "0" ]; then
  echo "STOP: ROS_DOMAIN_ID=${ROS_DOMAIN_ID}; the robot is on domain 0."; exit 1
fi
if ! ping -c 3 -W 1 -q 192.168.4.2 >/dev/null 2>&1; then
  echo "STOP: robot 192.168.4.2 does not answer ping. Is it on and on CENTAURUS-LAB Wi-Fi? Is the laptop VM on the lab router?"
  ip -br a | grep -v '^lo'
  exit 1
fi

echo_tf() {  # $1 parent, $2 child, rest: remaps
  local parent=$1 child=$2; shift 2
  echo "-- ${parent} -> ${child} on ${2#/tf:=} (+ its tf_static)"
  timeout 8 ros2 run tf2_ros tf2_echo "${parent}" "${child}" --ros-args "$@" 2>&1 \
    | grep -m3 -E "At time|Translation|Invalid|not exist|does not exist|Could not" || echo "   (no answer in 8 s)"
}

hz() {  # $1 topic; prints the average and the min/max line
  echo "-- hz $1"
  timeout 12 ros2 topic hz "$1" --window 500 2>&1 | grep -E "average rate|min:" | tail -2
}

{
date -Iseconds
echo "== 1 frames"
echo_tf base_link default_mount "${RB[@]}"
echo_tf odom base_link "${RB[@]}"
echo_tf base_link arm_0_end_effector_link "${RB[@]}"      # does the PLATFORM tree carry the arm too?
echo_tf default_mount arm_0_base_link "${RA[@]}"
echo_tf default_mount arm_0_end_effector_link "${RA[@]}"
echo "platform URDF: arm_0_ matches $(ros2 topic echo ${NS}/robot_description --once --field data 2>/dev/null | grep -c 'arm_0_'), links $(ros2 topic echo ${NS}/robot_description --once --field data 2>/dev/null | grep -c '<link name=')"
echo "arm URDF:      arm_0_ matches $(ros2 topic echo ${NS}/manipulators/robot_description --once --field data 2>/dev/null | grep -c 'arm_0_'), links $(ros2 topic echo ${NS}/manipulators/robot_description --once --field data 2>/dev/null | grep -c '<link name=')"

echo "== 2 QoS (publishers)"
for t in tf tf_static robot_description manipulators/tf manipulators/tf_static manipulators/robot_description \
         platform/joint_states platform/odom/filtered; do
  echo "-- ${NS}/${t}"
  ros2 topic info -v "${NS}/${t}" --no-daemon 2>&1 | grep -E "^Node name|Reliability|Durability|Publisher count|Subscription count"
done

echo "== 3 rates on the LAPTOP (over Wi-Fi)"
for t in tf manipulators/tf platform/joint_states platform/odom/filtered; do hz "${NS}/${t}"; done
for t in manipulators/tf platform/joint_states; do
  echo "-- bw ${NS}/${t}"; timeout 12 ros2 topic bw "${NS}/${t}" 2>&1 | grep -E "B/s" | tail -1
done

echo "== 4 rates on the ROBOT (local, for comparison)"
ssh "${ROBOT}" "${ON_ROBOT} for t in tf manipulators/tf platform/joint_states platform/odom/filtered; do \
  echo \"-- hz ${NS}/\$t\"; timeout 12 ros2 topic hz ${NS}/\$t --window 500 2>&1 | grep -E 'average rate|min:' | tail -2; done"

echo "== 5 latency and clock"
ping -c 50 -i 0.2 -q 192.168.4.2 | tail -2
t0=$(date +%s.%N); r=$(ssh "${ROBOT}" date +%s.%N); t1=$(date +%s.%N)
awk -v a="$t0" -v r="$r" -v b="$t1" 'BEGIN { printf "robot - laptop = %+.3f s (+- %.3f s)\n", r - (a + b) / 2, (b - a) / 2 }'
echo "-- laptop timedatectl"; timedatectl | grep -E "synchronized|NTP|Time zone"
echo "-- robot timedatectl";  ssh "${ROBOT}" timedatectl | grep -E "synchronized|NTP|Time zone"
echo "-- robot time sync service (read only)"
ssh "${ROBOT}" 'systemctl is-active systemd-timesyncd chrony 2>/dev/null; timedatectl show-timesync 2>/dev/null | grep -E "ServerName|ServerAddress|SystemNTPServers|FallbackNTPServers"'
echo "-- stamp delay odom/filtered on the laptop (= Wi-Fi latency + clock offset)"
timeout 10 ros2 topic delay "${NS}/platform/odom/filtered" 2>&1 | grep -E "average delay|min:" | tail -2
echo "-- stamp delay odom/filtered on the robot (local, ~0)"
ssh "${ROBOT}" "${ON_ROBOT} timeout 10 ros2 topic delay ${NS}/platform/odom/filtered 2>&1 | grep -E 'average delay|min:' | tail -2"

echo "== 6 links"
echo "-- robot Wi-Fi as seen by the robot"; timeout 5 ros2 topic echo "${NS}/platform/wifi_connected" --once 2>&1 | head -2
echo "-- arm link from the robot (must be 0 % loss)"; ssh "${ROBOT}" 'ping -c 100 -i 0.2 -q 192.168.131.40 | tail -2'
date -Iseconds
} 2>&1 | tee "${OUT}"
echo "written: ${OUT}"
