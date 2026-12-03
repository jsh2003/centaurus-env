# shellcheck shell=bash
# =====================================================================
#  CENTAURUS session script, mode robot (sourced by centaurus.sh; D7, SR-1, SR-3, SR-4, SR-6)
#
#  Runs on the laptop VM, bridged on the lab router (192.168.4.x), ROS domain 0 like R100-0135.
#  Our three nodes run on the robot (FR-1, tmux session "centaurus"); the laptop only sends
#  goals and the operator heartbeat (tmux session "centaurus-robot").
#
#    setup robot   network, SSH key, tmux, workspaces, commit on robot and laptop; deploys the
#                  current commit of this checkout to both, only after "y", with backups
#    start robot   preflight on the robot (0 % loss to the Kinova, both arm controllers active,
#                  arm pose), our software in tmux on the robot, heartbeat on the laptop,
#                  e-stop check with the safety person, reset
#    run robot ... status | reset | arm transport|home | base DX DY DYAW_DEG | task X Y Z |
#                  rest | wake | park SEQUENCE STEP | test NAME [TRIALS] | driver-restart
#                  (rest: transport -> pre-park, the rest pose before power-off; wake: back to
#                  transport. Both run the park steps validated on the robot on 1 Dec 2026, with
#                  one "yes" for the two 90-degree turns of the folded arm and one for the lift
#                  or fold. After every arm move the joints are compared with the goal, F1.)
#    status robot  network, processes on both sides, task / arm / base status
#    stop robot    stop the heartbeat and our software, check that nothing of ours publishes on
#                  the base input, print the shutdown steps (offers: stop clearpath-robot)
#
#  Guards: every motion command is printed and needs a typed "yes" (operator reads it aloud,
#  checker confirms, safety person at both e-stops). arm_pose.py refuses arm / base / task from
#  park, out-of-limit poses, named poses from anywhere but transport or home, and base / task
#  from anywhere but transport. No free joint goals on the robot (never run on hardware, FR-6
#  path check off). sudo on the robot is typed by you (ssh -t), never stored.
#  Environment: CENTAURUS_ROBOT (default robot@192.168.4.2), CENTAURUS_LAB_WS (~/centaurus_lab_ws).
# =====================================================================

ROBOT="${CENTAURUS_ROBOT:-robot@192.168.4.2}"
ROBOT_HOST="${ROBOT#*@}"
ROUTER_IP=192.168.4.1
KINOVA_IP=192.168.131.40
LAB_WS="${CENTAURUS_LAB_WS:-$HOME/centaurus_lab_ws}"
ROBOT_WS='~/centaurus_ws'
ROBOT_SESSION=centaurus
LAPTOP_SESSION=centaurus-robot
COMMIT_MARKER=.centaurus_commit
WAIT_DROPIN=/etc/systemd/system/clearpath-manipulators.service.d/wait-for-kinova.conf
BRINGUP_WAIT_S=240   # longest wait for both arm controllers after a (re)start of clearpath-robot
ARM_POSE="$REPO_DIR/scripts/session/arm_pose.py"

rsh()     { ssh -o BatchMode=yes -o ConnectTimeout=8 "$ROBOT" "$@"; }
rsh_tty() { ssh -t -o ConnectTimeout=8 "$ROBOT" "$@"; }

robot_env() {
  [ -f "$LAB_WS/install/setup.bash" ] || die "$LAB_WS not built: run 'centaurus.sh setup robot'"
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/jazzy/setup.bash
  # shellcheck source=/dev/null
  source "$LAB_WS/install/setup.bash"
  set -u
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
}

confirm_motion() {
  # confirm_motion "description" -> 0 only on a typed "yes"
  say ""
  say ">>> $1"
  say "    Operator reads it aloud, checker confirms, safety person at both e-stops."
  local answer; read -r -p "    Type yes to send: " answer
  [ "$answer" = yes ] || { say "not sent"; return 1; }
}

# ---------------------------------------------------------------- checks
check_network() {
  local addr; addr="$(ip -4 -br addr | awk '$3 ~ /^192\.168\.4\./ {print $1" "$3}')"
  [ -n "$addr" ] || die "no 192.168.4.x address: laptop cable on a router LAN port, VirtualBox adapter 1 Bridged on the Ethernet card (docs/ROBOT_LAB_GUIDE.md section 1)"
  say "laptop VM on the lab network: $addr"
  ping -c 2 -W 2 -q "$ROUTER_IP" >/dev/null || die "router $ROUTER_IP not reachable (VirtualBox bridge lost? Devices > Network > reconnect)"
  ping -c 2 -W 2 -q "$ROBOT_HOST" >/dev/null || die "robot $ROBOT_HOST not reachable (robot on, Wi-Fi up?)"
  say "router and robot reachable"
}

check_ssh() {
  rsh true 2>/dev/null || die "no SSH login without password to $ROBOT: run  ssh-copy-id $ROBOT"
  say "SSH to $ROBOT: ok"
}

robot_software_running() { rsh "pgrep -f 'centaurus_(arm|base|coordinator)/lib/' >/dev/null"; }

preflight() {
  # prints loss %, the controller states and the arm joints; sets PRE_LOSS, PRE_ACTIVE, PRE_JOINTS
  step "preflight on the robot"
  local out
  out="$(rsh "source /etc/clearpath/setup.bash >/dev/null 2>&1
    ping -c 100 -i 0.2 -q $KINOVA_IP | grep -oE '[0-9]+% packet loss'
    timeout 15 ros2 service call /r100_0135/manipulators/controller_manager/list_controllers controller_manager_msgs/srv/ListControllers 2>/dev/null | grep -oE \"name='[a-z_0-9]+'|state='[a-z]+'\" | paste - - | tr '\n' ';'
    echo")" || die "preflight over SSH failed"
  PRE_LOSS="$(printf '%s\n' "$out" | sed -n 1p | grep -oE '^[0-9]+')"
  local ctrl; ctrl="$(printf '%s\n' "$out" | sed -n 2p)"
  PRE_ACTIVE="$(printf '%s' "$ctrl" | grep -o "state='active'" | wc -l)"
  say "ping robot -> Kinova: ${PRE_LOSS:-?} % loss"
  say "arm controllers: ${ctrl:-none listed}"
  PRE_JOINTS="$(read_joints)"
  say "arm joints [deg]: ${PRE_JOINTS:-none}"
  [ -n "$PRE_JOINTS" ] && say "arm pose: $(python3 "$ARM_POSE" classify $PRE_JOINTS)"
}

read_joints() {
  # read_joints -> "J1 .. J7" in degrees from the laptop (empty if none)
  robot_env
  python3 - "$(cfg arm.joint_states_topic real)" "$(cfg arm.joint_prefix real)" <<'EOF' 2>/dev/null
import math, sys, time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
names = [f'{sys.argv[2]}joint_{i}' for i in range(1, 8)]
rclpy.init(); n = rclpy.create_node('centaurus_session_joints'); q = {}
n.create_subscription(JointState, sys.argv[1], lambda m: q.update(zip(m.name, m.position)),
                      qos_profile_sensor_data)
end = time.time() + 10
while time.time() < end and not all(k in q for k in names):
    rclpy.spin_once(n, timeout_sec=0.2)
if all(k in q for k in names):
    print(' '.join(f'{math.degrees(q[k]):.2f}' for k in names))
rclpy.shutdown()
EOF
}

guard() {
  # guard COMMAND [NAME] -> refuse unless arm_pose.py allows it from the measured pose
  # (from a pose other than transport / home it checks the direct path with the arm model)
  local joints; joints="$(read_joints)"
  [ -n "$joints" ] || die "no arm joint states: command NOT sent (driver running? run robot status)"
  local pose reason
  pose="$(python3 "$ARM_POSE" classify $joints)"
  reason="$(python3 "$ARM_POSE" allowed "$@" $joints)" || die "refused (arm pose $pose): $reason"
  if [ "$pose" = other ]; then
    say "arm pose other ($joints): direct path to ${2:-transport} checked with the arm model: OK"
  fi
}

# ---------------------------------------------------------------- setup / deploy
setup_robot() {
  step "network"; check_network
  step "SSH"; check_ssh
  step "tools"
  if ! command -v tmux >/dev/null; then
    say "tmux missing on the laptop VM. This installs only tmux (no apt upgrade):  sudo apt install -y tmux"
    local a; read -r -p "Install now? [y/N] " a
    [ "$a" = y ] || die "tmux needed"
    sudo apt-get install -y tmux || die "apt install failed"
  fi
  rsh 'command -v tmux >/dev/null' || die "tmux missing on the robot (ask the robot owner)"
  say "tmux on laptop and robot: ok"
  step "Kinova start-up wait (driver starts only after the arm has booted)"
  if rsh "cmp -s $WAIT_DROPIN /dev/stdin" < "$REPO_DIR/config/r100-0135_manipulators-wait-for-kinova.conf"; then
    say "installed: $WAIT_DROPIN"
  else
    say "missing or different: $WAIT_DROPIN (config/r100-0135_manipulators-wait-for-kinova.conf)."
    say "Without it the driver may connect while the Kinova boots: loss after every reboot (2 Dec)."
    local w; read -r -p "Install it now (you type the robot's sudo password; acts from the next driver start)? [y/N] " w
    if [ "$w" = y ]; then
      scp -q -o BatchMode=yes "$REPO_DIR/config/r100-0135_manipulators-wait-for-kinova.conf" "$ROBOT:~/wait-for-kinova.conf" \
        && rsh_tty "sudo mkdir -p $(dirname $WAIT_DROPIN) && sudo cp ~/wait-for-kinova.conf $WAIT_DROPIN && sudo systemctl daemon-reload && rm ~/wait-for-kinova.conf" \
        && say "installed; the next start of clearpath-manipulators waits for the Kinova" || say "not installed"
    fi
  fi
  step "workspaces and commits"
  local head here there
  head="$(git -C "$REPO_DIR" rev-parse --short HEAD)"
  here="$(cat "$LAB_WS/$COMMIT_MARKER" 2>/dev/null || echo unknown)"
  there="$(rsh "cat $ROBOT_WS/$COMMIT_MARKER 2>/dev/null || echo unknown")"
  say "this checkout: $head$(git -C "$REPO_DIR" diff --quiet HEAD 2>/dev/null || echo ' (local changes)')"
  say "laptop $LAB_WS: $here"
  say "robot  $ROBOT_WS: $there"
  if [ "$here" = "$head" ] && [ "$there" = "$head" ]; then
    say "robot and laptop run $head (FR-2): setup robot done. Next: $SELF start robot"
    return 0
  fi
  say "Robot and laptop must run the same commit (Jazzy ignores mismatching interface types)."
  local a; read -r -p "Deploy $head to the robot and the laptop now (old workspaces kept as backups)? [y/N] " a
  [ "$a" = y ] || { say "not deployed"; return 0; }
  deploy_robot "$head"
}

deploy_robot() {
  local head="$1"
  git -C "$REPO_DIR" diff --quiet HEAD || die "local changes in $REPO_DIR: commit or stash them first (the deploy must be a commit)"
  robot_software_running && die "our software runs on the robot: $SELF stop robot first"
  tmux has-session -t "$LAPTOP_SESSION" 2>/dev/null && die "the laptop heartbeat runs from $LAB_WS: $SELF stop robot first"
  local ts archive; ts="$(date +%Y%m%d_%H%M)"; archive="$HOME/centaurus-$head.tgz"
  step "archive $head"
  git -C "$REPO_DIR" archive --format=tar.gz -o "$archive" HEAD packages || die "git archive failed"
  scp -q -o BatchMode=yes "$archive" "$ROBOT:~/" || die "scp failed"
  step "robot: build (backup $ROBOT_WS -> ${ROBOT_WS}_backup_$ts)"
  rsh "set -e; [ -d $ROBOT_WS ] && mv $ROBOT_WS ${ROBOT_WS}_backup_$ts; mkdir -p $ROBOT_WS/src
    tar xzf ~/centaurus-$head.tgz -C $ROBOT_WS/src --strip-components=1
    cd $ROBOT_WS && source /opt/ros/jazzy/setup.bash && source ~/kortex_ws/install/setup.bash
    colcon build --parallel-workers 2 2>&1 | grep -E 'Summary|Failed'
    echo $head > $COMMIT_MARKER" || die "robot build failed (backup in ${ROBOT_WS}_backup_$ts)"
  step "laptop: build (backup $LAB_WS -> ${LAB_WS}_backup_$ts)"
  [ -d "$LAB_WS" ] && mv "$LAB_WS" "${LAB_WS}_backup_$ts"
  mkdir -p "$LAB_WS/src" && tar xzf "$archive" -C "$LAB_WS/src" --strip-components=1
  (cd "$LAB_WS" && set +u && source /opt/ros/jazzy/setup.bash && colcon build 2>&1 | grep -E 'Summary|Failed') \
    || die "laptop build failed"
  echo "$head" > "$LAB_WS/$COMMIT_MARKER"
  say "deployed $head to robot and laptop"
}

# ---------------------------------------------------------------- start / stop
driver_restart() {
  say "This restarts the Kinova driver on the robot (you type the robot's sudo password):"
  say "  sudo systemctl stop clearpath-manipulators; sudo systemctl start clearpath-manipulators"
  local a; read -r -p "Run it now? [y/N] " a
  [ "$a" = y ] || return 1
  rsh_tty 'sudo systemctl stop clearpath-manipulators && sleep 3 && sudo systemctl start clearpath-manipulators' || return 1
  bringup_wait
}

active_controllers() {
  # number of active controllers of the arm controller manager (0 if it does not answer)
  rsh "source /etc/clearpath/setup.bash >/dev/null 2>&1
    timeout 10 ros2 service call /r100_0135/manipulators/controller_manager/list_controllers controller_manager_msgs/srv/ListControllers 2>/dev/null | grep -o \"state='active'\" | wc -l" 2>/dev/null || echo 0
}

kinova_loss() {
  # kinova_loss N -> packet loss in % of N pings robot -> Kinova
  rsh "ping -c $1 -i 0.2 -q $KINOVA_IP | grep -oE '[0-9]+% packet loss' | grep -oE '^[0-9]+'" 2>/dev/null || echo 100
}

bringup_wait() {
  # Wait until clearpath-robot runs and both arm controllers are active (at most BRINGUP_WAIT_S).
  # Returns 1 if they are not active in time; the caller decides what to do.
  if ! rsh "systemctl is-active -q clearpath-robot"; then
    say "clearpath-robot is not running on the robot."
    local a; read -r -p "Start it now (you type the robot's sudo password)? [y/N] " a
    [ "$a" = y ] || return 1
    rsh_tty 'sudo systemctl start clearpath-robot' || return 1
  fi
  local t=0 n
  n="$(active_controllers)"
  if [ "${n:-0}" -lt 2 ]; then printf '    waiting for the bringup and both arm controllers (at most %s s) ' "$BRINGUP_WAIT_S"; fi
  while [ "${n:-0}" -lt 2 ] && [ $t -lt "$BRINGUP_WAIT_S" ]; do
    sleep 5; t=$((t + 5)); printf '.'; n="$(active_controllers)"
  done
  [ $t -gt 0 ] && echo " ${t} s"
  [ "${n:-0}" -ge 2 ]
}

kinova_recover() {
  # Arm link not ready after the bringup: find out whether the driver or the Kinova holds a stuck
  # session (2 Dec 2026, also 23 and 30 Nov) and walk through the fix. Returns 0 when the link is
  # ready (0 % loss, both controllers active), else 1.
  step "arm link recovery"
  say "1. Stop the Kinova driver and ping the arm without it (you type the robot's sudo password)."
  local a; read -r -p "Stop clearpath-manipulators now? [y/N] " a
  [ "$a" = y ] || return 1
  rsh_tty 'sudo systemctl stop clearpath-manipulators' || return 1
  local loss; loss="$(kinova_loss 100)"
  say "ping robot -> Kinova WITHOUT driver: $loss % loss"
  if [ "$loss" = 0 ]; then
    say "the stuck session was in the driver (F8): starting it again"
    rsh_tty 'sudo systemctl start clearpath-manipulators' || return 1
    bringup_wait || return 1
    [ "$(kinova_loss 100)" = 0 ]; return
  fi
  say "Loss without any driver: the Kinova itself holds a stuck session (2 Dec, 30 Nov, 23 Nov)."
  say "Fix: Kinova power cycle with clearpath-robot stopped. The Kinova has no brakes: switched off, the arm drops."
  read -r -p "Is the arm supported (rest pose on the pad, or held)? [y/N] " a
  [ "$a" = y ] || { say "support the arm first (run robot rest needs the driver: hold it or lay it on the pad by the team)"; return 1; }
  read -r -p "Safety person: press the Ridgeback e-stop, then Enter. " a
  rsh_tty 'sudo systemctl stop clearpath-robot' || return 1
  read -r -p "Switch the Kinova OFF, wait 10 s, switch it ON, wait for a steady green LED, then Enter. " a
  local try
  for try in 1 2 3; do
    loss="$(kinova_loss 50)"; say "ping robot -> Kinova, no driver (try $try): $loss % loss"
    [ "$loss" = 0 ] && break
    sleep 10
  done
  [ "$loss" = 0 ] || { say "still loss after a power cycle: reseat the Ethernet cable at the Kinova base, another Netgear port (F9, 1 Dec)"; return 1; }
  say "Kinova link clean: starting clearpath-robot (the driver now meets a booted arm)"
  rsh_tty 'sudo systemctl start clearpath-robot' || return 1
  bringup_wait || return 1
  [ "$(kinova_loss 100)" = 0 ]
}

start_robot() {
  check_network; check_ssh
  command -v tmux >/dev/null || die "tmux missing: $SELF setup robot"
  step "robot bringup"
  bringup_wait && say "clearpath-robot running, both arm controllers active" \
    || say "arm controllers not active after the wait"
  preflight
  if [ "${PRE_LOSS:-100}" != 0 ] || [ "${PRE_ACTIVE:-0}" -lt 2 ]; then
    say "Arm link not ready (loss ${PRE_LOSS:-?} %, ${PRE_ACTIVE:-0} of 2 controllers active)."
    kinova_recover || die "arm link not ready: not started (docs/ROBOT_LAB_GUIDE.md section 2)"
    preflight
    [ "${PRE_LOSS:-100}" = 0 ] && [ "${PRE_ACTIVE:-0}" -ge 2 ] || die "arm link still not ready: power-cycle the Kinova with clearpath-robot stopped (runbook 5.3). If the loss stays with every driver stopped (1 Dec: 10-19 % in bursts), power off, reseat the Ethernet cable at the Kinova base and use another Netgear port"
  fi
  local pose=unknown; [ -n "${PRE_JOINTS:-}" ] && pose="$(python3 "$ARM_POSE" classify $PRE_JOINTS)"
  case "$pose" in
    park) say "NOTE: the arm is in park or pre-park: arm, base and task commands will be refused. From pre-park (or the pose it settled into on the pad): $SELF run robot wake" ;;
    out_of_limits) say "WARNING: a joint is beyond its software limit: no arm command; the arm owner moves it back with the driver stopped." ;;
    other) say "NOTE: arm pose not transport / home: named poses will be refused (runbook 5.4)." ;;
  esac
  step "our software on the robot (tmux session $ROBOT_SESSION)"
  launch_software
  step "operator heartbeat on the laptop (tmux session $LAPTOP_SESSION)"
  if tmux has-session -t "$LAPTOP_SESSION" 2>/dev/null; then say "already running"; else
    tmux new-session -d -s "$LAPTOP_SESSION" -n heartbeat "$SELF _robot_heartbeat; exec bash"; sleep 3; say "started"
  fi
  step "e-stop check (runbook 5.7, mandatory)"
  estop_check || die "e-stop check failed: no motion until the cause is found"
  step "status"
  robot_env; ros_status real
  say ""
  say "Next: $SELF run robot status   |   $SELF run robot arm transport   |   $SELF stop robot"
}

launch_software() {
  # start our three nodes in the robot tmux session (kept if already running) and wait until ready
  if robot_software_running; then
    say "already running: kept"
  else
    local log; log="~/centaurus_launch_$(date +%Y%m%d_%H%M%S).log"
    rsh "tmux new-session -d -s $ROBOT_SESSION \"bash -c 'source /opt/ros/jazzy/setup.bash && source ~/kortex_ws/install/setup.bash && source $ROBOT_WS/install/setup.bash && export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp && ros2 launch centaurus_bringup centaurus.launch.py target:=real mount:=attached rviz:=false 2>&1 | tee $log; exec bash'\"" \
      || die "could not start tmux on the robot (session $ROBOT_SESSION already there? run robot status)"
    local t=0
    until rsh "grep -q 'arm_interface ready' $log && grep -q 'base_interface ready' $log" 2>/dev/null; do
      rsh "grep -qE 'process has died|refuses to start' $log" 2>/dev/null && { rsh "grep -E 'process has died|refuses to start' $log | head -5"; die "a node died on the robot; log $log there"; }
      [ $t -ge 90 ] && die "not ready after 90 s; log $log on the robot"
      sleep 3; t=$((t + 3)); printf '.'
    done
    say " ready (log $log on the robot)"
  fi
}

restart_robot() {
  # restart only our three nodes (after R7c / R7d kill one of them), then the operator reset.
  # Agreed 2 Dec (Hof): no e-stop check here; the full check stays in 'start robot' at the start
  # of the session and 'run robot estop-check' at its end (SR-1).
  check_network; check_ssh
  step "stop our software on the robot (clearpath-robot keeps running)"
  rsh "tmux send-keys -t $ROBOT_SESSION C-c 2>/dev/null; for i in \$(seq 1 15); do pgrep -f 'centaurus_(arm|base|coordinator)/lib/' >/dev/null || break; sleep 1; done; pkill -9 -f 'centaurus_(arm|base|coordinator)/lib/' 2>/dev/null; tmux kill-session -t $ROBOT_SESSION 2>/dev/null; true"
  step "start our software again"
  launch_software
  robot_env
  step "operator reset (clears STOP and the latched base watchdog)"
  local t=0 out=''
  until out="$(timeout 15 ros2 service call "$(cfg centaurus.reset_service real)" std_srvs/srv/Trigger 2>&1 | grep -oE "success=[A-Za-z]+|message='[^']*'" | tr '\n' ' ')"; [ "${out#success=True}" != "$out" ]; do
    [ $t -ge 30 ] && { say "reset not accepted: $out"; return 1; }
    sleep 3; t=$((t + 3))
  done
  say "$out"
}

_robot_heartbeat() {
  robot_env
  ros2 run centaurus_coordinator operator_heartbeat --ros-args \
    --params-file "$LAB_WS/install/centaurus_bringup/share/centaurus_bringup/config/common.yaml"
}

estop_value() {
  # true | false (lower case whatever ros2 topic echo prints), empty if no BaseStatus
  timeout 10 ros2 topic echo "$(cfg centaurus.base_status_topic real)" --once --field estop 2>/dev/null \
    | head -1 | tr '[:upper:]' '[:lower:]' | tr -d ' '
}

estop_check() {
  robot_env
  local a v t
  read -r -p "Safety person: press the Ridgeback e-stop now, then Enter. " a
  t=0; v="$(estop_value)"
  while [ "$v" != true ] && [ $t -lt 20 ]; do sleep 1; t=$((t + 1)); v="$(estop_value)"; done
  [ "$v" = true ] || { say "BaseStatus never showed estop: true (got '${v:-nothing}')"; return 1; }
  say "e-stop reached our software (estop: true)"
  read -r -p "Release the e-stop and press the robot's reset button, then Enter. " a
  t=0; v="$(estop_value)"
  while [ "$v" != false ] && [ $t -lt 20 ]; do sleep 1; t=$((t + 1)); v="$(estop_value)"; done
  [ "$v" = false ] || { say "estop still '${v:-nothing}' after release"; return 1; }
  say "released (estop: false)"
  run_robot reset
}

stop_robot() {
  step "operator heartbeat on the laptop"
  if tmux has-session -t "$LAPTOP_SESSION" 2>/dev/null; then
    tmux send-keys -t "$LAPTOP_SESSION" C-c; sleep 2; tmux kill-session -t "$LAPTOP_SESSION"; say "stopped"
  else say "not running"; fi
  step "our software on the robot"
  if rsh true 2>/dev/null; then
    rsh "tmux send-keys -t $ROBOT_SESSION C-c 2>/dev/null; for i in \$(seq 1 15); do pgrep -f 'centaurus_(arm|base|coordinator)/lib/' >/dev/null || break; sleep 2; done; tmux kill-session -t $ROBOT_SESSION 2>/dev/null; pgrep -af 'centaurus_(arm|base|coordinator)/lib/' | cut -c1-100 || echo 'no CENTAURUS process left'"
    step "base input"
    robot_env
    local pubs; pubs="$(timeout 15 ros2 topic info "$(cfg base.cmd_vel_topic real)" 2>/dev/null | grep -oE 'Publisher count: [0-9]+')"
    say "$(cfg base.cmd_vel_topic real): ${pubs:-no answer}"
  else
    say "robot not reachable: check its tmux session '$ROBOT_SESSION' on site"
  fi
  step "shutdown steps (docs/ROBOT_LAB_GUIDE.md section 7, runbook 8)"
  say "  1. arm at rest: '$SELF run robot rest' (pre-park, pad under the wrist) before 'stop robot', or transport with a pad"
  say "  2. safety person presses the Ridgeback e-stop"
  say "  3. stop clearpath-robot BEFORE the Kinova goes off (abrupt driver ends were followed by packet loss)"
  local a; read -r -p "Run 'sudo systemctl stop clearpath-robot' on the robot now? [y/N] " a
  [ "$a" = y ] && rsh_tty 'sudo systemctl stop clearpath-robot' && say "clearpath-robot stopped"
  say "  4. pad under the arm, Kinova off, then the Ridgeback off; check every stop; close the session record"
}

status_robot() {
  check_network; check_ssh
  step "processes"
  say "robot: $(rsh "pgrep -f 'centaurus_(arm|base|coordinator)/lib/' | wc -l") of 3 CENTAURUS nodes; tmux: $(rsh "tmux ls 2>/dev/null | cut -d: -f1 | tr '\n' ' '")"
  say "laptop heartbeat: $(tmux has-session -t "$LAPTOP_SESSION" 2>/dev/null && echo running || echo 'not running')"
  step "status"
  robot_env; ros_status real
  local j; j="$(read_joints)"; [ -n "$j" ] && say "  arm pose: $(python3 "$ARM_POSE" classify $j)"
}

# ---------------------------------------------------------------- arrival and rest pose
arm_arrived() {
  # arm_arrived NAME -> 0 if the measured joints are within 2 deg of the named pose. F1 (26 Nov,
  # 1 Dec): the controller reports success at the end of the trajectory time even when the
  # Kinova is in fault or ignores the goal, so SUCCEEDED alone is not trusted.
  sleep 1
  local joints; joints="$(read_joints)"
  [ -n "$joints" ] || { say "no arm joint states after the move: arrival NOT confirmed. Stop."; return 1; }
  python3 "$ARM_POSE" arrived "$1" $joints && return 0
  say "STOP: the arm is not at $1, whatever the action result said (F1). Ridgeback e-stop, check the"
  say "Kinova LED (red = fault: $SELF run robot driver-restart cleared it on 1 Dec), no further motion."
  return 1
}

park_step() {
  # park_step SEQUENCE STEP: one step of scripts/lab/park_steps.py, already confirmed with
  # confirm_motion. park_steps.py still checks the start pose and the arrival (2 deg) and exits
  # 1 on any problem; its own prompt gets the "yes" that was typed for this stage.
  say "--- park step $1 $2"
  printf 'yes\n' | python3 "$REPO_DIR/scripts/lab/park_steps.py" --send "$1" "$2" --target real
}

rest_robot() {
  # transport -> t1 (J1 90) -> t2 (J1 179) -> pre-park; validated on R100-0135 on 1 Dec 2026
  local joints pose; joints="$(read_joints)"
  [ -n "$joints" ] || die "no arm joint states: nothing sent"
  pose="$(python3 "$ARM_POSE" classify $joints)"
  [ "$pose" = transport ] || die "rest starts from transport (arm pose $pose): $SELF run robot arm transport first"
  confirm_motion "rest 1/2: the folded arm turns on its base, J1 0 -> 90 -> 179 (two MoveArm joint goals of 15 s); nobody within reach" || return 1
  park_step shutdown t1 && park_step shutdown t2 || die "rest stopped after a failed step: nothing more sent"
  confirm_motion "rest 2/2: the arm lowers to pre-park over the deck behind its base, wrist a few cm above the plate (15 s); deck clear?" || return 1
  park_step shutdown prepark || die "rest stopped: pre-park not confirmed"
  say "pre-park reached. Pad under the wrist WITHOUT pushing the arm (the wrist housing is only 1-2 cm above"
  say "the plate), then $SELF stop robot and power off: the arm settles slowly onto the pad."
}

wake_robot() {
  # pre-park (or the pose the arm settled into on the pad) -> t2 -> t1 -> transport
  confirm_motion "wake 1/2: the arm lifts from pre-park and folds, J1 stays at 179 (15 s); take the pad away afterwards" || return 1
  park_step startup prepark-back || die "wake stopped: nothing more sent (park_steps.py printed why)"
  confirm_motion "wake 2/2: the folded arm turns on its base, J1 179 -> 90 -> 0, ending in transport (two goals of 15 s); nobody within reach" || return 1
  park_step startup t2-back && park_step startup t1-back || die "wake stopped after a failed step: nothing more sent"
  ros_status real
}

# ---------------------------------------------------------------- bounded action client
bounded_goal() {
  # bounded_goal SECONDS PATTERN COMMAND...: run an action client, show the lines matching
  # PATTERN, and stop the client after SECONDS or on Ctrl+C. Lab 2 Dec (R7a): after a link loss
  # 'ros2 action send_goal' waited forever and ignored Ctrl+C. Stopping the client never moves
  # or stops the robot: task_server and base_interface keep their own state (run robot status).
  local t="$1" pattern="$2"; shift 2
  ( exec "$@" 2>&1 ) > >(grep --line-buffered -E "$pattern") &
  local pid=$! waited=0 rc=0
  trap "kill -KILL $pid 2>/dev/null; say 'client stopped (Ctrl+C); the robot keeps its own state: $SELF run robot status'" INT TERM
  while kill -0 "$pid" 2>/dev/null; do
    sleep 1; waited=$((waited + 1))
    if [ "$waited" -ge "$t" ]; then
      kill -KILL "$pid" 2>/dev/null
      say "no result after $t s: client stopped; the robot keeps its own state: $SELF run robot status"
      break
    fi
  done
  wait "$pid" 2>/dev/null || rc=$?
  trap - INT TERM
  sleep 0.2  # let grep print the last lines
  return "$rc"
}

# ---------------------------------------------------------------- run
run_robot() {
  local cmd="${1:-}"; shift || true
  [ -n "$cmd" ] || die "run robot needs a command: status | reset | arm | base | task | rest | wake | park | test | driver-restart | estop-check"
  case "$cmd" in
    status) status_robot; return ;;
    driver-restart) kinova_recover; preflight; return ;;
  esac
  robot_env
  case "$cmd" in
    estop-check)
      check_network; check_ssh; estop_check ;;
    reset)
      ros2 service call "$(cfg centaurus.reset_service real)" std_srvs/srv/Trigger 2>&1 | grep -oE "success=[A-Za-z]+|message='[^']*'" ;;
    arm)
      [ $# -eq 1 ] && { [ "$1" = transport ] || [ "$1" = home ]; } || die "usage: run robot arm transport|home"
      guard arm "$1"
      [ "$1" = home ] && say "NOTE (1 Dec): the Kinova faulted twice near home in home <-> transport (10 s); watch the LED."
      confirm_motion "MoveArm $1 in 10 s on $(cfg centaurus.move_arm_action real)" || return 1
      bounded_goal "${ARM_GOAL_TIMEOUT_S:-60}" "success|reason|status|position" \
        ros2 action send_goal "$(cfg centaurus.move_arm_action real)" centaurus_interfaces/action/MoveArm \
        "{named_pose: $1, duration_s: 10.0}"
      arm_arrived "$1" ;;
    base)
      [ $# -eq 3 ] || die "usage: run robot base DX DY DYAW_DEG (relative to the current pose)"
      guard base
      local goal
      goal="$(python3 - "$1" "$2" "$3" "$(cfg centaurus.base_status_topic real)" <<'EOF'
import math, sys, time, rclpy
from centaurus_interfaces.msg import BaseStatus
dx, dy, dyaw = float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3]))
rclpy.init(); n = rclpy.create_node('centaurus_session_pose'); got = []
n.create_subscription(BaseStatus, sys.argv[4], got.append, 10)
end = time.time() + 8
while not got and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
if not got:
    sys.exit('no BaseStatus: goal NOT sent')
b = got[0]; c, s = math.cos(b.yaw), math.sin(b.yaw)
print(f'{{frame_id: {b.header.frame_id}, x: {b.x + c*dx - s*dy:.4f}, y: {b.y + s*dx + c*dy:.4f}, yaw: {b.yaw + dyaw:.4f}}}')
EOF
)" || die "no base pose: goal NOT sent"
      confirm_motion "MoveBase $1 m forward, $2 m left, $3 deg (goal $goal), max 0.1 m/s; robot on blocks?" || return 1
      bounded_goal "${BASE_GOAL_TIMEOUT_S:-120}" "success|reason|final_|error_m|status" \
        ros2 action send_goal --feedback "$(cfg centaurus.move_base_action real)" centaurus_interfaces/action/MoveBase "$goal" ;;
    task)
      [ $# -eq 3 ] || die "usage: run robot task X Y Z (task frame, tool axis down)"
      guard task
      confirm_motion "ExecuteTask to ($1, $2, $3) in the task frame: arm -> transport, base, arm -> target" || return 1
      bounded_goal "${TASK_GOAL_TIMEOUT_S:-180}" "state:|success|reason|position_error|orientation_error|status" \
        ros2 action send_goal --feedback "$(cfg centaurus.execute_task_action real)" centaurus_interfaces/action/ExecuteTask \
        "{target: {header: {frame_id: $(cfg centaurus.task_frame_id real)}, pose: {position: {x: $1, y: $2, z: $3}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}" ;;
    rest)
      [ $# -eq 0 ] || die "usage: run robot rest"
      rest_robot ;;
    wake)
      [ $# -eq 0 ] || die "usage: run robot wake"
      wake_robot ;;
    park)
      [ $# -eq 2 ] || die "usage: run robot park SEQUENCE STEP (python3 scripts/lab/park_steps.py --check)"
      say "park steps: validated with the team only (runbook 8.1); park_steps.py checks the start pose and asks again"
      python3 "$REPO_DIR/scripts/lab/park_steps.py" --send "$1" "$2" --target real ;;
    test)
      [ $# -ge 1 ] || die "usage: run robot test NAME [TRIALS]"
      guard base
      confirm_motion "scenario test_$1 --target real, ${2:-10} trials (it moves; it asks for external measurements)" || return 1
      local results; results="$LOG_DIR/results/$(date +%Y-%m-%d)"; mkdir -p "$results"
      ros2 run centaurus_tests "test_$1" --target real --trials "${2:-10}" --results-dir "$results" ;;
    joints)
      die "free joint goals are not allowed on the robot (never run on hardware; FR-6 path check off). Use park steps or named poses." ;;
    *) die "unknown run command '$cmd'" ;;
  esac
}
