#!/usr/bin/env bash
# =====================================================================
#  CENTAURUS session script: one entry point per mode (SD5.6, VR-1, FR-1, FR-2)
#
#    centaurus.sh setup  sim     first time on a machine: check, build our packages, generate the
#                                Clearpath sim setup; installs missing apt packages only after asking
#    centaurus.sh start  sim     Gazebo + Clearpath + MoveIt + our three nodes + operator heartbeat,
#                                in tmux; waits until the nodes are ready, then resets the base watchdog
#    centaurus.sh run    sim CMD send one command through the pipeline (see "run commands" below)
#    centaurus.sh status sim     what is running
#    centaurus.sh stop   sim     stop everything cleanly and clean up processes left behind
#    centaurus.sh verify sim|robot  one-run verification of the open requirements (2 Dec 2026):
#                                scripts/session/verify_requirements.py --help
#    centaurus.sh restart robot  restart only our three nodes on the robot, then reset (no e-stop
#                                check: that stays in 'start robot' and 'run robot estop-check')
#
#  Modes:
#    sim    Digital Twin only (Gazebo), on its own ROS domain (default 11, never 0) and
#           ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST: the sim can never talk to R100-0135.
#    robot  R100-0135 from the laptop VM on the lab router (domain 0): see robot_mode.sh and
#           README.md; every motion is shown and needs a typed "yes"; refused from park
#    twin   robot and RViz from the laptop VM - not yet (refused with the reason)
#
#  run commands (sim):
#    status                      task, arm and base status, arm joints in degrees
#    reset                       /centaurus/reset (also clears the latched base watchdog)
#    prepare                     sim start pose (all joints 0) -> transport via J3 90 deg (a direct
#                                goal is a J3 half turn, refused by ADR-011)
#    arm  transport|home         MoveArm to a named pose, 10 s
#    joints J1 .. J7 [SECONDS]   MoveArm joint goal in degrees (default 15 s, minimum 8 s)
#    base DX DY DYAW_DEG         MoveBase relative to the current pose (DX forward, DY left [m])
#    task X Y Z                  ExecuteTask, target in the task frame [m], tool axis down
#    test NAME [TRIALS]          scenario script centaurus_tests test_NAME --target sim
#    park SEQUENCE STEP          one park-pose step (scripts/lab/park_steps.py --target sim)
#
#  Environment (optional): CENTAURUS_WS (workspace), CENTAURUS_SIM_DOMAIN (default 11).
#  Logs: ~/centaurus-session-logs/. Nothing here may run from CI (CLAUDE.md §2).
# =====================================================================
set -uo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SELF="$REPO_DIR/scripts/session/centaurus.sh"
SIM_DOMAIN="${CENTAURUS_SIM_DOMAIN:-11}"
SESSION=centaurus-sim
LOG_DIR="$HOME/centaurus-session-logs"
OUR_PACKAGES=(centaurus_interfaces centaurus_tests centaurus_arm centaurus_base
              centaurus_coordinator centaurus_bringup)
SIM_ROS_PACKAGES=(clearpath_gz clearpath_manipulators clearpath_generator_gz moveit_ros_move_group
                  ros_gz_sim ros_gz_bridge gz_ros2_control)
READY_TIMEOUT_S=300

say()  { printf '%s\n' "$*"; }
step() { printf '\n== %s\n' "$*"; }
die()  { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

usage() { sed -n '3,33p' "$SELF" | sed -e 's/^#  \{0,1\}//' -e 's/^#$//'; }

# ---------------------------------------------------------------- environment
find_ws() {
  local d
  for d in ${CENTAURUS_WS:-} "$HOME/clearpath_ws" "$HOME/centaurus_lab_ws" "$HOME/centaurus_dev_ws"; do
    [ -n "$d" ] && [ -e "$d/src/centaurus_bringup" ] && { echo "$d"; return 0; }
  done
  return 1
}

ros_env() {
  # ros_env sim -> Jazzy + workspace, own domain, local discovery only
  [ "$SIM_DOMAIN" != "0" ] || die "CENTAURUS_SIM_DOMAIN=0 is the robot's domain: the sim needs its own"
  local ws
  ws="$(find_ws)" || die "no workspace with centaurus_bringup: run 'centaurus.sh setup sim' first"
  [ -f "$ws/install/setup.bash" ] || die "$ws is not built: run 'centaurus.sh setup sim'"
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/jazzy/setup.bash
  # shellcheck source=/dev/null
  source "$ws/install/setup.bash"
  set -u
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID="$SIM_DOMAIN"
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export CLEARPATH_CONFIG="$HOME/.ros/centaurus/clearpath_sim/robot.yaml"
}

cfg() {
  # cfg KEY [TARGET] -> value from the installed common.yaml + TARGET.yaml (sim | real, default sim)
  python3 - "$1" "${2:-sim}" <<'EOF'
import os, sys, yaml
from ament_index_python.packages import get_package_share_directory
share = os.path.join(get_package_share_directory('centaurus_bringup'), 'config')
merged = {}
def flat(d, p=''):
    for k, v in d.items():
        if isinstance(v, dict):
            flat(v, f'{p}{k}.')
        else:
            merged[f'{p}{k}'] = v
for name in ('common.yaml', f'{sys.argv[2]}.yaml'):
    with open(os.path.join(share, name)) as f:
        flat(yaml.safe_load(f)['/**']['ros__parameters'])
print(merged[sys.argv[1]])
EOF
}

# ---------------------------------------------------------------- setup
setup_sim() {
  step "system"
  grep -q 'VERSION_ID="24.04"' /etc/os-release || die "Ubuntu 24.04 needed (found: $(. /etc/os-release; echo "$PRETTY_NAME"))"
  [ -f /opt/ros/jazzy/setup.bash ] || die "ROS 2 Jazzy not installed. On a fresh machine run the full install: $REPO_DIR/setup.sh (it also runs apt upgrade; see its header)"
  say "Ubuntu 24.04, ROS 2 Jazzy: ok"

  step "packages"
  local missing_apt=() p
  command -v tmux >/dev/null || missing_apt+=(tmux)
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/jazzy/setup.bash
  set -u
  command -v colcon >/dev/null || missing_apt+=(ros-dev-tools)
  for p in "${SIM_ROS_PACKAGES[@]}"; do
    ros2 pkg prefix "$p" >/dev/null 2>&1 || missing_apt+=("ros-jazzy-${p//_/-}")
  done
  if [ ${#missing_apt[@]} -gt 0 ]; then
    say "missing: ${missing_apt[*]}"
    say "This installs ONLY these packages (no apt upgrade, CLAUDE.md §2):"
    say "  sudo apt install -y ${missing_apt[*]}"
    read -r -p "Install now? [y/N] " answer
    [ "$answer" = y ] || die "not installed; run the command above, then 'centaurus.sh setup sim' again"
    sudo apt-get update && sudo apt-get install -y "${missing_apt[@]}" || die "apt install failed"
  else
    say "tmux, colcon and the sim packages: ok"
  fi

  step "workspace"
  local ws
  if ! ws="$(find_ws)"; then
    say "No workspace with our packages found (looked in ~/clearpath_ws, ~/centaurus_lab_ws)."
    say "On a fresh machine the full install builds it: $REPO_DIR/setup.sh"
    die "workspace missing"
  fi
  say "workspace: $ws"
  for p in "$REPO_DIR"/packages/centaurus_*/; do
    p="${p%/}"
    local link="$ws/src/$(basename "$p")"
    if [ -L "$link" ] && [ "$(readlink -f "$link")" = "$(readlink -f "$p")" ]; then
      continue
    elif [ -e "$link" ]; then
      # never re-point an existing package: it may belong to another checkout on purpose
      say "note: $link -> $(readlink -f "$link") (not this checkout; built as it is)"
    else
      ln -s "$p" "$link" && say "linked $link -> $p"
    fi
  done

  step "build our packages"
  (cd "$ws" && colcon build --symlink-install --packages-select "${OUR_PACKAGES[@]}" \
     --event-handlers console_cohesion- 2>&1 | grep -E "Summary|Failed|error" ) || true
  [ -f "$ws/install/centaurus_bringup/share/centaurus_bringup/package.xml" ] || die "build failed"

  step "Clearpath sim setup"
  ros_env
  ros2 run centaurus_bringup clearpath_setup --generate >/dev/null 2>&1 \
    && say "generated $HOME/.ros/centaurus/clearpath_sim/" || die "clearpath_setup failed"
  mkdir -p "$LOG_DIR"
  say ""
  say "setup sim: done. Next: $SELF start sim"
}

# ---------------------------------------------------------------- start / stop
sim_running() { tmux has-session -t "$SESSION" 2>/dev/null; }

start_sim() {
  command -v tmux >/dev/null || die "tmux missing: run 'centaurus.sh setup sim'"
  if sim_running; then
    say "sim already running (tmux session $SESSION); status:"; status_sim; return 0
  fi
  ros_env
  mkdir -p "$LOG_DIR"
  local log; log="$LOG_DIR/sim_$(date +%Y%m%d_%H%M%S).log"
  ln -sfn "$log" "$LOG_DIR/sim_latest.log"
  step "starting the Digital Twin (domain $SIM_DOMAIN, local discovery only), log $log"
  tmux new-session -d -s "$SESSION" -n launch "$SELF _launch $log; exec bash"
  local t=0
  until grep -q "arm_interface ready" "$log" 2>/dev/null && grep -q "base_interface ready" "$log" 2>/dev/null; do
    if grep -qE "process has died|refuses to start" "$log" 2>/dev/null; then
      grep -E "process has died|refuses to start" "$log" | head -5
      die "a node died during start-up; see $log ('centaurus.sh stop sim' cleans up)"
    fi
    [ $t -ge $READY_TIMEOUT_S ] && die "not ready after ${READY_TIMEOUT_S} s; see $log"
    sleep 5; t=$((t + 5)); printf '.'
  done
  say " ready after about ${t} s"
  tmux new-window -t "$SESSION" -n heartbeat "$SELF _heartbeat; exec bash"
  sleep 3
  step "reset (the base watchdog latches at every start, SR-4)"
  run_sim reset
  step "status"
  status_sim
  say ""
  say "Next: $SELF run sim prepare   |   $SELF run sim task 0.865 0 0.619   |   $SELF stop sim"
}

_launch() {
  ros_env
  ros2 launch centaurus_bringup centaurus_sim.launch.py headless:=true 2>&1 | tee "$1"
}

_heartbeat() {
  ros_env
  local share; share="$(ros2 pkg prefix centaurus_bringup)/share/centaurus_bringup/config"
  ros2 run centaurus_coordinator operator_heartbeat --ros-args --params-file "$share/common.yaml"
}

stop_sim() {
  if sim_running; then
    step "stopping the Digital Twin"
    tmux send-keys -t "$SESSION:heartbeat" C-c 2>/dev/null
    tmux send-keys -t "$SESSION:launch" C-c 2>/dev/null
    local t=0
    while pgrep -u "$USER" -f "ros2 launch centaurus_bringup centaurus_sim" >/dev/null && [ $t -lt 40 ]; do
      sleep 2; t=$((t + 2)); printf '.'
    done
    say ""
    tmux kill-session -t "$SESSION" 2>/dev/null
  else
    say "no tmux session $SESSION"
  fi
  step "processes left behind (user $USER only)"
  # only sim processes: Gazebo, its bridges, MoveIt, our nodes, and every node in the sim namespace
  local pattern='gz sim|ros_gz_bridge|parameter_bridge|move_group|__ns:=/r100_0000|centaurus_(arm|base|coordinator)/lib/'
  local left; left="$(pgrep -u "$USER" -af "$pattern" | grep -v -e pgrep -e "$SELF" || true)"
  if [ -n "$left" ]; then
    say "$left" | cut -c1-120
    pgrep -u "$USER" -f "$pattern" | xargs -r kill 2>/dev/null; sleep 5
    pgrep -u "$USER" -f "$pattern" | xargs -r kill -9 2>/dev/null
    say "stopped"
  else
    say "none"
  fi
  (ros_env && ros2 daemon stop >/dev/null 2>&1) || true
  say "stop sim: done"
}

status_sim() {
  if sim_running; then say "tmux session $SESSION: running"; else say "tmux session $SESSION: not running"; return 0; fi
  ros_env
  ros_status sim
}

ros_status() {
  # ros_status sim|real -> task, arm, base status and arm joints, topic names from the config
  python3 - "$(cfg arm.joint_states_topic "$1")" "$(cfg arm.joint_prefix "$1")" \
    "$(cfg centaurus.arm_status_topic "$1")" "$(cfg centaurus.base_status_topic "$1")" \
    "$(cfg centaurus.task_status_topic "$1")" <<'EOF'
import math, sys, time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from centaurus_interfaces.msg import ArmStatus, BaseStatus, TaskStatus
joints_topic, prefix, arm_t, base_t, task_t = sys.argv[1:6]
names = [f'{prefix}joint_{i}' for i in range(1, 8)]
rclpy.init(); n = rclpy.create_node('centaurus_session_status'); got = {}; q = {}
def keep(k):
    return lambda m: got.setdefault(k, m)
def joints(m):
    q.update(zip(m.name, m.position))
n.create_subscription(JointState, joints_topic, joints, qos_profile_sensor_data)
n.create_subscription(ArmStatus, arm_t, keep('arm'), 10)
n.create_subscription(BaseStatus, base_t, keep('base'), 10)
n.create_subscription(TaskStatus, task_t, keep('task'), 10)
end = time.time() + 8
while time.time() < end and (len(got) < 3 or not all(k in q for k in names)):
    rclpy.spin_once(n, timeout_sec=0.2)
t, a, b = got.get('task'), got.get('arm'), got.get('base')
print(f'  task: {t.state} reset_required={t.reset_required} {t.message!r}' if t else '  task: no TaskStatus')
print(f'  arm:  in_transport_posture={a.in_transport_posture} moving={a.moving} last_error={a.last_error!r}' if a else '  arm: no ArmStatus')
print(f'  base: x={b.x:.3f} y={b.y:.3f} yaw={math.degrees(b.yaw):.1f} deg moving={b.moving} estop={b.estop} watchdog_tripped={b.watchdog_tripped}' if b else '  base: no BaseStatus')
if all(k in q for k in names):
    print('  joints [deg]: ' + ' '.join(f'J{i + 1} {math.degrees(q[k]):.1f}' for i, k in enumerate(names)))
else:
    print('  joints: no arm joint states')
rclpy.shutdown()
EOF
}

# ---------------------------------------------------------------- run
deg2rad_list() { python3 -c "import math,sys; print(', '.join(f'{math.radians(float(v)):.6f}' for v in sys.argv[1:]))" "$@"; }

run_sim() {
  local cmd="${1:-}"; shift || true
  [ -n "$cmd" ] || die "run sim needs a command: status | reset | arm | joints | base | task | test | park"
  if [ "$cmd" != status ]; then sim_running || die "sim not running: $SELF start sim"; fi
  ros_env
  case "$cmd" in
    status) status_sim ;;
    reset)
      ros2 service call "$(cfg centaurus.reset_service)" std_srvs/srv/Trigger 2>&1 | grep -oE "success=[A-Za-z]+|message='[^']*'" ;;
    prepare)
      say "J3 to 90 deg first (from the sim start pose a direct transport goal is a J3 half turn)"
      run_sim joints 0 0 90 0 0 0 0 10 && run_sim arm transport ;;
    arm)
      [ $# -eq 1 ] || die "usage: run sim arm transport|home"
      ros2 action send_goal "$(cfg centaurus.move_arm_action)" centaurus_interfaces/action/MoveArm \
        "{named_pose: $1, duration_s: 10.0}" 2>&1 | grep -E "success|reason|status" ;;
    joints)
      [ $# -eq 7 ] || [ $# -eq 8 ] || die "usage: run sim joints J1 J2 J3 J4 J5 J6 J7 [SECONDS] (degrees)"
      local dur="${8:-15}"
      ros2 action send_goal "$(cfg centaurus.move_arm_action)" centaurus_interfaces/action/MoveArm \
        "{named_pose: '', joint_positions: [$(deg2rad_list "${@:1:7}")], duration_s: $dur}" 2>&1 | grep -E "success|reason|status" ;;
    base)
      [ $# -eq 3 ] || die "usage: run sim base DX DY DYAW_DEG (relative to the current pose)"
      local goal
      goal="$(python3 - "$1" "$2" "$3" "$(cfg centaurus.base_status_topic)" <<'EOF'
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
)" || die "no base pose"
      say "MoveBase goal: $goal"
      ros2 action send_goal --feedback "$(cfg centaurus.move_base_action)" centaurus_interfaces/action/MoveBase "$goal" 2>&1 \
        | grep -E "success|reason|final_|error_m|status" ;;
    task)
      [ $# -eq 3 ] || die "usage: run sim task X Y Z (task frame, tool axis down)"
      ros2 action send_goal --feedback "$(cfg centaurus.execute_task_action)" centaurus_interfaces/action/ExecuteTask \
        "{target: {header: {frame_id: $(cfg centaurus.task_frame_id)}, pose: {position: {x: $1, y: $2, z: $3}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}" 2>&1 \
        | grep -E "state:|success|reason|position_error|orientation_error|status" ;;
    test)
      [ $# -ge 1 ] || die "usage: run sim test NAME [TRIALS]  (arm_poses, base_goals, task, cancel, parallel, soak)"
      local results; results="$LOG_DIR/results/$(date +%Y-%m-%d)"; mkdir -p "$results"
      ros2 run centaurus_tests "test_$1" --target sim --trials "${2:-10}" --results-dir "$results" ;;
    park)
      [ $# -eq 2 ] || die "usage: run sim park SEQUENCE STEP  (see scripts/lab/park_steps.py --check)"
      python3 "$REPO_DIR/scripts/lab/park_steps.py" --send "$1" "$2" --target sim ;;
    *) die "unknown run command '$cmd'" ;;
  esac
}

# ---------------------------------------------------------------- not yet
blocked_twin() {
  cat <<'EOF'
mode twin: not available yet. Open points:
  - S3 (ADR-008 safety review): MoveIt on R100-0135 runs with allow_trajectory_execution: True,
    so a MoveIt client could move the arm outside arm_interface; switch execution off first
  - no bridge from RViz to our actions yet (RViz tools are remapped to /shadow/rviz/ on purpose)
  - this laptop VM lacks kortex_description for the arm meshes (docs/2026-11-24_rviz_shadow.md)
Read-only view of the real robot today: ros2 launch centaurus_bringup shadow.launch.py target:=real
EOF
  exit 3
}

# ---------------------------------------------------------------- main
main() {
  local action="${1:-}" mode="${2:-}"
  case "$action" in
    _launch) shift; _launch "$@"; return ;;
    _heartbeat) _heartbeat; return ;;
    _robot_heartbeat)
      # shellcheck source=robot_mode.sh
      source "$REPO_DIR/scripts/session/robot_mode.sh"; _robot_heartbeat; return ;;
    ""|-h|--help|help) usage; return 0 ;;
  esac
  case "$mode" in
    sim) ;;
    robot)
      # shellcheck source=robot_mode.sh
      source "$REPO_DIR/scripts/session/robot_mode.sh"
      shift 2
      case "$action" in
        setup) setup_robot ;; start) start_robot ;; run) run_robot "$@" ;;
        status) status_robot ;; stop) stop_robot ;; restart) restart_robot ;;
        verify) robot_env; exec python3 "$REPO_DIR/scripts/session/verify_requirements.py" --target real "$@" ;;
        *) usage; die "unknown action '$action'" ;;
      esac
      return ;;
    twin) blocked_twin ;;
    *) usage; die "mode must be sim, robot or twin" ;;
  esac
  shift 2
  case "$action" in
    setup) setup_sim ;;
    start) start_sim ;;
    run) run_sim "$@" ;;
    status) status_sim ;;
    stop) stop_sim ;;
    verify) ros_env; exec python3 "$REPO_DIR/scripts/session/verify_requirements.py" --target sim "$@" ;;
    *) usage; die "unknown action '$action'" ;;
  esac
}

main "$@"
