#!/bin/bash
# L3 — Digital Twin scenarios on the simulation VM (VR-1, VR-2, NFR-2; docs/TESTING.md).
#
# One entry point, with or without GitHub Actions:
#   1. take a checkout of the commit to test (--src DIR, or --ref REF = git worktree of this repo),
#   2. build the six centaurus packages from scratch in a fresh workspace on top of the fixed underlay,
#   3. start the simulation headless in an isolated ROS domain and Gazebo partition,
#   4. run test_task (10 trials), test_cancel (10 trials), test_soak (30 min), all with --target sim,
#   5. stop everything (process group), verify that nothing is left,
#   6. write CSVs + one Markdown report named L3_<date>_<time>_<sha>_<PASS|FAIL>.md; exit 0 only on PASS.
#
# SIMULATION ONLY. This script never starts centaurus.launch.py target:=real, never a Kortex driver,
# never eps_kinova.launch.py, and never talks to a robot. The scenario target is fixed to "sim".
#
# Usage: scripts/l3/run_l3.sh [--ref main | --src DIR] [--out-base DIR] [--underlay DIR]
#        [--task-trials 10] [--cancel-trials 10] [--soak-minutes 30] [--scenarios task,cancel,soak]
#        [--domain 42] [--keep-work]
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REF=""; SRC=""
OUT_BASE="${L3_OUT_BASE:-$HOME/l3-results}"
UNDERLAY="${L3_UNDERLAY:-/home/eps/clearpath_ws/install}"
TASK_TRIALS=10; CANCEL_TRIALS=10; SOAK_MIN=30
SCENARIOS="task,cancel,soak"
DOMAIN="${L3_DOMAIN_ID:-42}"
READY_TIMEOUT_S=900
KEEP_WORK=0
PACKAGES="centaurus_interfaces centaurus_tests centaurus_arm centaurus_base centaurus_coordinator centaurus_bringup"

die() { echo "L3 REFUSED: $*" >&2; exit 2; }
is_int() { [[ "$1" =~ ^[0-9]+$ ]]; }

while [ $# -gt 0 ]; do
  case "$1" in
    --ref) REF="$2"; shift 2 ;;
    --src) SRC="$2"; shift 2 ;;
    --out-base) OUT_BASE="$2"; shift 2 ;;
    --underlay) UNDERLAY="$2"; shift 2 ;;
    --task-trials) TASK_TRIALS="$2"; shift 2 ;;
    --cancel-trials) CANCEL_TRIALS="$2"; shift 2 ;;
    --soak-minutes) SOAK_MIN="$2"; shift 2 ;;
    --scenarios) SCENARIOS="$2"; shift 2 ;;
    --domain) DOMAIN="$2"; shift 2 ;;
    --keep-work) KEEP_WORK=1; shift ;;
    -h|--help) sed -n '2,19p' "$0"; exit 0 ;;
    *) die "unknown argument '$1'" ;;
  esac
done

# ---- guards (simulation only, sane values) ----------------------------------------------------
for v in "$TASK_TRIALS" "$CANCEL_TRIALS" "$SOAK_MIN" "$DOMAIN"; do is_int "$v" || die "not a number: '$v'"; done
[ "$DOMAIN" -ge 1 ] && [ "$DOMAIN" -le 101 ] || die "ROS_DOMAIN_ID $DOMAIN outside 1..101 (0 is the robot domain)"
[[ "$SCENARIOS" =~ ^(task|cancel|soak)(,(task|cancel|soak))*$ ]] || die "--scenarios must list task, cancel, soak"
[ -f "$UNDERLAY/setup.bash" ] || die "underlay $UNDERLAY/setup.bash not found (or not readable)"
if pgrep -u "$(id -u)" -f "eps_kinova|kortex_bringup|kortex_driver" >/dev/null; then
  die "a Kinova / Kortex process is running for this user; L3 never runs next to hardware drivers"
fi

DATE="$(TZ=Europe/Paris date +%Y-%m-%d_%H%M)"
T0=$(date +%s)
WORK="$(mktemp -d "${TMPDIR:-/tmp}/l3_work_XXXXXX")"
WORKTREE=""; REPO=""
if [ -z "$SRC" ]; then
  REF="${REF:-main}"
  REPO="$(git -C "$SCRIPT_DIR" rev-parse --show-toplevel)" || die "not inside a git repository"
  git -C "$REPO" fetch -q origin 2>/dev/null || echo "note: git fetch failed, using local refs"
  if git -C "$REPO" rev-parse -q --verify "origin/$REF^{commit}" >/dev/null; then REV="origin/$REF"; else REV="$REF"; fi
  WORKTREE="$WORK/src"
  git -C "$REPO" worktree add -q --detach "$WORKTREE" "$REV" || die "cannot check out '$REF'"
  SRC="$WORKTREE"
else
  REF="${REF:-$(git -C "$SRC" rev-parse --abbrev-ref HEAD 2>/dev/null || echo '?')}"
fi
SHA="$(git -C "$SRC" rev-parse --short=7 HEAD)" || die "--src $SRC is not a git checkout"
for p in $PACKAGES; do [ -d "$SRC/packages/$p" ] || die "package $p missing in $SRC/packages"; done

PREFIX="L3_${DATE}_${SHA}"
OUT="$OUT_BASE/${PREFIX}_RUNNING"
mkdir -p "$OUT/logs" "$OUT/results"
META="$OUT/meta.env"
{
  echo "sha=$SHA"; echo "ref=$REF"; echo "date=$DATE"; echo "host=$(hostname)"; echo "domain=$DOMAIN"
} > "$META"

# ---- isolation -------------------------------------------------------------------------------
export ROS_DOMAIN_ID="$DOMAIN"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST      # Jazzy: rmw/discovery_options.h (checked 25 Nov)
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_PARTITION="l3_${SHA}_$$"                   # Gazebo transport ignores ROS_DOMAIN_ID
export GZ_IP=127.0.0.1
export ROS_LOG_DIR="$OUT/logs/ros"
export L3_RUN_MARK="$GZ_PARTITION"                   # every child inherits it: used by the leftover check
echo "gz_partition=$GZ_PARTITION" >> "$META"

SIM_PGID=""; MON_PID=""; SC_PID=""; FINISHED=0; READY=no

leftovers() {  # PIDs of this user's processes that carry this run's mark (except this shell)
  local p
  for p in $(pgrep -u "$(id -u)"); do
    [ "$p" = "$$" ] || [ "$p" = "$BASHPID" ] && continue
    case "$(cat /proc/$p/comm 2>/dev/null)" in pgrep|grep|cat|sleep|tr|ps) continue ;; esac
    { tr '\0' '\n' < "/proc/$p/environ"; } 2>/dev/null | grep -qx "L3_RUN_MARK=$L3_RUN_MARK" && echo "$p"
  done
}

stop_group() {  # SIGINT, then SIGTERM, then SIGKILL to a process group
  local g=$1 s
  [ -n "$g" ] || return 0
  for s in INT TERM KILL; do
    kill -"$s" -- "-$g" 2>/dev/null || return 0
    for _ in $(seq 1 30); do pgrep -g "$g" >/dev/null || return 0; sleep 1; done
  done
}

finish() {
  [ "$FINISHED" = 1 ] && return
  FINISHED=1
  set +e
  echo "== cleanup"
  if [ -n "$SC_PID" ] && kill -0 "$SC_PID" 2>/dev/null; then   # a scenario is still running
    echo "stopping the running scenario"
    stop_group "$SC_PID"                                       # timeout leads its own group
  fi
  [ -n "$MON_PID" ] && kill -INT "$MON_PID" 2>/dev/null && wait "$MON_PID" 2>/dev/null
  stop_group "$SIM_PGID"
  sleep 2
  local left; left="$(leftovers | tr '\n' ' ')"
  if [ -n "${left// }" ]; then
    echo "LEFTOVER processes after cleanup: $left"
    ps -o pid,pgid,cmd -p ${left// /,} > "$OUT/logs/leftovers.txt" 2>&1
    kill -KILL $left 2>/dev/null
    echo "cleanup=LEFTOVERS ($(echo $left | wc -w) processes, killed; see logs/leftovers.txt)" >> "$META"
  else
    echo "cleanup=clean" >> "$META"
  fi
  echo "ready=$READY" >> "$META"
  echo "duration_min=$(( ($(date +%s) - T0) / 60 ))" >> "$META"
  python3 "$SCRIPT_DIR/summarize.py" "$OUT" --prefix "$PREFIX" > "$OUT/logs/summary.log" 2>&1
  local verdict; verdict="$(tail -1 "$OUT/logs/summary.log")"
  [ "$verdict" = PASS ] || verdict=FAIL
  local final="$OUT_BASE/${PREFIX}_${verdict}"
  mv "$OUT" "$final" && OUT="$final"
  [ -n "$WORKTREE" ] && git -C "$REPO" worktree remove --force "$WORKTREE" 2>/dev/null
  [ "$KEEP_WORK" = 1 ] || rm -rf "$WORK"
  echo "== L3 $verdict: $OUT/${PREFIX}_${verdict}.md"
  if [ -n "${GITHUB_OUTPUT:-}" ]; then
    { echo "dir=$OUT"; echo "name=${PREFIX}_${verdict}"; echo "verdict=$verdict"; } >> "$GITHUB_OUTPUT"
  fi
  [ -n "${GITHUB_STEP_SUMMARY:-}" ] && cat "$OUT/${PREFIX}_${verdict}.md" >> "$GITHUB_STEP_SUMMARY"
  [ "$verdict" = PASS ] && exit 0 || exit 1
}
trap finish EXIT
trap 'echo "L3 interrupted"; echo "interrupted=yes" >> "$META"; exit 130' INT TERM

# ---- 1+2: fresh workspace, build -------------------------------------------------------------
echo "== L3 $PREFIX  (ref $REF, domain $DOMAIN, partition $GZ_PARTITION)"
# shellcheck disable=SC1091
set +u; source "$UNDERLAY/setup.bash"; set -u     # ROS setup scripts use unset variables
if [ -n "$(ros2 node list --no-daemon --spin-time 3 2>/dev/null)" ]; then
  die "ROS domain $DOMAIN is already in use on this machine (another L3 run?)"
fi
mkdir -p "$WORK/ws/src"
for p in $PACKAGES; do ln -s "$SRC/packages/$p" "$WORK/ws/src/$p"; done
TB=$(date +%s)
echo "== build ($PACKAGES)"
( cd "$WORK/ws" && colcon build --symlink-install --packages-select $PACKAGES \
    --allow-overriding $PACKAGES --event-handlers console_cohesion+ ) > "$OUT/logs/build.log" 2>&1 \
  || { echo "build FAILED, see logs/build.log"; echo "build=failed" >> "$META"; exit 1; }
echo "build_min=$(( ($(date +%s) - TB) / 60 ))" >> "$META"
# shellcheck disable=SC1091
set +u; source "$WORK/ws/install/setup.bash"; set -u
for p in $PACKAGES; do
  prefix="$(ros2 pkg prefix "$p")"
  [ "$prefix" = "$WORK/ws/install/$p" ] || { echo "package $p resolves to $prefix, not the fresh build"; exit 1; }
done

# ---- 3: simulation, readiness, RTF recorder --------------------------------------------------
echo "== start simulation (headless)"
TS=$(date +%s)
setsid bash -c 'echo $$ > "$0"; exec ros2 launch centaurus_bringup centaurus_sim.launch.py headless:=true rviz:=false' \
  "$OUT/logs/sim.pgid" > "$OUT/logs/sim.log" 2>&1 &
for _ in $(seq 1 20); do [ -s "$OUT/logs/sim.pgid" ] && break; sleep 0.5; done
SIM_PGID="$(cat "$OUT/logs/sim.pgid" 2>/dev/null)"
python3 "$SCRIPT_DIR/l3_monitor.py" rtf --out "$OUT/rtf.csv" > "$OUT/logs/rtf.log" 2>&1 &
MON_PID=$!
if python3 "$SCRIPT_DIR/l3_monitor.py" ready --timeout "$READY_TIMEOUT_S" > "$OUT/logs/ready.log" 2>&1; then
  READY=yes
else
  echo "simulation not ready, see logs/ready.log"; tail -3 "$OUT/logs/ready.log"; exit 1
fi
echo "ready_min=$(( ($(date +%s) - TS) / 60 ))" >> "$META"

# ---- 4: scenarios (target fixed to sim) ------------------------------------------------------
run_scenario() {  # name, wall-clock limit [s], args...
  local name=$1 limit=$2; shift 2
  local start end code
  echo "== $name $*"
  start=$(date +%s.%N)
  # In the background + wait, so that Ctrl+C / a cancelled job reaches the trap at once (bash runs
  # traps only between foreground commands); timeout forms its own process group (SC_PID = pgid).
  ( cd "$OUT" && exec timeout --signal=INT --kill-after=60 "$limit" \
      ros2 run centaurus_tests "$name" --target sim --results-dir "$OUT/results" "$@" ) \
    > "$OUT/logs/$name.log" 2>&1 &
  SC_PID=$!
  wait "$SC_PID"; code=$?
  SC_PID=""
  end=$(date +%s.%N)
  printf '%s\t%s\t%s\t%s\n' "$name" "$start" "$end" "$code" >> "$OUT/scenarios.tsv"
  echo "   exit $code"
  if ! pgrep -g "$SIM_PGID" -f "gz sim" >/dev/null; then echo "Gazebo is gone, stopping"; exit 1; fi
}
[[ ",$SCENARIOS," == *",task,"* ]]   && run_scenario test_task   3600 --trials "$TASK_TRIALS"
[[ ",$SCENARIOS," == *",cancel,"* ]] && run_scenario test_cancel 2400 --trials "$CANCEL_TRIALS"
[[ ",$SCENARIOS," == *",soak,"* ]]   && run_scenario test_soak   $(( SOAK_MIN * 60 + 900 )) --minutes "$SOAK_MIN"

exit 0   # finish() (EXIT trap) cleans up, summarises and sets the real exit code
