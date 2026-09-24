#!/usr/bin/env bash
# =====================================================================
#  CENTAURUS environment setup — ROS 2 Jazzy on Ubuntu 24.04 (x86_64)
#
#  Rebuilds the simulation environment of the spring 2026 handover VM
#  from this repository on a fresh Ubuntu 24.04 host. Every step that
#  was needed is in this file; nothing is meant to be typed by hand.
#
#  Usage:
#    ./setup.sh              run all steps in order
#    ./setup.sh STEP...      run only the named steps (see STEPS below)
#    ./setup.sh --list       list the steps
#
#  Run as the normal user (not root). sudo is invoked where needed.
#  Every run is logged, with per-step timings, to ~/centaurus-setup-logs/.
#  Steps are idempotent: re-running a finished step is safe.
#
#  Scope: simulation only. Nothing here touches real hardware, and the
#  real-Kinova tutorial patch in patches/ is deliberately not applied.
# =====================================================================
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_DISTRO=jazzy
WS="$HOME/clearpath_ws"
CLEARPATH_DIR="$HOME/clearpath"
HANDOVER_WS="$HOME/clearpath_ws_handover"
WS_MARKER="$WS/.centaurus-setup"

# ros-apt-source release that configures the ROS 2 apt repository and
# signing key. Upstream docs fetch "latest" from the GitHub API; it is
# pinned here so that two runs of this script configure the same thing.
# 1.3.0 was the latest release on 2026-09-24.
ROS_APT_SOURCE_VERSION=1.3.0

# Build parallelism. --parallel-workers limits concurrent packages;
# MAKEFLAGS limits compiler jobs inside each package (colcon-cmake
# otherwise uses one job per CPU). 2 x 2 compile jobs keeps the MoveIt
# build inside 8 GB RAM + 8 GB swap.
COLCON_WORKERS=2
MAKE_JOBS=2

# Apt packages beyond ros-jazzy-desktop. eps_bringup declares no run
# dependencies in its package.xml, so rosdep cannot find these; they are
# taken from what eps_sim.launch.py includes and from the handover
# setup guide (names corrected, see docs/, recovery log §3.7).
# All names verified against the ROS noble amd64 index on 2026-09-24.
ROS_APT_PACKAGES=(
  ros-dev-tools                          # colcon, vcstool, rosdep
  ros-jazzy-desktop
  ros-jazzy-clearpath-simulator          # clearpath_gz (Gazebo Harmonic)
  ros-jazzy-clearpath-nav2-demos         # localization + nav2 launch files
  ros-jazzy-nav2-bringup
  ros-jazzy-topic-tools                  # cmd_vel relay in eps_sim.launch.py
  ros-jazzy-clearpath-msgs               # handover guide: "clearpathmsgs"
  ros-jazzy-ament-cmake-google-benchmark # handover guide: "amentcmake-..."
  ros-jazzy-py-binding-tools             # handover guide: "py-bindingtools"
  ros-jazzy-rmw-fastrtps-cpp             # RMW_IMPLEMENTATION (default, made explicit)
)

VNC_APT_PACKAGES=(
  xfce4
  xfce4-terminal
  dbus-x11
  tigervnc-standalone-server
  tigervnc-tools                         # tigervncpasswd
)

STEPS=(preflight locale apt_sources ros_packages rosdep_init clearpath_config
       workspace rosdep_deps build shell_env vnc)

# ---------------------------------------------------------------------
log()  { printf '\n[setup %(%H:%M:%S)T] %s\n' -1 "$*"; }
die()  { printf '\n[setup] ERROR: %s\n' "$*" >&2; exit 1; }

apt_install() {
  local missing=() p
  for p in "$@"; do
    apt-cache show "$p" >/dev/null 2>&1 || missing+=("$p")
  done
  [ ${#missing[@]} -eq 0 ] || die "apt packages not found: ${missing[*]}"
  # Only escalate for packages not yet installed, so re-runs need no sudo.
  local todo=()
  for p in "$@"; do
    dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q 'install ok installed' \
      || todo+=("$p")
  done
  [ ${#todo[@]} -eq 0 ] && { log "apt packages already installed: $*"; return 0; }
  sudo DEBIAN_FRONTEND=noninteractive apt-get install -y "${todo[@]}"
}

apply_patch() {
  local repo="$WS/src/$1" patch="$REPO_DIR/patches/$2"
  if git -C "$repo" apply --reverse --check "$patch" 2>/dev/null; then
    log "patch $2 already applied"
  else
    git -C "$repo" apply "$patch"
    log "patch $2 applied"
  fi
}

# ---------------------------------------------------------------------
step_preflight() {
  [ "$(id -u)" -ne 0 ] || die "run as the normal user, not root"
  [ "$(uname -m)" = x86_64 ] || die "x86_64 required, found $(uname -m)"
  . /etc/os-release
  [ "${VERSION_CODENAME:-}" = noble ] || die "Ubuntu 24.04 (noble) required, found ${PRETTY_NAME:-unknown}"
  local swap_kb
  swap_kb=$(awk '/SwapTotal/ {print $2}' /proc/meminfo)
  [ "$swap_kb" -ge 4000000 ] || die "at least 4 GB swap required for the MoveIt build (see recovery log §1.3)"
  uname -a; nproc; free -h; df -h "$HOME"
  sudo -v
}

# Upstream: docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
# (source: ros2/ros2_documentation, branch jazzy, _Ubuntu-Set-Locale.rst)
step_locale() {
  sudo apt-get update
  apt_install locales
  sudo locale-gen en_US en_US.UTF-8
  sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
}

# Upstream: _Apt-Repositories.rst. Replaces the manual keyring method of
# the June 2026 handover guide (curl ros.key -> ros-archive-keyring.gpg).
step_apt_sources() {
  grep -q '^Suites:.*noble-updates' /etc/apt/sources.list.d/ubuntu.sources \
    || die "noble-updates missing from ubuntu.sources (see upstream install docs)"
  apt_install software-properties-common curl
  sudo add-apt-repository -y universe
  if dpkg-query -W -f='${Version}' ros2-apt-source 2>/dev/null | grep -q "^${ROS_APT_SOURCE_VERSION}"; then
    log "ros2-apt-source ${ROS_APT_SOURCE_VERSION} already installed"
  else
    local deb
    deb="$(mktemp -d)/ros2-apt-source.deb"
    curl -fL -o "$deb" \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb"
    sha256sum "$deb"
    sudo dpkg -i "$deb"
  fi
  sudo apt-get update
}

step_ros_packages() {
  # Upstream recommends upgrading before installing ROS packages on a
  # fresh system (_Apt-Upgrade-Admonition.rst).
  sudo DEBIAN_FRONTEND=noninteractive apt-get upgrade -y
  apt_install "${ROS_APT_PACKAGES[@]}"
  dpkg-query -W -f='${Package} ${Version}\n' 'ros-jazzy-*' > "$LOG_DIR/ros-packages-$RUN_ID.txt"
  log "installed ROS package versions: $LOG_DIR/ros-packages-$RUN_ID.txt"
}

step_rosdep_init() {
  if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
  fi
  rosdep update --rosdistro "$ROS_DISTRO"
}

# eps_sim.launch.py reads ~/clearpath/robot.yaml; clearpath_gz generates
# the remaining files in that directory at launch time.
step_clearpath_config() {
  mkdir -p "$CLEARPATH_DIR"
  local target="$CLEARPATH_DIR/robot.yaml"
  if [ -f "$target" ] && ! cmp -s "$target" "$REPO_DIR/config/robot.yaml"; then
    cp -v "$target" "$target.bak.$RUN_ID"
  fi
  cp -v "$REPO_DIR/config/robot.yaml" "$target"
}

step_workspace() {
  # The workspace recovered from the handover VM carries a build/install
  # from a different machine. Keep it untouched as a reference, under a
  # different name, and build a fresh one.
  if [ -d "$WS" ] && [ ! -f "$WS_MARKER" ]; then
    [ ! -e "$HANDOVER_WS" ] || die "$WS exists and was not created by setup.sh, and $HANDOVER_WS also exists; resolve manually"
    log "moving handover workspace $WS -> $HANDOVER_WS"
    mv "$WS" "$HANDOVER_WS"
  fi
  mkdir -p "$WS/src"
  touch "$WS_MARKER"

  vcs import --recursive --input "$REPO_DIR/centaurus.repos" "$WS/src"
  vcs export --exact "$WS/src" > "$LOG_DIR/vcs-export-$RUN_ID.repos"

  # Reproduces the one local change in the VM clones that affects the
  # build (patches/README.md §1).
  touch "$WS/src/moveit2/moveit_ros/tests/COLCON_IGNORE"

  # Upstream build fixes needed because the apt packages are newer than
  # in June 2026 (patches/README.md §3). Skipped if already applied.
  apply_patch moveit_task_constructor moveit_task_constructor-158908ab-pybind11-order.patch

  # Project packages are linked, not copied: the repo stays the single
  # source of truth.
  local pkg
  for pkg in "$REPO_DIR"/packages/*/; do
    pkg="${pkg%/}"
    ln -sfn "$pkg" "$WS/src/$(basename "$pkg")"
  done
  ls -l "$WS/src"
}

step_rosdep_deps() {
  set +u
  # shellcheck source=/dev/null
  source "/opt/ros/$ROS_DISTRO/setup.bash"
  set -u
  rosdep install --from-paths "$WS/src" --ignore-src --rosdistro "$ROS_DISTRO" -y
}

step_build() {
  set +u
  # shellcheck source=/dev/null
  source "/opt/ros/$ROS_DISTRO/setup.bash"
  set -u
  cd "$WS"
  MAKEFLAGS="-j$MAKE_JOBS" colcon build \
    --symlink-install \
    --parallel-workers "$COLCON_WORKERS" \
    --event-handlers console_cohesion+ \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
}

step_shell_env() {
  local marker='# EPS Centaurus environment'
  if grep -qF "$marker" "$HOME/.bashrc"; then
    log "$HOME/.bashrc already contains the CENTAURUS block"
  else
    cat >> "$HOME/.bashrc" <<'EOF'

# EPS Centaurus environment
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export CLEARPATH_CONFIG=$HOME/clearpath/robot.yaml
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
[ -f $HOME/clearpath_ws/install/setup.bash ] && source $HOME/clearpath_ws/install/setup.bash
EOF
  fi
}

# Desktop over VNC for Gazebo/RViz. The server listens on localhost only
# and is reached through an SSH tunnel; see scripts/vnc.sh.
step_vnc() {
  apt_install "${VNC_APT_PACKAGES[@]}"
  mkdir -p "$HOME/.vnc"
  chmod 700 "$HOME/.vnc"
  if [ ! -f "$HOME/.vnc/passwd" ]; then
    # VNC passwords are truncated to 8 characters by the protocol.
    local pw
    # Bounded input: `tr </dev/urandom | head` dies of SIGPIPE, which
    # pipefail + set -e turn into a silent exit 141.
    pw="$(head -c 256 /dev/urandom | tr -dc 'A-Za-z0-9' | head -c 8)"
    printf '%s\n' "$pw" | tigervncpasswd -f > "$HOME/.vnc/passwd"
    printf '%s\n' "$pw" > "$HOME/.vnc/passwd.txt"
    chmod 600 "$HOME/.vnc/passwd" "$HOME/.vnc/passwd.txt"
    log "VNC password generated, stored in ~/.vnc/passwd.txt (mode 600)"
  fi
  cat > "$HOME/.vnc/xstartup" <<'EOF'
#!/bin/sh
unset SESSION_MANAGER
unset DBUS_SESSION_BUS_ADDRESS
exec dbus-launch --exit-with-session startxfce4
EOF
  chmod 755 "$HOME/.vnc/xstartup"
}

# ---------------------------------------------------------------------
main() {
  if [ "${1:-}" = --list ]; then printf '%s\n' "${STEPS[@]}"; exit 0; fi

  local run=("$@") s
  [ ${#run[@]} -gt 0 ] || run=("${STEPS[@]}")
  for s in "${run[@]}"; do
    declare -F "step_$s" >/dev/null || die "unknown step '$s' (try --list)"
  done

  LOG_DIR="$HOME/centaurus-setup-logs"
  RUN_ID="$(date +%Y%m%d-%H%M%S)"
  mkdir -p "$LOG_DIR"
  exec > >(tee -a "$LOG_DIR/setup-$RUN_ID.log") 2>&1
  log "centaurus-env $(git -C "$REPO_DIR" describe --always --dirty) on $(hostname), steps: ${run[*]}"

  local t0 t total_start=$SECONDS
  for s in "${run[@]}"; do
    log "=== step $s"
    t0=$SECONDS
    "step_$s"
    t=$((SECONDS - t0))
    log "=== step $s done in $((t / 60)) min $((t % 60)) s"
  done
  t=$((SECONDS - total_start))
  log "all requested steps done in $((t / 60)) min $((t % 60)) s"
}

main "$@"
