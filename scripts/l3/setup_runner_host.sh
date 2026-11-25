#!/bin/bash
# One-time set-up of the L3 self-hosted GitHub Actions runner on the simulation VM (docs/TESTING.md).
# Run by a person with sudo; read it before running it.
#
#   sudo bash scripts/l3/setup_runner_host.sh prepare     # user, read access to the underlay, runner files
#   # then, as l3runner, register with a token from GitHub (see the printed instructions)
#   sudo bash scripts/l3/setup_runner_host.sh service     # install + start the systemd service
#   sudo bash scripts/l3/setup_runner_host.sh status
#
# What it changes on the VM:
#   - creates the user l3runner (no sudo, own home /home/l3runner)
#   - ACLs: l3runner may traverse /home/eps and READ /home/eps/clearpath_ws and /home/eps/centaurus-env
#     (the underlay is a --symlink-install workspace whose files point into build/ and src/, so it
#     cannot be copied elsewhere); default ACLs keep this for files created later
#   - downloads the GitHub Actions runner into /home/l3runner/actions-runner (checksum verified)
#   - systemd service actions.runner.<repo>.<name>.service running as l3runner
# Undo: sudo ./svc.sh uninstall (in the runner dir), ./config.sh remove --token <removal token>,
#       setfacl -R -x u:l3runner /home/eps/clearpath_ws /home/eps/centaurus-env; setfacl -x u:l3runner /home/eps;
#       userdel -r l3runner
# Tokens are never written to a file by this script.
set -euo pipefail

RUNNER_USER=l3runner
OWNER_HOME=/home/eps
UNDERLAY_WS=$OWNER_HOME/clearpath_ws
REPO_DIR=$OWNER_HOME/centaurus-env
RUNNER_VERSION=2.338.2
RUNNER_SHA256=baebf204307bac6193480852732f0aba2ae97b6c5597c244f4d5558390147c40   # GitHub release digest, 25 Nov 2026
RUNNER_DIR=/home/$RUNNER_USER/actions-runner
REPO_URL=https://github.com/jsh2003/centaurus-env

[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }

case "${1:-}" in
  prepare)
    if ! id "$RUNNER_USER" >/dev/null 2>&1; then
      useradd --create-home --shell /bin/bash "$RUNNER_USER"
      echo "created user $RUNNER_USER (no sudo)"
    fi
    setfacl -m "u:$RUNNER_USER:--x" "$OWNER_HOME"
    for d in "$UNDERLAY_WS" "$REPO_DIR"; do
      setfacl -R -m "u:$RUNNER_USER:rX" "$d"
      find "$d" -type d -exec setfacl -d -m "u:$RUNNER_USER:rX" {} +
    done
    echo "read access for $RUNNER_USER: $UNDERLAY_WS, $REPO_DIR (traverse only on $OWNER_HOME)"
    sudo -u "$RUNNER_USER" bash -c "test -r $UNDERLAY_WS/install/setup.bash" \
      && echo "check: $RUNNER_USER can read the underlay"
    sudo -u "$RUNNER_USER" mkdir -p "$RUNNER_DIR"
    tarball=actions-runner-linux-x64-$RUNNER_VERSION.tar.gz
    sudo -u "$RUNNER_USER" bash -c "cd $RUNNER_DIR && curl -fsSL -o $tarball \
      https://github.com/actions/runner/releases/download/v$RUNNER_VERSION/$tarball \
      && echo '$RUNNER_SHA256  $tarball' | sha256sum -c - && tar xzf $tarball && rm $tarball"
    "$RUNNER_DIR/bin/installdependencies.sh" >/dev/null 2>&1 || true
    cat <<EOF

Next step (token, only by you):
  1. GitHub: $REPO_URL -> Settings -> Actions -> Runners -> New self-hosted runner -> Linux x64.
     Copy only the token shown in the "Configure" box (valid for 1 hour).
  2. On the VM:
       sudo -iu $RUNNER_USER
       cd $RUNNER_DIR
       read -rs TOKEN          # paste the token, Enter (not echoed, not in the shell history)
       ./config.sh --unattended --url $REPO_URL --token "\$TOKEN" \\
         --name centaurus-poc-l3 --labels l3-sim --work _work --replace
       unset TOKEN; exit
  3. sudo bash scripts/l3/setup_runner_host.sh service
EOF
    ;;
  service)
    [ -f "$RUNNER_DIR/.runner" ] || { echo "runner not registered yet (config.sh)"; exit 1; }
    cd "$RUNNER_DIR"
    ./svc.sh install "$RUNNER_USER"
    ./svc.sh start
    ./svc.sh status | head -5
    ;;
  status)
    cd "$RUNNER_DIR" && ./svc.sh status | head -8
    ;;
  *)
    sed -n '2,22p' "$0"; exit 1 ;;
esac
