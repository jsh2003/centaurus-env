# CENTAURUS: short command for the arrow-key teleop of the Ridgeback R100-0135.
# Append to ~/.bashrc of the lab VM (see scripts/lab/README.md), then `source ~/.bashrc`.
# Expects teleop_arrows.py (v2.2) copied to ~/teleop_arrows.py.
ridgeback() {
  case "$1" in
    manual)
      shift
      source /opt/ros/jazzy/setup.bash
      python3 ~/teleop_arrows.py --ros-args \
        -p cmd_vel_topic:=/r100_0135/cmd_vel \
        -p estop_topic:=/r100_0135/platform/emergency_stop "$@"
      ;;
    *)
      echo "Usage: ridgeback manual            (arrow keys, 0.05 m/s, cruise 5 s)"
      echo "       ridgeback manual -p speed:=0.08 -p cruise_max_s:=4.0"
      ;;
  esac
}
