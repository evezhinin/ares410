#!/usr/bin/env bash

set -euo pipefail

RULES_PATH="/etc/udev/rules.d/99-ares-multi-lidar.rules"

print_usage() {
  cat <<'EOF'
Usage:
  install_multi_lidar_udev_rules.sh \
    --center-id-path <ID_PATH> \
    --front-id-path <ID_PATH> \
    --rear-id-path <ID_PATH>

Find each ID_PATH with:
  udevadm info -q property -n /dev/ttyUSB0 | grep '^ID_PATH='

Run that once for the lidar plugged into the center USB port, once for front,
and once for rear. The resulting /dev aliases will be:
  /dev/center_rplidar
  /dev/front_rplidar
  /dev/rear_rplidar
EOF
}

center_id_path=""
front_id_path=""
rear_id_path=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --center-id-path)
      center_id_path="${2:-}"
      shift 2
      ;;
    --front-id-path)
      front_id_path="${2:-}"
      shift 2
      ;;
    --rear-id-path)
      rear_id_path="${2:-}"
      shift 2
      ;;
    -h|--help)
      print_usage
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      print_usage
      exit 1
      ;;
  esac
done

if [[ -z "$center_id_path" || -z "$front_id_path" || -z "$rear_id_path" ]]; then
  echo "All three ID_PATH values are required." >&2
  print_usage
  exit 1
fi

sudo tee "$RULES_PATH" > /dev/null <<EOF
# Stable aliases for the three ARES RPLidars.
# Match by physical USB path so plug-in order does not matter.
SUBSYSTEM=="tty", ENV{ID_PATH}=="$center_id_path", SYMLINK+="center_rplidar", MODE:="0666"
SUBSYSTEM=="tty", ENV{ID_PATH}=="$front_id_path", SYMLINK+="front_rplidar", MODE:="0666"
SUBSYSTEM=="tty", ENV{ID_PATH}=="$rear_id_path", SYMLINK+="rear_rplidar", MODE:="0666"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger

echo "Installed $RULES_PATH"
echo "Expected aliases:"
echo "  /dev/center_rplidar"
echo "  /dev/front_rplidar"
echo "  /dev/rear_rplidar"
