#!/bin/bash
# ARES Kiosk — manual launch script
# Run this on Pi 4 for testing. For boot, enable the systemd services instead.

# ── 1. ROS bridge ──────────────────────────────────────────────────
source /opt/ros/jazzy/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
ROSBRIDGE_PID=$!
echo "rosbridge started (PID $ROSBRIDGE_PID)"

# ── 2. Static file server ──────────────────────────────────────────
serve /home/ares/ares-kiosk -l 5173 &
SERVE_PID=$!
echo "serve started (PID $SERVE_PID)"

# Wait for servers to be ready
sleep 3

# ── 3. Display environment ─────────────────────────────────────────
export DISPLAY=:0
export XDG_RUNTIME_DIR=/run/user/$(id -u)

# ── 3. Hide cursor ─────────────────────────────────────────────────
unclutter -idle 0 &

# ── 4. Chromium kiosk ──────────────────────────────────────────────
chromium-browser \
  --kiosk \
  --noerrdialogs \
  --disable-session-crashed-bubble \
  --disable-infobars \
  --no-first-run \
  --app=http://localhost:5173 &
CHROMIUM_PID=$!
echo "Chromium started (PID $CHROMIUM_PID)"

echo ""
echo "ARES Kiosk running. Press Ctrl+C to stop all."

# Stop everything on Ctrl+C
trap "kill $ROSBRIDGE_PID $SERVE_PID $CHROMIUM_PID 2>/dev/null; exit" INT TERM
wait
