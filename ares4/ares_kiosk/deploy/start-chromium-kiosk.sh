
# Launch Chromium after the desktop session and local services have settled.
sleep 5

export DISPLAY=:0
export XDG_RUNTIME_DIR=/run/user/$(id -u)

exec chromium \
  --kiosk \
  --noerrdialogs \
  --disable-session-crashed-bubble \
  --disable-infobars \
  --no-first-run \
  --touch-events=enabled \
  --app=http://localhost:5173
