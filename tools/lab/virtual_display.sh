# starts (or reuses) a private virtual X display so Gazebo can render the lidar and cameras on the CPU.
# Sourced by env.sh when the GPU isn't accessible (the normal case over SSH on CSELabs machines).
#
# Why: Gazebo's --headless-rendering needs the GPU device, which only the person at the console may use.
# On a virtual X display Mesa's llvmpipe gives OpenGL 4.5, which Gazebo's renderer accepts.
# Uses ThinLinc's Xvnc (installed on CSELabs machines) or Xvfb if present. There is no network listener:
# only a unix socket in your home folder, readable by you alone.

_xvnc=""
for _x in /opt/thinlinc/libexec/Xvnc "$(command -v Xvnc 2>/dev/null)"; do [ -x "$_x" ] && { _xvnc="$_x"; break; }; done
_xvfb="$(command -v Xvfb 2>/dev/null)"
_state="$HOME/.mower_display"          # holds "<display> <pid>" while it's running

_running() { [ -f "$_state" ] && read -r _d _p < "$_state" && kill -0 "$_p" 2>/dev/null && [ -S "/tmp/.X11-unix/X${_d#:}" ]; }

if ! _running; then
  # pick a free display number from a range unlikely to clash with other users
  _n=$(( 300 + $(id -u) % 500 ))
  while [ -e "/tmp/.X11-unix/X$_n" ] || [ -e "/tmp/.X$_n-lock" ]; do _n=$((_n + 1)); done
  if [ -n "$_xvnc" ]; then
    nohup setsid "$_xvnc" ":$_n" -geometry 1280x1024 -depth 24 -SecurityTypes None -rfbport -1 \
      -rfbunixpath "$HOME/.mower_xvnc.sock" -rfbunixmode 0600 -ac -nolisten tcp \
      > "$HOME/.mower_display.log" 2>&1 < /dev/null &
  elif [ -n "$_xvfb" ]; then
    nohup setsid "$_xvfb" ":$_n" -screen 0 1280x1024x24 -nolisten tcp > "$HOME/.mower_display.log" 2>&1 < /dev/null &
  else
    echo "virtual_display.sh: no Xvnc or Xvfb found, Gazebo sensors will not render" >&2
  fi
  echo ":$_n $!" > "$_state"
  for _i in $(seq 1 20); do [ -S "/tmp/.X11-unix/X$_n" ] && break; sleep 0.5; done
fi

if _running; then
  read -r _d _p < "$_state"
  export DISPLAY="$_d"
  export LIBGL_ALWAYS_SOFTWARE=1       # Mesa llvmpipe
  # llvmpipe starts a thread pool per render context sized to the core count. CSELabs caps each user
  # at 2500 processes+threads (ulimit -u), so keep it small or parallel sims hit the cap.
  export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
  export MOWER_RENDER_ON_DISPLAY=1     # lawn.launch.py: run gz server-only, rendering through $DISPLAY
fi
unset _xvnc _xvfb _x _n _i _d _p
