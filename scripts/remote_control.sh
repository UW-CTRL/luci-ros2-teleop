#!/usr/bin/env bash
# Drives the wheelchair from this PC through the whole ROS path:
#   Xbox controller or keyboard -> node on this PC (luci-ros2-teleop, branch kaz-dev)
#        -> /cmd_vel over the Wi-Fi -> luci_central_controller on the Orin -> LUCI -> chair
#
# Usage: remote_control.sh [--keyboard] [--luci-safety] [--no-foxglove]
#                          [forward %] [turn %] [backward %]
#
# Foxglove opens alongside (--no-foxglove to skip), showing the room as the mocap gives it:
# the cage from the mocap cameras, the keep-in area, the chair's footprint and the other
# tracked bodies (/ams/mocap/scene), to compare with the real room while driving. With the
# Foxglove desktop app installed it is opened on the Orin's bridge; otherwise the web app
# is opened in the browser through an SSH tunnel to this PC's port 8765 (the web app may
# only connect to localhost). The first time, sign in and import the layout
# scripts/foxglove_room_layout.json (Layouts > Import from file).
#
# Xbox controller (the default; plugged into this PC):
#   left stick   up/down drives forward/backward, left/right turns; how far it is pushed
#                sets how much, up to the percentages below
#   A            arm: LUCI goes to AUTONAV and the stick drives
#   B            stop and disarm: LUCI goes back to IDLE
#   Letting go of the stick stops the chair at once. Ctrl-C in this terminal quits.
#   The controller is read on its own topic (/remote/joy), so the stack's own gamepad
#   teleop on the Orin (A for TELEOP on /joy) is not involved.
#
# --keyboard   arrows or W/A/S/D drive while held, any other key (space) stops at once,
#              q quits. This terminal must have the focus. Letting go of a key stops the
#              chair 0.3 s later (the controller's /cmd_vel timeout).
#
# Full manual control is the default: LUCI's own safety scaling (collision avoidance,
# drop-off protection) is off while this drives, as it is for the whole stack by default.
# Nothing slows or stops the chair for obstacles, and the chair's own joystick does not
# work while driving: stop with the stick, B, the keys or the e-stop.
#
# --luci-safety  drive with LUCI's scaling on. LUCI then cuts the joystick wherever it sees
#                an obstacle or a drop-off, which on the padded floor stops turns in open
#                space. The stack's setting is put back at exit.
#
# The numbers are joystick percent (how far the chair's joystick is "pushed") at full stick
# or for a held key, default 100 for forward and for turning. Backward defaults to whatever
# goes as fast as the forward percentage, as far as the chair can: it reverses much more
# slowly than it drives forward, so that is often 100 % and still slower. The speeds come
# from the last measurement of this chair (chair_hw.yaml); nothing here or in the nodes
# assumes a speed for 100 %, they ask the controller on the Orin how it converts /cmd_vel.
#
# Nothing here watches the cage or the drones: eyes and the e-stop.

SAFETY=false
INPUT=xbox
FOXGLOVE=true
ORIN=ctrl@192.168.1.57   # the chair's computer, for the Foxglove tunnel
BRIDGE_PORT=8765
ARGS=()
for arg in "$@"; do
  case $arg in
    --luci-safety) SAFETY=true ;;
    --no-luci-safety) SAFETY=false ;;
    --keyboard) INPUT=keyboard ;;
    --xbox) INPUT=xbox ;;
    --no-foxglove) FOXGLOVE=false ;;
    *) ARGS+=("$arg") ;;
  esac
done
FWD=${ARGS[0]:-100}
TURN=${ARGS[1]:-100}
BACK=${ARGS[2]:-}
CONTROLLER=/luci_central_controller_node
HW=~/ams_dev_ws/ams-setup/src/internal/responsibility_learning/ros2/ws/src/resp_ros2/config/chair_hw.yaml

source /opt/ros/humble/setup.bash
source ~/ams_dev_ws/ams-setup/install/setup.bash
set -eo pipefail

# Prints "forward% turn% backward%" as floats for the node, and says on stderr what speeds
# to expect. Speed is a straight line from zero at <x>_zero_pct to <x>_at_100pct at 100 %.
read -r FWD TURN BACK < <(python3 - "$FWD" "$TURN" "$BACK" "$HW" <<'EOF'
import sys, yaml
fwd, turn, back, path = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3], sys.argv[4]
try:
    hw = yaml.safe_load(open(path))
except OSError:
    hw = None
def speed(pct, top, zero):
    return max(hw[top] * (pct - hw[zero]) / (100.0 - hw[zero]), 0.0)
note = ''
if back:
    back = float(back)
elif hw is None:
    back = fwd
    note = ' (same percent as forward: no chair measurement found)'
else:
    v = speed(fwd, 'speed_at_100pct', 'speed_zero_pct')
    need = hw['reverse_zero_pct'] + (100.0 - hw['reverse_zero_pct']) * v / hw['reverse_at_100pct'] if v > 0 else 0.0
    back = min(round(need), 100.0)
    note = ' (the most the chair reverses; forward is faster)' if need > 100.5 else ' (matches the forward speed)'
if hw is None:
    print(f'Joystick: forward {fwd:.0f} %, backward {back:.0f} %{note}, turning {turn:.0f} %.', file=sys.stderr)
else:
    print(f"Joystick: forward {fwd:.0f} % (about {speed(fwd, 'speed_at_100pct', 'speed_zero_pct'):.2f} m/s), "
          f"backward {back:.0f} % (about {speed(back, 'reverse_at_100pct', 'reverse_zero_pct'):.2f} m/s){note}, "
          f"turning {turn:.0f} % (about {speed(turn, 'yaw_rate_at_100pct', 'yaw_zero_pct') * 57.3:.0f} deg/s).\n"
          f"Speeds as measured {hw.get('measured', '?')}; they change with the chair's speed setting.", file=sys.stderr)
print(float(fwd), float(turn), float(back))
EOF
)

luci_safety() {  # luci_safety true|false: sets it on the controller, 0 if it took
  for _ in 1 2 3; do
    if ros2 param set --no-daemon --spin-time 4 "$CONTROLLER" luci_safety "$1" 2>&1 \
      | grep -q "successful"; then return 0; fi
  done
  return 1
}
restore() {
  if [[ -n ${JOY_PID:-} ]]; then kill "$JOY_PID" 2> /dev/null || true; fi
  if [[ -n ${TUNNEL_PID:-} ]]; then kill "$TUNNEL_PID" 2> /dev/null || true; fi
  if [[ -n ${DELAY:-} ]]; then
    xset r rate "$DELAY" "${RATE:-33}" || true
    echo "Key repeat back to $DELAY ms."
  fi
  if [[ -n ${WAS:-} && $WAS != "$SAFETY" ]]; then
    if luci_safety "$WAS"; then
      echo "LUCI safety scaling is back to $WAS, as the stack had it."
    else
      echo "!!! Could not put LUCI safety scaling back to $WAS. Run:"
      echo "!!!   ros2 param set $CONTROLLER luci_safety $WAS"
    fi
  fi
  # In case the node could not say so itself: LUCI back to IDLE
  ros2 topic pub --times 3 --rate 5 /luci/autonav_request std_msgs/msg/Bool "{data: false}" \
    > /dev/null 2>&1 || true
  echo "LUCI asked to go to IDLE."
}
trap restore EXIT

# What the stack has now (true or false), to put back at exit
WAS=$(ros2 param get --no-daemon --spin-time 4 "$CONTROLLER" luci_safety 2>/dev/null \
  | awk '/Boolean value is/ {print tolower($NF)}')
if [[ -z $WAS ]]; then
  echo "No answer from $CONTROLLER (is the stack on the Orin running?)."
  exit 1
fi
if [[ $WAS != "$SAFETY" ]] && ! luci_safety "$SAFETY"; then
  WAS=
  echo "Could not set LUCI safety scaling to $SAFETY."
  exit 1
fi
if [[ $SAFETY == false ]]; then
  echo "LUCI safety scaling is OFF: nothing slows or stops the chair for obstacles, and its"
  echo "own joystick does not work while you drive. Stop with the controls or the e-stop."
else
  echo "LUCI safety scaling is ON for this session (it can stop the chair on this floor)."
fi

if [[ $FOXGLOVE == true ]]; then
  host=${ORIN#*@}
  if command -v foxglove-studio > /dev/null; then
    foxglove-studio "foxglove://open?ds=foxglove-websocket&ds.url=ws://$host:$BRIDGE_PORT" \
      > /dev/null 2>&1 &
    echo "Foxglove: desktop app opened on ws://$host:$BRIDGE_PORT."
  else
    if ! (exec 3<> "/dev/tcp/localhost/$BRIDGE_PORT") 2> /dev/null; then
      ssh -N -o ExitOnForwardFailure=yes -o BatchMode=yes \
        -L "$BRIDGE_PORT:localhost:$BRIDGE_PORT" "$ORIN" > /dev/null 2>&1 &
      TUNNEL_PID=$!
      sleep 2
    fi
    if (exec 3<> "/dev/tcp/localhost/$BRIDGE_PORT") 2> /dev/null; then
      url="https://app.foxglove.dev/~/view?ds=foxglove-websocket&ds.url=ws%3A%2F%2Flocalhost%3A$BRIDGE_PORT"
      if [[ -z ${REMOTE_CONTROL_NO_BROWSER:-} ]]; then xdg-open "$url" > /dev/null 2>&1 & fi
      echo "Foxglove: web app on ws://localhost:$BRIDGE_PORT (tunnel to the Orin)."
      echo "  3D panel, fixed frame 'mocap', topic /ams/mocap/scene; or import the layout"
      echo "  $(dirname "$(readlink -f "$0")")/foxglove_room_layout.json"
    else
      echo "Foxglove: could not reach the bridge on the Orin; carrying on without it."
    fi
  fi
fi

# invert_turn: on this chair a positive angular.z turns right, so flip it for left = left
if [[ $INPUT == keyboard ]]; then
  # A held key repeats only after the keyboard's repeat delay (500 ms here), but the
  # controller stops the chair after 0.3 s without a command: shorten the delay while
  # this runs so a held key is one unbroken command, and put it back afterwards.
  read -r DELAY RATE < <(xset q | awk '/auto repeat delay/ {print $4, $7}')
  xset r rate 200 "${RATE:-33}"
  echo "Keyboard: arrows or W/A/S/D drive, space stops, q quits."
  ros2 run luci_basic_teleop keyboard_teleop_node --ros-args -p use_cmd_vel:=true \
    -p forward_pct:="$FWD" -p reverse_pct:="$BACK" -p turn_pct:="$TURN" -p invert_turn:=true || true
else
  if ! ros2 run joy joy_enumerate_devices 2> /dev/null | grep -q "^ *[0-9]"; then
    echo "No game controller found on this PC. Plug it in, or use --keyboard."
    exit 1
  fi
  # The controller's own topic, so the stack's gamepad teleop on the Orin does not see it
  # (the executable itself, not "ros2 run", so that stopping it at exit reaches it)
  "$(ros2 pkg prefix joy)/lib/joy/joy_node" --ros-args -r joy:=/remote/joy \
    -r joy/set_feedback:=/remote/joy/set_feedback -p autorepeat_rate:=30.0 \
    -p deadzone:=0.05 > /dev/null 2>&1 &
  JOY_PID=$!
  echo "Xbox controller: A arms, the left stick drives, B stops and disarms. Ctrl-C quits."
  ros2 run luci_basic_teleop xbox_cmd_vel_node --ros-args -r joy:=/remote/joy \
    -p forward_pct:="$FWD" -p reverse_pct:="$BACK" -p turn_pct:="$TURN" -p invert_turn:=true || true
fi
