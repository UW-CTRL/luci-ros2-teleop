# LUCI Basic Teleop Package

The `luci_basic_teleop` package provides user input drivers for controlling LUCI using an Xbox controller or keyboard. This package translates gamepad events into standardized `LuciJoystick` messages published to the central command multiplexer.

It is designed for Linux-based ROS 2 environments (Humble / Jazzy) and works in tandem with `luci_core_control`.

TODO: add keyboard documentation.

---

## Node Documentation

### Xbox Teleop Node (`xbox_teleop_node.py`)
Reads Linux gamepad events on `/joy` and converts stick deflections into scaled percentage values (`-100` to `100`) and directional zones (`JS_FRONT`, `JS_BACK`, `JS_LEFT`, `JS_RIGHT`, `JS_ORIGIN`).

* **Subscribed Topics:**
  * `/joy` (`sensor_msgs/msg/Joy`) — Raw gamepad axis and button events.
* **Published Topics:**
  * `/xbox` (`luci_messages/msg/LuciJoystick`) — Scaled gamepad commands for `CentralController`.

---

## Gamepad Controls

| Control | Action / Mapping |
| :--- | :--- |
| **A Button** (`buttons[0]`) | Transitions system state from **`IDLE` $\rightarrow$ `TELEOP`** |
| **B Button** (`buttons[1]`) | Transitions system state from **`TELEOP` $\rightarrow$ `IDLE`** |
| **Left Stick (Vertical)** | Controls forward/backward velocity percentage (`-100` to `100`) |
| **Left Stick (Horizontal)** | Controls left/right turning percentage (`-100` to `100`) |

## Driving through `/cmd_vel` from another computer

> This branch, `ams-remote-control`, is built off `kaz-dev` (commit 9a82752) and adds what this section describes.

Two nodes drive the chair through the stack's `/cmd_vel` path (`luci_central_controller`, `AUTONAV`), so they can run on any computer on the ROS network and are covered by the controller's `/cmd_vel` timeout. Both think in **joystick percent**, which is what LUCI is driven with: the speed a percentage gives depends on the chair and its speed setting. `/cmd_vel` itself is in m/s and rad/s, so at start-up they ask the controller for the values it takes to be 100 % (`controller_scale.py`) instead of assuming them.

### Gamepad (`xbox_cmd_vel_node.py`)

Left stick up/down is forward/backward, left/right turns, proportional. **A** arms (LUCI is asked for `AUTONAV` on `/luci/autonav_request`), **B** stops and disarms (`IDLE`). While armed, `/cmd_vel` is published the moment the stick changes and otherwise at `rate`, zeros included, so letting go of the stick stops the chair at once; a gamepad silent for 0.3 s gives zeros as well.

| Parameter | Default | Meaning |
| :--- | :--- | :--- |
| `forward_pct`, `reverse_pct`, `turn_pct` | `100.0` | Joystick percent at full stick |
| `invert_turn` | `false` | `true` where a positive `angular.z` turns the chair right |
| `deadzone` | `0.1` | Stick dead zone |
| `rate` | `30.0` | Steady publishing rate [Hz] |
| `controller_node` | `luci_central_controller_node` | Node asked for `max_linear_speed` / `max_angular_speed` |

It subscribes to `joy`; remap it (for example `-r joy:=/remote/joy`, with `joy_node` remapped the same way) so the stack's own gamepad teleop on `/joy` does not see the same controller.

### Keyboard (`keyboard_teleop_node.py`)

Arrow keys or W/A/S/D drive while held, any other key stops, `q` quits. With `use_cmd_vel:=true` it publishes `/cmd_vel` and asks for `AUTONAV`, and sends the chair nothing directly; without it, it writes to `/luci/remote_joystick` as before. Parameters `forward_pct`, `reverse_pct`, `turn_pct` (joystick percent for a held key, default 100), `invert_turn` and `controller_node` as above. Run it with `ros2 run`, not through `keyboard_teleop_launch.py`, on a computer that is not the chair's: the launch file also starts the LUCI bring-up.

### `scripts/remote_control.sh`

The script used on the mocap PC: gamepad by default, `--keyboard` for keys, percentages as arguments, and `--luci-safety` to drive with LUCI's own safety scaling on (the stack's `luci_safety` parameter; see `luci_core_control`). Its paths are that PC's.

It opens Foxglove alongside (`--no-foxglove` to skip): the desktop app on the Orin's bridge if it is installed, otherwise the web app through an SSH tunnel to `localhost:8765`. `scripts/foxglove_room_layout.json` is the layout for it (Layouts > Import from file; import it again when it changes). Its 3D panel shows `/ams/mocap/scene` from `ams_mocap`'s `scene_markers`: a block for the chair, a block for the virtual Spot of a Phase A run, their gammas, and what the experiment is doing. It also has an indicator panel coloured by `/ams/mocap/experiment_state` (IDLE, STARTING, WAITING, RESETTING, READY, RUNNING, FINISHED, ABORTED), the status sentence from `/experiment/status`, a timeline of that state next to LUCI's, and plots of the command chain and the speeds. No camera or point-cloud topics: they made the view lag over the Wi-Fi.
