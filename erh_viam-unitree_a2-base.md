# Model erh:viam-unitree:a2-base

Base component for the Unitree A2 and A2-W quadrupeds. It talks to the robot's
`sport` service over DDS (the same service the unitree_sdk2 `a2::SportClient`
uses), so the Viam Base API drives the robot and DoCommand exposes its stances,
gaits and tricks.

## Connecting

Plug the computer running viam-server into the robot's Ethernet port and give
that interface a static address on the robot's network, `192.168.123.x`
(e.g. `192.168.123.222/24`). Set `network_interface` to that interface's
name. When the module runs on the robot's own development computer, the
interface is usually `eth0`.

## Configuration

```json
{
  "network_interface": "eth0"
}
```

### Attributes

| Name                | Type   | Inclusion | Description                                                        |
|---------------------|--------|-----------|--------------------------------------------------------------------|
| `network_interface` | string | Optional  | Network interface for DDS communication (default: `eth0`)          |
| `max_linear_mps`    | float  | Optional  | Speed at full SetPower, m/s (default: 1.0)                          |
| `max_angular_radps` | float  | Optional  | Turn rate at full SetPower, rad/s (default: 2.0)                    |
| `width_meters`      | float  | Optional  | Width reported by Properties (default: 0.45)                        |

The robot must be standing in a walking mode (`stand_up`, then
`balance_stand`) before it accepts moves.

## DoCommand

```json
{ "command": "stand_up" }
```

| Command           | Arguments                                         | Description                                          |
|-------------------|---------------------------------------------------|------------------------------------------------------|
| `damp`            |                                                   | Damp all joints (soft stop; the robot sinks)         |
| `stand_up`        |                                                   | Stand up with locked joints                          |
| `stand_down`      |                                                   | Lie down                                             |
| `balance_stand`   |                                                   | Balanced stand, ready to walk                        |
| `recovery_stand`  |                                                   | Get up after a fall                                  |
| `stop_move`       |                                                   | Stop walking                                         |
| `euler`           | `roll`, `pitch`, `yaw` (rad)                      | Tilt the standing body                               |
| `body_position`   | `x`, `y`, `z` (m), `yaw` (rad)                    | Shift the standing body (alias `pose`)               |
| `body_height`     | `height` (m)                                      | Set body height                                      |
| `switch_gait`     | `gait` (int)                                      | Switch gait                                          |
| `speed_level`     | `level` (int)                                     | Set speed level                                      |
| `auto_recovery`   | `enable` (bool, default true)                     | Turn automatic fall recovery on or off               |
| `trajectory`      | `path`: `[{"t", "x", "y", "yaw"}]`, `feedback_mode` (default 1) | Follow a timed path (seconds, meters, radians, odometry frame) |
| `reset_estimator` |                                                   | Reset the odometry estimator                         |
| `get_state`       |                                                   | Returns `fsm_id`, `fsm_name`, `speed_level`, `auto_recovery_switch`, `process_state` |
| `left_side_gait`, `right_side_gait`, `handstand`, `biped_stand` | `enter` (bool, default true) | Enter or leave the move (test in an open area) |
| `front_flip`, `back_flip` |                                           | Flips (test in an open area)                         |

Example trajectory, 1 m forward over 4 s:

```json
{
  "command": "trajectory",
  "path": [
    {"t": 0, "x": 0, "y": 0},
    {"t": 2, "x": 0.45, "y": 0},
    {"t": 4, "x": 1.0, "y": 0}
  ]
}
```
