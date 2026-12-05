# Model erh:viam-unitree:a2-movementsensor

Movement sensor for the Unitree A2 and A2-W, read from the sport state the
robot publishes on `rt/lf/sportmodestate` (`SportModeState`, 20 Hz). It works
like [`g1-movementsensor`](erh_viam-unitree_g1-movementsensor.md): orientation,
linear and angular velocity and linear acceleration from the API, and odometry
position in Readings.

## Configuration

```json
{
  "network_interface": "eth0"
}
```

| Name                | Type   | Inclusion | Description                                                  |
|---------------------|--------|-----------|--------------------------------------------------------------|
| `network_interface` | string | Optional  | Network interface for DDS communication (default: `eth0`)    |
| `topic`             | string | Optional  | SportModeState topic (default: `rt/lf/sportmodestate`)       |

## Readings

Besides the movement sensor readings: `position_meters` (`x`, `y`, `z` in the
odometry frame), `body_height_m`, `rpy_rad`, `yaw_speed_rad_s`, and the A2
locomotion state: `mode` (sport FSM id), `mode_name` (e.g. `stand_up`,
`default`, `running`, `recovery`), `progress`, `gait_type` and `foot_force`
(4 feet).
