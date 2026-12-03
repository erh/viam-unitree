# Model erh:viam-unitree:g1-lidar-imu

Movement sensor for the IMU inside the G1's head lidar (Livox Mid-360).

The G1 has another IMU in its torso. This one is inside the lidar, so it moves with the lidar whatever the head does. Use it when something needs to know how the lidar itself is tilted or turning, such as lidar SLAM.

It reports angular velocity and linear acceleration. The Mid-360 does not compute an orientation and neither does this model, so `Orientation` is unimplemented. Standing still, the acceleration is gravity, about 9.81 m/s² along +z.

## Sources

Use the same source as the `g1-lidar` component. Only one program can talk to the Mid-360, so the IMU comes from wherever the point cloud does.

| `source` | Behavior |
|----------|----------|
| `livox` (default) | Reads the IMU over the Livox-SDK2 connection the `g1-lidar` component opens. |
| `dds` | Subscribes to a `sensor_msgs` `Imu` DDS topic from Unitree's lidar driver, by default `rt/utlidar/imu_livox_mid360`. |

## Configuration (Livox — default)

```json
{
  "lidar": "lidar"
}
```

| Attribute | Default | Notes |
|-----------|---------|-------|
| `source` | `livox` | `livox` or `dds` |
| `lidar` | (required) | Name of the `g1-lidar` component, which must run with `"source": "livox"` too |
| `max_age_ms` | `500` | A read fails when the newest sample is older than this. The unit sends at 200 Hz |

The lidar component asks the unit to send IMU data each time it connects, so nothing has to be set on the Mid-360 itself.

## Configuration (DDS)

```json
{
  "source": "dds",
  "topic": "rt/utlidar/imu_livox_mid360",
  "network_interface": "eth0"
}
```

| Attribute | Default | Notes |
|-----------|---------|-------|
| `topic` | `rt/utlidar/imu_livox_mid360` | A topic of type `sensor_msgs::msg::dds_::Imu_` |
| `network_interface` | `eth0` | Interface DDS runs on |
| `acceleration_unit` | `auto` | What the topic's `linear_acceleration` is in: `g`, `m/s2`, or `auto`, which tells them apart by the size of gravity in the first sample (about 1 or about 9.8) and keeps that |
| `max_age_ms` | `500` | As above |

On some G1 images Unitree's lidar driver publishes only while its SLAM is running, see the `g1-lidar` page. Use that component's `dds_scan` DoCommand to see whether the topic is there.

## Frame

The readings are in the same frame as the point cloud from the same source.

In `livox` mode they get the lidar component's mount correction. With its default for the G1's upside-down head mount, `(x, -y, -z)`, the IMU is turned the same way as the cloud. In `dds` mode both come from Unitree's driver and neither is changed here.

Give this component a frame with the lidar as its parent and no rotation:

```json
"frame": { "parent": "lidar", "translation": { "x": 0, "y": 0, "z": 0 } }
```

The IMU sits a few centimetres from the origin of the point cloud inside the unit. That offset is not applied here.

## Data

| Method | Source | Notes |
|--------|--------|-------|
| AngularVelocity | gyro | deg/s |
| LinearAcceleration | accelerometer | m/s², includes gravity |
| Readings.sample_age_ms | | How long ago the newest sample arrived |
| Orientation, Position, LinearVelocity, CompassHeading | — | Unimplemented |

Each read returns the newest sample. Samples between two reads are not kept.
