# drdds

The DEEP Robotics `drdds` messages that `m20_driver` needs for `velocity_via: nav_cmd`: the
robot's `/NAV_CMD` topic, `drdds/msg/NavCmd`. Rebuilt from the layouts in the Lynx M20 Software
Development Guide V1.3.1-0 (section 2.3.1); package, message and field names match the robot's,
so the DDS type names do too.

| Message | Fields |
|---|---|
| `NavCmd` | `MetaType header`, `NavCmdValue data` |
| `NavCmdValue` | `float32 x_vel` (m/s, forward), `float32 y_vel` (m/s, left), `float32 yaw_vel` (rad/s, counter-clockwise) |
| `MetaType` | `uint64 frame_id`, `Timestamp timestamp` |
| `Timestamp` | `int32 sec`, `uint32 nsec` |

Not built by default (`M20_BUILD_DRDDS=OFF`): CI and computers that never publish `/NAV_CMD`
need nothing here, and a computer that has the robot's own `drdds` keeps using that one. Where
it is missing:

```bash
colcon build --cmake-args -DM20_BUILD_DRDDS=ON
```
