# Interfaces
How the packages talk to each other.
```
TODO
```
## Topics and services
| Name | Type | From -> To | Notes |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | sim -> slam, navigation | LiDAR |
| `/odom` | `nav_msgs/Odometry` | sim -> slam, navigation | wheel encoders |
| `/camera/image_raw` | `sensor_msgs/Image` | sim -> vision | RGB camera |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | sim → vision | needed to compute 3D position |
| `/clock` | `rosgraph_msgs/Clock` | sim -> all | simulation time |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | navigation → sim | stamped, as in our Jazzy lab |
| `/map` | `nav_msgs/OccupancyGrid` | slam -> navigation | |
| `/tennis_balls` | `geometry_msgs/PoseArray` | vision -> navigation | ball positions in the `map` frame; empty if none seen |
| `/robot/pickup` | `std_srvs/Trigger` |navigation -> sim | picks up (and drops in the basket) a ball in range; `success=false` if none |

## Frames
`map -> odom -> base_link -> sensor links` (TBD, this is the proposal)
- `map → odom`: slam
- `odom → base_link` and `base_link → lidar / camera`: sim

ROS convention: x forward, y left, z up. Meters and radians.
## Rules for everyone
- Shared numbers (TBD, keep them the same everywhere): tennis ball diameter, basket position, court size.
