# Interfaces
How our packages talk to each other.

## Topics and services
| Name | Type | From -> To | Notes |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | sim -> slam, navigation | LiDAR, 360 degrees, 12 m range |
| `/odom` | `nav_msgs/Odometry` | sim -> navigation | wheel encoders (slam uses the `odom -> base_link` transform instead) |
| `/camera/image_raw` | `sensor_msgs/Image` | sim -> vision | RGB camera, 640x480 |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | sim -> vision | needed to work out the 3D position |
| `/clock` | `rosgraph_msgs/Clock` | sim -> all | simulation time |
| `/tf` | `tf2_msgs/TFMessage` | sim, slam -> all | sim publishes `odom -> base_link`, slam publishes `map -> odom` |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | navigation -> sim | stamped, like in our Jazzy lab. Goes through Nav2's velocity smoother and collision monitor first |
| `/map` | `nav_msgs/OccupancyGrid` | slam -> navigation | live map from slam_toolbox |
| `/detected_balls` | `geometry_msgs/PointStamped` | vision -> navigation | one message per ball seen, in the camera frame (x right, y down, z forward) |
| `/vision/debug_image` | `sensor_msgs/Image` | vision -> (viewing only) | camera image with circles drawn around detected balls |
| `/tennis_balls` | `geometry_msgs/PoseArray` | navigation (ball_tracker -> ball_collector) | confirmed ball positions in the `map` frame; empty if no balls seen |
| `/balls_collected` | `std_msgs/Int32` | sim -> navigation | how many balls the roller has picked up so far |
| `/robot/pickup` | `std_srvs/Trigger` | navigation -> sim | picks up a ball that's in range; `success=false` if there isn't one |
| `/robot/store_ball` | `std_srvs/Trigger` | navigation -> sim | puts the picked-up ball in the basket; `success=false` if the basket is full |
| `navigate_to_pose`, `spin` | Nav2 actions | navigation -> Nav2 | used by ball_collector to drive to waypoints and balls, and to look around |
| `/world/tennis_court/create`, `/world/tennis_court/remove` | `ros_gz_interfaces` `SpawnEntity`, `DeleteEntity` | sim nodes -> Gazebo | bridged Gazebo services, used by the ball spawner, pickup and storage |

## Frames
`map -> odom -> base_link -> sensor links`
- `map -> odom`: slam
- `odom -> base_link`: sim (Gazebo diff drive)
- `base_link -> lidar_link / camera_link / basket_link / wheels`: sim (from the URDF)

The camera image is labeled `camera_link`, but the detections use the optical axes (z forward). `ball_tracker` turns them into the normal ROS axes (`detections_in_optical_convention` in `collector_params.yaml`).

ROS convention: x forward, y left, z up. Meters and radians.

## Rules for everyone
Shared numbers, keep them the same everywhere:
- Tennis ball: 0.067 m across (radius 0.0335 m)
- Court: 30 m x 15 m, net at world x = 0
- Robot starts at world x = -6, so map x = 6 is the net
- Basket (inside, in `base_link` coordinates): x from -0.5225 to -0.23, half width 0.1525, floor at z = 0.07