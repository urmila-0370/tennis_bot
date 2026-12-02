# tennis_bot_slam

OWNER: Mina. Runs `slam_toolbox` on `/scan` + odometry, publishes `/map` and `map -> odom`,
and opens RViz with the map, the LiDAR scan and the TF tree.

| In | Out |
|---|---|
| `/scan` (`sensor_msgs/LaserScan`), `odom -> base_link` on `/tf`, `/clock` | `/map` (`nav_msgs/OccupancyGrid`), `map -> odom` on `/tf` |

## Practice on TurtleBot3 (until our robot is ready)

TurtleBot3's base frame is `base_footprint` and its LDS LiDAR only reaches 3.5 m, so
override both. Three terminals, each starting with:

```bash
source /opt/ros/jazzy/setup.bash
source ~/tennis_bot/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export TURTLEBOT3_MODEL=burger
```

```bash
# 1. the simulator
ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py

# 2. SLAM + RViz
ros2 launch tennis_bot_slam slam.launch.py base_frame:=base_footprint max_laser_range:=3.5

# 3. drive around slowly (w/x speed, a/d turn, s stop)
ros2 run turtlebot3_teleop teleop_keyboard
```

Drive slowly and do at least one full loop of a room, so loop closure has something to close.

## Our robot

```bash
ros2 launch tennis_bot_sim sim.launch.py
ros2 launch tennis_bot_slam slam.launch.py
```

## Save the map

```bash
mkdir -p ~/tennis_bot/src/tennis_bot_slam/maps
# .pgm + .yaml, used by Nav2 / map_server
ros2 run nav2_map_server map_saver_cli -f ~/tennis_bot/src/tennis_bot_slam/maps/house
# slam_toolbox's own format, so mapping can be continued later
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/tennis_bot/src/tennis_bot_slam/maps/house'}"
```

The SlamToolbox panel in RViz has "Save Map" / "Serialize Map" buttons too.

## Evidence for the check-in

- [ ] RViz screenshot early in the run (partial map, red scan points lining up with the walls)
- [ ] RViz screenshot of the finished map
- [ ] Output of `ros2 run tf2_tools view_frames` (shows `map -> odom -> base_*`)
- [ ] Saved `house.pgm` / `house.yaml`

## If there's no map

| Symptom | Check |
|---|---|
| RViz: "Frame [map] does not exist" | `ros2 lifecycle get /slam_toolbox` should say `active`. Look for errors in the SLAM terminal. |
| SLAM log: "Failed to compute odom pose" / message filter dropping | Wrong `base_frame`; check `ros2 run tf2_ros tf2_echo odom base_footprint` |
| Nothing updates, timestamps look odd | `use_sim_time` must be true and `/clock` must be published (`ros2 topic hz /clock`) |
| Map smears or doubles walls when turning | Turn slower; lower `minimum_travel_heading` |
| Scan doesn't show in RViz | LaserScan topic QoS is Best Effort in `slam.rviz`; set it to Reliable if your sensor publishes reliable |

## Note for the tennis court

A LiDAR only sees things that stick up. An open court with just painted lines gives
slam_toolbox nothing to match, so the court world needs walls or a fence (and ideally the
net posts) for mapping to work. `max_laser_range` (12 m by default) should match the real
LiDAR range in Fabiha's URDF.
