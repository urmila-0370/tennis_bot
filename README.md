# Tennis Bot

A robot that drives around a tennis court, builds a map, spots loose tennis balls with a camera, picks them up and drops them in a basket.

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic.

## Who does what

| Package | What it does | Owner |
|---|---|---|
| `tennis_bot_sim` | Gazebo tennis court, robot model with basket and sensors, Gazebo-to-ROS bridges, random ball spawner, ball pickup (a virtual roller that removes and counts balls), and ball storage (puts picked-up balls in the basket) | Fabiha (world, robot, spawner); Urmila (pickup, service bridge) |
| `tennis_bot_slam` | Builds the court map live with slam_toolbox and provides `/map` and `map -> odom`. Keeps a saved copy of the map (`court.yaml` / `court.pgm`) | Mina |
| `tennis_bot_vision` | Detects tennis balls in the camera image (HSV color mask, round-blob filter) and estimates each ball's position in the camera frame, published on `/detected_balls`. Also has the HSV tuner, fake camera and keyboard teleop tools | Urmila |
| `tennis_bot_navigation` | Nav2 on the live SLAM map, the ball tracker (turns detections into map positions), and the collector state machine (search, approach, collect, store) | Tasneem |
| `tennis_bot_bringup` | `full_system.launch.py`: starts the simulation (spawner and pickup included), SLAM, vision, and navigation with one command | everyone |

**Please read [`docs/interfaces.md`](docs/interfaces.md) first.** It has the topics, frames and message types our packages use to talk to each other.

## Setup

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

git clone https://github.com/urmila-0370/tennis_bot.git tennis_bot && cd tennis_bot
colcon build --symlink-install
source install/setup.bash
```

## Dependencies

Install these before building (Ubuntu 24.04, ROS 2 Jazzy):

```bash
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-ros-gz \
  ros-jazzy-cv-bridge ros-jazzy-rviz2 ros-jazzy-xacro python3-opencv
```

## Run

```bash
ros2 launch tennis_bot_bringup full_system.launch.py
```

This opens Gazebo with the court, the robot and a few balls, plus RViz showing the map. The robot drives to a series of waypoints and spins at each one to look for balls. When it sees one it drives onto it, picks it up and puts it in the basket. It stops when the bin is full or it has covered the whole court.

You can also launch one package at a time, for example `ros2 launch tennis_bot_sim sim.launch.py`.

## How it works

1. The sim publishes the camera image and lidar scan. SLAM builds a map from the lidar.
2. Vision finds tennis balls in the image and publishes their position in the camera frame (`/detected_balls`).
3. The tracker converts those positions to map coordinates and only reports a ball after several sightings (`/tennis_balls`).
4. The collector picks the closest ball, sends a goal to Nav2, then calls the pickup and storage services.


## Notes

- This only runs in simulation. The patrol waypoints are set for this court, with the robot starting at x = -6.
- The vision node uses color, so it may miss balls in very different lighting. `tools/hsv_tuner.py` helps retune it.
- The robot may not collect every ball. The 5 random balls are placed in a new spot each run, and the robot only looks for balls from a fixed set of patrol waypoints. It stops when it has visited all of them, so a typical run picks up about 4 to 7 of the 8 balls.
- Ball positions are estimated from the camera, so they can be a little off. The robot sometimes drives to a spot where there isn't a ball, gives up after a few pickup attempts and moves on.
