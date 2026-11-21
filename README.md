# Tennis Bot

Autonomous robot that explores a tennis court, builds a map, finds stray tennis balls with a camera, picks them up and puts them in a basket.

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic.

## Who owns what

| Package | What it does | Owner |
|---|---|---|
| `tennis_bot_sim` | Gazebo world, robot model, sensors, ball pickup | Fabiha |
| `tennis_bot_slam` | SLAM and mapping | Mina |
| `tennis_bot_vision` | Tennis ball detection and 3D position | Urmila |
| `tennis_bot_navigation` | Nav2 and the collect-balls behavior | Tasneem |
| `tennis_bot_bringup` | Launch files that start everything together | everyone, later |

**Read [`docs/interfaces.md`](docs/interfaces.md) first.** It lists the topics, frames and message types that the packages use to talk to each other.

## Setup

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

git clone <repo-url> tennis_bot && cd tennis_bot
colcon build --symlink-install
source install/setup.bash
```

Run your own package by itself, for example `ros2 launch tennis_bot_sim sim.launch.py`.

## Git rules

- Don't push directly to `main`. Work on a branch and open a pull request; one teammate looks at it before merging.
- Stay inside your own package. If you need something from another one, ask its owner.
- Don't commit `build/`, `install/`, `log/` or bag files (the `.gitignore` covers them).
- Put numbers you'll want to tune in `config/*.yaml`, not in the code.
