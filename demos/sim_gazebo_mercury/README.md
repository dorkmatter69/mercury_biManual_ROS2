# Gazebo Mercury TeleOp Episode Lab

Executable scaffold for collecting Mercury pick-place episodes from a Dockerized Gazebo/noVNC session.

The v1 path is designed for macOS:

```bash
make sim-start
```

Then open the playground, select this demo, choose an object, set a Cartesian goal, arm keyboard teleop, and start an episode.

The API records frontend teleop commands, target state, event markers, metadata, and a Rerun replay artifact. When native ROS2/Gazebo recording is connected, the same episode contract should be filled with rosbag2 MCAP topics.
