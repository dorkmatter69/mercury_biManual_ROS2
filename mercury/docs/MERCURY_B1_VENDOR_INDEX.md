# Mercury B1 Vendor ROS2 Index

Source checkout:

```text
mercury/vendor/mercury_ros2
```

Official upstream:

```text
https://github.com/elephantrobotics/mercury_ros2
```

## Packages

```text
mercury_b1/
  ROS 2 B1 launch files, RViz config, and Python nodes.

mercury_description/
  URDF and DAE mesh assets for Mercury A1 and B1.

mercury_a1/
  Related single-arm Mercury A1 package.
```

## B1 Control Package

```text
mercury/vendor/mercury_ros2/mercury_b1
```

Important files:

```text
config/mercury_b1.rviz
launch/slider_control.launch.py
launch/mercury_follow.launch.py
launch/test.launch.py
mercury_b1/slider_control.py
mercury_b1/follow_display.py
setup.py
package.xml
```

### `slider_control.launch.py`

Starts:

```text
robot_state_publisher
joint_state_publisher_gui
rviz2
slider_control
```

Purpose:

```text
RViz/joint-state slider control -> /joint_states -> pymycobot Mercury commands
```

### `mercury_follow.launch.py`

Starts:

```text
robot_state_publisher
follow_display
rviz2
```

Purpose:

```text
physical Mercury joint angles -> /joint_states -> RViz model follows robot
```

## Python Nodes

### `slider_control.py`

Node name:

```text
control_slider
```

Subscribes:

```text
joint_states: sensor_msgs/JointState
```

Hardware calls:

```python
Mercury("/dev/left_arm", 115200)
Mercury("/dev/right_arm", 115200)
send_angles(left_arm, 16, _async=True)
send_angles(right_arm, 16, _async=True)
send_angle(11, eye, 16, _async=True)
send_angle(12, head, 16, _async=True)
send_angle(13, body, 16, _async=True)
```

Joint-state split:

```text
positions[0:7]    -> left arm
positions[7:-3]   -> right arm
positions[-3:]    -> eye, head, body
```

### `follow_display.py`

Node name:

```text
follow_display
```

Publishes:

```text
joint_states: sensor_msgs/JointState
visualization_marker: visualization_msgs/Marker
```

Hardware calls:

```python
get_angles()
get_angle(11)  # eye
get_angle(12)  # head
get_angle(13)  # body
get_coords()
```

Joint order published:

```text
joint1_L ... joint7_L
joint1_R ... joint7_R
eye
head
body
```

## Description Package

```text
mercury/vendor/mercury_ros2/mercury_description
```

B1 assets:

```text
urdf/mercury_b1/mercury_b1.urdf
urdf/mercury_b1/base.dae
urdf/mercury_b1/body.dae
urdf/mercury_b1/head.dae
urdf/mercury_b1/head_eye.dae
urdf/mercury_b1/joint1_L.dae ... joint7_L.dae
urdf/mercury_b1/joint1_R.dae ... joint7_R.dae
```

Normalized browser assets:

```text
mercury/assets/robots/mercury_b1/web/mercury_b1.urdf
mercury/assets/robots/mercury_b1/web/*.dae
```

## URDF Link Tree

```text
base
└── link_body
    ├── link1_L
    │   └── link2_L
    │       └── link3_L
    │           └── link4_L
    │               └── link5_L
    │                   └── link6_L
    │                       └── link7_L
    ├── link1_R
    │   └── link2_R
    │       └── link3_R
    │           └── link4_R
    │               └── link5_R
    │                   └── link6_R
    │                       └── link7_R
    └── link_head
        └── link_eye
```

## Joint Limits

Radians from URDF:

```text
joint1_L/R: -2.879  to  2.879
joint2_L/R: -0.8726 to  2.0943
joint3_L/R: -2.879  to  2.879
joint4_L/R: -2.879  to  0.087
joint5_L/R: -2.879  to  2.879
joint6_L/R: -0.3490 to  4.6251
joint7_L/R: -3.14   to  3.14
eye:        -1.04   to  0
head:       -2.408  to  3.2812
body:       -2.059  to  2.0594
```

Planner interpretation:

```text
14 DOF arm planning: joint1_L..joint7_L + joint1_R..joint7_R
17 DOF visualization/control: 14 arm joints + eye + head + body
```

## RViz Config

```text
mercury_b1/config/mercury_b1.rviz
```

Displays:

```text
Grid
RobotModel from /robot_description
Axes
TF tree
```

Fixed frame:

```text
base
```

This config is useful as the canonical model/link/joint reference for browser and ROS visualizers.
