FROM tiryoh/ros2-desktop-vnc:humble

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive

RUN sudo apt-get update && sudo apt-get install -y --no-install-recommends \
    libglew2.2 \
    libglfw3 \
    libglvnd0 \
    libosmesa6 \
    python3-pip \
    python3-colcon-common-extensions \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-moveit \
    ros-humble-moveit-kinematics \
    ros-humble-moveit-planners-ompl \
    ros-humble-moveit-ros-move-group \
    ros-humble-moveit-ros-visualization \
    ros-humble-robot-state-publisher \
    ros-humble-ros-gz-bridge \
    ros-humble-ros-gz-sim \
    ros-humble-rviz2 \
    ros-humble-xacro \
    && sudo rm -rf /var/lib/apt/lists/*

RUN python3 -m pip install --no-cache-dir mujoco

COPY sim/gazebo /workspace/gazebo
COPY mercury/sim/mujoco /workspace/mercury_mujoco
COPY mercury/sim/ros2 /workspace/mercury_sim_ros2
COPY mercury/vendor/mercury_ros2 /workspace/mercury_ros2

RUN sudo chmod -R a+rX /workspace/gazebo /workspace/mercury_mujoco /workspace/mercury_sim_ros2 /workspace/mercury_ros2

WORKDIR /workspace
