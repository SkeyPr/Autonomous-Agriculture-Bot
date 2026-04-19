# AgriBot — Autonomous Agricultural Robot (ROS 2 Humble)

A fully simulated autonomous agricultural robot built in ROS 2 Humble + Gazebo Classic.

## Robot Overview
- 4-wheel differential drive chassis
- 4-DOF robotic arm (waist/shoulder/elbow/wrist)
- Parallel gripper
- Velodyne VLP-16 style 3D LiDAR on rear mast
- Intel RealSense style depth camera on arm end-effector

## Dependencies
```bash
sudo apt install -y \
  ros-humble-slam-toolbox \
  ros-humble-nav2-bringup \
  ros-humble-moveit \
  ros-humble-gazebo-ros2-control \
  ros-humble-joint-trajectory-controller \
  ros-humble-position-controllers \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-joy \
  ros-humble-teleop-twist-joy

pip3 install ultralytics
```

## Build
```bash
mkdir -p ~/agribot_ws/src
cd ~/agribot_ws/src
git clone <this-repo>
cd ~/agribot_ws
colcon build --symlink-install
source install/setup.bash
```

## Launch Sequence

### Teleoperation
```bash
ros2 launch agribot gazebo.launch.py
ros2 launch agribot joystick.launch.py
```

### SLAM Mapping
```bash
ros2 launch agribot slam.launch.py
# Drive robot around with joystick, then save map:
ros2 run nav2_map_server map_saver_cli -f src/agribot/maps/greenhouse
```

### Autonomous Navigation
```bash
# Terminal 1
ros2 launch agribot gazebo.launch.py
# Terminal 2
ros2 launch agribot map_server.launch.py
# Terminal 3
ros2 launch agribot nav2_bare.launch.py
# Terminal 4
ros2 launch agribot rviz.launch.py
# Terminal 5 — set initial pose
ros2 topic pub --once /initialpose \
  geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: "map"}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [0.1,0,0,0,0,0,0,0.1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.05]}}'
```

## Status
- [x] Robot URDF + Gazebo simulation
- [x] Teleoperation (PS3 joystick)
- [x] SLAM mapping
- [x] Nav2 localisation (AMCL)
- [ ] Autonomous waypoint navigation
- [ ] YOLO perception integration
- [ ] Arm pick sequence
- [ ] Full mission loop

## License
MIT
