ROS driver for HTC VIVE Tracker based on libsurvive

## Features

1. Capture raw tracking data from VIVE lighthouse & trackers using open-source library `libsurvive`.
2. Auto-detect all connected devices, filter out VIVE controllers (serial number starts with LHB) and only output tracker 6DoF poses.
3. Create an independent ROS topic for each tracker. Automatically replace `-` in serial numbers with underscores to comply with ROS naming rules.
4. Continuously publish standard `geometry_msgs/PoseStamped` pose messages under native tracking coordinate frame `world`.
5. Collect button, touchpad and trigger axis input from VIVE controllers, support vibration feedback when system button is pressed.
6. Capture Ctrl+C SIGINT signal to shut down tracking context gracefully and release hardware resources safely.

## Dependencies

- Compiled & installed libsurvive library


## Build \& Run 

### ROS1 Noetic

```Plain Text
cd ~/catkin_ws/src
git clone YOUR_REPO_URL vive_tracker_ros
cd ..
catkin_make
source devel/setup.bash

rosrun vive_tracker_ros vive_tracker_pose_node

```

### ROS2 Jazzy

```Plain Text
cd ~/jazzy_ws/src
git clone YOUR_REPO_URL vive_tracker_ros
cd ..
colcon build --packages-select vive_tracker_ros
source install/setup.bash

ros2 run vive_tracker_ros vive_tracker_node

```

## Published Topics

**Topic:**`/vive_tracker/pose_<DEVICE_SN>`

**Type:**

- ROS1: `geometry_msgs/PoseStamped`

- ROS2: `geometry_msgs/msg/PoseStamped`

**Fields:**

- `frame_id: world`

- `stamp`: high\-precision tracking timestamp

- `pose`: 3D position \+ wxyz quaternion rotation

## Device Filter Rule

This program automatically skips VIVE controllers whose serial numbers start with `LHB`, only trackers will output pose data. Comment the related judgment code if you need controller pose output.

## Debug Commands

### ROS1

```Plain Text
rostopic list | grep vive
rostopic echo /vive_tracker/pose_XXX
```

### ROS2

```Plain Text
ros2 topic list | grep vive
ros2 topic echo /vive_tracker/pose_XXX
ros2 topic bw /vive_tracker/pose_XXX

```

## Common Issues

1. Initialization failed on startup: Make sure libsurvive is properly installed and run `sudo ldconfig` to refresh library cache.
2. No tracker detected: Check power supply of lighthouse / tracker and USB camera permissions.
3. Cannot exit with Ctrl+C: The program only handles SIGINT / SIGTERM, avoid force-killing the process.