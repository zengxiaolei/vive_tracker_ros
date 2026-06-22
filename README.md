ROS driver for HTC VIVE Tracker based on libsurvive

## Features

1. Capture raw tracking data from VIVE lighthouse & trackers using open-source library `libsurvive`.
2. Auto-detect all connected devices, filter out VIVE controllers (serial number starts with LHB) and only output tracker 6DoF poses.
3. Create an independent ROS topic for each tracker. Automatically replace `-` in serial numbers with underscores to comply with ROS naming rules.
4. Continuously publish standard `geometry_msgs/PoseStamped` pose messages under native tracking coordinate frame `world`.
5. Collect button, touchpad and trigger axis input from VIVE controllers, support vibration feedback when system button is pressed.
6. Capture Ctrl+C SIGINT signal to shut down tracking context gracefully and release hardware resources safely.

## Dependencies

- Ubuntu 20.04 + ROS Noetic
- Compiled & installed libsurvive library
- ros-noetic-roscpp, ros-noetic-geometry-msgs

## Build & Install

1. Clone this repo into your catkin workspace src folder

```
cd ~/catkin_ws/src
git clone YOUR_REPOSITORY_URL
cd ..
catkin_make
source devel/setup.bash
```

## Run

```
rosrun vive_survive_tracker_ros vive_tracker_pose_node
```

## Published Topics

Tracker pose topic format: `/vive_tracker/pose_DEVICE_SERIAL_NUMBER`

Message type: `geometry_msgs/PoseStamped`

- frame_id: `world` (native tracking world frame from libsurvive)
- stamp: High-precision raw timestamp from tracking system
- pose: 3D position + quaternion rotation of tracker

## Device Filter Rule

This program automatically skips VIVE controllers whose serial numbers start with `LHB`, only trackers will output pose data. Comment the related judgment code if you need controller pose output.

## Debug Commands

```
# List all tracker pose topics
rostopic list | grep /vive_tracker/pose
# Print real-time pose of single tracker
rostopic echo /vive_tracker/pose_YOUR_TRACKER_SN
```

## Common Issues

1. Initialization failed on startup: Make sure libsurvive is properly installed and run `sudo ldconfig` to refresh library cache.
2. No tracker detected: Check power supply of lighthouse / tracker and USB camera permissions.
3. Cannot exit with Ctrl+C: The program only handles SIGINT / SIGTERM, avoid force-killing the process.