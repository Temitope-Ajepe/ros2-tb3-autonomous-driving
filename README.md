# ros2-tb3-autonomous-driving
Autonomous line following for a TurtleBot3 Burger using camera-based perception, built with ROS 2 Humble and tested in Gazebo

## Where to look

- `track_following/` - Part I: my own camera-only track follower, with detector (`lane_core.py`) and ROS 2 node (`lane_node.py`), results, videos and pictures. Start here.
- `config/` - camera and lane parameter files from the test sessions.
- `calibration/` - camera calibration images and data.
- `robot/` - files used on the robot.
