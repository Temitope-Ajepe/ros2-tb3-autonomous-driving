# ros2-tb3-autonomous-driving
Autonomous line following for a TurtleBot3 Burger using camera-based perception (ROS 2 Humble). Part I of the Robotics Project, tested on the real robot.

## Camera lane follower (TurtleBot3 Burger)

Classical computer-vision lane following: yellow line on the left, white line on the right.
Camera only, no lidar. Two files:

- `lane_core.py` - detector and steering: HSV thresholds for yellow and white, a trapezoid
  region of interest, several look-ahead rows (the first row that finds a line is used),
  lane centre = halfway between the two lines (or the visible line plus half a lane width),
  error scaled to -1..+1, `angular.z = -kp * error`.
- `lane_node.py` - ROS 2 node. Subscribes to `/camera/image_rect`, publishes `/cmd_vel`,
  `/my_lane/error` and a debug picture `/my_lane/debug`. The robot only moves when the
  parameter `enabled` is true, and it sends a zero command when disabled, on Ctrl+C,
  or after about 0.5 s without any line.

![detector view on a recorded frame](track_following/debug_view.png)

Green trapezoid = region the detector looks at. Orange dot = yellow line, cyan dot = white
line, red dot = lane centre the robot steers toward.

## Run (ROS_DOMAIN_ID=30)
1. Bring up the robot and the camera (see `config/`), then the rectified image:
   `ros2 launch turtlebot3_autorace_camera intrinsic_camera_calibration.launch.py`
2. `python3 track_following/lane_node.py --ros-args -p image_topic:=/camera/image_rect`
3. Start: `ros2 param set /my_lane_node enabled true`
   Stop: `ros2 param set /my_lane_node enabled false` (or Ctrl+C)
4. View the detector: `rqt` -> Image View -> `/my_lane/debug`

Defaults: speed 0.05 m/s, kp 1.5 (parameters `speed`, `kp`).
Fastest clean setting: speed 0.14 m/s (lap about 46 s); fallback 0.12 m/s (lap about 52 s).

## Result
One full lap of the track including the S curve. Robot (left) and detector view (right):
- Baseline lap at 0.05 m/s, about 2 min: https://drive.google.com/file/d/1M1kje91CTkD2HMcKkweDm00R0RKXdPEr/view?usp=sharing
- Fast lap at 0.14 m/s, 46 s: https://drive.google.com/file/d/1A3OvRmJjrl7_Os-0-SHTa6iXcNYv5hPz/view?usp=sharing

![Robot on the S curve](track_following/images/s_curve.png)

![Robot finishing the lap](track_following/images/finish.png)

## Limits
- Thresholds are tuned to the lab lighting; 0.14 m/s was the fastest clean setting.
- Proportional control only: in tight curves the robot sits off-centre; in the tightest
  left curve it comes close to the outer line.
- No smoothing of the error.

## Credits
- Camera calibration and rectification: ROBOTIS `turtlebot3_autorace_camera`.
- Written in guided steps with the help of an AI assistant (Claude).

## Where to look

- `track_following/` - Part I: camera-only track follower, with detector (`lane_core.py`) and ROS 2 node (`lane_node.py`), results, videos and pictures. Start here.
- `config/` - camera and lane parameter files from the test sessions.
- `calibration/` - camera calibration images and data.
- `robot/` - files used on the robot.
