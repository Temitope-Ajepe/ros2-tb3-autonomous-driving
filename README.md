# ros2-tb3-autonomous-driving
Autonomous line following for a TurtleBot3 Burger using camera-based perception (ROS 2 Humble). Part I of the Robotics Project, tested on the real robot.

## Stage 1: ROBOTIS autorace pipeline, launched and tuned

The ROBOTIS `turtlebot3_autorace` packages (ROS 2 Humble) run on the real robot with the camera at 320x240, the size the calibration was made at:

1. `intrinsic_camera_calibration.launch.py`: rectified image.
2. `extrinsic_camera_calibration.launch.py`: bird's-eye projection of the road.
3. `detect_lane.launch.py`: HSV thresholds for the yellow and white lines, line fitting, lane centre.
4. `control_lane.launch.py`: PD controller on the lane centre; the speed drops in curves.

Our saved parameters are loaded into the running nodes: `config/image_projection_final.yaml` and `config/detect_lane_final.yaml`. The controller is a modified copy of the ROBOTIS `control_lane.py` (`robot/control_lane.py`), built in an overlay workspace so that the ROBOTIS launch file starts it.

Changes to the controller: a shutdown fix (zero command on Ctrl+C), a jump filter (a lane centre that jumps by more than 150 px between two frames is ignored), and tuned Kp, Kd and speed cap. ROBOTIS defaults: Kp 0.0025, Kd 0.007, speed cap 0.05 m/s.

| Kp | Kd | Speed cap | Curve slowing | Lap | Result |
|---|---|---|---|---|---|
| 0.0025 | 0.007 | 0.05 | 2.2 | 2:07 | touches the line in curve 1 |
| 0.0035 | 0.007 | 0.05 | 2.2 | 2:04 | nearly leaves in curve 3 |
| 0.0035 | 0.010 | 0.05 | 2.2 | 2:04 | curve 3 better |
| 0.0035 | 0.010 | 0.08 | 2.2 | - | falls out in curve 3 |
| 0.0035 | 0.010 | 0.065 | 2.2 | 1:44 | clean |
| 0.0035 | 0.010 | 0.08 | 3.5 | 1:31 | touches the line in curves 1 and 3 |
| 0.0035 | 0.010 | 0.07 | 3.5 | 1:36 | touches the line in curve 1, wobbles in curve 3 |
| 0.0035 | 0.010 | 0.065 | 2.2 | **1:43** | **clean, with the jump filter (recorded run)** |

Result: the full track, including the S curve, completed with the ROBOTIS launch files and the tuned parameters. Robot (left) and detector view (right): https://drive.google.com/file/d/1-xFWYsVn5uxFxpNYq9RQUGVJSMcLcw-W/view?usp=sharing

Detector (left) and bird's-eye projection (right):

![ROBOTIS detector and projection](robot/images/robotis_detector.png)

![Robot at the start](robot/images/robotis_start.jpg)

![Robot near the end of the lap](robot/images/robotis_finish.jpg)

## Stage 2: Camera-only track follower (`track_following/`)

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

### Run (ROS_DOMAIN_ID=30)
1. Bring up the robot and the camera (see `config/`), then the rectified image:
   `ros2 launch turtlebot3_autorace_camera intrinsic_camera_calibration.launch.py`
2. `python3 track_following/lane_node.py --ros-args -p image_topic:=/camera/image_rect`
3. Start: `ros2 param set /my_lane_node enabled true`
   Stop: `ros2 param set /my_lane_node enabled false` (or Ctrl+C)
4. View the detector: `rqt` -> Image View -> `/my_lane/debug`

Defaults: speed 0.05 m/s, kp 1.5 (parameters `speed`, `kp`).
Fastest clean setting: speed 0.14 m/s (lap about 46 s); fallback 0.12 m/s (lap about 52 s).

### Result
One full lap of the track including the S curve. Robot (left) and detector view (right):
- Baseline lap at 0.05 m/s, about 2 min: https://drive.google.com/file/d/1M1kje91CTkD2HMcKkweDm00R0RKXdPEr/view?usp=sharing
- Fast lap at 0.14 m/s, 46 s: https://drive.google.com/file/d/1A3OvRmJjrl7_Os-0-SHTa6iXcNYv5hPz/view?usp=sharing

![Robot on the S curve](track_following/images/s_curve.png)

![Robot finishing the lap](track_following/images/finish.png)

### Limits
- Thresholds are tuned to the lab lighting; 0.14 m/s was the fastest clean setting.
- Proportional control only: in tight curves the robot sits off-centre; in the tightest
  left curve it comes close to the outer line.
- No smoothing of the error.

## Credits
- Camera calibration and rectification: ROBOTIS `turtlebot3_autorace_camera`.
- Written in guided steps with the help of an AI assistant (Claude).

## Where to look

- `track_following/` - Stage 2: camera-only track follower, with detector (`lane_core.py`) and ROS 2 node (`lane_node.py`), results, videos and pictures.
- `config/` - camera and lane parameter files from the test sessions.
- `calibration/` - camera calibration images and data.
- `robot/` - Stage 1: the modified ROBOTIS `control_lane.py`, the tweak table (`TWEAKS.md`) and pictures.
