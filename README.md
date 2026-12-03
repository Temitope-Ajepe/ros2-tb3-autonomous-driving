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

## Stage 2: additional experiment, camera-only track follower

After the ROBOTIS pipeline worked, we also wrote, with the help of an AI assistant (Claude), a simpler camera-only follower (`track_following/`: `lane_core.py` for detection and steering, `lane_node.py` as ROS 2 node) to see how much faster it could go. It needs fewer steps per frame and reaches a lap of about 46 s at 0.14 m/s (about 52 s at 0.12 m/s), against about 2 minutes at 0.05 m/s.

- Baseline lap at 0.05 m/s: https://drive.google.com/file/d/1M1kje91CTkD2HMcKkweDm00R0RKXdPEr/view?usp=sharing
- Fast lap at 0.14 m/s: https://drive.google.com/file/d/1A3OvRmJjrl7_Os-0-SHTa6iXcNYv5hPz/view?usp=sharing

Run: `python3 track_following/lane_node.py --ros-args -p image_topic:=/camera/image_rect`, then `ros2 param set /my_lane_node enabled true`. Limits: the colour thresholds are tuned to the lab lighting, and the control is proportional only.

## Credits
- Camera calibration and rectification: ROBOTIS `turtlebot3_autorace_camera`.
- Written in guided steps with the help of an AI assistant (Claude).

## Where to look

- `track_following/` - Stage 2: camera-only track follower, with detector (`lane_core.py`) and ROS 2 node (`lane_node.py`), results, videos and pictures.
- `config/` - camera and lane parameter files from the test sessions.
- `calibration/` - camera calibration images and data.
- `robot/` - Stage 1: the modified ROBOTIS `control_lane.py`, the tweak table (`TWEAKS.md`) and pictures.
