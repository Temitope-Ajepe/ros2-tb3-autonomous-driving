# ROBOTIS control_lane tweaks (3 Dec session, camera 320x240)

Pipeline: ROBOTIS projection and detect_lane with saved parameters
(config/image_projection_final.yaml, config/detect_lane_final.yaml),
control_lane.py with a shutdown fix and the tweaks below.

| Kp | Kd | Speed cap | Curve slowing | Lap | Result |
|---|---|---|---|---|---|
| 0.0025 | 0.007 | 0.05 | 2.2 | 2:07 | touches the line in curve 1 |
| 0.0035 | 0.007 | 0.05 | 2.2 | 2:04 | nearly leaves in curve 3 |
| 0.0035 | 0.010 | 0.05 | 2.2 | 2:04 | curve 3 better |
| 0.0035 | 0.010 | 0.08 | 2.2 | - | falls out in curve 3 |
| 0.0035 | 0.010 | 0.065 | 2.2 | 1:44 | clean |
| 0.0035 | 0.010 | 0.08 | 3.5 | 1:31 | touches the line in curves 1 and 3 |
| 0.0035 | 0.010 | 0.07 | 3.5 | 1:36 | touches the line in curve 1, wobbles in curve 3 |
| 0.0035 | 0.010 | 0.065 | 2.2 | 1:43 | clean (recorded run) |
