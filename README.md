# 106A final project: gesture-controlled button pressing on the UR7e

Show 1-5 fingers, the UR7e presses the matching soundboard button.

## Roadmap
1. **Sense finger gestures** (code written, needs webcam test)
2. **Press a button** (code written, needs build + robot test)
3. **Rhythm** (stretch, not started)

## Layout
| Path | What |
|---|---|
| `src/perception` | `gesture` (`usb_cam` image to `/button_command`), `keyboard` (typed stand-in) |
| `src/planning` | `localizer` (ArUco to `/button_pose/<n>`), `press` (UR7e motion), bringup launch |
| `src/ros2_aruco*` | copied unchanged from lab7 |
| `tools/gesture_demo.py` | gesture sensing on a laptop, no ROS |

    webcam -> usb_cam -> /image_raw -> gesture -> /button_command -> press -> MoveIt -> UR7e
    RealSense -> aruco_node -> TF -> localizer -> /button_pose/<n> -> press

## Setup
    pip install -r requirements.txt
    python3 tools/gesture_demo.py          # laptop test

    colcon build && source install/setup.bash   # lab machine

## Run on the robot
Start the UR driver and enable the robot as in lab. Free-drive to an observation
pose where the wrist camera sees the marker; that pose is also "home". Then, in
separate terminals:

    ros2 launch planning bringup.launch.py
    ros2 run planning press                 # dry run: plans only
    ros2 run usb_cam usb_cam_node_exe       # webcam facing you (skip if using keyboard)
    ros2 run perception gesture             # or: ros2 run perception keyboard

`gesture` reads `/image_raw`; change it with `-p image_topic:=...`. To skip
`usb_cam` and open the webcam directly:

    ros2 run perception gesture --ros-args -p image_topic:="''" -p camera_index:=0

Gestures: make a fist (arms the trigger), then hold 1-5 fingers.

## Before setting `dry_run:=false`
- [ ] Measure button offsets into `src/planning/config/buttons.yaml`
- [ ] Measure `tool_length` (tool0 to fingertip); keep gripper closed
- [ ] Check `config/obstacles.yaml` (copied from lab5) matches the station, add the soundboard
- [ ] Check the camera mount values in `static_tf_transform.py`
- [ ] In RViz, compare `ar_marker_1` and the `/button_pose` values to reality
- [ ] First live run: pendant speed slider low, hand on e-stop, and a large `tool_length`
      margin (e.g. +0.03) so the "press" stops in the air

    ros2 run planning press --ros-args -p dry_run:=false -p tool_length:=<measured + 0.03>

The board is assumed to lie flat, with the tool pressing straight down.

## Tests
    PYTHONPATH=src/perception:src/planning python3 -m pytest src/perception/test/test_gestures.py src/planning/test/test_geometry.py
