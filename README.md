# 106A final project: gesture-controlled button pressing on the UR7e

Show a hand gesture, the UR7e presses the matching soundboard button.

## Roadmap
1. **Sense finger gestures** (code written, needs webcam test)
2. **Press a button** (code written, needs build + robot test)
3. **Sequences and rhythm** (two-hand recording and arm playback written; untested on the robot)

## Layout
| Path | What |
|---|---|
| `src/perception` | `gesture` (`usb_cam` image to `/button_command`), `keyboard` (typed stand-in) |
| `src/planning` | `localizer` (ArUco to `/button_pose/button_<n>`), `press` (UR7e motion), bringup launch |
| `src/ros2_aruco*` | copied unchanged from lab7 |
| `tools/gesture_demo.py` | gesture sensing on a laptop, no ROS |

    webcam -> usb_cam -> /image_raw -> gesture -> /button_command -> press -> MoveIt -> UR7e
    RealSense -> aruco_node -> TF -> localizer -> /button_pose/button_<n> -> press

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

Make a fist (arms the trigger), then hold:

| Hand | 1-5 fingers | Thumbs up | Thumbs down | I love you |
|---|---|---|---|---|
| Sends | 1-5 (press button) | 6 | 7 | 8 |

6-8 are published but not assigned to any action yet.

This needs the model file (about 8.4 MB, not in git), once per machine:

    mkdir -p models && curl -fLo models/gesture_recognizer.task https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task

The node looks in `~/106a-final-project/models/`; override with `-p model_path:=...`.
Other modes: `-p mode:=count` (fingers only, no model file) or `-p mode:=gesture`
(named gestures only: point=1, victory=2, thumb up=3, thumb down=4, palm=5).
In the demo use `--mode`.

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

## Colored cups
Bringup finds cups by color by default (`config/colors.yaml`): 1 green, 2 orange,
3 magenta. Button 4 is deactivated. The `tf` node attaches RealSense's
`camera_link` to `wrist_3_link`, so both the depth frames and the color optical
frame used by `detector:=tag` are connected to the robot.

- Put the cups **upside down** so the press lands on a flat top.
- Tune the HSV ranges and the `workspace` box under lab lighting.
- Cups are not added to MoveIt's scene: keep the viewing pose high above them,
  check paths in RViz, or add boxes to `obstacles.yaml`.
- Compare the printed positions with reality and dry run before moving.

## Two-hand sequences
| Hands | Meaning |
|---|---|
| One open palm (other hand down or fist) | Start recording / stop |
| Right 1-3 fingers + left 1-4 fingers | Add step: button (right), presses in that beat (left) |
| Both open palms | Cancel |
| Fists or no hands | Ready for the next command |

    python3 tools/sequence_demo.py            # laptop, no model file needed
    ros2 run perception sequence              # publishes /sequence when recording stops

### Playing a sequence on the arm
With bringup running, run `play` **instead of** `press`:

    ros2 run planning play                    # dry run: plans and checks timing
    ros2 run perception sequence

It plans the whole sequence first and sends one trajectory. Presses land
`beat` seconds apart per step (default 8; `-p beat:=10.0`), split evenly by
repeats. It refuses if cups 1-3 are not all detected or the beat is too short.
Before `dry_run:=false`, do the checklist above. The first approach and the
return use RRT, which does not know about the cups, so check them in RViz.
A pendant speed slider below 100% stretches the beat.

## Tests
    PYTHONPATH=src/perception:src/planning python3 -m pytest src/perception/test src/planning/test/test_geometry.py
