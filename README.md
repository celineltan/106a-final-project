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
    ros2 run planning press --ros-args -p dry_run:=true   # plans only
    ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:="/dev/video6"      # webcam facing you (skip if using keyboard)
    ros2 run perception sequence           # or: ros2 run perception keyboard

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

## Before moving the arm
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
Bringup finds cups by color (`config/colors.yaml`):

| 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|
| blue | green | light pink | white | dark pink | red | yellow | purple |

Buttons 1-5 are that many fingers. 6 = thumb + pinky, 7 = index + pinky,
8 = thumb + index + pinky.

### Press defaults
`press` **moves the arm by default**, presses 7 mm deep and closes the gripper
before its first motion. `play` moves the arm too, with the same depth and gripper
behaviour.

- **Open the gripper before every start.** `/toggle_gripper` only toggles, so a
  closed gripper would open. Otherwise add `-p close_gripper:=false`.
- Plan without moving (`press` only): `-p dry_run:=true`
- Fine tuning: `-p depth:=0.003` (max 0.02), `-p x_offset:=0.001`, and
  `y_offset` / `z_offset` (base_link, meters)

### Button 4: tag 23
The white button is found by an ArUco tag (id 23, `DICT_5X5_250`) taped flat on top.
Color mode starts the tag detector for it. Pass the black square's measured width:
`ros2 launch planning bringup.launch.py tag_size:=0.04` (meters).

### ArUco tags instead of colors
If the camera tints the image so colors cannot be told apart, put one tag on top of
each cup (tag id = button number) and launch with `detector:=aruco`.

    python tools/make_tags.py                  # writes tags/tag_1.png .. tag_8.png
    ros2 launch planning bringup.launch.py detector:=aruco

Print at 100% scale, measure the black square with a ruler, and pass it:
`ros2 launch planning bringup.launch.py detector:=aruco tag_size:=0.05` (meters;
default 0.04). A wrong size puts every cup at the wrong distance.
`calibrate_colors` also outlines every tag it sees, to check they are readable.
Tags need the camera link in `tf` (both optical frames are linked to the wrist).

### Calibrating colors (do this if cups are not found)
    ros2 run planning calibrate_colors     # with bringup running
Press 1-8, click that cup's top, check the green highlight covers only it,
repeat, then `s` to save. `colcon build`, source, restart bringup.

`play` only needs the cups used in the sequence (`-p require_all:=true` for all).

- Put the cups **upside down** so the press lands on a flat top.
- Tune the HSV ranges and the `workspace` box under lab lighting.
- Cups are not added to MoveIt's scene: keep the viewing pose high above them,
  check paths in RViz, or add boxes to `obstacles.yaml`.
- Compare the printed positions with reality and dry run before moving.

## Two-hand sequences
| Hands | Meaning |
|---|---|
| One open palm (other hand down or fist) | Start recording / stop |
| Right hand + left hand | Add step: button (right: 1, 2, 4, 5, 6, 8), measures until the next press (left: 2, 3, 4, 6, 7, 8) |
| Both open palms | Cancel |
| Fists or no hands | Ready for the next command |

    python3 tools/sequence_demo.py            # laptop, no model file needed
    ros2 run perception sequence              # publishes /sequence when recording stops

Numbers 6, 7, 8 are thumb+pinky, index+pinky and thumb+index+pinky. One measure is
3 beats at 72 bpm (2.5 s). The node publishes a score; set `-p speed:=50.0` to match
the pendant slider.

### Playing a sequence on the arm
Between cups the arm lifts, crosses and lowers in one move with rounded corners
(`-p blend:=0.015`, meters; `0.0` gives sharp corners). Lifting uses
`travel_speed`; only the downward press uses `press_speed`.
With bringup running, run `play` **instead of** `press`:

    ros2 run planning play                    # executes after planning and timing checks
    ros2 run perception sequence
    ros2 run planning play --ros-args -p 'required_buttons:=[5,4,1,2]'


It plans the whole sequence first and sends one trajectory. It refuses if a cup in
the sequence is not detected or the tempo is too fast. A hand-typed
`[[button, repeats], ...]` list still works, with the `beat` parameter.
Before sending a sequence, do the checklist above. The first approach and the
return use RRT, which does not know about the cups, so check them in RViz.
A pendant speed slider below 100% stretches the beat.

### Playing your own rhythm
Send a score instead of a gesture sequence: each note is `[button, beats until
the next note]`. The `beat` parameter is ignored for scores.

    ros2 topic pub --once /sequence std_msgs/msg/String "{data: '{\"bpm\": 40, \"notes\": [[1,2],[1,2],[3,4]]}'}"

Each press is timed to reach the bottom on its beat. If the tempo is too fast,
`play` refuses and says which move limits it and the fastest tempo that fits.
Leave `bpm` out to play at 90% of the fastest tempo. Try with `-p dry_run:=true`
first. Up to 64 notes. Not yet tested on the arm.

## Tests
    PYTHONPATH=src/perception:src/planning python3 -m pytest src/perception/test src/planning/test/test_geometry.py

## Web sequence builder

Arrange the six clips measure by measure, preview them, and send the score to `play`.
On the lab computer, with ROS sourced and `play` running:

    python3 web/server.py

Open http://localhost:8000. Set the page's speed box to match the pendant slider.
The server only accepts this computer. There is no stop button on the page: use the E-stop.
