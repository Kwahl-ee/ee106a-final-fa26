# Testing the vision node by hand

Bring up the vision node without the planner, ask it where the cups are from
the terminal, and move the arm to them with `arm_executor`.

These commands follow from the code and the launch files. They have not been
run on a lab computer yet.

Do not use `bringup.launch.py` for this: it starts the planner, which runs the
sweep and the recipe by itself.

To test the vision node together with the planner's sweep and closer looks,
without picking anything up, see
[Testing the looking only](../path_planning/README.md#testing-the-looking-only)
in the planner README. The rest of this page is for the vision node on its own.

## The short way

[scripts/vision_test.sh](../../scripts/vision_test.sh) does steps 5 and 2 below,
with color (HSV) detection only: no depth image is needed.

```bash
# after terminals 1 to 4 of the bring-up below
scripts/vision_test.sh node     # terminal 5: the vision node, leave it running

# terminal 6: point the camera down (step 1 below), then
scripts/vision_test.sh find
```

`find` prints each thing's position and color, and a ready-to-paste
`goto_pose` command that puts the gripper above it. `LOOK_SEC=5` looks for
longer; `HOVER=0.405` sets how far above the table the printed move puts
`wrist_3_link` (default 0.36). It also prints the height of the table top,
measured from the depth images while it looked, and the printed moves are
above that height.

The script starts the node with `shaker_mode:=leftover` and
`use_latest_tf:=true`.
The second is for the warning `No base_link -> camera_color_optical_frame for
this image: ... extrapolation ...`: it means the camera's clock and the arm's
clock disagree, so TF has nothing at the image's time stamp. With
`use_latest_tf` the node uses the newest transform instead, which is right as
long as the arm is still.

## Bring-up

One terminal each, all sourced (`source install/setup.bash`).

```bash
# 0. once
colcon build && source install/setup.bash

# 1. arm
ros2 run ur7e_utils enable_comms

# 2. MoveIt + arm_executor (wait for "arm_executor ready")
ros2 launch execution arm_executor.launch.py

# 3. camera
ros2 launch realsense2_camera rs_launch.py publish_tf:=false align_depth.enable:=true

# 4. camera position on the wrist
ros2 run tf2_ros static_transform_publisher --x -0.025 --y 0.13 --z 0.0 \
    --frame-id wrist_3_link --child-frame-id camera_color_optical_frame

# 5. vision node, reading the camera directly (the planner normally relays the images)
ros2 run vision vision_node --ros-args \
    --params-file $(ros2 pkg prefix vision)/share/vision/config/vision_params.yaml \
    -r /sweep/image_raw:=/camera/camera/color/image_raw \
    -p debug_image:=true
```

The shaker is found without the depth image by default (`shaker_mode:
leftover`, see the [README](README.md)). Add `-p shaker_mode:=depth` to use
depth instead.

## Test

In a sixth terminal. Every `goto_pose` goal moves the arm: keep a hand on the
emergency stop.

### 1. Point the camera straight down over the middle of the table

```bash
ros2 action send_goal /bartender/goto_pose bartender_interfaces/action/GoToPose \
  "{pose: {header: {frame_id: base_link}, pose: {position: {x: -0.025, y: 0.42, z: 0.51}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}}"
```

This puts the camera 0.51 m above (0, 0.55). From there it sees roughly
±0.27 m in x and ±0.15 m in y around that point at the height of the cup lips.
A cup cut off by the image edge is ignored, so keep the cups well inside that.

### 2. Ask for the positions

Wait about 2 s after the arm stops, then:

```bash
ros2 action send_goal /find_cups cup_interfaces/action/FindCups "{}"
```

- The result is a list of `{x, y, z}` in `base_link`, in meters. There are no
  labels in it and `z` is always 0.
- `table_z` is the height of the table top, and `table_measured` says whether
  it was measured from the depth images (true) or is just the parameter.
- The labels are in the vision node's own terminal:
  `(-0.250, 0.450) seen 11 times as {'red': 11}`.
- Each call returns what was seen since the previous call, so wait a second or
  two between calls.

### 3. Move above one of them

Replace `X` and `Y` with a returned position:

```bash
ros2 action send_goal /bartender/goto_pose bartender_interfaces/action/GoToPose \
  "{pose: {header: {frame_id: base_link}, pose: {position: {x: X, y: Y, z: 0.36}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}}"
```

`z: 0.36` puts the fingertips 10 cm above a cup lip if the table top is at
z = 0: 0.12 m cup + 0.14 m gripper + 0.10 m clearance. Add the table height
from the `/find_cups` result (`table_z`) if it is not 0. Use `0.405` for the
shaker (0.165 m tall). These are the placeholder heights, so check them
against the real cup before going lower.

To open and close the gripper:

```bash
ros2 service call /bartender/close_gripper std_srvs/srv/Trigger
ros2 service call /bartender/open_gripper std_srvs/srv/Trigger
```

### 4. Optional: the closer look

This gives the label and the exact position of one thing. Put the camera (not
the wrist) above it, 0.40 m up. The camera is 0.025 m in x and 0.13 m in y from
the wrist, so send the wrist to (X − 0.025, Y − 0.13, 0.40):

```bash
ros2 action send_goal /bartender/goto_pose bartender_interfaces/action/GoToPose \
  "{pose: {header: {frame_id: base_link}, pose: {position: {x: X_MINUS_0.025, y: Y_MINUS_0.13, z: 0.40}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}}"
```

Then, with the rough position from step 2:

```bash
ros2 action send_goal /refine_cup cup_interfaces/action/RefineCup "{rough: {x: X, y: Y, z: 0.0}}"
```

The result has `found`, `label` (a color, or `shaker`) and `position`.

## If nothing comes back

See what it detects:

```bash
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```

Read the vision node's status line, printed every few seconds:
`N images in, M used, skipped {'tilted': .., 'moving': .., 'no tf': ..}`.

| It says | The problem is |
| --- | --- |
| nothing, or `0 images in` | the camera (terminal 3) or the remap in terminal 5 |
| `no tf` goes up | the arm (terminal 1), the camera transform (terminal 4), or the clocks: add `-p use_latest_tf:=true` |
| `No depth image to go with this color image` | `shaker_mode` is `depth`: drop that option, or check `align_depth.enable:=true` in terminal 3 |
| cups are found but not the shaker | look at the debug image: every thing gets a magenta circle marked `beads` or `no beads`. No circle on the shaker means the `things` range does not separate it from the table, or it touches a cup or the image edge |
| `tilted` goes up | the camera is not within 8° of straight down |
| `moving` goes up | the arm has not stopped |
| images are used but nothing is found | the HSV ranges or the cup position in the image: look at the debug image |

Start again from nothing:

```bash
ros2 service call /vision/clear_detections std_srvs/srv/Trigger
```

## The robustness settings, on the RealSense

`cut_to_table`, `thing_texture`, the empty-cup check (`cup` range,
`empty_cup_share`), `max_thing_diameter` and the `spoon` label were tried
only on iPhone photos (see the
README's "Reference photos" section). With `debug_image:=true` and the camera
above the table:

| Check | Expect | If not |
| --- | --- | --- |
| Green outline round the table top | follows the table's edges, takes in all of it | a second table or the floor inside it: raise `table_min_share`; no outline at all: `cut_to_table: false` |
| Table grain and shadows | not magenta | raise `thing_texture` (14) |
| The shaker | one magenta disc with a circle | lower `thing_texture` |
| An empty cup | labeled `empty cup` | add a `cup` entry (hsv_tuner on the cup's inside) |
| Bead discs | as before | the bead ranges were not changed |
| The open shaker | `shaker`, never `spoon` | raise `shaker_dark_v` (120) |
| Spoon by mixed readings (`shaker_min_share` 0.95) | the find event's `labels` for the spoon mixed (under 95% `shaker`), labeled `spoon`; the shaker's 95% or more `shaker`, labeled `shaker` | the shaker taken for the spoon: lower `shaker_min_share`; the spoon still `shaker`: its readings are steady too, raise it towards 1.0 |
| Tape on the spoon's base, spoon in the shaker, camera above the shaker, `ros2 action send_goal /refine_cup cup_interfaces/action/RefineCup "{rough: {x: X, y: Y, z: 0.0}, want: tape}"` with the shaker's x and y | `found: true`, `label: tape`, the position on the side the spoon leans; circled in the debug image | not found: tune the range (`hsv_tuner -p name:=tape`, put it in the `hsv_ranges_file` as `tape`), lower `tape_min_area`; something else blue taken for it (a cup, beads in the shaker): lower `tape_search_radius`, raise `tape_min_above`, or narrow the range |
| No shaker on the table (`shaker_fallback_share` 0.5) | the spoon stays `spoon`, the planner says the shaker was not found | the spoon still `shaker`: raise `shaker_fallback_share`; a real shaker missed: lower it |

To look again later without the robot, save what the node sees with
`ros2 service call /vision/save_snapshot std_srvs/srv/Trigger` (it logs the
file name) and run `python3 scripts/check_reference_images.py <file>.npz`
on any computer with numpy, opencv-python and pyyaml.
