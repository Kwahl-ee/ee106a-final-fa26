# Testing the vision node by hand

Bring up the vision node without the planner, ask it where the cups are from
the terminal, and move the arm to them with `arm_executor`.

These commands follow from the code and the launch files. They have not been
run on a lab computer yet.

Do not use `bringup.launch.py` for this: it starts the planner, which runs the
sweep and the recipe by itself.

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

Add `-p shaker_mode:=fill` to step 5 to find the shaker without the depth
image (see the [README](README.md)).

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

`z: 0.36` puts the fingertips 10 cm above a cup lip: 0.12 m cup + 0.14 m
gripper + 0.10 m clearance. Use `0.405` for the shaker (0.165 m tall). These
are the placeholder heights, so check them against the real cup before going
lower.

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
| `no tf` goes up | the arm (terminal 1) or the camera transform (terminal 4) |
| `tilted` goes up | the camera is not within 8° of straight down |
| `moving` goes up | the arm has not stopped |
| images are used but nothing is found | the HSV ranges or the cup position in the image: look at the debug image |

Start again from nothing:

```bash
ros2 service call /vision/clear_detections std_srvs/srv/Trigger
```
