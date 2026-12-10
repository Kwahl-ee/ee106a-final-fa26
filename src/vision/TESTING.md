# What to test in the vision node (branch `swirl-pour-model`)

Only the vision changes that have not run on the real camera yet. The whole
robot run, in stages, is in
[path_planning/TESTING.md](../path_planning/TESTING.md): stages 1 and 2 there
cover the sweep and the bead level. This page is for trying the new shaker
and lid detection without the planner.

## 0. The robustness settings, on the RealSense

`cut_to_table`, `thing_texture`, the empty-cup check (`cup` range,
`empty_cup_share`), `max_thing_diameter` and the new `opening_dark_v` (120)
and `opening_dark_share` (0.6) were tried only on iPhone photos (see the
README's "Reference photos" section). With `debug_image:=true` and the camera
above the table:

| Check | Expect | If not |
| --- | --- | --- |
| Green outline round the table top | follows the table's edges, takes in all of it | a second table or the floor inside it: raise `table_min_share`; no outline at all: `cut_to_table: false` |
| Table grain and shadows | not magenta | raise `thing_texture` (14) |
| The shaker | one magenta disc with a circle | lower `thing_texture` |
| An empty cup | labeled `empty cup` | add a `cup` entry (hsv_tuner on the cup's inside) |
| Bead discs | as before | the bead ranges were not changed |

## 1. Saved images, no robot

Save snapshots from the running node (bring-up in section 2), with the camera
pointing down:

```bash
# saves /tmp/vision_snapshot_HHMMSS.npz; the vision node logs the name
ros2 service call /vision/save_snapshot std_srvs/srv/Trigger
```

Then, on any computer with numpy, opencv-python and pyyaml:

```bash
python3 scripts/check_reference_images.py /tmp/vision_snapshot_*.npz --mode metal
```

It prints each thing found and writes the debug image to
`reference_images/checked/`, with each thing's numbers under it
(`S 0.29 sdV 0.19 hi 0.02 dark 0.58 score 1.13`).

| Check | Expect | If not |
| --- | --- | --- |
| The shaker and the lid are each one thing | one circle each | split in pieces or missing: lower `thing_texture`, check the green table outline |
| They outscore every cup by a clear margin | metal over 1 | change `METAL_WEIGHTS` in `detection.py`: the order is (1 − S), spread of V, highlights, no depth |
| `dark` tells them apart | near 1 for the open shaker, under 0.6 for the lid | `opening_dark_v` (120) and `opening_dark_share` (0.6) in the yaml |

## 2. The node on its own

One terminal each, all sourced (`source install/setup.bash`). Do not use
`bringup.launch.py` here: it starts the planner.

```bash
ros2 run ur7e_utils enable_comms
ros2 launch execution arm_executor.launch.py          # wait for "arm_executor ready"
ros2 launch realsense2_camera rs_launch.py publish_tf:=false align_depth.enable:=true
ros2 run tf2_ros static_transform_publisher --x -0.025 --y 0.13 --z 0.0 \
    --frame-id wrist_3_link --child-frame-id camera_color_optical_frame
ros2 run vision vision_node --ros-args \
    --params-file $(ros2 pkg prefix vision)/share/vision/config/vision_params.yaml \
    -r /sweep/image_raw:=/camera/camera/color/image_raw \
    -p debug_image:=true -p shaker_mode:=metal -p use_latest_tf:=true
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```

Point the camera straight down over the middle of the table (this moves the arm):

```bash
ros2 action send_goal /bartender/goto_pose bartender_interfaces/action/GoToPose \
  "{pose: {header: {frame_id: base_link}, pose: {position: {x: -0.025, y: 0.42, z: 0.335}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}}"
```

`z: 0.335` is 0.51 m above a table top at z = −0.175.

| Check | Expect | If not |
| --- | --- | --- |
| Things | a magenta circle on every cup, the shaker and the lid | none on the shaker or lid: `No depth image to go with this color image` in the log means the aligned depth is not arriving |
| Numbers | under each thing with no beads: `S .. sdV .. hi .. nodepth .. dark .. score ..` | |
| Labels | `shaker` on the open shaker, `lid` on the lid | tune as in part 1. `metal_min_score` is 0, so nothing is dropped yet: set it between the cups' scores and the metal's once you have read them |

Then ask what it saw, and for a closer look at one place (X, Y from the
first answer):

```bash
ros2 action send_goal /find_cups cup_interfaces/action/FindCups "{}"
ros2 action send_goal /refine_cup cup_interfaces/action/RefineCup "{rough: {x: X, y: Y, z: 0.0}}"
```

| Check | Expect |
| --- | --- |
| `/find_cups` result | `positions` best seen first with `labels` the same length; a `lid` and a `shaker` among them |
| `/refine_cup` on a cup | `label` its color and `bead_height` in meters; the node logs `beads N cm deep, their top M cm across`. Compare with a ruler |
| `/refine_cup` on the shaker or lid | `label` `shaker` or `lid`, `bead_height` NaN, and a log line `thing with no beads, taken for ...` with the numbers |

Start again from nothing:

```bash
ros2 service call /vision/clear_detections std_srvs/srv/Trigger
```
