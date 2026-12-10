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

Save an image of the empty table and one with the things on it, from the same
camera position (the arm must not move in between), then:

```bash
ros2 run vision metal_check scene.npz --empty empty_table.npz
```

Each can be a picture file or a snapshot from the node (below). It prints one line per blob, best score first, and saves `scene_metal.png` next to the scene:

```
1. at (900, 300), 162 px across: S 0.01 sdV 0.30 hi 0.02 dark 1.00 score 1.65 -> shaker
2. at (1100, 550), 112 px across: S 0.02 sdV 0.14 hi 0.10 dark 0.00 score 1.57 -> lid
3. at (300, 300), 141 px across: S 0.80 sdV 0.01 hi 0.00 dark 0.00 score 0.22 -> not metal
```

| Check | Expect | If not |
| --- | --- | --- |
| The shaker and the lid are each one blob | one circle each on `scene_metal.png` | split in pieces or missing: `--threshold` lower (default 30) |
| They outscore every cup by a clear margin | cups near 0.2, metal over 1 in the made-up scene | change `METAL_WEIGHTS` in `detection.py`: the order is (1 − S), spread of V, highlights, no depth |
| `dark` tells them apart | near 1 for the open shaker, near 0 for the lid | `opening_dark_v` (70) and `opening_dark_share` (0.3) in the yaml |

Without `--empty` it uses the table's color instead, as the node does when it
has no depth. A gray shaker is the table's hue and will be missing: that is
the case the depth image is for.

To get the two images from the running node (bring-up below), with the camera
pointing down:

```bash
# saves /tmp/vision_snapshot_HHMMSS.npz; the vision node logs the name
ros2 service call /vision/save_snapshot std_srvs/srv/Trigger
```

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
