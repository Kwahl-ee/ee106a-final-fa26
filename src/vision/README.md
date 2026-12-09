# vision

The `vision` node (`vision_node`). It finds the cups and the shaker for the
planner: the planner moves the camera and passes its images on, and this node
answers two actions with what is on the table and where.

**Status: builds on the lab computers. Checked against the planner without ROS,
on synthetic camera images. See [Incomplete](#incomplete) before a real run.**

## Running it

Normally it is started by the planner's launch file, with everything else:

```bash
ros2 launch path_planning bringup.launch.py recipe:=B
```

See the [planner README](../path_planning/README.md) for the full startup.
To use your own parameter file, add `vision_params:=/full/path/to/params.yaml`.

### On its own

For tuning, without the planner. The arm must be connected
(`ros2 run ur7e_utils enable_comms`), because positions come from TF. Not yet
tried on a lab computer in this form.

```bash
# 1. camera, with aligned depth and without its own TF tree
ros2 launch realsense2_camera rs_launch.py publish_tf:=false align_depth.enable:=true

# 2. where the camera sits on the wrist (same numbers as bringup.launch.py)
ros2 run tf2_ros static_transform_publisher --x -0.025 --y 0.13 --z 0.0 \
    --frame-id wrist_3_link --child-frame-id camera_color_optical_frame

# 3. the node, reading the camera directly instead of the planner's relay
ros2 run vision vision_node --ros-args \
    --params-file $(ros2 pkg prefix vision)/share/vision/config/vision_params.yaml \
    -p debug_image:=true \
    -r /sweep/image_raw:=/camera/camera/color/image_raw

# 4. point the camera straight down at the table, hold still, then ask
ros2 action send_goal /find_cups cup_interfaces/action/FindCups "{}"
ros2 action send_goal /refine_cup cup_interfaces/action/RefineCup \
    "{rough: {x: 0.0, y: 0.55, z: 0.0}}"
```

`rqt_image_view /vision/debug_image` shows each detection drawn on the image.

[TESTING.md](TESTING.md) has the full walk-through: these steps, moving the arm
above the cups it reports, and what to check when nothing comes back.

## Interfaces

The two actions, with their fields and the order of calls, are described in
the [cup_interfaces README](../cup_interfaces/README.md).

| Name | Kind | Direction | Contents |
| --- | --- | --- | --- |
| `/sweep/image_raw` | topic | in | color images, passed on by the planner |
| `/camera/camera/color/camera_info` | topic | in | camera intrinsics |
| `/camera/camera/aligned_depth_to_color/image_raw` | topic | in | depth, only for `shaker_mode: depth` |
| TF `base_link` ← `camera_color_optical_frame` | tf | in | where the camera was when each image was taken |
| `/find_cups` | action | serves | `cup_interfaces/FindCups`: rough position of everything seen in the sweep |
| `/refine_cup` | action | serves | `cup_interfaces/RefineCup`: label (a color, or `shaker`) and exact position of the thing under the camera |
| `/vision/clear_detections` | service | serves | `std_srvs/Trigger`: forget the sweep so far |
| `/vision/save_snapshot` | service | serves | `std_srvs/Trigger`: save the next usable image, depth and camera pose to `snapshot_dir` (`/tmp`) as `.npz` |
| `/vision/debug_image` | topic | out | detections drawn on the image, when `debug_image` is true |

## How it finds things

Code: [vision_node.py](vision/vision_node.py) (ROS side) and
[detection.py](vision/detection.py) (image and geometry, no ROS).

**Which images count.** At most 5 a second. An image is used only if the
camera was within 8° of straight down and moving slower than 3 cm/s when it
was taken. The rest are skipped.

**Cups.** All cups look the same from above, so a cup is found by the color of
its beads:

1. Threshold the image in HSV, once per color.
2. Join the speckles into one disc. Discs cut off by the image edge are ignored.
3. The disc's size gives the bead height (the cup is a cone, so its width at
   the bead surface says how full it is).
4. Cast the middle of the disc onto the bead surface to get (x, y) in `base_link`.

**Shaker** (`shaker_mode: depth`, the default). Color is not used:

1. Turn the aligned depth image into heights above the table.
2. Keep points between halfway from cup lip to shaker top, and 4 cm above the
   shaker top, over the table area.
3. The largest round patch of those points is the shaker's top. A patch must
   fill at least 30% of its enclosing circle.

**Shaker without depth** (`shaker_mode: fill`). One HSV range (the `rims`
entry: H 80–100, S ≥ 44, V ≥ 87 by default) catches the rim of every cup and
the top of the shaker, but not the beads. A cup is then a ring and the shaker
a filled-in circle. The shaker is the fullest circle that:

- covers at least `shaker_min_fill` (0.8) of itself,
- has no bead disc inside it (so a nearly empty cup, which shows a lot of
  wall, is still a cup),
- is over the table.

To change the range, add a `rims` entry to the `hsv_ranges_file`.

`shaker_mode: hsv` finds it as a bright, unsaturated blob instead. Its range is
an untuned placeholder.

**Answering.**

- `/find_cups`: detections within 4 cm of each other are one thing. A thing
  must be seen in at least 3 images. A sweep older than 10 s is forgotten.
- `/refine_cup`: collects images for at least 1 s (and 3 images, 5 s at most),
  keeps detections within 8 cm of the rough position, and answers with the
  label most of them agree on and the median position.

## Tuning

Parameters are in [vision_params.yaml](vision/vision_params.yaml), each with a
comment. The ones that matter most:

| Parameter | Must match |
| --- | --- |
| `cup_height`, `shaker_height`, `table_z` | `CUP_HEIGHT`, `SHAKER_HEIGHT`, `TABLE_Z` in [planner_node.py](../path_planning/path_planning/planner_node.py) |
| `table_center`, `table_size` | `TABLE_CENTER`, `TABLE_SIZE` in the planner |
| `cup_inner_top_diameter`, `cup_inner_bottom_diameter`, `cup_floor_thickness` | the real cup, measured inside |

### Colors

The default ranges are `DEFAULT_RANGES` at the top of
[detection.py](vision/detection.py). To find the range of a color:

```bash
ros2 run vision hsv_tuner --ros-args -p name:=yellow
```

Drag the sliders until only the beads are white, press `p` to print the entry
and `q` to quit. Collect the entries in a file:

```yaml
# hsv_ranges.yaml. OpenCV hues go 0-179, s and v 0-255.
yellow:
  h: [[23, 35]]      # one or more [min, max] hue intervals
  s_min: 100
  v_min: 70          # s_max and v_max are optional
```

and set `hsv_ranges_file` to its full path in the parameter file. Entries in
the file replace or add to the defaults. A label here is the label the planner
gets, so it must match the color names in
[recipes.yaml](../path_planning/config/recipes.yaml).

## Other executables

| Executable | What it is |
| --- | --- |
| `hsv_tuner` | the slider tool above |
| `cup_vision` | the older node, serving the `GetCupPositions` service. Not used by the planner |
| `bead_level` | bead height in each cup from the point cloud. Not used by the planner |

## Complete

- Both actions, matching what the planner sends. Both always answer.
- Cup detection by bead color for red, green and blue, with ranges tuned on the
  real beads.
- Shaker detection from depth, or from the rims mask (`shaker_mode: fill`).
- Skipping of blurred or tilted images.
- In the ROS-free check with the planner (three cups and a closed-top shaker,
  ideal images): everything found, right labels, positions within 1 mm, in
  both `depth` and `fill` modes. `fill` also held with nearly empty cups and
  with no shaker on the table.

## Incomplete

- **The launch file does not turn aligned depth on**, so with
  `shaker_mode: depth` (still the default) the shaker is never found and the
  planner stops with `The shaker was not found`. Either add
  `'align_depth.enable': 'true'` to the RealSense `launch_arguments` in
  [bringup.launch.py](../path_planning/launch/bringup.launch.py), or set
  `shaker_mode: fill`.
- **`shaker_mode: fill` has not seen a real image.** It needs the shaker's top
  to come out filled in the mask: in the check an open-top shaker showing only
  its rim was not found. A nearly empty cup of a color with no range (yellow,
  purple) was labeled `shaker`.
- **Yellow and purple have no range** (commented out in `DEFAULT_RANGES`), but
  the recipes use them. A yellow cup is not seen. A purple cup is labeled
  `red`, and can take the real red cup's place in the planner.
- **In `depth` mode an open-top shaker with a thin rim is rejected.** In the
  check, rims of 2 mm and 4 mm were not found and 8 mm was. The 30% fill limit (`min_fill` in
  `shaker_from_depth`) is the cause, and it is not a parameter.
- **Heights disagree with the planner:** 0.12 / 0.165 m here, 0.10 / 0.18 m
  there. Measure and set both.
- Red (hue 124–179) and blue (109–151) overlap.
- At the closer look the shaker top is about 23 cm from the camera, which may
  be under the D435's minimum depth range. Not checked on the camera.
- Not tested: real lighting and depth noise beyond the three tuned colors, and
  TF timing on the real arm.
