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
| `/sweep/image_raw` | topic | in | color images, passed on by the planner only while it is looking: the sweep, the closer looks, the look for the tape |
| `/camera/camera/color/camera_info` | topic | in | camera intrinsics |
| `/camera/camera/aligned_depth_to_color/image_raw` | topic | in | depth, for the table height (RANSAC plane fit), telling the standing spoon from the shaker, and the shaker in `shaker_mode: depth` |
| TF `base_link` ← `camera_color_optical_frame` | tf | in | where the camera was when each image was taken |
| `/find_cups` | action | serves | `cup_interfaces/FindCups`: one rough position per bead color and one for the shaker, and the measured table height |
| `/refine_cup` | action | serves | `cup_interfaces/RefineCup`: label (a color, `shaker` or `spoon`) and exact position of the thing under the camera; with `want: tape`, where the tape on the spoon's base is |
| `/vision/clear_detections` | service | serves | `std_srvs/Trigger`: forget the sweep so far, and the table height |
| `/vision/save_snapshot` | service | serves | `std_srvs/Trigger`: save the next usable image, depth and camera pose to `snapshot_dir` (`/tmp`) as `.npz` |
| `/vision/debug_image` | topic | out | detections drawn on the image, when `debug_image` is true |
| `/bartender/events` | topic | out | `std_msgs/String`: what was seen in each image, the table height, each answer, for `run_logger` (see the [planner README](../path_planning/README.md#run-records)) |

## How it finds things

Code: [vision_node.py](vision/vision_node.py) (ROS side) and
[detection.py](vision/detection.py) (image and geometry, no ROS).

**Which images count.** At most 5 a second. An image is used only if the
camera was within 8° of straight down when it was taken. During a closer look
it must also have been moving slower than 3 cm/s and 10°/s. The sweep does
not stop, so its images are used up to 30 cm/s and 30°/s (`sweep_max_speed`,
`sweep_max_turn_rate_deg`). The rest are skipped.

**Cups.** All cups look the same from above, so a cup is found by the color of
its beads:

1. Threshold the image in HSV, once per color.
2. Join the speckles into one disc. Discs cut off by the image edge are ignored.
   So is a blob whose circle is more than 15% (`bead_size_slack`) wider than
   the inside of a cup's rim (`cup_inner_top_diameter`) would look at the
   height of the lip: beads lie inside a cup, so nothing wider is beads. The
   biggest blob that fits is the disc.
3. The disc's size gives the bead height (the cup is a cone, so its width at
   the bead surface says how full it is). The size and the
   middle are those of the circle most of the blob's outline lies on
   (`outline_circle`: circles through three outline points at a time, the one
   with the most of the outline on it wins). A bite taken out by glare or a
   stray tail is just outline that is not on the circle, so neither moves
   the size or the middle. If under half the outline lies on one circle, the
   blob's own middle and area are used. The
   closer look reports the median height over its images as `bead_height`
   in the `/refine_cup` result and logs it (`beads 6.6 cm deep, their top
   7.1 cm across`). The planner pours by it, so `cup_inner_top_diameter`,
   `cup_inner_bottom_diameter`, `cup_height` and `cup_floor_thickness` have
   to be measured.
4. Cast the middle of the disc onto the bead surface to get (x, y) in `base_link`.

**Shaker** (`shaker_mode: leftover`, the default). No depth image is needed:

1. The table top is the biggest patch of the table's color, H 0–31 with any
   S and V (the `things` entry, which is inverted), and its convex hull is its
   outline (`cut_to_table`). Nothing outside it counts, beads included: the
   floor, the wall, tape or a second table beside it.
2. Inside it, everything that is not the color of the table is a thing on it,
   and so is every pixel where the brightness changes sharply
   (`thing_texture`): polished metal mirrors the table and takes its color,
   but not its smoothness. Holes in a blob are filled.
3. Each whole blob of at least `min_thing_area` (5000) pixels is a thing: a cup
   or the shaker. Blobs touching the image edge are ignored. Its middle and
   size are those of the circle most of its outline lies on, so a shadow or a
   spoon sticking out of it does not move them. A blob wider than
   `max_thing_diameter` (14 cm) is things run together and is dropped.
4. A thing with a bead disc of a known color inside it is that cup.
5. A thing with no beads that is at least `empty_cup_share` (35%) cup-colored
   (the `cup` range) is an empty cup and is left out.
6. A small thing (from `min_spoon_area`, 800 pixels) that fills at least half
   its circle (`spoon_min_fill`), is not dark in the middle (the open
   shaker is: `shaker_dark_v`, `shaker_dark_share`) and is at most
   `spoon_max_diameter` (5 cm) across when taken to be at the top of the
   standing spoon (`spoon_height`, which must match the planner's
   `SPOON_LENGTH`) is the spoon standing on its disc, bowl up. It is
   reported as `spoon`, placed at that height.
   With depth (`spoon_by_depth: true`, the default) the height decides
   instead of the shape: a thing is the spoon if at least
   `spoon_tall_share` (10%) of its pixels with a depth reading stand higher
   than halfway between the shaker's top and the spoon's top. The open
   shaker's middle is its inside floor, the spoon's is the bowl. Only when
   at least `depth_min_valid` (20%) of the thing's pixels have a reading
   (shiny metal can leave holes); otherwise the shape test above decides.
   The debug image shows the numbers under each thing with no beads:
   `6.3cm fill 0.42 dark 0.10 tall 0.35 top 24cm` (size at the spoon's top,
   fill, dark share, tall share, 90th-percentile height above the table),
   or `... depth 0.12` when too few pixels had a reading. Each `seen` event
   of the run record has the same numbers under `measured`. A spoon
   standing inside the shaker would be read as the spoon.
   In `/find_cups` and `/refine_cup` a place with no beads is the spoon if it
   was seen as the spoon in at least `spoon_min_seen` (1) images, however
   often it was taken for the shaker: the spoon test misses the spoon more
   often than not, but has not taken anything else for it. Raise
   `spoon_min_seen` if the shaker ever comes out as the spoon. It is also
   the spoon if fewer than `shaker_min_share` (0.95) of all its detections
   said `shaker`: the shaker reads steady, the spoon mixed (shaker, spoon, a
   bead color now and then). If every bead-less place came out as the
   spoon, the one with the fewest spoon readings, then the steadiest, is the
   shaker, but only if at least `shaker_fallback_share` (0.5) of its
   readings said shaker: a thing that reads mostly spoon stays the spoon,
   and the planner says the shaker was not found. If the closer look calls the
   sweep's shaker the spoon, the planner keeps it as the shaker (with a
   warning). Lower `shaker_min_share` if the shaker is taken for the spoon.
   A spoon lying down or already
   in the shaker is not labeled: the planner then looks for it in the shaker.
   `spoon_height: 0` turns this off.
7. Any other thing is reported as `shaker`, at the middle of its circle.

So during the sweep every thing on the table gets a rough position whatever
is in it, and on the closer look it is a cup if beads of a known color show
and the shaker if not.

To change the table's range, add a `things` entry to the `hsv_ranges_file`:

```yaml
things:
  h: [[0, 31]]
  invert: true     # the range is the table; the things are everything else
```

**Shaker from depth** (`shaker_mode: depth`). Color is not used:

1. Turn the aligned depth image into heights above the table.
2. Keep points between halfway from cup lip to shaker top, and 4 cm above the
   shaker top, over the table area.
3. The largest round patch of those points is the shaker's top. A patch must
   fill at least 30% of its enclosing circle.

`shaker_mode: hsv` finds it as a bright, unsaturated blob instead. Its range is
an untuned placeholder.

**Answering.**

- `/find_cups`: detections outside the table area (`table_center`,
  `table_size`, `table_margin`) are dropped. The rest are grouped: detections
  within 4 cm of each other are one thing. A thing is a cup if beads of one
  color were seen there in at least 30% of its images, and the shaker if not.
  A thing must be seen in at least 3 images. There is one cup of each color
  and one shaker, so the things are reported best seen first, with their
  labels: the planner looks at the first one with each label, and at the
  others only if that one turns out not to be it. Seen best means from the most camera positions (positions
  within 3 cm count once), and in the most images if that is a tie: the sweep
  starts and stops slowly, so things near its ends are in many more images
  than things in the middle. The others are logged as `second choice`, and things outside the table
  area as `off the table, not reported`, with the table area the parameters
  give: if one of those is a cup, `table_center` and `table_size` are wrong.
  A sweep
  older than 10 s is forgotten.
- `/refine_cup`: collects images for at least 1 s (and 3 images, 5 s at most),
  keeps detections within 8 cm of the rough position, and answers with the
  label (by the same 30% rule) and the median position.
- `/refine_cup` with `want: "tape"`: looks only for the blue painter's tape
  on the base of the spoon standing in the shaker. In each image the
  biggest patch of the tape's color (`DEFAULT_TAPE_RANGE`: H 70-122, S 190
  and up, V 100 and up, looser than the hsv_tuner run's H 75-117, S 255,
  V 138, which missed it in one run; at least `tape_min_area`, 25, pixels)
  within `tape_search_radius` (9 cm) of the rough position is cast onto the
  tape's height (`tape_height` above the table). With a depth reading, a
  patch lower than `tape_min_above` (1 cm) over the shaker's top is passed
  over: blue beads in the shaker have the tape's color. Found if seen in at
  least a third of the images; the answer is the median place, label `tape`. With
  `debug_image` it is circled. Not tried on the robot.

## Reference photos and the iPhone

[reference_images/](../../reference_images) has iPhone photos of the real
table from above: `swirl/` with the shaker and its lid, `stir/` with the
spoon. To run the detector on them, without ROS:

```bash
python3 scripts/check_reference_images.py            # needs numpy, opencv-python, pyyaml
python3 scripts/check_reference_images.py /tmp/vision_snapshot_*.npz
```

A `.npz` from `/vision/save_snapshot` is run as the node saw it: the
RealSense image and depth, the real camera pose and intrinsics, and the
hand-tuned ranges with no brightness curve. OpenCV's own threads can change a
blob by a pixel from one run to the next; nothing else in it is random.

It prints what each photo gives and writes the debug images to
`reference_images/checked/` (not committed). The camera is taken to look
straight down from 0.55 m (`--height`); the close-ups (2392, 2393) need
`--height 0.32`, and 2396 is from the side.

The iPhone sees the beads far darker than the RealSense. Comparing the
hand-tuned `v_min` of each bead color with the darkest tenth of those beads in
the photos gives a brightness curve, V_rs = 255 (V_phone / 255)^0.57 (gamma
0.48, 0.60, 0.63 for red, green, blue; a plain gain fits far worse). S agrees
to about 10%. The check brings every photo through that curve and then uses
the hand-tuned ranges as they are, which stay the ones to trust. With it they
find all the red and blue bead discs, without it 3 of 15. Hue does not map:
the phone sees the green beads at H 86–101, over the range's top of 90, so
[phone_hsv_ranges.yaml](../../reference_images/phone_hsv_ranges.yaml) lets
green reach 100 for the photos only. If the RealSense misses green beads too,
that is the setting to try.

On the photos (top-down ones, the curve and the green hue): every cup with
beads and every shaker is found, once, and nothing else; empty cups are left
out. The spoon standing on the table (2397) is found as `spoon`, once, and
nothing else is. The settings this section names are not hand-tuned: check them on the
debug image.

## Tuning

Parameters are in [vision_params.yaml](vision/vision_params.yaml), each with a
comment. Every setting of `Detector` (in `detection.py`) is a parameter of
the same name with the same default, so a new one needs no change in
`vision_node.py`; the cup's inside is `cup_inner_top_diameter`,
`cup_inner_bottom_diameter` and `cup_floor_thickness`. The ones that matter
most:

| Parameter | Must match |
| --- | --- |
| `cup_height`, `shaker_height` | `CUP_HEIGHT`, `SHAKER_HEIGHT` in [planner_node.py](../path_planning/path_planning/planner_node.py) |
| `table_center`, `table_size` | `TABLE_CENTER`, `TABLE_SIZE` in the planner |
| `cup_inner_top_diameter`, `cup_inner_bottom_diameter`, `cup_floor_thickness` | the real cup, measured inside |

### Table height

The table height is measured during the sweep, not set by hand:

1. Each usable sweep image's aligned depth is turned into points in
   `base_link`, with the camera's pose from TF.
2. RANSAC finds the plane most of those points lie on: 200 times it takes 3
   points at random, and keeps the plane with the most points within 1 cm.
   A least-squares plane is then fitted to those points. The cups, the shaker
   and bad readings are off that plane, so they have no say in it. (Same
   steps as hw5's `plane_fitting.py`; the code is `fit_plane_ransac` and
   `table_plane` in [detection.py](vision/detection.py).)
3. A plane tilted more than 15°, holding less than half the points, or more
   than `table_max_change` (0.30 m) from `table_z` is not taken for the table.
4. The table's height is the middle of the heights from all images so far.
   Every position is cast with it, from the first image on.
5. `/find_cups` reports it to the planner, which uses it from then on.

`table_z` is only where this starts from, and what is used when there are no
depth images (the camera must be launched with `align_depth.enable:=true`).
`estimate_table: false` turns the measuring off.

### Colors

The default ranges are `DEFAULT_RANGES` at the top of
[detection.py](vision/detection.py). To find the range of a color:

```bash
ros2 run vision hsv_tuner --ros-args -p name:=red
```

Drag the sliders until only the beads are white, press `p` to print the entry
and `q` to quit. Collect the entries in a file:

```yaml
# hsv_ranges.yaml. OpenCV hues go 0-179, s and v 0-255.
red:
  h: [[124, 179]]    # one or more [min, max] hue intervals
  s_min: 113
  v_min: 106         # s_max and v_max are optional
```

and set `hsv_ranges_file` to its full path in the parameter file. Entries in
the file replace or add to the defaults. A label here is the label the planner
gets, so it must match the color names in
[recipes.yaml](../path_planning/config/recipes.yaml).

## Other executables

| Executable | What it is |
| --- | --- |
| `hsv_tuner` | the slider tool above |

The older `cup_vision` and `bead_level` were removed: the vision node does
what they did. `msg/CupPositions.msg` and `srv/GetCupPositions.srv` in
`cup_interfaces` were only for them and are now unused.

## Complete

- Both actions, matching what the planner sends. Both always answer.
- Cup detection by bead color for red, green and blue, with ranges tuned on the
  real beads.
- Shaker detection as the thing with no beads in it (`leftover`), or from
  depth.
- Skipping of blurred or tilted images.
- Table height from the sweep's depth images by RANSAC. In the check, with the
  table really 17 cm below `table_z`, it was measured to within 1 mm and every
  position came out right; with the measuring off, positions were up to 5 cm
  out and the shaker was reported three times.
- In the ROS-free check with the planner (three cups and a closed-top shaker,
  ideal images): everything found, right labels, positions within 1 mm, in
  both `leftover` and `depth` modes. `leftover` also held with nearly empty
  cups, with an open-top shaker, and with no shaker on the table.

## Incomplete

- **`shaker_mode: leftover` has not seen a real image.** Known limits, from
  the check:
  - A cup whose bead color has no range (anything but red, green and blue)
    counts as a `shaker`. Keep such cups off the table.
  - Anything on the table that is not its color and has no beads in it is a
    shaker candidate too, and wins if it is seen from more camera positions
    than the shaker. In the check a 16 cm patch tied with the shaker and won.
  - From sweep height an open-top shaker with a 3 mm rim may not be found:
    the thin ring is cleaned out of the mask. The texture test and the hole
    filling should keep it now, but that is from the phone photos only.
  - Sweep images are taken on the move. Blur was not part of the check. With
    `use_latest_tf` the rough positions are also off by how far the camera
    went while the image was on its way, about 1 cm.
  - `table_center` and `table_size` are placeholders. Until they match the
    real table, things beside it are not dropped.
  - A cup standing against the shaker makes one blob with it, and the shaker
    is not found. The same goes for a thing touching the edge of the table as
    the camera sees it.
  - The check had a plain table filling the whole image. The floor, cables or
    the gripper in view were not part of it. In the phone photos the table's
    outline cut those away; a gripper finger inside the outline would be a
    thing.
- **The table height has not been measured on the real camera.** Real depth
  is noisier than the check's, and has holes on shiny things. If more than
  about half of an image is floor, the floor is the bigger plane: the 0.30 m
  limit is what stops it being taken for the table.
- **In `depth` mode an open-top shaker with a thin rim is rejected.** In the
  check, rims of 2 mm and 4 mm were not found and 8 mm was. The 30% fill limit (`min_fill` in
  `shaker_from_depth`) is the cause, and it is not a parameter.
- Red (hue 124–179) and blue (109–151) overlap.
- At the closer look the shaker top is about 23 cm from the camera, which may
  be under the D435's minimum depth range. Not checked on the camera.
- Not tested: real lighting and depth noise beyond the three tuned colors, and
  TF timing on the real arm.
