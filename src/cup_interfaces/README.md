# Planner and vision interface

Everything the `planner` node (package `path_planning`) and the vision node
share, and how each side is expected to use it.

The planner decides where the camera goes. The vision node does all the
looking: finding things in the images and working out where they are. The
planner never looks at a pixel.

## Summary

| Name | Kind | Type | Direction |
| --- | --- | --- | --- |
| `/sweep/image_raw` | topic | `sensor_msgs/msg/Image` | planner publishes, vision subscribes |
| `/find_cups` | action | `cup_interfaces/action/FindCups` | vision serves, planner calls |
| `/refine_cup` | action | `cup_interfaces/action/RefineCup` | vision serves, planner calls |

No services are shared. The vision node also needs three things that do not
come from the planner:

| Name | Kind | Type | From |
| --- | --- | --- | --- |
| `/camera/camera/color/camera_info` | topic | `sensor_msgs/msg/CameraInfo` | RealSense driver |
| `/camera/camera/aligned_depth_to_color/image_raw` | topic | `sensor_msgs/msg/Image` | RealSense driver, launched with `align_depth.enable:=true`. Used to measure the table height (and to find the shaker in `shaker_mode: depth`) |
| `base_link` to `camera_color_optical_frame` | TF | | arm driver, plus the static wrist-to-camera transform in `bringup.launch.py` |

The launch file starts the vision node as executable `vision_node` in package
`vision`. How it finds things, and its known gaps, are in the
[vision README](../vision/README.md).

`msg/CupPositions.msg` and `srv/GetCupPositions.srv` in this package were
for the older `cup_vision` and `bead_level` nodes, which are removed. Nothing
uses them now.

## Conventions

- **Frame and units:** every position is in `base_link`, in meters.
- **Position of a thing:** the middle of its top (the lip of a cup, the mouth
  of the shaker). The planner uses only `x` and `y`. It takes heights from its
  own measured constants, so `z` can be left at 0.
- **Labels:** a cup's label is its color exactly as written in
  `path_planning/config/recipes.yaml` (`red`, `green`,
  `blue`). The shaker's label is `shaker`.

## How a run goes

```
planner                                   vision
   |  starts passing images on               |
   |---- /sweep/image_raw (continuous) ----->|  collects images
   |  one straight pass along the table,     |
   |  without stopping                       |
   |                                         |
   |---- FindCups goal --------------------->|  one place per color and one shaker
   |<--- result: rough positions, -----------|
   |             table height                |
   |                                         |
   |  for each rough position, left to right:|
   |    moves the camera straight above it   |
   |    (images still streaming)             |
   |---- RefineCup goal (rough) ------------>|  looks at what is under the camera
   |<--- result: found, label, position -----|
   |                                         |
   |  stops passing images on                |
   |  runs the recipe                        |
```

The planner sends one goal at a time and waits for its result before doing
anything else. There is no timeout, so every goal must end with a result.

## `/sweep/image_raw`

```
sensor_msgs/msg/Image
  std_msgs/Header header    # stamp and frame_id are the camera's own, unchanged
  uint32 height
  uint32 width
  string encoding           # as the RealSense sends it, rgb8 unless reconfigured
  uint8 is_bigendian
  uint32 step
  uint8[] data
```

- **What it is:** the RealSense color image from
  `/camera/camera/color/image_raw`, passed on without changes.
- **When:** from the start of the sweep until the last `RefineCup` result. Not
  before, and not during the recipe.
- **Where the camera was:** look up `base_link` to `header.frame_id` in TF at
  `header.stamp`.
- **The arm may be moving.** Images arrive during travel too. During the
  sweep the camera points straight down but does not stop: it moves in a
  straight line along the table with no joint over 0.40 rad/s
  (`SWEEP_JOINT_SPEED` in `planner_node.py`), about 0.25 m/s at the camera. It holds still for about
  1 s at each end (`LOOK_SEC`). On the way to a closer look it is not
  guaranteed to point straight down. It is stopped and pointing straight down
  from when a `RefineCup` goal is sent until its result is returned.
- **QoS:** published reliable, keep last 10. A default or sensor-data
  subscription both work.

## `/find_cups`

```
# cup_interfaces/action/FindCups
# goal: empty
---
geometry_msgs/Point[] positions
string[] labels
float64 table_z
bool table_measured
---
# no feedback
```

- **When it is sent:** once, right after the sweep ends. The arm is
  stopped. The goal carries nothing: it means "the sweep is over".
- **What the vision node does:** from the sweep images it has collected,
  report where each thing on the table roughly is.
- **`positions`, `labels`:** every place something was seen, best seen
  first, and what it was taken for (a bead color, or `shaker`). The two lists
  have the same length. There is one cup of each color and one shaker, so the
  first entry with a label is where the planner looks. Later entries with
  that label are second choices: the planner looks at them only if the first
  turns out not to be it. Places outside the table area are left out. A few
  centimeters of error is fine, since each one gets a closer look.
- **`table_z`, `table_measured`:** the height of the table top. During the
  sweep the vision node fits a plane to each depth image with RANSAC and takes
  the middle of the heights. `table_measured` is true if at least 3 images
  gave a height and they agree to within 1 cm. If it is false, `table_z` is
  just the vision node's `table_z` parameter.
- **What the planner does with it:** drops entries that are off the table,
  then visits them from left to right. An empty list ends the run with "the
  shaker was not found". If `table_measured` is true and `table_z` is within
  0.30 m of its own `TABLE_Z`, it uses `table_z` for every height from then
  on (closer looks, grasps, pours, the table in the planning scene).

During the sweep the camera is high enough for one pass to take in the whole
table, about 0.5 m above it at 1280x720. The planner works the height out
from the table size and `camera_info`.

## `/refine_cup`

```
# cup_interfaces/action/RefineCup
geometry_msgs/Point rough
string want
---
bool found
string label
geometry_msgs/Point position
float64 bead_height
---
# no feedback
```

- **`bead_height`:** for a cup, how high the beads stand above its inside
  floor, in meters, from how wide the circle of beads looks. NaN for the
  shaker or if it could not be worked out. The planner works out how far to
  tip the cup from it.
- **When it is sent:** each time the arm has stopped with the camera straight
  above one rough position. The goal is the planner saying "I have arrived".
- **`rough`:** the position from `FindCups` that the camera is now above.
- **`want`:** empty for a closer look at whatever stands there. `"tape"`,
  sent before stirring with the camera above the shaker: look only for the
  blue tape on the base of the spoon standing in the shaker. The result's
  `label` is then `tape` and `position` where the tape is, from which the
  planner tells which side of the shaker the spoon leans on.
- **Where the camera is:** looking straight down, its lens within about 1 cm
  of directly above `rough`, 0.40 m above the table (`REFINE_HEIGHT`). It can
  be turned any amount about the vertical, so do not assume which way is up
  in the image. The arm stays still until the result comes back.
- **What the vision node does:** find the thing under the camera in the
  images arriving now, and return what it is and exactly where.
- **`found`:** false if nothing is there. The planner logs it and moves on;
  `label` and `position` are then ignored.
- **`label`:** the cup's color, or `shaker` (see Conventions).
- **`position`:** the refined middle of its top. This is where the gripper
  will go, so it should be good to a few millimeters.
- **Repeats:** if two goals return the same color the planner keeps the first.

## Trying it without the planner

```bash
ros2 topic hz /sweep/image_raw
ros2 action send_goal /find_cups cup_interfaces/action/FindCups "{}"
ros2 action send_goal /refine_cup cup_interfaces/action/RefineCup "{rough: {x: 0.1, y: 0.5, z: 0.0}}"
```

To feed the vision node images without the planner running, remap its
subscription to the camera:

```bash
ros2 run vision vision_node --ros-args -r /sweep/image_raw:=/camera/camera/color/image_raw
```

## Notes for the vision node

- **Use a multi-threaded executor.** An action's execute callback that waits
  for new images needs the image callback to keep running meanwhile. Spin the
  node with a `MultiThreadedExecutor` and put the callbacks in a
  `ReentrantCallbackGroup`, as `arm_executor.py` does.
- **Always return a result.** Call `goal_handle.succeed()` and return the
  result even when nothing was found, with `found` false or `positions` empty.
