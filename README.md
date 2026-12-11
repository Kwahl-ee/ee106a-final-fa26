# Robot Bartender — EECS C106A Fa26 Final Project

A UR7e arm that mixes "drinks" out of colored beads. Cups of single-colored
beads sit on a table. Given a recipe (an amount per color), the robot finds
each cup and the shaker with its wrist camera, puts the spoon in the shaker,
picks each cup up by the lip, pours the amount into the shaker, puts the cup
back, and finally stirs the shaker with the spoon.

**Team:** Elise, Nathan, Kevin, Jonathan

## Quick start

On a lab computer, with the arm connected and the RealSense plugged in:

```bash
colcon build && source install/setup.bash
ros2 run ur7e_utils enable_comms                        # terminal 1
ros2 launch path_planning bringup.launch.py recipe:=B   # terminal 2
```

The full startup, what to expect in the logs and what to check before the
first run are in the [planner README](src/path_planning/README.md). Each run is
recorded in `~/bartender_runs/`; `python3 scripts/plot_run.py <run folder>`
draws it ([Run records](src/path_planning/README.md#run-records)).

## System overview

Three nodes, one per stage of sense → plan → act, and two packages of
interface definitions. All under [src/](src/).

| Package | Node | Role |
| --- | --- | --- |
| [vision](src/vision/) | `vision` | Sensing: finds the cups (by bead color) and the shaker in the camera images, in the base frame |
| [path_planning](src/path_planning/) | `planner` | Planning: where the camera looks, then every pick, carry, pour and mix move for the recipe |
| [execution](src/execution/) | `arm_executor` | Actuation: IK, MoveIt plans, trajectories, gripper |
| [path_planning](src/path_planning/) | `run_logger` | Records each run (events, the wrist's path, debug images) for `scripts/plot_run.py` |
| [cup_interfaces](src/cup_interfaces/) | | `FindCups` and `RefineCup` actions, between planner and vision |
| [bartender_interfaces](src/bartender_interfaces/) | | `GoToPose` action, between planner and execution |

The planner drives everything. It never looks at a pixel and never sends a
trajectory: it asks the vision node what is where, and sends `arm_executor`
one wrist pose at a time. Before a grasp it asks MoveIt whether the poses can
be reached, so it can pick another way without moving the arm.

Around those three, not ours: the RealSense driver (`realsense2_camera`), the
arm driver and its trajectory controller (`ur_robot_driver`, kept running by
`ros2 run ur7e_utils enable_comms`), the gripper driver, and MoveIt's
`move_group`. `bringup.launch.py` starts the camera, MoveIt, the camera's
static transform and our four nodes; `enable_comms` runs in its own
terminal. When the planner finishes, the launch runs `ur7e_utils`' `tuck`.

### Node graph

Ovals are nodes, boxes are topics, hexagons are actions, dashed lines are
services and other inputs.

```mermaid
flowchart LR
    cam([realsense2_camera])
    camtf([camera_tf<br/>static_transform_publisher])
    vis([vision])
    plan([planner])
    exe([arm_executor])
    moveit([MoveIt move_group])
    ur([ur_robot_driver])
    grip([gripper driver])
    logger([run_logger])

    img["/camera/camera/color/image_raw<br/>/camera/camera/color/camera_info"]
    depth["/camera/camera/aligned_depth_to_color/image_raw"]
    sweep["/sweep/image_raw"]
    js["/joint_states"]
    tf["/tf, /tf_static"]
    events["/bartender/events"]
    debug["/vision/debug_image"]

    look{{"/find_cups<br/>/refine_cup"}}
    goto{{"/bartender/goto_pose"}}
    traj{{"follow_joint_trajectory"}}
    recipe[("recipes.yaml<br/>or custom_recipe")]

    cam --> img --> plan
    img -->|camera_info| vis
    plan --> sweep --> vis
    cam --> depth --> vis
    recipe -.-> plan
    plan -->|goal| look --> vis
    plan -->|goal| goto --> exe
    plan -.->|open / close gripper| exe
    plan -.->|IK and line checks,<br/>table, camera sphere| moveit
    exe -.->|IK, lines, plans,<br/>collision checks| moveit
    exe -->|goal| traj --> ur
    exe -.->|/toggle_gripper| grip
    ur --> js --> exe
    js --> plan
    js --> logger
    js --> moveit
    ur --> tf
    camtf --> tf
    tf --> vis
    tf --> plan
    tf --> exe
    tf --> logger
    plan --> events
    vis --> events
    events --> logger
    vis --> debug --> logger
```

### How the nodes interact

Who asks whom for what, in the order of a run. A solid arrow is a request, a
dashed one its answer.

```mermaid
sequenceDiagram
    participant P as planner
    participant V as vision
    participant E as arm_executor
    participant M as MoveIt
    participant R as arm and gripper drivers

    P->>M: add the table and the camera's guard sphere to the planning scene
    Note over P,V: Sweep: the planner passes every camera image on (/sweep/image_raw)
    P->>E: GoToPose: along the table in one direct move
    E->>M: IK for each pose, collision check of the joint path
    E->>R: follow_joint_trajectory
    E-->>P: arrived (within 1 cm, checked in TF), or why not
    P->>V: FindCups
    V-->>P: rough places with labels, the table's height (RANSAC on depth)
    loop each place, left to right
        P->>E: GoToPose: camera above the place
        P->>V: RefineCup (rough place)
        V-->>P: label, exact position, bead height
    end
    Note over P,V: images stop
    loop spoon drop, then each cup
        P->>M: IK and straight-line checks of the grasp, lift and tip
        P->>E: GoToPose, open / close gripper, one at a time
        E->>M: IK, a straight line, or an RRTConnect plan
        E->>R: follow_joint_trajectory, /toggle_gripper
        E-->>P: arrived, or why not
    end
    Note over P,V: images on again for one look
    P->>E: GoToPose: camera above the shaker
    P->>V: RefineCup (want: tape)
    V-->>P: where the tape on the spoon's base is
    P->>E: GoToPose moves that take the handle and stir
    Note over P,V: both publish what happened on /bartender/events, kept by run_logger
```

- **planner → vision** is two actions. The planner decides where the camera
  looks and says when it has arrived; the vision node answers with labels
  and positions in `base_link`. The images themselves go through the
  planner (`/sweep/image_raw`), so the vision node only sees images while
  the planner is looking: during the sweep, the closer looks, and the one
  look into the shaker before stirring.
- **planner → arm_executor** is one action and two services. Every arm
  motion, pouring and stirring included, is a `GoToPose` goal: a pose for
  `wrist_3_link`, with `direct` for one smooth joint-space move and `via`
  poses to pass through without stopping. The result says whether the arm
  arrived and, if not, why.
- **planner → MoveIt**: the planning scene (the table as a box, a sphere
  round the camera) and feasibility checks only (`/compute_ik`,
  `/compute_cartesian_path`). The planner never executes anything itself.
- **arm_executor → MoveIt and the drivers**: IK, straight lines, RRTConnect
  plans and collision checks from MoveIt; the trajectory to
  `scaled_joint_trajectory_controller`; `/toggle_gripper` to the gripper.
- **TF** ties the three together: the vision node places what it sees with
  the camera's pose at each image's time stamp, the planner reads where
  the camera sits on the wrist, and the executor checks arrival with it.
- **run_logger** only listens: the events, the wrist's pose from TF, the
  joint angles and the debug images.

### Run sequence

1. **Sweep.** The planner works out, from the table size and the camera's
   intrinsics, one straight pass that carries the wrist camera along the
   whole table (looking straight down, without stopping).
   It passes the camera images on to the vision node as it goes.
2. **Find.** The planner sends `/find_cups`. The vision node answers with one
   rough position for each bead color and one for the shaker (the place seen
   as that in the most images), and the height of the table, which it measured
   from the sweep's depth images.
3. **Refine.** The planner puts the camera straight above each rough position
   and sends `/refine_cup`. The vision node answers with what is there (a bead
   color, or `shaker`) and exactly where.
4. **Spoon.** If the spoon stands on the table: grip it level, lift it high,
   turn it bowl down (the camera goes under the gripper only up there) and
   drop it into the shaker, then turn the camera back on top. If that cannot
   be planned the spoon stays on the table, the cups are still poured and
   the stirring is left out.
5. **Recipe.** For each color in the recipe: grasp the cup by its lip, lift,
   tip it until it is 30° above lying flat, carry it like that to the
   shaker's mouth in one move, tip it the rest of the way to pour, and the
   same back. Each step is a `/bartender/goto_pose` goal.
6. **Mix.** Look straight down into the shaker for the blue tape on the
   spoon's base, which says roughly where the handle is. Lay the open
   gripper level and go straight forward to the handle there (or, if the
   tape is not seen, sweep across the top of the shaker to catch it), close,
   and stir in circles.

## Interfaces

Ours, between our nodes:

| Name | Kind | Type | Who | What it does |
| --- | --- | --- | --- | --- |
| `/sweep/image_raw` | topic | `sensor_msgs/Image` | planner → vision | The camera's color images, unchanged, only while the planner is looking: the sweep, the closer looks, the look for the tape before stirring. It is how the planner turns the vision node's eyes on and off |
| `/find_cups` | action | `cup_interfaces/FindCups` | planner → vision | "The sweep is over." Result: `Point[] positions` and `string[] labels` (every place something was seen, best seen first), `table_z`, `table_measured` |
| `/refine_cup` | action | `cup_interfaces/RefineCup` | planner → vision | "The camera has stopped above this place." Goal: `Point rough`, `string want` (empty, or `tape`). Result: `found`, `label`, `position`, `bead_height` |
| `/bartender/goto_pose` | action | `bartender_interfaces/GoToPose` | planner → arm_executor | Put `wrist_3_link` at a `PoseStamped`. `direct`: one smooth move in joint space; `via`: poses to pass through; `max_joint_speed`, `max_joint_accel`. Result: `success` (within 1 cm), `message` (why not), `distance` |
| `/bartender/open_gripper`, `/bartender/close_gripper` | service | `std_srvs/Trigger` | planner → arm_executor | Open or close the gripper |
| `/bartender/events` | topic | `std_msgs/String` (JSON) | planner, vision → run_logger | One line per thing that happened: each job, each move done or failed and why, what was seen in each image, each answer. Latched |
| `/vision/debug_image` | topic | `sensor_msgs/Image` | vision → run_logger, rqt | The image with every detection drawn on it, with `debug_image:=true` |
| `/vision/clear_detections`, `/vision/save_snapshot` | service | `std_srvs/Trigger` | by hand → vision | Forget the sweep so far; save the next image, depth and camera pose as `.npz` |

From the drivers and MoveIt:

| Name | Kind | From | Used by | What for |
| --- | --- | --- | --- | --- |
| `/camera/camera/color/image_raw` | topic | RealSense | planner | The images it passes on as `/sweep/image_raw` |
| `/camera/camera/color/camera_info` | topic | RealSense | planner, vision | Intrinsics: the planner sizes the sweep from the field of view, the vision node turns pixels into rays |
| `/camera/camera/aligned_depth_to_color/image_raw` | topic | RealSense | vision | Depth lined up with the color image: the table's height, and telling the standing spoon from the shaker |
| `/joint_states` | topic | arm driver | arm_executor, planner, run_logger, MoveIt | Where the joints are: the start of every plan and IK seed, and the joint columns of a run record |
| `/tf`, `/tf_static` | topic | arm driver, `camera_tf` | vision, planner, arm_executor, run_logger | `base_link` → `wrist_3_link` from the arm, and `wrist_3_link` → `camera_color_optical_frame` from a static publisher in the launch file |
| `/compute_ik` | service | MoveIt | arm_executor, planner | A joint solution for a wrist pose, collisions avoided. The planner only asks whether there is one |
| `/compute_cartesian_path` | service | MoveIt | arm_executor, planner | A straight line of the wrist. The planner only asks how much of it can be followed |
| `/plan_kinematic_path` | service | MoveIt | arm_executor | An RRTConnect plan in joint space, for a move that cannot be direct or a straight line |
| `/check_state_validity` | service | MoveIt | arm_executor | Is this joint state free of collisions: asked along a direct move before it runs |
| `/apply_planning_scene`, `/get_planning_scene` | service | MoveIt | planner | Adds the table (a box) and the camera's guard sphere (attached to the wrist), which every MoveIt answer then avoids |
| `/scaled_joint_trajectory_controller/follow_joint_trajectory` | action | arm driver | arm_executor | Runs a joint trajectory on the arm |
| `/controller_manager/switch_controller` | service | arm driver | arm_executor | Once at startup, back to the trajectory controller |
| `/toggle_gripper` | service | gripper driver | arm_executor | Flips the gripper; the executor keeps track of open and closed |

Every position is in `base_link`, in meters. Details, field by field:
[planner and vision](src/cup_interfaces/README.md),
[execution](src/execution/README.md),
[planner](src/path_planning/README.md#interfaces),
[vision](src/vision/README.md#interfaces).

## Tools and course code used

What the project takes from the course labs, homework and standard ROS
packages, and where. A lab or homework is named only where the code's own
comments name it; the lab repositories are not part of this one, so check
those against them.

| Tool | From | Where we use it |
| --- | --- | --- |
| MoveIt 2 `move_group` (`ur_moveit_config`) | lab setup | Every IK solution, plan and collision check. Started by `bringup.launch.py` |
| MoveIt IK, `/compute_ik` | lab 5 (`IKPlanner.compute_ik`) | [ik.py](src/execution/execution/ik.py) is the lab 5 class, extended. Also the planner's reachability checks ([moveit_check.py](src/path_planning/path_planning/moveit_check.py)) |
| MoveIt motion plan, `/plan_kinematic_path`, RRTConnect | lab 5 (`IKPlanner.plan_to_joints`) | The executor's plan for a long move, or one that cannot be direct or a straight line |
| MoveIt Cartesian path, `/compute_cartesian_path` | lab 3 | Straight lines of the wrist of 25 cm or less (onto a lip, lifting, setting down), and the planner's check that a grasp path can be followed |
| MoveIt state validity, `/check_state_validity` | MoveIt | Collision check of our own joint-space moves before they run |
| MoveIt planning scene | MoveIt | The table as a box and a guard sphere round the camera |
| Job queue worked through one job at a time | lab 5's pattern | The planner (`job_queue`, `execute_jobs`) |
| `scaled_joint_trajectory_controller`, `FollowJointTrajectory` | UR driver, as in the labs | How every trajectory reaches the arm |
| `ur7e_utils`: `enable_comms`, `tuck` | course package | `enable_comms` keeps the arm driver up; `tuck` puts the arm away after a run |
| `/toggle_gripper` | course gripper driver | Open and close, through `arm_executor` |
| Wrist camera transform, `static_transform_publisher` | lab 7 (`static_tf_transform.py`) | `wrist_3_link` → `camera_color_optical_frame` in `bringup.launch.py`: 2.5 cm along -x, 13 cm along +y |
| tf2 (`Buffer`, `TransformListener`) | ROS 2 | The camera's pose for each image, arrival checks, the wrist's path in a run record |
| RealSense D435i driver (`realsense2_camera`), aligned depth | lab setup | Color images, intrinsics and depth |
| RANSAC plane fit | homework 5 (`fit_plane_ransac`, which used pyransac3d; rewritten with numpy) | The table's height from each sweep depth image (`table_plane` in [detection.py](src/vision/vision/detection.py)) |
| RANSAC-style circle fit | ours, same idea | The circle most of a bead disc's outline lies on (`outline_circle`), so glare or a shadow does not move it |
| HSV color thresholds, OpenCV, `cv_bridge` | OpenCV, ROS 2 | Bead colors, the table's color, the tape on the spoon; `hsv_tuner` finds the ranges |
| Pinhole camera model | course material | Pixel → ray → point on a plane of known height (`pixel_to_plane`), bead height from the disc's width |
| ROS 2 actions and services | ROS 2 | Every interface between our nodes |

Ours, not from the labs: direct joint-space moves and their timing
([joint_path.py](src/execution/execution/joint_path.py)), the base-facing IK
seed, the pour model (bead level, cup shape, angle of repose), the sweep
sized from the camera's field of view, the clustering of detections over
images, and the run records.

## Recipes

Amounts go from 0 (none) to 1 (the whole cup). Color names must be the labels
the vision node gives the cups.

```yaml
# src/path_planning/config/recipes.yaml
recipes:
  - name: A
    amount:
      red: 0.56
      green: 0.89
      blue: 0.62
```

```bash
ros2 launch path_planning bringup.launch.py recipe:=A
ros2 launch path_planning bringup.launch.py custom_recipe:="{red: 0.5, blue: 0.25}"
```

## Node notes

Each package has its own README with how to run it alone, its parameters, and
what is complete and incomplete.

### `vision` ([README](src/vision/README.md))

- A cup is found by the color of its beads: an HSV threshold per color, tuned
  with `hsv_tuner`. The size of the bead disc gives how full the cup is. A
  blob wider than the inside of a cup's rim is not taken for beads.
- The shaker is shiny and has no color of its own. Everything that is not the
  color of the table is a thing on it, and the thing with no beads of a known
  color in it is the shaker (`shaker_mode: leftover`). It can also be found in
  the aligned depth image, as the round patch higher than any cup
  (`shaker_mode: depth`).
- The table's height is measured during the sweep: a RANSAC plane fit to each
  depth image. The planner uses it for every height after the sweep.
- Positions come from the camera's pose in TF at each image's own time stamp.
  Only images taken with the camera still and pointing straight down are used.
- Detections are grouped over several images before anything is reported.
  There is one cup of each color and one shaker: of the places seen as the
  same thing, only the one seen in the most images is reported, and anything
  outside the table area is dropped.

### `planner` ([README](src/path_planning/README.md))

- Works through a queue of jobs (`Move`, `Look`, `Find`, `Refine`, `Grip`,
  `Pour`, `Mix`, ...), one at a time.
- `recipe` picks an entry of the YAML file; `custom_recipe` overrides it.
- Cup and shaker positions are fixed after the closer looks. Nothing is
  re-detected during the recipe.
- A grasp is checked with MoveIt before the arm moves. If the far lip of a cup
  cannot be reached it tries the near lip, then a pour from the shaker's +x
  side, then leaves that color out.
- How much is poured is open loop: a table from amount to tilt angle and hold
  time.
- The table is added to MoveIt's planning scene, and a move that takes over
  60 s is cancelled.

### `arm_executor` ([README](src/execution/README.md))

- One pose at a time: MoveIt IK and planning, then the trajectory on
  `scaled_joint_trajectory_controller`.
- Moves of 25 cm or less run as straight lines; longer ones are planned in
  joint space. A goal marked `direct` runs as one straight line in joint
  space, which keeps a tool that points down pointing down.
- Reports success only once TF shows the wrist within 1 cm of the goal.
- The gripper driver only toggles, so the node tracks open and closed itself.

## Recent changes, and how to test each

None of these has run on the robot yet. Test them one at a time, in this
order, after `git pull` and `colcon build && source install/setup.bash`.
Keep `ros2 run ur7e_utils enable_comms` running in a terminal of its own.

### 1. Colcon output no longer tracked

`build/`, `install/`, `log/` were removed from git (generated files only, no
source). Test: after `git pull`, run `colcon build`. If it complains about a
stale workspace, `rm -rf build install log` and build again.

### 2. Reference photos and the offline check

iPhone photos of the real table are in [reference_images/](reference_images).
[scripts/check_reference_images.py](scripts/check_reference_images.py) runs
the detector on them without ROS, after mapping the phone's brightness to the
RealSense's.

1. On any computer with Python: `pip install numpy opencv-python pyyaml`.
2. `python3 scripts/check_reference_images.py`
3. Expect each top-down photo to list every cup with beads once, the shaker
   once, and in `IMG_2397` one `spoon`. Debug images go to
   `reference_images/checked/`.

### 3. Table outline, metal, empty cups (vision)

Everything outside the table is ignored; polished metal is found by its
texture; empty cups and blobs over 14 cm are dropped. Hand-tuned bead ranges
are unchanged.

1. `ros2 launch path_planning bringup.launch.py stop_after:=sweep debug_image:=true`
2. Second terminal: `ros2 run rqt_image_view rqt_image_view /vision/debug_image`
3. Go down the table in
   [src/vision/TESTING.md](src/vision/TESTING.md#the-robustness-settings-on-the-realsense)
   ("The robustness settings, on the RealSense"): green outline on the table
   edge, no magenta on bare table, one magenta disc on the shaker, `empty cup`
   on an empty cup.
4. The launch log must still list every cup and the shaker.

### 4. Spoon standing on the table (vision)

1. Measure the spoon standing on its disc, table to top. Put it in
   `spoon_height` ([vision_params.yaml](src/vision/vision/vision_params.yaml))
   and `SPOON_LENGTH` (top of
   [planner_node.py](src/path_planning/path_planning/planner_node.py)).
   Measure the bowl's width; `spoon_max_diameter` must be a little more.
2. Stand the spoon on the table, bowl up, away from the cups and shaker.
3. `ros2 launch path_planning bringup.launch.py stop_after:=refine debug_image:=true`
4. Expect `spoon standing at (x, y)` in the log, within 2 cm of the real
   spoon, and the shaker still labeled `shaker`. If not, see the spoon rows
   in [src/vision/TESTING.md](src/vision/TESTING.md).

### 5. Spoon pick, flip and drop (planner)

`plan_spoon_drop`: grip the stem level 15 cm up (was 8, see item 22), lift until the flipped spoon
and the camera sphere clear everything by 5 cm, roll half a turn (bowl down,
camera under), carry over the shaker, drop, roll back, catch and stir.

1. Do test 4 first. Shaker on the table with no lid; no cups needed.
2. Hand on the e-stop. Run mixing only (a recipe of nothing to pour):

   ```bash
   ros2 launch path_planning bringup.launch.py custom_recipe:="{red: 0.0}"
   ```

3. Watch, in order: grip low on the stem, straight up, the half turn high
   above everything, over the shaker, the spoon dropped bowl first, back up,
   camera back on top, then the catch and the stir.
4. If the bowl hits the rim, raise `SPOON_DROP_GAP`. If the grip misses the
   stem, check `SPOON_GRIP_HEIGHT`. `Putting the spoon from the table in the
   shaker, bowl first` in the log means the moves were solved; `Leaving the
   mixing out` means they were not: send the log.

### 6. Catch with the camera clear of the shaker (planner)

The catch is raised if the camera sphere would not clear the shaker top. With
the nominal camera mount it is not, and the catch is 3 cm over the rim.

1. Stand the spoon in the shaker yourself, handle up; nothing on the table.
2. Run the command of test 5.
3. Expect the open gripper to pass over the shaker with the camera above its
   rim, catch the handle and stir. `does not stand high enough out of the
   shaker` in the log means the spoon is too short for the camera to clear
   the shaker: a longer spoon, or check `SPOON_LENGTH`.

### 7. Simpler code, same behaviour

Repeated planner code is now shared (`finger_yaw`, `heading`, `line_moves`,
`_check_path`, `camera_offset`); the vision node reads every `Detector`
setting from the parameter of the same name; `cup_vision`, `bead_level` and
`ArmExecutor.move_to_joints` are gone. Checked offline: the same jobs for
every pick, pour, spoon drop and stir (one repeated IK check fewer), and the
same detections and debug images on every photo.

1. `rm -rf build install log`, then `colcon build`: the removed executables
   must not be left installed.
2. `ros2 pkg executables vision` lists only `hsv_tuner` and `vision_node`.
3. `ros2 launch path_planning bringup.launch.py stop_after:=refine`: no
   parameter errors at startup, and the same things found as before the
   pull. `ros2 param dump /vision` shows every setting the node took.
4. One small pour, `custom_recipe:="{red: 0.25}"`: same moves as before.
5. Snapshots: `ros2 service call /vision/save_snapshot std_srvs/srv/Trigger`,
   copy the `.npz` off, `python3 scripts/check_reference_images.py
   <file>.npz` gives what the node logged.

### 8. Spoon told from the shaker by depth (vision)

On the robot the spoon was never labeled `spoon`: from the sweep it looked
too wide and not round enough, so it was taken for a second shaker and
dropped. Now the aligned depth image decides by height (the spoon's bowl
stands above the shaker's top), and the shape test is only the fallback
when shiny metal leaves too few depth readings. And since the spoon test
misses the spoon but has never taken anything else for it, one `spoon`
sighting makes a place the spoon (`spoon_min_seen: 1`), on the sweep and on
the closer look; if the closer look still says `shaker` where the sweep saw
the spoon, the planner takes it for the spoon (with a warning). Not tried on
the robot.

1. `colcon build --packages-select vision && source install/setup.bash`
2. Spoon on the table, bowl up, apart from the shaker and the cups.
3. `ros2 launch path_planning bringup.launch.py stop_after:=refine debug_image:=true`
4. On the debug image the spoon reads `spoon by depth`, the shaker
   `no beads`. Under each, the numbers: the spoon's `tall` well over 0.1
   and `top` near its height, the shaker's `tall` near 0.
5. Log: `spoon standing at (x, y)`, and `find` keeps one `shaker`.
6. If not, the rows for the spoon and the shaker in
   [src/vision/TESTING.md](src/vision/TESTING.md). The same numbers are in
   the run record's `seen` events (`measured`).

### 9. Run records

`run_logger` (started by the launch, `record:=false` to leave it out) writes
each run to `~/bartender_runs/<date>_<time>/`: every planner job and move,
what the vision node saw and answered, the wrist's path and, with
`debug_image:=true`, the debug images. `scripts/plot_run.py` draws it from
above and over time. Only tried on a simulated run.

1. `colcon build` (new executable), then any run, e.g.
   `ros2 launch path_planning bringup.launch.py stop_after:=refine debug_image:=true`.
2. Expect `Recording this run in ~/bartender_runs/...` at startup.
3. `pip install matplotlib`, then
   `python3 scripts/plot_run.py ~/bartender_runs/$(ls -t ~/bartender_runs | head -1)`.
4. Open `run.png` in that folder: the detections sit where the cups are,
   the wrist path is what the arm did. `summary.txt` lists the jobs in order.
   What each file holds: [Run records](src/path_planning/README.md#run-records).

### 10. Shaker height, pour clearance (planner)

`SHAKER_HEIGHT` is now 0.165 m, as in the vision yaml (was 0.18), which
lowers the pour, the mixing and the closer looks by 1.5 cm. The cup's lip
now pours 1.5 cm over the shaker's top (`POUR_ABOVE`, lowered 3 cm from
4.5), so its wall passes only about 0.1 cm over the rim in the model. A nearly full cup is carried in more
upright; if its wall would then come lower than `POUR_WALL_CLEARANCE` over
the rim, its lip is raised just enough (`wall_drop`). Not tried on the
robot.

1. Measure the shaker, table to top. If it is not 0.165 m, set
   `SHAKER_HEIGHT` in planner_node.py and `shaker_height` in
   vision_params.yaml to it.
2. `colcon build --packages-select path_planning && source install/setup.bash`
3. One small pour, slow on the pendant: `custom_recipe:="{red: 0.25}"`.
4. Watch the cup come in over the shaker: its wall must not touch the rim.
   If it scrapes, raise `POUR_WALL_CLEARANCE` (0); if the beads miss the
   shaker, check `SHAKER_HEIGHT`.

### 11. Fallback pour from the shaker's right (planner)

When a pour cannot be planned by either lip, the cup is poured from the
shaker's right side (+x in `base_link`, `FALLBACK_POUR_SIDE`) instead of
being left out: held by its +x lip, carried over the shaker at the lift
height to its +x side, lowered and tipped toward -x. When a move of any pour
fails on the arm (even in steps), the cup goes back the way it came to
upright, is set down, and is picked up again for the fallback pour; if the
beads were already out it only comes straight back and is set down. Not
tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Put a cup where its pour failed before (close to the robot, like the
   green cup at (0.05, 0.42) that was left out), and run a recipe with it.
3. Expect `Pouring green by the far lip from the fallback side: the cup goes
   over the shaker to its 0 degree side and pours from there`; the cup is
   carried over the shaker, lowered on its +x side, tips toward -x, comes
   back and is set down, and the run goes on.
4. A move failing mid-pour logs `The green pour cannot go on as planned`,
   the cup is set down and picked up again; `plot_run.py` shows
   `POUR RECOVERY` in the summary.
5. Watch the carry over the shaker: the cup's bottom must clear its rim at
   the lift height (`CARRY_LIFT`).

### 12. Spoon by mixed readings (vision)

The spoon was being taken for the shaker again. A bead-less place is now
the spoon if fewer than 95% of its sweep (or closer-look) detections said
`shaker` (`shaker_min_share` in vision_params.yaml): the shaker reads
steady, the spoon flickers between shaker, spoon and a bead color. One
`spoon` sighting still makes it the spoon too (`spoon_min_seen`). So the
shaker cannot be lost that way, the sweep keeps one shaker (the
steadiest bead-less place if all came out as the spoon, see item 20), and the planner
keeps the sweep's shaker if the closer look calls it the spoon. Not tried
on the robot.

1. `colcon build --packages-select vision path_planning && source install/setup.bash`
2. Spoon on the table, bowl up, apart from the shaker and the cups.
3. `ros2 launch path_planning bringup.launch.py stop_after:=refine debug_image:=true`
4. Log: `spoon standing at (x, y)` and `Shaker at ...`, at the right places.
   The run record's `find` event lists each place's `labels`: the shaker's
   should be 95% or more `shaker`, the spoon's less.
5. Shaker taken for the spoon: lower `shaker_min_share`. Spoon still the
   shaker: its readings were steady too; raise it towards 1.0.

### 13. Angle of repose test (planner)

`ros2 run path_planning repose_test` measures the angle of repose: hand
the gripper a cup of beads, type how deep they stand, and press Enter to tip
it a little more each time; type `p` when the first beads come out. It
records the tilt and the angle of repose that fits it to
`~/bartender_runs/repose.csv`. Steps in the
[path_planning README](src/path_planning/README.md#measuring-the-angle-of-repose).
Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. `ros2 launch path_planning repose.launch.py`, then in another terminal
   `ros2 run path_planning repose_test`.
3. A few tries, at two or three bead depths: the angles should agree within
   a few degrees. Put the mean in `BEAD_REPOSE_DEG` for those beads.

### 14. Spoon grip tried higher (planner)

The mixing was left out with `Only 0% of the way in to the spoon and up can
be solved`: MoveIt could not lay the gripper level 8 cm above the table to
come in to the spoon's stem (most likely the wrist meets the table). The
stirring, which comes in the same way about 20 cm up, could. Now the grip
is tried 2 cm higher at a time, up to 16 cm (`SPOON_GRIP_STEP`,
`SPOON_GRIP_MAX_HEIGHT`), and the first height MoveIt can solve is used.
`SPOON_LENGTH` is 0.225 m, as the vision yaml's `spoon_height`. Not tried on
the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. A run with the spoon standing on the table, bowl up.
3. Expect `Gripping the spoon N cm above the table, not 8` (or nothing if 8
   works), then `Putting the spoon from the table in the shaker`.
4. If every height fails, the message names the reason at 8 cm and the
   heights tried. Measure where the bowl starts on the spoon and keep
   `SPOON_GRIP_MAX_HEIGHT` under it; send the run folder if it still fails.

### 15. Cup hanging off the gripper (planner)

The cup's walls lean out about 9 degrees, and the fingers press the gripped
wall flat, so the lifted cup hangs that far off the gripper
(`CUP_GRIP_TILT_DEG`, measured at 12 degrees). In the angle of repose
test the cup was at about 92 degrees when the gripper was at 80. Now every tilt the pour model and the
test use is the cup's own: the planner tips the gripper 12 degrees less
when held by the far lip (more by the near lip), and takes the pouring lip
where it hangs, 1.9 cm lower. `repose_test` adds the 12 degrees to the
gripper's tilt and shows both. Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Lift a cup with the arm (or in `repose_test`) and measure the angle
   between the gripper and the cup's axis. Set `CUP_GRIP_TILT_DEG` to it
   (0 if the cup hangs straight).
3. Run `repose_test` again: `p` prints the cup's tilt (gripper plus
   `CUP_GRIP_TILT_DEG`) and the angle of repose from it.
4. A pour: the first beads should come out at about the tilt the log gives.

### 16. Measured cup (planner, vision)

The cup is 9 cm across the top, 5.5 cm at the bottom and 12 cm tall. The
planner's `CUP_LIP_DIAMETER` (0.09), `CUP_HEIGHT` (0.12), `CUP_INNER_TOP`
(0.09) and `CUP_INNER_BOTTOM` (0.055), and the vision yaml's
`cup_inner_top_diameter` and `cup_inner_bottom_diameter`, are set from it.
`cup_height` was already 0.12; the planner's `CUP_HEIGHT` was 0.10, so cups
are now gripped 2 cm higher. The walls are taken as thin and the floor as
1 cm (`CUP_INNER_DEPTH` 0.11): measure the inside depth if you can. The
walls lean 9 degrees; the cup was measured hanging 12 degrees off the
gripper (`CUP_GRIP_TILT_DEG`). Not tried on the robot.

The first repose test (beads 3 cm deep, out with the gripper at 70
degrees, so the cup at 82) gives an angle of repose of 17 degrees with
these sizes, too low for beads: with so few beads they most likely rolled
out along the wall on the pouring side, which at that tilt already slopes
down to the lip (past 81 degrees it does), before the heap's surface
reached the lip. Round
beads roll on a nearly level smooth wall at the arm's slightest jolt. Test with the cup filled level to the brim instead: the first
beads then come out when the cup's tilt is the angle of repose, whatever
the cup's shape.

1. `colcon build --packages-select path_planning vision && source install/setup.bash`
2. A run: the fingers close 1 cm under the lip of the 12 cm cup.
3. `repose_test` with a brim-full cup (12 cm less the floor: type 11).

### 17. Measured angles of repose, whole-cup pours, grasp height (planner)

- **Angles of repose,** from `repose_test` with cups filled level to the
  brim: big beads (red, green) 50, 58, 58, so 55; small beads (blue) 40, 48,
  34, so 41 (`BEAD_REPOSE_DEG`). Large beads cannot be levelled exactly, so
  each reading is good to about 5 degrees.
- **The wall limit.** 3 cm of big beads in the full cup came out at a cup
  tilt of 82, long before the heap's surface could reach the lip (about 120
  at 55 degrees): past about 81 the wall below the pouring lip slopes down
  to it and the beads roll out along it. The model now takes the cup to be
  empty past that (`wall_out`, `WALL_SLIDE_DEG` 1).
- **So every cup is poured out whole for now** (`DUMP_WHOLE_CUP`): with
  these angles a tilt cannot measure out part of a cup, as nothing comes
  out until the wall slides and then all of it does. Each cup is tipped to
  105 degrees (`DUMP_TILT_DEG`; 95 was not deep enough on the robot; the
  wall below the lip then slopes 24 degrees down to it), and held 2 s
  (`DUMP_HOLD_SEC`; 4 s until item 41, then 1 s). A recipe
  amount above 0 now only says which cups to pour.
- **Grasp height.** With the 12 cm `CUP_HEIGHT` the fingers stopped 2 to 3
  cm above the lip. `GRASP_DEPTH` is now 0.03, which puts the fingertips 9
  cm above the table, where they gripped well with the old 0.10 height.

Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. A run: the fingers close about 1 cm under each lip, and the log says
   `Pouring all of red: ... 105 degrees for 2.0 s`.
3. The cup should empty into the shaker. If beads are left, raise
   `DUMP_HOLD_SEC`; if the arm cannot tip that far, lower `DUMP_TILT_DEG`.

### 18. Faster move from cup to cup (planner, execution)

The empty gripper's move to above each cup's lip now runs at twice the
executor's usual joint speed and acceleration: `CUP_TO_CUP_SPEED` 1.6 rad/s
and `CUP_TO_CUP_ACCEL` 4.0 rad/s² (were 0.8 and 2.0). The executor's
`joint_speed_limit` is raised from 1.5 to 1.6 rad/s to let it through. The
cup-carrying moves keep their speeds.

Not tried on the robot.

1. `colcon build --packages-select path_planning execution && source install/setup.bash`
2. A run: the arm moves to each next cup about twice as fast as before.
3. If it is too fast or jerks, lower `CUP_TO_CUP_SPEED` and `CUP_TO_CUP_ACCEL`.

### 19. No more swinging round the robot (execution)

Going from above the shaker to beside the spoon, the arm turned the wrong
way and swung most of a turn round the robot. The IK had answered with the
arm reaching back over its shoulder, the base 2.7 rad from facing the
spoon, and the executor let the base turn up to half a turn; its fallback
planning would have gone to the same answer. Now an IK answer with the
base more than `ik_max_base_off` (1.2 rad) from facing the goal is
refused: the IK is tried again from two other seeds (wrist_1 a quarter turn
either way), and if all answers are like that the move is refused and the
log says so. This applies to every move, not only the spoon's. Not tried
on the robot.

1. `colcon build --packages-select execution && source install/setup.bash`
2. The same run as before (just the spoon and the shaker,
   `custom_recipe:="{red: 0}"`): the arm turns the short way to the spoon,
   or stops with `The only IK answers for ... have the base turned ... rad
   from facing it`.
3. If ordinary moves are now refused with that message and a small number
   (under about 1.5 rad), raise `ik_max_base_off`.

### 20. The spoon alone is no longer taken for the shaker (vision)

With no shaker on the table, the sweep took the spoon (31 of 35 readings
spoon) for the shaker, because there had to be one, and the planner tried
to stir in it. Now the least spoon-like bead-less thing is taken for the
shaker only if at least `shaker_fallback_share` (0.5) of its readings said
shaker. Not tried on the robot.

1. `colcon build --packages-select vision && source install/setup.bash`
2. A run with the spoon and no shaker: the planner logs `The shaker was not
   found, nowhere to pour` and stops.
3. With both on the table: still one `shaker` and one `spoon`. If the real
   shaker is now missed, lower `shaker_fallback_share`.

### 21. The spoon from other sides (planner)

The level gripper still comes at the spoon along the line from the robot's
base to the spoon first. If MoveIt cannot solve that, or only with the arm
reaching back over its shoulder (the base more than `IK_MAX_BASE_OFF`, 1.2
rad, from facing the spoon, which the executor now refuses), it is tried
turned 30, 60 and 90° either way (`SPOON_HEADINGS_DEG`), at each grip
height from the lowest up. The camera stays on top for all of them. Not
tried on the robot.

1. `colcon build --packages-select path_planning execution && source install/setup.bash`
2. Just the spoon and the shaker, `custom_recipe:="{red: 0}"`, hand on the
   e-stop. The arm turns the short way to the spoon. If it does not come in
   straight out from the base, the log says `Coming at the spoon turned N
   degrees`.
3. `Cannot lay the gripper level beside the spoon with the spoon gripped 8
   to 16 cm above the table`: no heading works. Send the log.

### 22. Spoon gripped 15 cm up (planner)

Gripping the spoon from 8 cm up, a shoulder of the arm ran at the table's
edge. The grip now starts at 15 cm (`SPOON_GRIP_HEIGHT`) and is tried at 16
cm if that cannot be solved (`SPOON_GRIP_STEP` 0.01, `SPOON_GRIP_MAX_HEIGHT`
0.16, kept under the bowl). Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Just the spoon and the shaker, `custom_recipe:="{red: 0}"`, hand on the
   e-stop: the fingers close on the stem about 15 cm up, the arm well clear
   of the table's edge.
3. If the fingers reach the bowl, lower `SPOON_GRIP_MAX_HEIGHT` (and
   `SPOON_GRIP_HEIGHT` with it).

### 23. The spoon flip in 20 degree steps (planner)

The half turn that puts the spoon's bowl down failed: it went through a
pose every 30°, all of it a turn of wrist_3, and the executor refuses a
move that turns a joint more than 0.5 rad (29°) between two poses. Now
every 20° (`SPOON_TURN_STEP_DEG`), for the turn back with the camera too.
Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Just the spoon and the shaker, `custom_recipe:="{red: 0}"`, hand on the
   e-stop: after the lift, the executor logs `Moving in one go through 8
   poses` and the spoon turns bowl down, the camera under the gripper.
3. Still refused: send the executor's warning just before it.

### 24. Spoon dropped from just above the shaker (planner)

The spoon was let go far above the shaker: with the camera under the
gripper, its guard sphere was kept 5 cm above the shaker's top, which held
the wrist about 23 cm up. The drop height now comes from the shaker's
height and where the spoon is gripped only: the bowl's tip is let go 1.5 cm
above the shaker's top (`SPOON_DROP_GAP` = `POUR_ABOVE`, the cups' pouring
level). The camera then hangs beside the shaker, about 12 cm from its
middle, below its top; the table is still kept clear by MoveIt. Not tried
on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Just the spoon and the shaker, `custom_recipe:="{red: 0}"`, hand on the
   e-stop: the bowl comes down to just above the shaker's rim before the
   fingers open. Watch that the camera clears the shaker's side.
3. If the bowl hits the rim, raise `SPOON_DROP_GAP`.

### 25. Spoon dropped 5 cm lower (planner)

The spoon was still let go too high. `SPOON_DROP_GAP` is now -0.035: the
bowl's tip goes 3.5 cm into the shaker, below its top, before the fingers
open (was 1.5 cm above). The camera then hangs about 9 cm below the
shaker's top, beside it. Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Just the spoon and the shaker, `custom_recipe:="{red: 0}"`, hand on the
   e-stop: the bowl goes into the shaker before the fingers open. Watch the
   camera beside the shaker and the table.
3. If the bowl hits the rim on the way down, raise `SPOON_DROP_GAP`.

### 26. Stirring from other sides (planner)

`Only 1% of the stirring path can be solved` means the very start failed:
the IK for the level gripper beside the shaker was solved from wherever the
arm was, and could land on the arm reaching back over its shoulder, from
where the straight lines cannot be followed. The stirring check now solves
it facing the shaker, as the executor does, and refuses that kind of answer
(`IK_MAX_BASE_OFF`). If pointing straight out from the robot cannot be
solved, the gripper is turned 30, 60 and 90° either way
(`SPOON_HEADINGS_DEG`), camera on top. Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop: after
   the drop the gripper is laid level beside the shaker and stirs. If it is
   turned, the log says `Stirring with the gripper turned N degrees`.
3. `Cannot lay the gripper level beside the shaker, at every heading`, or
   `Only N% of the stirring path` at every heading: send the run folder.

### 27. Joint speed limits 1.5 times higher (execution)

The executor's joint limits are all 1.5 times what they were:
`max_joint_speed` 1.2 rad/s and `max_joint_accel` 3.0 rad/s² (were 0.8 and
2.0), the speed and acceleration of every move that does not ask for its
own, and `joint_speed_limit` 2.4 rad/s and `joint_accel_limit` 6.0 rad/s²
(were 1.6 and 4.0), the most a move may ask for. Moves that set their own
speed keep it: the sweep (`SWEEP_JOINT_SPEED` 0.40, the vision node needs it
slow), the cup to cup move (1.6) and the stirring (`MIX_SPEED` 1.0). Not
tried on the robot.

1. `colcon build --packages-select execution && source install/setup.bash`
2. A run, hand on the e-stop: the moves are faster, nothing jerks.
3. Too fast or jerky: lower `max_joint_speed` and `max_joint_accel` (launch
   parameters of the executor, or their defaults in `arm_executor.py`).

### 28. Stirring: handle caught 3 cm lower, a little faster (planner)

The level gripper now catches the spoon's handle with its middle level with
the shaker's top (`STIR_ABOVE` 0, was 0.03; now -0.01, 1 cm below it), and
stirs about a third
faster (`MIX_SPEED` 1.3 rad/s, `MIX_ACCEL` 4.0 rad/s², were 1.0 and 3.0).
Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop.
3. The fingers sweep across the top at the rim's height. If they catch the
   rim or push the shaker, raise `STIR_ABOVE` a centimeter at a time. If
   the shaker is dragged about while stirring, lower `MIX_ACCEL`.

### 29. Spoon gripped up to 20 degrees from level (planner)

If MoveIt cannot lay the gripper level beside the spoon, it is now tipped
10° and then 20° from level, fingers down and then up
(`SPOON_PITCHES_DEG`), at each heading (`SPOON_HEADINGS_DEG`) and grip
height. A tipped gripper comes in to the stem along its own axis and holds
the stem at that angle to the fingers; over the shaker it is tipped the
other way so the stem hangs straight down, and once the spoon is let go it
is levelled before the camera is turned back on top. Not tried on the robot.

Up to 35 ways are tried at each grip height before giving up (7 headings, 5
tilts), each with a few MoveIt calls; if none works that can take a minute
or two before the log says so.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop. If
   level could not be solved, the log says `Gripping the spoon with the
   gripper tipped N degrees`.
3. Check the fingers close round the stem and the bowl goes into the shaker
   straight down.

### 30. Spoon first, failure reasons (planner, execution)

From the runs of 12-09 and 12-10. Not tried on the robot.

- **Order:** the spoon is put in the shaker before any cup is poured
  (`SpoonDrop`), then the cups, then the stirring. If the spoon drop cannot
  be planned, the spoon stays on the table, the cups are still poured, and
  the stirring is left out. The spoon stands in the shaker during the
  pours, its handle about 6 cm over the rim: watch that the cups miss it.
- **Why a move failed:** `GoToPose`'s result `message` now says why (no IK
  answer at a point, the IK answers turned from facing it, something in the
  way N% along, a joint turning N rad between two poses, MoveIt could not
  plan, the controller's error), where it used to say `Could not solve or
  run the move`. It is in the run record as `move_failed.why`.
- **wrist.csv** has the six arm joint angles as extra columns.
- Tried on the robot and taken out again: the planner doing no IK and
  trying each way of a step with moves the executor refused at once
  (`GoToPose.exact`), with a 1 s IK timeout. Execution was much worse. The
  planner checks each grasp, the cup's tip and the spoon and stirring paths
  with MoveIt before moving, as before, and the IK timeout is 5 s.

1. `colcon build && source install/setup.bash` (the `GoToPose` action lost
   its `exact` field again: `bartender_interfaces` must be rebuilt).
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop: the
   spoon goes in first, then the stirring.
3. A full recipe: spoon, cups, stir. Watch the cups' lips pass the spoon's
   handle.
4. In `events.jsonl`, `move_failed` events now carry the reason.

### 31. Spoon found by the tape on its base (vision, planner, cup_interfaces)

Blue painter's tape is on the base of the spoon, a small circle, on top once
the spoon stands bowl down in the shaker. Before stirring, the camera goes
straight above the shaker (as for a closer look) with the images on again,
and the planner asks the vision node for the tape (`/refine_cup` with the
new goal field `want: "tape"`). The side of the shaker's middle the tape is
on is the side the spoon leans on (`spoon_side`), which puts the handle
roughly: on the rim on that side. The level gripper, pointing straight out
from the robot, then goes forward to the handle there,
1 cm under the shaker's top as the planner has it (`GRAB_ABOVE` -0.01;
3.5 cm above it was 6 cm too high on the robot, 2.5 cm under 2 cm too low),
closes with the fingertips at
it (`GRAB_PAST`), carries it to the middle and stirs (`grab_at`). If MoveIt cannot solve
it pointing straight out, the gripper is turned 30, 60 or 90° either way
about the handle (`SPOON_HEADINGS_DEG`). (At first it came at the handle
from the side the spoon leans on; on the robot that had the arm reaching
round the shaker.) If the tape is not seen, is within 1.5 cm of the
middle (`TAPE_MIN_OFFSET`), or no heading can be solved, the mouth is swept
as before. Not tried on the robot.

The tape's color was H 75-117, S 255, V 138 and up (`DEFAULT_TAPE_RANGE` in
`detection.py`; a `tape` entry in the `hsv_ranges_file` overrides it); it is
looser now, see item 34.
`tape_height` (0.21, a guess), `tape_min_area` and `tape_search_radius` are
in `vision_params.yaml`. `GRAB_HANDLE_RADIUS` is a guess.

Picking the spoon off the table, the gripper now stops 1 cm short of where
`GRIPPER_LENGTH` puts the fingertips at the stem (`SPOON_PAST` -0.01, right
on the robot; was 2 cm past it, then 0 and -0.02), gripping the stem 15 cm
above the table. Taking the handle of the spoon in the shaker where the
tape put it, the fingertips stop at the handle (`GRAB_PAST` 0, was 2 cm
past it) and 1 cm under the shaker's top (`GRAB_ABOVE` -0.01; -0.025 was
2 cm too low on the handle, -0.005 half a centimeter too high): it was
2 cm too deep: on the robot it went too far both times and the tips of
the fingers did not catch the stem.

1. `colcon build && source install/setup.bash` (the `RefineCup` action has a
   new field: `cup_interfaces` must be rebuilt).
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, `debug_image:=true`, hand
   on the e-stop. After the spoon is dropped in, the camera goes above the
   shaker; `/vision/debug_image` shows the tape circled and labeled `tape`.
3. The vision node logs `Tape on the spoon at ...`, the planner `The spoon
   leans on the shaker's rim N degrees round from +x` and `Going forward to
   the spoon's handle where the tape put it`. Check N against where the spoon really
   leans (0 is +x, 90 is +y, away from the robot).
4. `No tape on the spoon seen`: check the range with `ros2 run vision
   hsv_tuner --ros-args -p name:=tape` and lower `tape_min_area`.
5. The fingers miss the handle: too far out or in, change
   `GRAB_HANDLE_RADIUS`; they catch the lip, raise `GRAB_ABOVE`.
6. Picking the spoon off the table: the stem should sit in the tips of the
   fingers when they close. Still too deep: lower `SPOON_PAST` a
   centimeter at a time; the tips stop short of it: raise it.

### 32. Tuck after a run (launch, planner)

When the planner finishes a run, `bringup.launch.py` now runs
`ros2 run ur7e_utils tuck` and stops everything once the tuck exits. A run
that gave up is not tucked: the planner then exits with code 1, and the arm
stays where it stopped, as it may be holding a cup or have the gripper at
the shaker. `tuck:=false` turns it off. Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. `stop_after:=sweep` first, hand on the e-stop: after the sweep the arm
   tucks, then the launch stops.
3. A full run: after `let go of the spoon` the gripper is level 10 cm above
   the stirring height, and the tuck goes straight to its pose in joint
   space from there. Watch that it clears the shaker and the cups.
4. If the tuck does not start, check `ros2 run ur7e_utils tuck` by hand.

### 33. Gripper laid level in two moves (planner)

In the run of 12-11 the arm swung round behind the robot on the way to the
spoon in the shaker: the base went 140 degrees from the table and back. The
move from tool-down to the level gripper could not be one direct move, so
the executor planned it with RRTConnect, which may take any route. Now the
gripper is laid level in two moves, neither of which needs a planned path
(`level_approach`), for the spoon on the table, the grab of the handle in
the shaker and the sweep across the mouth:

1. With the tool still pointing down, to above the place it comes in from,
   high enough that the fingertips clear the tallest thing on the table by
   3 cm (`LEVEL_TURN_CLEARANCE`): a direct move, as between any two
   tool-down poses. If the tool has to turn more than 90° about the vertical
   on the way, it does so in steps (`LEVEL_YAW_STEP_DEG`).
2. On the spot, the tool is tipped up to level through poses 15° apart
   (`LEVEL_TURN_STEP_DEG`; 5° since item 34), in one move. The executor does it or refuses it
   without moving.

Then it comes straight down to the height it works at and in, as before.
If the executor refuses the tipping, the run ended there with the arm still
tool-down above the table; since item 34 it goes on to the next heading. Not
tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop. Each
   time the gripper is laid level the log has `above the place beside ...,
   tool down`, then `lay the gripper level beside ...`, and the executor
   says `Moving in a straight line in joint space` and `Moving in one go
   through 5 poses`. Neither should be followed by a planned path.
3. `A joint would turn N rad between two poses` on the tipping: lower
   `LEVEL_TURN_STEP_DEG`.
4. The tool-down move itself wanders: the executor's line before it says
   why it could not be direct; send the run folder.

### 34. Tipping level not refused, looser tape (planner, execution, vision)

From the run after item 33. The tape was not seen (0 of 3 images, where the
run before had it in all 4), so the mouth was swept; the first heading
MoveIt could solve was 60° to one side, and there the executor refused the
tipping up to level: `A joint would turn 0.76 rad between two poses`. The
run ended. Not tried on the robot.

- **Tipping in 5° steps** (`LEVEL_TURN_STEP_DEG`, was 15). With the gripper
  pointing off to one side of the arm, the wrist joints turn several times
  faster than the tool near level.
- **The executor's limit between two via poses is 1.0 rad** (`VIA_MAX_STEP`,
  was 0.5). It is not a limit of the arm: it is there to catch the IK
  jumping to another way of reaching a pose (an elbow or wrist flip, 2 rad
  or more). The path between the poses is still checked for collisions and
  timed within the joint speed limits. It applies to every move with via
  poses: the pours, the sweep, the spoon flip, the stirring.
- **The planner checks the tipping first**, as the executor will: each pose
  solved from the one before, no joint over `VIA_MAX_STEP` (keep the
  planner's and the executor's the same). A heading that fails is passed
  over before anything moves.
- **A refused tipping goes on to the next way** instead of ending the run:
  the rest of that way is dropped (`Drop`) and the spoon drop or the
  stirring is planned again without the ways tried so far (`skip`). The arm
  has not moved when the tipping is refused. With none left, the spoon
  stays on the table, or the stirring is left out.
- **Looser tape color:** H 70-122, S 190 and up, V 100 and up
  (`DEFAULT_TAPE_RANGE`). It is found if seen in a third of the images (was
  half), from 25 pixels (`tape_min_area`, was 40), within 9 cm of the
  shaker's middle (`tape_search_radius`, was 12, tighter as the color is
  looser).
- **Blue beads in the shaker have the tape's color.** With a depth reading,
  a patch lower than 1 cm above the shaker's top (`tape_min_above`) is
  passed over. The camera is about 19 cm above the tape: if the depth
  image has no reading that close, the color alone decides, and beads in
  the shaker can be taken for the tape (they read near the middle, so most
  often the mouth is then swept).

1. `colcon build --packages-select vision execution path_planning && source
   install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, `debug_image:=true`, hand
   on the e-stop. The tape is circled in the debug image during the look
   into the shaker; the vision node logs `Tape on the spoon at ...`.
3. Each time the gripper is laid level the executor says `Moving in one go
   through 17 poses`. A refusal logs `the arm has not moved, trying the
   next way`.
4. A full recipe with the blue cup: after the pours, check the tape is
   still the thing circled, not the beads in the shaker. If the beads are,
   narrow the range with a `tape` entry in the `hsv_ranges_file`.
5. Watch the pours and the spoon flip once: with the looser `VIA_MAX_STEP`
   a move that used to be refused may now run. If one swings, send the run
   folder.

### 35. Spoon in the shaker taken from the inside outward, 17° down (planner)

The spoon leans outward in the shaker, about 17° from upright. With the
tape seen, the ways of taking its handle are now, in order:

1. From the inside of the shaker outward: pointing the way the spoon leans
   (from the shaker's middle to the handle) and 17° down from level
   (`GRAB_TILT_DEG`), so the gripper is square to the leaning handle. Then
   the same turned 30° either way (`GRAB_TILT_HEADINGS_DEG`). The wrist is
   over the shaker's mouth, 4 cm higher than the fingertips.
2. Level, going forward to the handle, pointing straight out from the
   robot, then turned 30, 60 or 90° either way from that.

(At first the level grasp pointing straight out came before these.)

Without the tape the mouth is swept with the gripper level, as before. (A
first version tried 17° down at every heading; that is gone.) If the spoon
leans toward the robot, way 1 points the gripper back at the robot and
MoveIt will most likely refuse it. Not tried on the robot, and not checked
against MoveIt here.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop. The
   log says `Stirring by taking the spoon's handle from the inside of the
   shaker outward, ...` when that way is used; the `no_path` events in the
   run record say which ways were refused and why.
3. Coming from the inside, the open fingers come down into the shaker's
   mouth 3 cm short of the handle and the gripper's body passes over the
   far lip: watch both. If the body touches the lip, raise `GRAB_ABOVE`.

### 36. Up from the shaker and turning back in one move (planner)

After the spoon is let go in the shaker, the gripper used to go straight
up, level itself, and then turn the camera back on top on the spot: three
or four moves. Now it is one (`up from the shaker, turning the camera back
on top`): straight up, the open fingers still either side of the stem,
until they are 5 cm above the spoon's top (`SPOON_CLEARANCE`), then on up
while the gripper is levelled and turned back, ending where it used to with
the camera on top. By the time the camera has swung 6 cm out to the side it
is 19 cm above the table, over the cups and the shaker. If the executor
cannot do it in one, it does the old moves one by one. Not tried on the
robot.

It was far too slow as one move: the executor slows a whole move to the
pace of its sharpest bend, and the corner where the straight rise turned
into rising and turning held all of it back (about 14 s in a model of the
timing). It is now two moves. `up clear of the spoon`: straight up 4 cm.
Then `up from the shaker, turning the camera back on top`: every joint
turns steadily all the way, a straight line in joint space with no bend,
at the executor's top joint speed and acceleration (`SPOON_RETURN_SPEED`
2.4 rad/s, `SPOON_RETURN_ACCEL` 6.0 rad/s²). In the same model the turn
takes about 2 s. If it is too violent on the robot, lower those two.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop. Watch
   the fingers leave the spoon before the gripper starts to turn; if they
   catch the spoon's top, raise `SPOON_CLEARANCE`.
3. `going in steps` after it means the executor refused the single move:
   send the run folder.

### 37. Spoon turned bowl down on the way to the shaker (planner)

The half turn that puts the bowl down used to be a move of its own, on the
spot where the spoon was lifted (about 16 s on the robot), followed by the
carry to above the shaker (5 s). They are now one move, `turn the spoon
bowl down on the way over the shaker`: at the same height all the way, the
tool swings round to face the shaker and rolls the half turn in step with
the way gone, so every joint turns steadily, a straight line in joint space
with nothing to slow it. It ends in the pose the carry ended in. If the
executor cannot do it in one, it does the two old moves. It runs at the
executor's top joint speed and acceleration (`SPOON_FLIP_SPEED` 2.4 rad/s,
`SPOON_FLIP_ACCEL` 6.0 rad/s², twice the usual): lower them if the spoon
slips in the fingers or swings. Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop. The
   spoon now sweeps round sideways while the arm carries it: watch that it
   and the camera clear the cups and the arm itself on the way.
3. `going in steps` after it means the executor refused the single move:
   send the run folder.

### 38. Stirring: spoon lifted off the bottom, shallower grab, faster (planner, execution)

From the robot. Not tried on the robot as changed.

- Once the fingers have closed on the spoon in the shaker, the gripper goes
  up 1.5 cm as it brings the handle to the middle, and stirs at that height
  (`STIR_RAISE`): held where it was caught, the bowl jammed against the
  bottom of the shaker. Both ways of catching the spoon do this.
- The grab where the tape put the handle stops 1 cm short of it
  (`GRAB_PAST` -0.01, was 0): still a centimeter too deep.
- The stirring asks for 2.4 rad/s and 9.0 rad/s² (`MIX_SPEED`, `MIX_ACCEL`,
  were 1.3 and 4.0), and the executor's cap on what a move may ask for is
  raised to match (`joint_accel_limit` 9.0, was 6.0; only the stirring asks
  for more than 6). The circles are all bends, so the acceleration sets the
  pace: about 1.5 times faster, some 5 s for the four circles where it was 7.

1. `colcon build --packages-select execution path_planning && source
   install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop.
3. The spoon comes up a little before it is moved: if it still jams, raise
   `STIR_RAISE`; if it comes out of the beads, lower it.
4. The stirring is harder on the shaker now: if it is dragged about or
   tips, lower `MIX_ACCEL` (and `MIX_RADIUS`).

### 39. Faster: clear-of-table moves, cups tipped on the way, stirring (planner, execution)

The run works end to end; this is for speed. Not tried on the robot.

- **Moves clear of the table run twice as fast** (`FAST_SPEED` 2.4 rad/s,
  `FAST_ACCEL` 6.0 rad/s², twice the executor's usual 1.2 and 3.0): the
  closer looks, lifting a cup, tipping and carrying it, letting go and
  rising, laying the gripper level, lifting the spoon. The move from cup to
  cup goes from 1.6 to 2.4 rad/s, the most the executor allows
  (`joint_speed_limit`), not to 3.2. Moves that come down onto something (a
  cup's lip, the spoon's stem, setting a cup down, the spoon into the
  shaker, the gripper to the spoon in the shaker) and the sweep keep the
  usual pace.
- **Straight lines can be asked to go faster.** `GoToPose`'s
  `max_joint_speed` used to matter only for direct moves. A short move that
  is not direct (a straight line of the wrist, e.g. lifting a cup) now runs
  that much faster than usual: 2.4 asked for, twice as fast.
- **A cup is tipped on the way to the shaker,** in one move (`_tip_carry`):
  its lip goes in a straight line from where it was lifted to the pouring
  point while the cup tips from upright to the carry tilt, in step with the
  way gone. It was two moves (tip, then carry). The way back is one move
  too, from the pouring tilt: the cup is turned upright while it is carried
  back to above where it stood, so the tipping back at the shaker is gone
  and the set-down that follows only lowers it. The
  cup's wall clears the shaker's rim as before: the lip only gets inside
  the rim at the end, tipped all the way by then. The fallback pour (over
  the shaker and down) is still tipped first and brought back the way it
  came. If the executor cannot do one of these moves: tip, carry, tip, in
  stops.
- **Stirring twice as fast again:** `MIX_ACCEL` 36 rad/s² (was 9; the
  circles are all bends, so twice the pace takes four times the
  acceleration), and the executor's cap raised to match (`joint_accel_limit`
  36). This is hard on the arm and the shaker.

1. `colcon build && source install/setup.bash` (the comment in the
   `GoToPose` action changed; no field did).
2. First `stop_after:=refine`, hand on the e-stop: the closer looks are
   twice as fast. Check the vision node still gets its images at each
   (`Only N usable images` means it is not still long enough).
3. One cup, `custom_recipe:="{red: 1}"`: the lift, the carry while tipping,
   the pour and the way back. Watch for beads leaving the cup on the carry
   (it is tipped while it accelerates now): if they do, lower `FAST_ACCEL`
   or `CARRY_TILT_DEG`.
4. The stir, spoon and shaker only: if the arm stops itself (a protective
   stop on the pendant) or the shaker is dragged about, lower `MIX_ACCEL`
   (9.0 was the last value that ran).
5. Then a full recipe.

### 40. Sweep twice as fast (planner)

In the last runs the sweep took 14 s for 58 cm: 4 cm/s at the camera, the
fastest joint at 0.08 rad/s, nowhere near `SWEEP_JOINT_SPEED` (0.40 rad/s).
What sets its pace is the acceleration: the executor slows a whole move to
its sharpest bend. The sweep now asks for 12 rad/s² (`SWEEP_JOINT_ACCEL`;
the usual is 3), and the pace goes with the square root of that: twice as
fast, about 7 s. The vision node saw each thing in 15 to 25 sweep images;
at twice the pace that is 7 to 12, and it needs 3 (`min_observations`).
8 cm/s is far below what blurs an image or what the vision node refuses
(`sweep_max_speed` 0.45 m/s). Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. `stop_after:=sweep`, twice, with everything on the table: the sweep
   takes about 7 s, and `/find_cups` reports the same things as before.
   The run record's `find` event gives how many images each was seen in.
3. If a thing is missed or mislabeled that was not before, lower
   `SWEEP_JOINT_ACCEL` (3.0 is the old pace).

### 41. Shorter pour hold, cup moves twice as fast again (planner, execution)

Not tried on the robot.

- A tipped cup is held 1 s for the beads to run out (`DUMP_HOLD_SEC`, was
  4 s).
- The stirring goes round eight circles (`MIX_TURNS`, was 4), still in one
  move, now through 128 poses.
- The moves with a cup in the hand run twice as fast again (`CUP_SPEED`
  4.8 rad/s, `CUP_ACCEL` 24 rad/s²): lifting it, carrying it to the shaker
  while tipping, tipping to pour, and the way back. Tipping and carrying
  are paced by the acceleration, which is four times what it was (6): twice
  as fast. No joint goes over the executor's 2.4 rad/s (`joint_speed_limit`,
  kept under what the arm's big joints can do); a straight lift now runs
  four times as fast as a line usually does, the executor scaling a line by
  the speed asked for even past that cap. Setting a cup down, and the move
  from cup to cup (already at the cap), are as they were.

1. `colcon build --packages-select execution path_planning && source
   install/setup.bash`
2. One cup, `custom_recipe:="{red: 1}"`, hand on the e-stop. The cup is
   tipped while it is thrown about four times as hard as before item 39:
   watch for beads leaving it on the way to the shaker, and for the cup
   slipping in the fingers on the lift. Lower `CUP_ACCEL` (6 was the last
   value that ran) or `CUP_SPEED` if they do.
3. Beads left in the cup after the pour: raise `DUMP_HOLD_SEC`.

### 42. Arm kept over the front of the robot (execution, planner)

With the spoon in an odd place the arm sometimes went all the way round to
the back to turn it over. The executor now keeps two joints in range on
every move, however it is made (IK answers, direct moves, straight lines,
MoveIt's plans):

- **Base joint** (`shoulder_pan`): within 50° (`pan_limit_deg`) of
  straight ahead, 285° (`pan_front_deg`: the hand straight out over the
  middle of the table, +y; whole turns do not count, so -75° is the same).
  In the two runs that worked it stayed between 243° and 316°, 42° from
  that at most: 50° leaves 8° to spare at the right-hand end of the table.
- **Second joint** (`shoulder_lift`, -90° with the upper arm upright): no
  further back than -75° (`lift_back_limit_deg`). Not -90°, "never past
  upright": in a run that worked, the closer look at a cup near the robot
  had it at -79°, and the sweep at -92°. Set it to -90 to forbid leaning
  back at all, and see whether cups close to the robot still get their
  closer look.

An IK answer outside these is passed over (other seeds are tried); a direct
move or a straight line that would leave them is refused or planned another
way; MoveIt plans with both as path constraints and a plan that leaves them
is planned again, three times at most. A move that starts outside (the arm
tucked away) is let through, so it can come in. The planner's own checks
use the same limits (`PAN_FRONT_DEG`, `PAN_LIMIT_DEG`,
`LIFT_BACK_LIMIT_DEG`: keep them the same as the executor's), so it picks
another heading before anything moves. Not tried on the robot.

1. `colcon build --packages-select execution path_planning && source
   install/setup.bash`
2. A full run with things at both ends of the table, hand on the e-stop.
   Everything should go as before. A refusal says `the base would be turned
   N degrees from straight ahead` or `the shoulder would lean back to N
   degrees`.
3. If a place at the edge of the table is refused that the arm could reach
   before: raise `pan_limit_deg` (and `PAN_LIMIT_DEG`). Send the run folder.
4. The spoon in the place that made it go round the back: it should now
   take another heading, or leave the spoon on the table and say so.

### 43. Faster closer looks and cup carries, spoon raised more (planner, execution)

Not tried on the robot.

- The moves to above each place for its closer look ask for four times the
  acceleration (`REFINE_ACCEL` 24 rad/s², was 6): they are short, so that
  is about twice as fast. Their top joint speed stays at the executor's
  2.4 rad/s.
- Lifting a cup, carrying it to the shaker and bringing it back run 1.5
  times as fast again (`CUP_CARRY_SPEED` 7.2, `CUP_CARRY_ACCEL` 54 rad/s²:
  1.5 times the pace takes 2.25 times the acceleration). The executor's cap
  is raised to match (`joint_accel_limit` 54, was 36). Tipping the cup to
  pour, at the shaker, is as it was (`CUP_SPEED`, `CUP_ACCEL`).
- Before stirring the spoon is raised 2.5 cm (`STIR_RAISE`, was 1.5).

1. `colcon build --packages-select execution path_planning && source
   install/setup.bash`
2. `stop_after:=refine` first: every closer look still answers. `Only N
   usable images` from the vision node means the arm is still shaking when
   it looks: lower `REFINE_ACCEL`.
3. One cup, hand on the e-stop: beads leaving the cup on the carry, the
   cup slipping on the lift, or the arm stopping itself (a protective stop
   on the pendant) all mean `CUP_CARRY_ACCEL` is too much (24 was the last
   value that ran).

### 44. The cup close to the robot that was never looked at (planner, execution)

In the run after item 43 the red cup, 42 cm from the base at (0.12, 0.40),
was left out. The sweep saw it (23 images), but the move to above it for
the closer look failed at once, with no reason, and was skipped; without
that look the planner does not know the cup. Two causes:

- **No reason in the record.** The executor logged a refusal as a warning
  or an error from the same line of code, and rclpy raises an exception
  when one line logs at two levels. That ended the goal with an empty
  result. Fixed: two lines. Every refusal since item 30 that came after one
  of the other kind had this.
- **The pose itself.** For the closer look the tool is turned so the
  camera is on the far side of the wrist, which for this cup puts the
  wrist 28 cm from the base, nearly over it. Most likely the shoulder has
  to lean back past the new limit there (`lift_back_limit_deg`, item 42:
  at 34 cm it was at -79°), so the executor refused it. Now, if that move
  is refused, the camera looks from the other side: the tool turned half a
  turn, the wrist 55 cm out for this cup, the camera over the same spot.

Not tried on the robot.

1. `colcon build --packages-select execution path_planning && source
   install/setup.bash`
2. `stop_after:=refine` with a cup as close to the robot as the red one
   was. The log says `Could not get above the red at ... (the shoulder
   would lean back to N degrees ...): looking from its far side instead`,
   then `red cup at ...`.
3. If the far-side look is refused too, send the run folder: the reason is
   in `move_failed.why` again.

### 45. Tool turns faster where the controller can follow (execution)

On a direct move the last joint (wrist_3, which turns the tool about its
own axis) may go up to twice as fast and speed up twice as hard as the
other joints (`wrist_3_pace` 2.0, a parameter of the executor; 1 is the old
behaviour), but never over the executor's own caps (`joint_speed_limit`
2.4 rad/s, `joint_accel_limit`).

The first version let it reach 4.8 rad/s. On the robot the trajectory
controller then aborted moves with a path tolerance violation: the joint
could not keep up with the trajectory. Nearly every direct move already
asks for 2.4 rad/s, so for those the tool turns as fast as it did before
this item; only a move that asks for less (the usual 1.2 rad/s) gains. The
tool cannot be turned faster than about 2.4 rad/s without loosening the
controller's tolerance, which is in the arm driver's configuration, not in
this repository. Not tried on the robot.

1. `colcon build --packages-select execution && source install/setup.bash`
2. A full run: no move should end with `Execution failed, code -4` (path
   tolerance violated). If one does, the executor's line names the move and
   the joint: send it, and lower the speed or acceleration that move asks
   for (`REFINE_ACCEL`, `CUP_CARRY_ACCEL`, `MIX_ACCEL`, `SPOON_FLIP_SPEED`).

### 46. Cups poured furthest from the shaker first (planner)

The order used to be: the cup furthest from the robot, then each time the
cup nearest to the one before. In the last run that gave blue, green, red,
which is nearest to furthest from the shaker (0.25, 0.27 and 0.46 m). It
is now simply furthest from the shaker first, down to the nearest
(`cup_order`): red, green, blue for that table. The log still says
`Pouring in this order: ...`. Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Any recipe: check the order in the log against the table.

### 47. Spoon not turned over: the last joint at its limit (planner)

A run ended while holding the spoon: `turn the spoon bowl down on the way
over the shaker` was refused (`the shoulder would lean back to 257
degrees`), and so was the half turn on the spot (`the base would be turned
118 degrees`). Before the base and shoulder were limited (item 42) this is
what went the long way round.

It is not about which side the spoon is on. The last joint (wrist_3) only
goes one turn either way, and for the same pose it can stand at either of
two angles a whole turn apart; which one is left over from how the arm got
to the sweep. In the runs that worked it was at -176° beside the spoon and
the half turn took it to +4°. In this run it was at +184°: the half turn
would have taken it to 356°, into its limit, so the IK had no answer near
by and jumped to other ways of holding the arm (the shoulder a whole turn
round, the base turned right round), which the executor refused.

- **Fix:** on the way to the spoon the planner reads wrist_3 from
  `/joint_states`. If laying the gripper level would leave it above 150°
  (`WRIST_3_MAX_DEG`), the tool is turned a whole turn the other way about
  the vertical on the way there, which brings wrist_3 down by 360°. The log
  says `wrist_3 would be at N degrees beside the spoon ...: turning the
  tool a whole turn the other way on the way there`.
- **Also: the gripper is laid level on the way,** in one move, for the
  spoon on the table and in the shaker (`to beside the spoon, laying the
  gripper level on the way`): from the closer look the wrist goes straight
  to the place beside the spoon while the tool turns about the vertical and
  tips up, in step with the way gone. The fingertips stay above the spoon's
  top all the way. It was two moves (item 33), and those are what is done
  if the executor refuses the one.

Not tried on the robot.

1. `colcon build --packages-select path_planning && source install/setup.bash`
2. Spoon and shaker, `custom_recipe:="{red: 0}"`, hand on the e-stop,
   several times: wrist_3's angle differs from run to run. When the log
   has the `whole turn` line, watch the camera's cable as the tool turns.
3. If the spoon still is not turned over, send the run folder.

## Open issues

- Measurements: the table's place and size, and the cup, shaker and gripper
  sizes in the planner are placeholders, and the cup and shaker heights
  disagree between the planner and the vision parameters. (The table's height
  is measured.)
- The pour table (amount to tilt and hold time) is not calibrated.
- A cup of a color with no HSV range is taken for the shaker, and a cup
  touching the shaker hides it.
- The camera's place on the wrist is the labs' nominal transform, not a
  hand–eye calibration.
