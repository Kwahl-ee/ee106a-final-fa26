# What to test on the robot (branch `swirl-pour-model`)

Only the changes that have not run on the robot yet, in the order to try
them. Each stage adds to the one before, so stop at the first one that goes
wrong. Everything here was only checked in a simulation and a model of the arm.

Keep a hand on the emergency stop, and the teach pendant's speed slider at
100% (it scales every move).

## Get the code

```bash
git fetch origin
git checkout swirl-pour-model
git pull
colcon build && source install/setup.bash    # all packages: both action files changed
ros2 run ur7e_utils enable_comms             # terminal 1
```

Watch the vision node's picture in another terminal for every stage:

```bash
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```

In the launch terminal the planner's lines start with `[planner`, the vision
node's with `[vision_node`, the executor's with `[arm_executor`.

## Every stage: the run record

New: `run_logger` writes each run to `~/bartender_runs/<date>_<time>/`. It
is a new executable, so build `path_planning` again after the pull (the full
`colcon build` above does). Run any stage with `debug_image:=true`, then:

```bash
ls -t ~/bartender_runs | head -1                    # the last run
python3 scripts/plot_run.py ~/bartender_runs/<run>  # pip install matplotlib first
```

| New | Expect | If not |
| --- | --- | --- |
| Recording | `Recording this run in ...` at startup; `Recorded N events and M images so far` every 30 s; the folder has `events.jsonl`, `wrist.csv` and `images/` | `Cannot record this run in ...`: the folder cannot be written, set `runs_folder:=`. The run goes on unrecorded. No `wrist.csv` rows: the TF from `base_link` to `wrist_3_link` is missing |
| Plot | `run.png`: the dots where the vision node saw things sit on the real cups; the wrist path follows what the arm did; `summary.txt` lists the jobs in order | dots off the real cups: the camera transform or the table height is off |

## Stage 1: the sweep

```bash
ros2 launch path_planning bringup.launch.py stop_after:=sweep debug_image:=true
```

| New | Expect | If not |
| --- | --- | --- |
| Camera guard | `Guarding the camera: a sphere of 10 cm across ...`, and a sphere on the wrist in RViz | If every move now fails on IK or collisions, the sphere touches a tool link: read the `Could not ask MoveIt for the robot's links` warning, or lower `CAMERA_GUARD_RADIUS` |
| Collision check of direct moves | `Moving in one go through N poses` from the executor | `State validity service did not answer` means MoveIt's `/check_state_validity` is not up |
| Straight sweep in one move | `Sweeping 0.57 m along the table in one move with the camera 0.61 m up`; the camera runs along the table without stopping, about 5 s | `going in steps`: the executor refused the one move, its warning just above says why. Still works, with stops |
| Table height | `Table top measured at z = ... (TABLE_Z was -0.175)`, the two within a few cm | Set `TABLE_Z` (planner) and `table_z` (vision yaml) to the measured value |
| Everything found | one line per cup and one for the shaker | `off the table, not reported: <label> at (x, y)` with the table area: fix `TABLE_CENTER`/`TABLE_SIZE` and `table_center`/`table_size`. A cup still missed: try `SWEEP_JOINT_SPEED = 0.25` (was the default before 0.40) |
| Second choices | `second choice: another shaker at ...` for false sightings | nothing to do: they are only looked at if the first choice fails |

## Stage 2: the closer looks

```bash
ros2 launch path_planning bringup.launch.py stop_after:=refine debug_image:=true
```

| New | Expect | If not |
| --- | --- | --- |
| Order | the camera visits the things from left to right as the robot sees the table | |
| One move each | `Moving in a straight line in joint space` for each, no long pauses | `planning the usual way`: slower, still fine |
| Wrong first choice | if a place is empty: `Nothing at (x, y) on the closer look`, then `Still no shaker: looking at the next best place for it` | |
| Bead level | `red cup at (x, y), beads N cm deep` for every cup, and from the vision node `beads N cm deep, their top M cm across` | Measure the real depth of beads with a ruler. Off by over 5 mm: measure `cup_inner_top_diameter`, `cup_inner_bottom_diameter`, `cup_height`, `cup_floor_thickness` (vision yaml) and set the planner's `CUP_INNER_*` to match |

It ends with `Closer looks done. Shaker at ...` and one line per cup.

## Stage 3: one small pour

Fill one cup about half, and measure these first, they are still guesses:

- `ANGLE_OF_REPOSE_DEG` (30): heap the beads on a flat surface, measure the
  slope of the heap's side.
- `CUP_HEIGHT` (0.10 in the planner, 0.12 in the vision yaml: they must agree).

```bash
ros2 launch path_planning bringup.launch.py custom_recipe:="{red: 0.25}" debug_image:=true
```

| New | Expect | If not |
| --- | --- | --- |
| Cup grip | fingertips close 1 cm below the lip, without catching the cup | `GRASP_DEPTH`, or `CUP_HEIGHT` is wrong |
| Tilt worked out | `Pouring 0.25 of red: tipping A degrees for the carry and B degrees for 2.0 s (beads N cm deep, V ml, first out at C degrees)` | `the bead height is not known`: stage 2 gave no bead level |
| Tip, carry, tip | the cup tips where it was lifted, is carried tipped to the shaker in one move, tips further, and the same back: 6 moves, each `Moving in one go through N poses` | `going in steps`: the executor's warning above says why |
| Nothing spilt on the carry | no beads out before the shaker | lower `CARRY_TILT_DEG`, or raise `SPILL_MARGIN_DEG` |
| Fallback pour | with a pour MoveIt cannot do by either lip (cup close to the robot), `Pouring ... from the fallback side`: the cup is carried over the shaker to its +x side, lowered, tips toward -x, comes back; the run goes on | `No pour of ... can be planned`: the arm cannot pour from the +x side either. A move failing mid-pour logs `The ... pour cannot go on as planned`: the cup goes back, is set down and picked up again for the fallback pour |
| Cup clears the shaker | the lip 1.5 cm over the shaker's top, the cup wall just over the rim (about 0.1 cm in the model, more for a nearly full cup, which is raised) | scrapes the rim: raise `POUR_WALL_CLEARANCE` (0); beads miss the shaker: check `SHAKER_HEIGHT` (0.165, not measured) |
| Whole-cup pour, grasp height | fingers close about 1 cm under the lip; `Pouring all of red ... 95 degrees`; the cup empties into the shaker | fingers above the lip: raise `GRASP_DEPTH` (0.03); beads left: raise `DUMP_HOLD_SEC`; tip refused: lower `DUMP_TILT_DEG` |
| Faster cup to cup | the empty gripper moves to each next cup about twice as fast as before | too fast or jerky: lower `CUP_TO_CUP_SPEED` (1.6) and `CUP_TO_CUP_ACCEL` (4.0) |
| Joint limits 1.5x | every move that does not set its own speed is about 1.5 times faster | too fast or jerky: lower the executor's `max_joint_speed` (1.2) and `max_joint_accel` (3.0) |
| No swinging round | every move turns the base the short way; no `The only IK answers ... have the base turned` errors on ordinary moves | the error on an ordinary move with an angle under about 1.5 rad: raise `ik_max_base_off` (1.2) in the executor |
| Cup hangs off the gripper (`CUP_GRIP_TILT_DEG` 9) | the lifted cup leans about 9 degrees toward the lip it pours over; beads first come out about when the log's tilt says | the cup hangs straight: set it to 0; pours come out early or late: measure the angle between the gripper and the lifted cup |
| Angle of repose test (`repose_test`) | the arm holds the cup at (0, 0.40), each Enter tips it 2 degrees about the far lip without swinging, `p` prints the angle and adds a line to `~/bartender_runs/repose.csv` | `Could not tip to N degrees`: lower `hold_y` or raise `lip_height`; the cup turns about the wrong lip: check `CUP_LIP_DIAMETER`, `GRIPPER_LENGTH` |
| Camera guard 20 cm across (`CAMERA_GUARD_RADIUS` 0.10) | the log says `Guarding the camera: a sphere of 20 cm across`; grips, pours and the swirl are still planned | moves near the table or the shaker refused (`no_path`, `move_failed`): lower `CAMERA_GUARD_RADIUS` |
| Amount | about a quarter of the beads end up in the shaker | too little: lower `ANGLE_OF_REPOSE_DEG`; too much: raise it. Then longer `POUR_HOLD_SEC` if beads are still running when it tips back |
| Speed | moves are about 1.6 times faster than before | `max_joint_speed` (0.8), `max_joint_accel` (2.0), `straight_line_speed` (0.6) in `arm_executor.py` |

The swirl runs right after the pour:

| New | Expect | If not |
| --- | --- | --- |
| Shaker grip | fingers close on the lip, 4 cm down | `SHAKER_GRASP_DEPTH`, `SHAKER_HEIGHT` |
| Swirl | `Mixing: 4 circles of 4 cm in one move`, about 6.5 s, the shaker stays in the grip | lower `MIX_ACCEL` (3.0) or `MIX_RADIUS` |

## Stage 4: a whole recipe

```bash
ros2 launch path_planning bringup.launch.py recipe:=A debug_image:=true
```

| New | Expect |
| --- | --- |
| Pour order | `Pouring in this order: ...`: the cup furthest from the robot first, then the rest from the nearest to that cup to the furthest |
| A full cup | is carried more upright than a half-full one (`tipping A degrees for the carry`) |

## Stage 5: the shaker by its metal, and the lid

Needs the camera's aligned depth. See [vision/TESTING.md](../vision/TESTING.md)
for trying the detection on its own first. Then set `shaker_mode: metal` in
`src/vision/vision/vision_params.yaml`, measure the lid and set `LID_HEIGHT`,
`LID_DIAMETER`, `LID_GRASP_DEPTH` in `planner_node.py` and `lid_height` in the
yaml, build, put the lid on the table away from the cups, and:

```bash
colcon build --packages-select vision path_planning && source install/setup.bash
ros2 launch path_planning bringup.launch.py stop_after:=refine debug_image:=true
```

| New | Expect | If not |
| --- | --- | --- |
| Shaker and lid told apart | `Shaker at ...` and `Lid at ...`, each where the thing is; under each thing on the debug image its numbers | see the vision page |

Then a full run (`custom_recipe:="{red: 0.25}"`). After the swirl:

| New | Expect | If not |
| --- | --- | --- |
| Lid | `Putting the lid at (x, y) on the shaker`; the gripper comes down over the middle of the lid, closes across it, carries it over the shaker, lowers it on, lets go | `Leaving the lid off`: the line says why. Sits too high or is pressed: `LID_SEAT`. Lands off the middle: the swirl moved the shaker; set `MIX_TURNS = 0` to check the lid alone |
