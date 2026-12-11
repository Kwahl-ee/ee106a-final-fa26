# path_planning

The `planner` node. It decides where the arm goes: `arm_executor` does the
moving and the vision node does the looking. A run goes:

1. **Sweep.** The wrist camera moves along the table in one straight line,
   without stopping, looking straight down. The height and the two ends of
   the line are worked out from the table size and the camera's intrinsics
   so the pass takes in the whole table.
2. **Find.** The planner asks the vision node roughly where everything is.
3. **Refine.** The camera goes straight above each of those places. On arrival
   the planner tells the vision node, which answers with what is there (a cup
   color, or the shaker) and exactly where.
4. **Spoon.** If the spoon stands on the table, the gripper picks it up,
   turns it bowl down high above everything and drops it in the shaker.
5. **Recipe.** Each cup in the recipe is picked up by its lip, tipped, carried
   to the shaker, tipped further to pour and put back.
6. **Mix.** The camera looks into the shaker for the tape on the spoon's
   base, the gripper goes straight forward to the handle where the tape puts it (or
   sweeps across the mouth for it) and stirs.

Camera images are passed to the vision node all through steps 1 to 3.

**Status: builds on the lab computers. Steps 1 to 3 have been checked against
the real vision node without ROS, on synthetic camera images. See
[Before the first run](#before-the-first-run).**

## Startup

All on a lab computer. Every new terminal needs step 3's `source` line.

**1. Check the terminal can see the course packages.** This should print a path:

```bash
ros2 pkg prefix ur7e_utils
```

If it says the package is not found, this terminal has not sourced the course
install. Open a terminal the way you do for the labs and copy its `source`
lines (`grep -n source ~/.bashrc`).

**2. Get the code.**

```bash
git clone <repo url> && cd eecs106a-final-fa26
git checkout vision-pour-mix     # until this branch is merged into main
```

**3. Build and source.** Run from the repository root, not from `src/`:

```bash
colcon build && source install/setup.bash
```

This builds `bartender_interfaces`, `cup_interfaces`, `execution`,
`path_planning` and `vision`. If it stops with
`unexpected keyword argument 'strip_trailing_zero'`, run
`pip3 install --user setuptools==58.2.0` and build again. Re-run this step
after editing any file, including Python ones.

**4. Set up the hardware.** Plug in the RealSense, clear the table area, and
keep a hand on the emergency stop.

**5. Connect to the arm** (terminal 1, leave it running):

```bash
ros2 run ur7e_utils enable_comms
```

Then check, in another terminal, that the arm and the gripper are there:

```bash
ros2 topic echo --once /joint_states
ros2 service list | grep toggle_gripper
```

**6. Launch everything** (terminal 2):

```bash
ros2 launch path_planning bringup.launch.py recipe:=B
```

`recipe` is a name in [config/recipes.yaml](config/recipes.yaml) (A, B or C).
Amounts go from 0 (none) to 1 (the whole cup). To give a recipe directly
instead:

```bash
ros2 launch path_planning bringup.launch.py custom_recipe:="{red: 0.5, blue: 0.25}"
```

The launch file starts the RealSense, MoveIt with RViz, the wrist-to-camera
transform, the vision node, `arm_executor` and `planner`. If any of them
exits, the whole launch shuts down. It also starts `run_logger`, which records
the run: see [Run records](#run-records).

**7. What you should see.** The planner logs `Waiting for ...` until MoveIt,
`/joint_states`, `arm_executor`, the camera's `camera_info` and the camera
transform are up. Then `Sweeping L m along the table in one move with the camera
H m up`, `Moving to the start of the sweep`, `Moving to the end of the
sweep`, `N things on the table to look at more closely`, the position of each cup and the shaker as it is refined, then for
each color in the recipe its moves and `Pouring 0.56 of red: tipping N degrees
for S s`, then `Stirring: 4 circles of 2 cm with the spoon`. It ends with
`No jobs left, shutting down.`

### Testing the looking only

`stop_after` ends the run before anything is picked up. The arm still moves:
it does the sweep, and for `refine` it also goes above each thing.

```bash
# sweep, then print roughly where everything is and the table height
ros2 launch path_planning bringup.launch.py stop_after:=sweep debug_image:=true

# sweep and every closer look, then print each cup's color and place, and the shaker's
ros2 launch path_planning bringup.launch.py stop_after:=refine debug_image:=true
```

- `debug_image:=true` makes the vision node publish what it sees. Watch it
  in another terminal: `ros2 run rqt_image_view rqt_image_view /vision/debug_image`.
- Add `use_latest_tf:=true` if the vision node warns about TF `extrapolation`.
- When the planner finishes a run, the launch tucks the arm away with
  `ros2 run ur7e_utils tuck` and stops everything once that is done. Not
  after a run that gave up (the planner then exits with code 1): the arm
  stays where it stopped, as it may be holding a cup. `tuck:=false` leaves
  the arm where it is after any run.
- The launch shuts everything down when the planner is done, so read the
  results in the launch terminal: the planner's lines start with `[planner`,
  the vision node's with `[vision_node`.

### Measuring the angle of repose

`repose_test` tips a cup the gripper holds a little at a time until the
first beads come out, and works out the angle of repose from that tilt and
how deep the beads stood: the angle that makes the planner's pour model
(`repose_from_first_out`, the inverse of `beads_left`) expect the first
beads at the same tilt. With the cup full to the lip it is the tilt itself.

```bash
ros2 launch path_planning repose.launch.py    # terminal 2: MoveIt and arm_executor only
ros2 run path_planning repose_test            # terminal 3: it reads the keyboard
```

1. The arm goes to the hold pose, the gripped lip at (0, 0.40) and 30 cm
   over the table (`hold_x`, `hold_y`, `lip_height`), and opens. Put the
   cup's lip between the fingers, one inside and one outside, and press
   Enter: it closes.
2. Level the beads, measure how deep they stand from the inside floor, type
   it in cm.
3. Hold a bowl under the lip across from the fingers (the cup pours
   straight away from the robot unless `toward_deg` is set). Press Enter to
   tip `step_deg` (2) further each time; `b` goes back a step, `s 1` makes
   steps 1 degree.
4. Type `p` as soon as the first beads come out. The cup's tilt is the
   gripper's plus `CUP_GRIP_TILT_DEG` (the prompt shows both). It prints the
   angle of repose, and the one from a step earlier (the real one is between), adds
   them to `~/bartender_runs/repose.csv`, and goes back upright. Pour the
   beads back, and go again from 2; at different depths is a good check
   of the model.
5. `q` goes upright and opens the gripper when you press Enter (hold the
   cup). It prints the mean: put it in `BEAD_REPOSE_DEG` for those beads.

For example: `ros2 run path_planning repose_test --ros-args -p step_deg:=1.0`.
The table is not in the planning scene in this test, so keep `lip_height`
high enough that the tipped cup and wrist clear it.

### Before the first run

- **Shaker:** the vision node takes the shaker to be the thing on the table
  with no beads of a known color in it. Keep the cups from touching the
  shaker, each other and the table edge, and keep cups of unknown colors off
  the table: each one is reported as a shaker. A run with no shaker ends with
  `The shaker was not found, nowhere to pour`.
- **Colors:** only red, green and blue cups are used. A cup of any other
  color would be taken for the shaker, so keep such cups off the table.
- **Table height:** `TABLE_Z` (-0.175, as measured on the lab table) is only
  a first guess, used for the sweep. Keep it and the vision node's `table_z`
  close to the real height: with it 17 cm too high the sweep ran that much
  further up and missed a cup. The
  vision node measures the real height from the sweep's depth images and the
  planner logs `Table top measured at z = ...` and uses that from then on. If
  it logs `did not measure the table height` instead, the camera's aligned
  depth is not arriving and `TABLE_Z` is used as it is. A measured height over
  0.30 m from `TABLE_Z` is not believed.
- **Measurements:** the table's place and size, and the cup, shaker and gripper
  sizes at the top of
  [planner_node.py](path_planning/planner_node.py) are placeholders. The
  shaker's height (0.165 m) now matches
  [vision_params.yaml](../vision/vision/vision_params.yaml), but is not
  measured. The cup is measured: 9 cm across the top, 5.5 cm at the bottom,
  12 cm tall (`CUP_LIP_DIAMETER`, `CUP_HEIGHT`, `CUP_INNER_*`, and the vision
  yaml's `cup_height` and `cup_inner_*`); the 1 cm floor is a guess.
- **Pouring:** each color's angle of repose is in `BEAD_REPOSE_DEG`, measured
  with `repose_test` in a cup filled level to the brim (see
  [Measuring the angle of repose](#measuring-the-angle-of-repose)): 55 for
  the big beads (red, green: 50, 58, 58), 41 for the small ones (blue: 40,
  48, 34), good to about 5 degrees. `ANGLE_OF_REPOSE_DEG` (55) is for any
  other color. `WALL_SLIDE_DEG` (1) is a guess from one reading. `CUP_INNER_TOP`,
  `CUP_INNER_BOTTOM` and `CUP_INNER_DEPTH` have to match the vision node's
  cup parameters. `POUR_TABLE` is only used for a cup with no bead height.
  `CUP_GRIP_TILT_DEG` (12, measured) is how far the lifted cup hangs off
  the gripper, because the fingers press its slanted wall flat.
- **Gripper:** `arm_executor` assumes the gripper starts open. See the
  [execution README](../execution/README.md) if it starts closed, or to run
  `arm_executor` on its own.

## Run records

`bringup.launch.py` starts `run_logger` with the rest (`record:=false` to
leave it out). It writes each run into a folder of its own,
`~/bartender_runs/<date>_<time>/` (`runs_folder:=<dir>` for another place):

| File | What is in it |
| --- | --- |
| `events.jsonl` | one JSON object per line: every job as it starts, every move done or failed, each image the vision node used and what it saw in it, what `/find_cups` and `/refine_cup` answered, each pour's tilt and hold |
| `wrist.csv` | `wrist_3_link` and the camera lens in `base_link`, 10 times a second while the arm moves (`t, x, y, z, qx, qy, qz, qw, camera_x, camera_y, camera_z, gripper`) |
| `images/` | `/vision/debug_image`, at most one a second. Only with `debug_image:=true` |

To see a run, copy the folder to any computer with Python (no ROS needed):

```bash
pip install matplotlib
python3 scripts/plot_run.py ~/bartender_runs/<run>          # --show to open a window too
```

It prints a timeline (each job, move, find, closer look and pour, with the
time since the start) and writes it to `summary.txt`, and draws `run.png`:

- **From above:** the search area and the robot base; every detection of the
  sweep and the closer looks as a small dot in its label's color; the rough
  places from `/find_cups` as open circles; the refined places as filled
  circles the size of the thing, with the bead depth; the wrist's path, thick
  orange while the gripper is closed; the camera's path dashed; each move's
  goal as `x` and a failed move as a red `X`.
- **Below:** the wrist's and the camera's height over time, shaded while the
  gripper is closed, with the table and the top of the shaker.

Every event line has `t` (Unix time), `source` (`planner` or `vision`) and
`kind`:

| Source | Kind | When | Fields |
| --- | --- | --- | --- |
| planner | `start` | ready to go | `recipe_name`, `recipe`, `stop_after`, `table_center`, `table_size`, `sweep_margin`, `table_z`, `camera_mount`, `sizes` |
| planner | `job` | each job as it starts | `job` (`Move`, `Grip`, `Pour`, ...), `left` (jobs after it), the job's fields (a `Move`'s `via` as positions, its `fallback` as a count) |
| planner | `moved`, `move_failed` | a move ends | `label`; failed: `why` (the executor's reason), `then` (`fallback`, `skip` or `give up`) |
| planner | `found`, `to_look_at` | `/find_cups` answered | `places`, `labels`, `table_z`; then `first` (one place per label) and `backups` |
| planner | `refined` | `/refine_cup` answered | `rough`, `expected`, `found`, `label`, `position`, `bead_height` |
| planner | `pour` | a pour is planned | `color`, `amount`, `bead_height`, `carry_tilt_deg`, `tilt_deg`, `hold_sec`, `first_out_deg` |
| planner | `no_path` | a pick, mix or lid cannot be planned | `what`, `why`, `then` |
| planner | `gave_up`, `done` | the run ends | `gave_up`: `reason` |
| vision | `seen` | each image used | `phase` (`sweep` or `refine`), `camera` (position), `things` (`label, x, y, bead_height`) |
| vision | `table` | the table height is measured | `z`, `images` |
| vision | `find`, `refine` | each answer | what was kept, a second choice or off the table, and what each place was seen as how often (`labels`); the label, position and bead height |

Both nodes publish on `/bartender/events` (`std_msgs/String`, latched: the
last 1000 reach a logger that starts late). The file formats and the
encoding are in [run_events.py](path_planning/run_events.py), which needs no
ROS: `read_run(folder)` gives the events and the wrist rows to any script.
The launch stops every node when the planner is done (after tucking the
arm, unless `tuck:=false`), so the last event or
two of a run may be missing.

## Interfaces

| Name | Kind | Direction | Contents |
| --- | --- | --- | --- |
| `/camera/camera/color/image_raw` | topic | in | camera images |
| `/camera/camera/color/camera_info` | topic | in | camera intrinsics, used to size the sweep |
| `/joint_states` | topic | in | the seed for the IK checks |
| TF `wrist_3_link` ← `camera_color_optical_frame` | tf | in | where the camera sits on the wrist: aims the sweep and the closer looks, places the guard sphere |
| `/sweep/image_raw` | topic | out | the camera images, unchanged, from the start of the sweep to the last closer look, and again for the look into the shaker before stirring |
| `/bartender/events` | topic | out | `std_msgs/String`, one JSON event per message, for `run_logger` ([Run records](#run-records)) |
| `/find_cups` | action | calls | `cup_interfaces/FindCups`: sent when the sweep is over; the result is the rough position of everything on the table, and the measured height of the table |
| `/refine_cup` | action | calls | `cup_interfaces/RefineCup`: sent each time the camera has stopped above one rough position; the result is a label (a color, `shaker` or `spoon`) and the exact position. With `want: tape`, sent above the shaker before stirring, where the tape on the spoon's base is |
| `/bartender/goto_pose` | action | calls | `bartender_interfaces/GoToPose`: a `PoseStamped` for `wrist_3_link` in `base_link`, done once the arm is within 1 cm; the result's `message` says why a move failed |
| `/bartender/open_gripper`, `/bartender/close_gripper` | service | calls | `std_srvs/Trigger` |
| `/compute_ik`, `/compute_cartesian_path` | service | calls | MoveIt, to check a grasp, a tip, the spoon paths and the sweep height can be solved before moving. Nothing is executed through these |
| `/apply_planning_scene`, `/get_planning_scene` | service | calls | MoveIt, at startup: the table as a box (moved to the measured height after the sweep) and the camera's guard sphere |

`run_logger`, the package's other node, only listens: `/bartender/events`,
`/vision/debug_image`, `/joint_states` and TF (`base_link` ←
`wrist_3_link`, `camera_color_optical_frame`).

The actions shared with the vision node are described field by field in the
[cup_interfaces README](../cup_interfaces/README.md).

## Adding jobs

All of this is in [planner_node.py](path_planning/planner_node.py). The planner
keeps a list, `self.job_queue`. `execute_jobs()` takes the first job off the
list and hands it to that job's handler. When the handler is done it calls
`execute_jobs()` again, which starts the next job.

| Job | What it does | Handler |
| --- | --- | --- |
| `Move(x, y, z, label, yaw=0.0, optional=False, quat=None, direct=False, speed=0.0, accel=0.0, via=(), fallback=())` | put `wrist_3_link` there, tool pointing down (`quat` tilts it, for pouring only). `via` are points a direct move passes through without stopping (each may carry its own `quat`), `fallback` the jobs to do instead if the move fails, and `accel` its hardest joint acceleration. `direct` makes it one smooth move in joint space, with `speed` its top joint speed | `_move` |
| `Look()` | hold still for a moment at each end of the sweep | `_look` |
| `Wait(seconds, label)` | hold still for a time | `_wait` |
| `Find()` | ask the vision node for the rough positions | `_find` |
| `Refine(x, y, label='', want='')` | tell the vision node the camera is above (x, y), store its answer. `label` is what the sweep took the place for: if the answer is not that, the next best place for it is looked at. `want='tape'` asks only for the tape on the spoon in the shaker (`_on_tape`) | `_refine` |
| `StartRecipe()` | stop passing images on and queue the recipe | `_start_recipe` |
| `Ingredient(color, amount)` | expands into the jobs for one cup | `_start_ingredient` |
| `Grip(open=True)` | open or close the gripper | `_grip` |
| `Pour(color, amount, toward, wrist, yaw, pivot)` | expands into tilted `Move`s about the lip, a `Wait` and the way back | `_pour` |
| `SpoonDrop()` | expands into the jobs that put the spoon from the table in the shaker (`plan_spoon_drop`) | `_spoon_drop` |
| `Mix()` | expands into the jobs that catch the spoon in the shaker and stir with it (`plan_mix`); left out if the spoon is still on the table | `_mix` |

### Queue a job that already exists

Put it in the list where it should happen. There are four places:

- `queue_sweep()`: runs once at startup. The move to the start of the line,
  the pass along it, then `Find()`.
- `queue_refine()`: runs when the rough positions arrive. A `Move` and a
  `Refine` for each, then `StartRecipe()`.
- `queue_recipe()`: runs once the cups are known. `SpoonDrop()` if the spoon
  stands on the table, one `Ingredient` per color, then `Mix()`.
- `plan_ingredient()`: returns the list of jobs for one cup, in order.
- `plan_mix()`: returns the list of jobs for the shaker, in order.

For example, to back the arm away after the last cup, at the end of
`queue_recipe()` (the numbers are made up):

```python
self.job_queue.append(Move(0.0, 0.40, 0.50, 'clear of the table'))
```

`Move` positions are for `wrist_3_link` in `base_link`, in meters. The
fingertips are `GRIPPER_LENGTH` below that.

### Add a new kind of job

Four steps, shown for a made-up `Say` job that logs a line:

```python
# 1. Describe it, next to the other jobs
@dataclass
class Say:
    """Log a line."""

    text: str


# 2. Write its handler in Planner. It must finish by calling execute_jobs().
def _say(self, job):
    self.get_logger().info(job.text)
    self.execute_jobs()


# 3. Send it to the handler, in execute_jobs()
elif isinstance(job, Say):
    self._say(job)


# 4. Queue it, here at the end of queue_recipe()
self.job_queue.append(Say('Your drink is ready'))
```

Rules for a handler:

- **Call `execute_jobs()` exactly once, when the job is really done.** If it is
  never called the planner stops there without an error. For a job that only
  starts something, call it from the callback that reports the result, as
  `_grip` does with `_on_gripped`.
- **Do not sleep or wait in a loop.** Nothing else in the node runs meanwhile.
  To wait for a time, queue a `Wait(seconds, label)`.
- **To stop the run, call `self._give_up('reason')`** and return without
  calling `execute_jobs()`.
- **To move the arm, queue `Move` jobs** instead of talking to `arm_executor`
  directly. To run them now, put them at the front, as `_pour` and `_mix` do:
  `self.job_queue = [Move(...), Move(...)] + self.job_queue`.
- A `Move` that takes over 60 s (`MOVE_TIMEOUT_SEC`) is cancelled and the run
  stops.

## Complete

Written. The sweep, find and refine steps were also run without ROS against
the real vision node code on synthetic camera images; pouring and mixing were
not part of that check.

- Recipe loading and validation, from the file or `custom_recipe`.
- Sweep as one straight line of the camera along x over the middle of the
  table, its height and ends worked out from the table size and the camera
  intrinsics, tool pointing straight down, long side of the image across
  the table. It is one `direct` move through points 5 cm apart on the line
  (`SWEEP_VIA_STEP`), so it does not stop, with no joint over 0.40 rad/s
  (`SWEEP_JOINT_SPEED`). With the placeholder table that is 0.57 m in about
  3 s at 0.27 m/s at most in a model; on the robot it took 14 s, its pace
  set by the acceleration, which the sweep now asks more of
  (`SWEEP_JOINT_ACCEL` 12 rad/s², for about 7 s). The camera is 0.61 m
  above the table; in a model of
  the arm the wrist stays within 1 mm of the line and the tool level. The
  vision node reads the images as they come. If `arm_executor` cannot run
  it in one move, the planner logs `going in steps` and sends the line as
  stops 20 cm apart.
- The sweep runs 10 cm higher than it needs to to take in the table
  (`SWEEP_EXTRA_HEIGHT`), so things on the edge of the table are whole in the
  images: that shows about 7 cm more at the front and back edges and 4 cm more
  at the ends. If MoveIt finds no IK that high, the planner comes down 2 cm
  at a time and logs the height it settled on.
- Image relay to the vision node from the start of the sweep to the last
  closer look.
- Find, then a closer look at the best seen place for each color and for the
  shaker, from left to right as the robot sees the table, each in one direct
  move. Rough positions off the
  table are ignored, and places that repeat a color are skipped with a
  warning. Only the first shaker is kept. If a place turns out empty, turns
  out to be something else, or cannot be reached, the next best place the
  sweep had for that thing is looked at (`REFINE_BACKUPS`, 2 per thing), with
  `Still no shaker: looking at the next best place for it`.
- A closer look that the executor refuses (a thing close to the robot puts
  the wrist nearly over the base) is tried again from the thing's far
  side: the tool turned half a turn, the camera over the same spot. Only if
  that is refused too is the place skipped.
- Pour order: not the order of the recipe. The cup furthest from the shaker
  goes first, down to the nearest
  (`cup_order`; the log says `Pouring in this order: ...`).
- Lip grasp: pick up at the lip furthest from the shaker with the fingertips
  9 cm above the table (`GRASP_DEPTH`), carry to the shaker, set the cup back. Falls back to the nearest lip, then skips the
  color, if MoveIt cannot solve the path.
- The cup's tilt, not the gripper's: the fingers press the cup's slanted
  wall flat, so the lifted cup hangs `CUP_GRIP_TILT_DEG` (12, measured) off the
  gripper, toward the pouring lip when held by the far lip, away from it
  when held by the near (pouring) lip. Every tilt of the pour (the model's,
  the log's, the run record's) is the cup's; the gripper is tipped that
  much less (or more) (`tool_tilt`), and the pouring lip is taken where it
  hangs, `CUP_LIP_DIAMETER` sin 12° (1.9 cm) lower when held across from it
  (`hanging_lip`).
- Pouring is three moves: carry while tipping, tip to pour, and one move
  back that turns the cup upright on the way from the pouring tilt to above
  where it stood (`_tip_carry`, `_tip`); the set-down after it only lowers
  the cup. From where it was lifted the cup is carried in a
  straight line to the shaker and tipped on the way, in step with the way
  gone, to 60° when it gets there (`CARRY_TILT_DEG`, which leaves it 30°
  above lying flat), about the point of its lip nearest the shaker. (It
  used to be tipped where it was lifted and then carried: two moves. The
  fallback pour, which goes over the shaker and down, still does that.)
  That lip leads, and is carried until it is 3.5 cm inside the shaker's
  rim (`POUR_INSIDE`), which is 1 cm from the shaker's middle, and 1.5 cm
  above its top (`POUR_ABOVE`, lowered from 4.5 cm). Carried in tipped under
  90°, the cup's wall runs down and away from that lip and passes over the
  rim lower than it; for a nearly full cup, carried more upright, the lip is
  raised just enough that the wall clears the rim by `POUR_WALL_CLEARANCE`
  (`wall_drop`; the log says `Pouring ... with its lip N cm over the
  shaker`). The rest of the tipping, the hold and the tipping back happen
  there.
- **Fallback pour**, so a pour that cannot be done does not end the run.
  If neither lip can be planned, the cup is poured from the shaker's right
  (+x in `base_link`, `FALLBACK_POUR_SIDE`), where the arm reaches over the
  shaker most easily: it is held by its +x lip (else its -x lip), tipped
  toward -x, carried at the height it was lifted to over the shaker to its
  +x side, lowered to the usual pouring point there and tipped toward -x,
  then brought back the same way. If a move of the pour fails while running
  (even in steps, for example the executor finds a collision), the rest of
  that pour is dropped (`Recover`): the cup goes back through the poses it
  already reached, ending upright where it was lifted, is set down and let
  go of, and is picked up again for the fallback pour. If the beads were
  already out, it only goes straight back upright and is set down. The log
  says `Pouring red by the far lip from the fallback side` or `The red pour
  cannot go on as planned`, and the run record has a `pour_recover` event.
  Only if no pour at all can be planned is the color left out.
- **For now every cup is poured out whole** (`DUMP_WHOLE_CUP`): tipped to
  105° (`DUMP_TILT_DEG`; 95° was not deep enough on the robot: the wall
  below the lip then slopes 24° down to it) and held 2 s (`DUMP_HOLD_SEC`, was 4, then 1), whatever the
  recipe's amount; the log says `Pouring all of red`. With the measured
  angles of repose the model below cannot measure out part of a cup: past
  a cup tilt of about 82° the wall below the pouring lip slopes down to it
  and the beads roll out along it however low they stand (`wall_out`,
  `WALL_SLIDE_DEG`; 3 cm of big beads came out at 82°), and the heap's
  surface reaches the lip before that only in a nearly full cup. A recipe
  amount above 0 says which cups to pour. Set `DUMP_WHOLE_CUP = False` to
  tip by the model again.
- How far to tip, with `DUMP_WHOLE_CUP = False`: a recipe amount is the share of what is in the cup. The
  vision node reports how deep the beads stand (`cup at ..., beads 6.6 cm
  deep`). In a tipped cup beads run out until their surface, at the angle
  of repose to the horizontal, just reaches the pouring lip; with the cup's
  inside shape that gives the volume left at any tilt (`beads_left`), and
  the planner tips to the tilt that leaves 1 − amount of what was there
  (`pour_tilt`), holding `POUR_HOLD_SEC` (2 s). E.g. 6.6 cm of beads
  (192 ml): first beads out at 78°, half poured at 92°, all at 111°. The
  log line `Pouring 0.50 of red: ...` gives the numbers used.
- The carry tilt is `CARRY_TILT_DEG` or 8° short of the tilt at which the
  first beads come out (`SPILL_MARGIN_DEG`), whichever is less: a full cup
  is carried more upright.
- With no bead height for a cup, tilt and hold time come from `POUR_TABLE`.
- Each of those is one `direct` move through via poses, asking for 24
  rad/s² (`CUP_ACCEL`, eight times the executor's usual 3; the pace of a
  move through via poses goes with its square root) and more speed than
  the executor gives (`CUP_SPEED`), so it does not
  stop on the way: every 5° for a tipping (`POUR_VIA_DEG`), every 5 cm for a
  carry (`CARRY_VIA_STEP`). If `arm_executor` cannot run one like that, the
  planner logs `going in steps` and sends the same path as stops
  (`Move.fallback`): 15° apart for a tipping, 20 cm for a carry.
- The moves to above a cup's lip and above the shaker's lip are `direct`
  too.
- Spoon on the table (`plan_spoon_drop`): if the vision node reported a
  `spoon` (standing on its disc, bowl up), it goes in the shaker before
  any cup is poured. The level
  gripper, camera on top, comes in to the stem 15 cm above the table
  (`SPOON_GRIP_HEIGHT`; lower, a shoulder of the arm ran at the table's
  edge) the way the stirring comes in to the handle, closes,
  (if MoveIt cannot lay the gripper level that low, the grip is tried 1 cm
  higher, up to 16 cm, `SPOON_GRIP_STEP` and
  `SPOON_GRIP_MAX_HEIGHT`; the log says `Gripping the spoon N cm above the
  table`). It points along the line from the robot's base to the spoon if
  it can; at each height, if that cannot be solved, or only with the arm
  reaching back over its shoulder (base more than `IK_MAX_BASE_OFF` from
  facing the spoon, which the executor refuses), it comes in turned 30, 60
  or 90° either way instead (`SPOON_HEADINGS_DEG`; the log says `Coming at
  the spoon turned N degrees`). At each heading the gripper is level if
  MoveIt can solve that, else tipped 10° then 20°, fingers down then up
  (`SPOON_PITCHES_DEG`; the log says `Gripping the spoon with the gripper
  tipped N degrees`): it then comes in along its own tipped axis, is tipped
  the other way over the shaker so the stem hangs straight down, and is
  levelled again once the spoon is let go. The camera stays on top whatever
  the heading,
  and goes straight up until the spoon turned end over end about the
  fingers, and the camera's guard sphere turned with it, would clear the
  tallest thing on the table by 5 cm (`SPOON_CLEARANCE`). At that height it goes over the shaker, and on
  the way turns the tool half a turn about its own axis, in one `direct`
  move through a pose every 20° of the turn (`SPOON_TURN_STEP_DEG`), at
  the executor's top joint speed (`SPOON_FLIP_SPEED`, `SPOON_FLIP_ACCEL`): the
  bowl is down and the camera under the gripper when it gets there. (If
  the executor cannot do that in one: the half turn where the spoon was
  lifted, then the carry.) It comes down until the
  bowl's tip is 3.5 cm inside the shaker, under its top (`SPOON_DROP_GAP`
  -0.035; 1.5 cm above was too high on the robot), from the shaker's height
  and where the spoon is gripped only, and
  lets go. With the hand empty it goes straight up until the fingers are
  5 cm above the spoon's top, then, in a second move, on up while the
  gripper is levelled and the camera turned back on top, at the executor's
  top joint speed (`SPOON_RETURN_SPEED` 2.4 rad/s, `SPOON_RETURN_ACCEL`
  6.0 rad/s²; if the executor cannot do that: up, level, turn back, one by
  one). It waits 1 s (`SPOON_SETTLE_SEC`); the stirring below comes after
  the pours. So the camera is
  only under the gripper high up, never near the shaker or the table. In a
  model with the lens 8 cm off the tool's axis, the half turn is 40 cm above
  the table (wrist) and the spoon is let go 37 cm up, its bowl 2 cm over the
  rim. If the moves cannot
  be solved the spoon stays on the table, the cups are poured and the
  mixing is left out. With no spoon on the table it is taken
  to be in the shaker already.
- Laying the gripper level (`level_approach`), for the spoon on the table
  and in the shaker: when the arm has just had a closer look (the tool
  pointing down), in one move, the wrist going straight to the place beside
  the spoon while the tool turns about the vertical and tips up in step
  with the way gone. For the spoon on the table the tool is turned a whole
  turn more on the way if wrist_3 would otherwise be left above 150°
  (`WRIST_3_MAX_DEG`): turning the spoon over takes it half a turn
  further, and it only goes one turn either way. If the executor refuses
  the one move, or the tool is not pointing down to start with: in two moves, so the executor never plans a path of
  its own for it (that once swung the arm round behind the robot). First,
  tool still pointing down, to straight above the place the gripper comes
  in from, the fingertips 3 cm clear of the tallest thing on the table
  (`LEVEL_TURN_CLEARANCE`), turning about the vertical in steps of at most
  90° (`LEVEL_YAW_STEP_DEG`) from how the tool was. Then the tool is tipped
  up to level on the spot, in one direct move through poses 5° apart
  (`LEVEL_TURN_STEP_DEG`), which the executor does or refuses without
  moving. The planner checks it first as the executor will (each pose
  solved from the one before, no joint over `VIA_MAX_STEP`, 1.0 rad). If
  the executor refuses it all the same, the rest of that way is dropped
  (`Drop`) and the step is planned again without the ways tried so far
  (`SpoonDrop.skip`, `Mix.skip`). From there it comes straight down and in.
- Where the spoon leans: before stirring, the camera goes straight above
  the shaker with the images on again and the vision node is asked for the
  blue tape on the spoon's base (`Refine` with `want='tape'`). The direction
  from the shaker's middle to the tape is the side the spoon leans on
  (`spoon_side`; the log says `The spoon leans on the shaker's rim N degrees
  round from +x`). That puts the handle roughly: on the rim on that side
  (`GRAB_HANDLE_RADIUS` out from the middle). The level gripper, camera on
  top and pointing straight out from the robot, then goes forward to it, its middle 1 cm under the shaker's top as
  the planner has it (`GRAB_ABOVE` -0.01; 3.5 cm above was 6 cm too high
  on the robot, 2.5 cm under 2 cm too low). The shaker is not in MoveIt's scene: watch the fingers at
  the lip. It stops with the
  fingertips 1 cm short of the handle (`GRAB_PAST` -0.01; 2 cm past and at it were too deep), closes, carries the handle
  to the middle and stirs as below (`grab_at`). If MoveIt cannot solve
  that it is turned 30, 60 or 90° either way about the handle
  (`SPOON_HEADINGS_DEG`). If the tape is not
  seen, is within 1.5 cm of the middle (`TAPE_MIN_OFFSET`), the camera
  cannot get above the shaker, or no heading can be solved, the mouth is
  swept as follows.
- With the tape seen, the handle is taken first from the inside of the
  shaker outward, pointing the way the spoon leans and 17° down from level
  (`GRAB_TILT_DEG`: the spoon leans about that much, so the gripper is
  square to its handle), straight along the lean and turned 30° either way
  (`GRAB_TILT_HEADINGS_DEG`), the wrist over the shaker's mouth. If MoveIt
  cannot solve any of those: level, going forward, pointing straight out
  from the robot and then turned 30, 60 or 90° either way. Without the tape the sweep is
  level.
- Mixing without the tape: a spoon stands in the shaker, leaning on the rim
  somewhere. The
  open gripper is laid level, pointing away from the robot, fingers closing
  sideways and the camera on top (the side is taken from the camera's TF;
  if MoveIt cannot solve that heading, or only with the arm reaching back
  over its shoulder, it is turned 30, 60 or 90° either way,
  `SPOON_HEADINGS_DEG`, and the log says `Stirring with the gripper turned
  N degrees`),
  with its middle 1 cm below the shaker's top (`STIR_ABOVE` -0.01; was 3 cm
  above, then level with it), or higher if
  the camera's guard sphere would not clear the shaker, which then needs the
  handle to stand that much higher (`SPOON_LENGTH`). It sweeps
  across the top from 3 cm short of the near rim until the fingertips are
  2 cm past the far rim (`STIR_PAST`), so the fingers pass either side of the
  handle wherever it is, and closes there. It pulls the handle back to the
  middle (`STIR_BACK`) and moves it round eight circles of 2.35 cm (was 2)
  (`MIX_TURNS`, `MIX_RADIUS`) in one `direct` move through 16 points a
  circle, then lets go and goes straight up. In a model of the arm the
  circles took about 7 s at `MIX_ACCEL` 4.0 and `MIX_SPEED` 1.3; they are now 9.0 and 2.4 (the executor's caps), about 1.5 times faster. Once the fingers close, the gripper goes up 2.5 cm (`STIR_RAISE`) as it brings the handle to the middle, so the bowl does not jam against the shaker's bottom. If the
  executor cannot run the circles, the spoon is let go. The planner warns
  if a cup stands between the robot and the shaker, where the arm comes in
  low.
- The table is added to the MoveIt planning scene at startup, and moved to
  the measured height after the sweep.
- The camera is guarded: at startup a sphere 20 cm across
  (`CAMERA_GUARD_RADIUS`) is fixed to `wrist_3_link` at the camera lens (from
  TF) in the planning scene, as the attached object `camera_guard`. MoveIt's
  IK, plans, straight lines and the executor's direct-move checks then all
  refuse a pose where the arm or the table would touch it. It is allowed to
  touch `wrist_3_link` and the links on the tool (every link MoveIt knows
  other than the arm's own, asked from `/get_planning_scene`). The planner
  logs `Guarding the camera`; it shows in RViz on the wrist.
- Every height after the sweep is worked out from the table height the vision
  node measured.
- A move that takes over 60 s is cancelled and the run stops.
- Launch file and the `cup_interfaces` actions.

## Incomplete

- `run_logger` and the events have only run on a simulated run, not on the
  robot. See the [top-level README](../../README.md#9-run-records).
- See [Before the first run](#before-the-first-run): the shaker, colors,
  measurements and the pour table.
- Pouring is open loop: nothing measures how much came out.
- A cup whose color the vision node gets wrong is poured as that color. The
  planner keeps the first cup of each color it is told about.
- A straight line (onto a lip, lifting, setting down) is one move if it is
  20 cm or less (`LINE_STEP`), and stops every 20 cm if longer.
  `arm_executor` runs each as a straight line; one MoveIt cannot solve as a
  line is planned in joint space and the tool may tilt on the way.
- The straight sweep has not been run on the robot as one move.
- The sweep height is worked out from `TABLE_Z`, since the table is only
  measured during the sweep. If the real table is lower than `TABLE_Z` says,
  the camera is that much further from it.
- Cups are gripped with the fingertips 9 cm above the table, where they
  gripped well before (`GRASP_DEPTH` 0.03 under the 12 cm `CUP_HEIGHT`).
  With 0.01 they stopped 2 to 3 cm above the lip: in the arm's frame the
  lip sits about 2 cm lower than 12 cm, so `GRIPPER_LENGTH` (0.14) may be
  2 cm long or the table measured 2 cm high. Measure the fingertips from
  `wrist_3_link`.
- Nothing with the spoon on the table has been run on the robot, and the
  spoon is not measured: `SPOON_LENGTH` (0.225, as the vision node's
  `spoon_height`) and `SPOON_GRIP_HEIGHT` are guesses, and the vision node's `spoon_height` must match `SPOON_LENGTH`.
  Whether the dropped spoon lands bowl down and leans so the handle can be
  caught is a guess; raise `SPOON_DROP_GAP` only if the bowl catches the
  rim. The half turn is checked with MoveIt only at its start and end
  poses. The spoon itself is not in the planning scene: the gripper is
  taken to swing it clear by the heights alone.
- The stirring has not been run on the robot. The spoon's handle has to
  stand above the shaker's top and within the open fingers'
  width (the rim is 8.5 cm across). A handle the fingers do not pass is
  pushed along by the palm: `STIR_PAST` has to stay under the length of the
  fingers, or the palm pushes the shaker over. The shaker is not held while
  stirring: lower `MIX_RADIUS` or `MIX_ACCEL` if it is dragged about.
- Whether beads stay in a cup carried tipped 60° has not been tried: lower
  `CARRY_TILT_DEG` if they spill on the way.
- The pour has only been checked in a model: with the constants as they are
  the cup's wall passes about 0.1 cm over the shaker's rim (the wall's
  thickness not counted), the tilt strays 0.05° on
  a carry, and a pour takes about 11 s plus the hold. Tipping to 130° came
  close to the executor's 0.5 rad limit between via poses (0.42); past it,
  the tipping goes in steps. `SHAKER_DIAMETER`,
  `SHAKER_HEIGHT`, `CUP_HEIGHT` and `CUP_LIP_DIAMETER` have to be right for
  that to hold.
