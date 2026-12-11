# CLAUDE.md

Instructions and context for Claude Code in this repository.

## Preferences

### Tone & Style
- Be concise, direct, and pragmatic.
- Prioritize raw code blocks over long conversational explanations.
- If multiple solutions exist, briefly present the trade-offs.

### Git & Workflow Conventions
- Follow Conventional Commits format (e.g., `feat: add auth`, `fix: resolve crash`).
- Start every commit message with the type of commit it is i.e. 'feat:', 'fix:', 'doc:', etc.
- Commit messages should never be more than 50 characters
- Never commit secrets, `.env` files, or API keys.
- Write commit messages in the imperative mood (e.g., "Fix bug" not "Fixed bug").
- Unless absolutely needed, never write commits that are more than one line
- Never add Claude as a co-author or attribution (no `Co-Authored-By: Claude` trailers, no "Generated with Claude Code" lines) in commits or PRs
- Commit and push only when asked. A force-push needs its own yes.
- Code and docs go in separate commits (`feat:`/`fix:` then `docs:`).
- Never commit colcon output (`build/`, `install/`, `log/`). It is in
  `.gitignore`; stage files by name rather than `git add -A` / `git add .`.

### Shell & System Environment
- Preferred shell: bash (change to zsh/powershell if needed).
- Use standard Unix tools (`grep`, `find`, `sed`) where possible.

## The project

EECS 106A final project, fall 2026: "Robot Bartender". A UR7e arm with a
gripper and a wrist camera (RealSense) finds cups of colored beads and a
shaker on a table, pours a recipe's amount of each cup into the shaker, and
mixes. Team: Elise, Nathan, Kevin, Jonathan.

- Remote: `https://github.com/Kwahl-ee/ee106a-final-fa26.git`
- The top-level [README.md](README.md) and each package's README describe how
  everything works. Keep them in step with the code in the same piece of work.

### Branches

| Branch | What it is |
| --- | --- |
| `swirl-pour-model` | Current work. Mixing = pick the shaker up and swirl it. Has the metal shaker mode and the lid placement |
| `stir-pour-model` | Same up to the lid work, but mixing = stir with a spoon: picked off the table, flipped bowl down high up and dropped in the shaker before the pours, then caught and stirred after them. Or caught in the shaker if it is not on the table |
| `vision-pour-mix` | Rewound to the state of 2026-12-09 14:40. Older code |
| `main`, `Kevin-Planning-Node`, `Elise` | Teammates' and merged work. Read with `git show`, do not check out over local work |

### Where code runs

- **Only the lab computer has ROS.** Nathan's laptop and Claude Code cloud
  sessions do not. Do not try `colcon build`, `ros2 ...` or to import `rclpy`
  anywhere else. Code is written here, pushed, and pulled on a lab
  computer (ROS 2 Humble, Python 3.10, inside a distrobox, no venv), where it
  is built and run on the real arm. The user reports back logs and what the
  arm did.
- So nothing new is verified on the robot when it is written. Say so. What
  has not run on the robot yet is listed, with what to run, in
  [src/path_planning/TESTING.md](src/path_planning/TESTING.md) and
  [src/vision/TESTING.md](src/vision/TESTING.md). Update them when adding
  untested behavior, and drop entries the user reports as working.
- To check logic without ROS: `python3 -m py_compile` every edited file, and
  keep geometry and timing code free of ROS imports so it can be run with
  plain Python (`execution/joint_path.py`, `vision/detection.py`, and the
  module-level functions of `planner_node.py` are like that). A venv with
  numpy, scipy and opencv is needed for those; the system Python has only
  `yaml`. Node classes can be exercised by stubbing `rclpy` and the message
  packages with `unittest.mock.MagicMock` and building the node with
  `Class.__new__(Class)`.
- Lab build, after a pull:

  ```bash
  colcon build && source install/setup.bash
  ros2 run ur7e_utils enable_comms                        # terminal 1
  ros2 launch path_planning bringup.launch.py recipe:=A   # terminal 2
  ```

  `stop_after:=sweep` or `stop_after:=refine` ends the run before anything is
  picked up. `debug_image:=true` publishes `/vision/debug_image`.
- Style checks: each package has the ament `test_flake8`, `test_pep257` and
  `test_copyright` tests. On the lab machine:

  ```bash
  colcon test --packages-select path_planning && colcon test-result --verbose
  ```

  Off the lab machine, plain flake8 is a close stand-in for `ament_flake8`
  (`pip install flake8` first):

  ```bash
  python3 -m flake8 --max-line-length=99 --exclude=test src
  ```

  There are existing warnings; don't add new ones in files you touch.
- Reference code from the course labs is on Nathan's laptop only (not in a
  cloud session) in
  `/home/nathan/Projects/classes/eecs-106a-student-labs` (lab5 planning and
  IK, lab7 wrist camera transform) and homework in
  `/home/nathan/Projects/classes/eecs106a-fa26`.

## Layout

| Package | Main files | Does |
| --- | --- | --- |
| `src/path_planning` | `planner_node.py`, `moveit_check.py`, `run_logger.py`, `run_events.py`, `repose_test.py`, `launch/bringup.launch.py`, `config/recipes.yaml` | The planner: a queue of jobs (`Move`, `Look`, `Find`, `Refine`, `Ingredient`, `Pour`, `Mix`, `Lid`, ...) worked through one at a time. All tunable constants are at the top of `planner_node.py` |
| `src/execution` | `arm_executor.py`, `ik.py`, `joint_path.py` | Serves `/bartender/goto_pose` and the gripper services. Plans with MoveIt and sends joint trajectories |
| `src/vision` | `vision_node.py`, `detection.py`, `vision_params.yaml` | Finds cups by bead color and the shaker; serves `/find_cups` and `/refine_cup` |
| `src/cup_interfaces` | `action/FindCups.action`, `action/RefineCup.action` | planner ↔ vision |
| `src/bartender_interfaces` | `action/GoToPose.action` | planner ↔ execution |

`run_logger` records each run to `~/bartender_runs/<date>_<time>/` from the
JSON events the planner and the vision node publish on `/bartender/events`;
`scripts/plot_run.py` (no ROS, needs matplotlib) draws a run folder. Add an
`_event(...)` call next to any new planner step worth seeing afterwards.

A change to an `.action` file means the interface package must be rebuilt on
the lab machine: say so when it happens.

## How a run goes

1. **Sweep.** The camera moves in one straight line along the table, looking
   straight down, without stopping. The vision node reads the images as they
   come and measures the table height from depth.
2. **Find.** `/find_cups` returns every place something was seen, best seen
   first, with labels. The first place per label is looked at; later ones are
   second choices.
3. **Refine.** A closer look from above each place, left to right.
   `/refine_cup` returns the label, the exact position and, for a cup, how
   deep the beads stand (`bead_height`).
4. **Spoon.** If the spoon stands on the table it is put in the shaker first
   (`SpoonDrop`). If that cannot be planned, it stays there, the cups are
   poured and the stir is left out.
5. **Recipe.** Furthest cup from the robot first, then each time the
   nearest cup left to the last one. Each cup: grip the lip,
   lift, carry to the shaker tipping on the way (one move), tip further to pour,
   and back upright to above where it stood in one move, then lower. For now every cup is poured out whole (`DUMP_WHOLE_CUP`: tipped
   to `DUMP_TILT_DEG`); otherwise the tilt comes from the bead level, the
   cup's inside shape and the beads' angle of repose (`pour_tilt`,
   `BEAD_REPOSE_DEG`), up to the tilt at which the beads roll out along the
   wall (`wall_out`). If that pour cannot be planned,
   or one of its moves fails, the cup is set back down and poured from the
   shaker's +x side instead (`FALLBACK_POUR_SIDE`), where the arm reaches
   most easily, rather than ending the run.
6. **Mix.** Swirl the shaker (or stir with the spoon on `stir-pour-model`:
   the camera first looks into the shaker for the blue tape on the spoon's
   base, `/refine_cup` with `want: "tape"`, and the gripper goes straight
   forward to the handle where the tape puts it, else sweeps across the mouth).
   The camera is a sphere 20 cm across (`CAMERA_GUARD_RADIUS` 0.10) for
   collision checks: keep it clear of the table and the shaker.
7. **Lid.** If vision reported a `lid` (`shaker_mode: metal`), put it on the
   shaker.

### Moves

- A `Move` is a `GoToPose` goal. `direct=True` is one smooth move in joint
  space (IK seeded with the base turned to face the goal, collision-checked
  one state at a time through `/check_state_validity`, timed
  ramp-cruise-ramp). With `via` poses it follows a smooth curve through all of
  them without stopping, and fails without moving if it cannot; the planner
  then runs the `Move`'s `fallback` jobs.
- A non-direct move is a Cartesian straight line if 25 cm or less, else an
  RRTConnect plan, which may wander and tilt the tool.
- The executor keeps the base joint within 50 degrees of straight ahead and
  the shoulder from leaning back past -75 degrees (`pan_limit_deg`,
  `pan_front_deg`, `lift_back_limit_deg`; mirrored in the planner's
  `PAN_*` and `LIFT_BACK_LIMIT_DEG`), on every kind of move.
- A UR tool pointing straight down stays straight down along any joint-space
  line between two tool-down poses on the same IK branch. That is why direct
  moves are safe for a level camera.
- MoveIt services keep only the last 10 requests: never send a burst of
  requests at once.

## Things that are still guesses

Measure these on the real setup before trusting a run. All are flagged in the
READMEs.

- Table: `TABLE_CENTER`, `TABLE_SIZE` (planner) and `table_center`,
  `table_size` (vision yaml) are placeholders. `TABLE_Z = -0.175` was measured.
- Cup: measured 9 cm across the top, 5.5 cm at the bottom, 12 cm tall
  (`CUP_LIP_DIAMETER`, `CUP_HEIGHT`, `CUP_INNER_*` in the planner, `cup_height`
  and `cup_inner_*` in the vision yaml: keep them in step). The 1 cm floor
  (`cup_floor_thickness`, so `CUP_INNER_DEPTH` 0.11) is a guess. The lifted
  cup hangs 12 degrees off the gripper (`CUP_GRIP_TILT_DEG`, measured).
- `WALL_SLIDE_DEG` (one reading), `GRIPPER_LENGTH` (cup grasps sit 2 cm
  lower than it says, `GRASP_DEPTH` 0.03 makes up for it), `SHAKER_HEIGHT` (0.165 in both,
  not measured), the lid's `LID_*` constants.
- `SHAKER_DIAMETER = 0.085` was measured.
- Only red, green and blue cups are used (yellow and purple were dropped). A
  cup of any other color is taken for a shaker.
- In the default `shaker_mode: leftover`, anything that is not the table's
  color and has no beads is a shaker candidate, and a gray shaker (the
  table's hue) may be missed. `shaker_mode: metal` uses depth for that and is
  untested.

## Code conventions

- Lines up to 99 characters. Check with
  `awk 'length > 99 {print FILENAME": "FNR": "length}' <files>`.
- Comments and docstrings say why, in plain words, and name the constant to
  change when something is off. Log lines are full sentences a person at the
  robot can act on.
- Tunable numbers are named constants at the top of `planner_node.py` or
  parameters in `vision_params.yaml`, each with a comment saying what it is
  and whether it was measured.
- Prefer one continuous move to several stop-start ones, and give a move that
  might be refused a fallback rather than failing the run.
