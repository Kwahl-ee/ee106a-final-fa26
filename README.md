# Robot Bartender — EECS C106A Fa26 Final Project

A UR7e arm that mixes "drinks" out of colored beads. Cups of single-colored beads sit on a table; given a recipe (amount per color), the robot finds each cup, picks it up, pours the prescribed amount into a shaker, puts the cup back, and finally swirls the shaker to mix.

**Team:** Elise, Nathan, Kevin, Jonathan

## Goals

Identify cup colors, reach each cup anywhere on the table, pick without dropping, pour into the shaker in the right proportions, return the cup, gently swirl or place lid on top and shake

## System Overview

Three ROS 2 Python packages under [src/](src/), one per stage of sense → plan → act:

| Package | Node | Role |
| --- | --- | --- |
| [vision](src/vision/) | `cup_detector` | Sensing: cup color + position, shaker position, table plane |
| [path_planning](src/path_planning/) | `bartender_planner` | Planning: recipe → ordered pick/pour steps, tracks task state |
| [execution](src/execution/) | `arm_executor` | Actuation: IK, trajectories, gripper |


### Node Graph

Ovals are nodes, boxes are topics, hexagons are actions, dashed lines are non-topic inputs.

```mermaid
flowchart LR
    cam([realsense2_camera])
    vis([cup_detector])
    plan([bartender_planner])
    exe([arm_executor])
    ur([ur_robot_driver])
    grip([gripper driver])

    img["/camera/.../color/image_raw<br/>/camera/.../aligned_depth_to_color/image_raw<br/>/camera/.../camera_info"]
    cups["/bartender/cups"]
    shaker["/bartender/shaker"]
    js["/joint_states"]
    traj["/scaled_joint_trajectory_controller/joint_trajectory"]
    tf["/tf, /tf_static"]

    act{{"/bartender/pour_cup<br/>/bartender/mix"}}
    recipe[("recipes.yaml<br/>or CLI dict")]

    cam --> img --> vis
    vis --> cups --> plan
    vis --> shaker --> plan
    recipe -.-> plan
    plan -- goal --> act --> exe
    exe -. feedback / result .-> plan
    exe --> traj --> ur
    ur --> js --> exe
    exe -- open / close --> grip
    ur --> tf
    tf --> vis
```

### Run Sequence

1. Arm visits a few preset camera poses; `cup_detector` publishes cup and shaker poses in the base frame.
2. `bartender_planner` loads the recipe and matches each color to a detected cup.
3. For each ingredient, the planner sends one `pour_cup` goal. `arm_executor` then runs: approach → grasp → lift → move over shaker → tilt to pour → untilt → return → release → home.
4. After the last ingredient, the planner sends a `mix` goal and the arm picks up and swirls the shaker.

## Interfaces

Custom types need a separate `ament_cmake` package (e.g. `bartender_interfaces`).

| Name | Kind | Contents |
| --- | --- | --- |
| `/bartender/cups` | topic | `Cup[]`: color, pose (base frame), confidence |
| `/bartender/shaker` | topic | `PoseStamped` (base frame) |
| `/bartender/pour_cup` | action | Goal: cup pose, shaker pose, amount. Feedback: stage. Result: success |
| `/bartender/mix` | action | Goal: shaker pose, duration. Result: success |

## Recipes

```yaml
# src/path_planning/config/recipes.yaml
recipes:
  sunrise: {red: 2, orange: 1}
  ocean: {blue: 3, green: 1}
```

```bash
ros2 run path_planning bartender_planner --ros-args -p recipe:=sunrise
ros2 run path_planning bartender_planner --ros-args -p custom_recipe:="{red: 2, blue: 1}"
```

## Node Notes

### `cup_detector` (vision)

- HSV threshold per bead color in a config yaml
- Deproject the centroid with aligned depth, transform to the base frame via TF (needs hand–eye calibration).
- RANSAC table plane: reject off-table detections, give the executor a Z floor.
- Shaker is metallic (bad depth, no hue): tag it, band it, or fix its position.
- Average over several frames and camera poses before publishing.

### `bartender_planner` (path_planning)

- `recipe` param picks a YAML preset; `custom_recipe` takes a dict string and overrides it.
- Validate before moving: every color has a detected cup, shaker is found.
- State machine: `WAIT_FOR_DETECTIONS → VALIDATE → POUR(i) → MIX → DONE`, one goal at a time, stop on abort.
- Freeze cup poses at the start; don't re-detect mid-run.

### `arm_executor` (execution)

- Analytic UR IK; pick the solution closest to the current joint state.
- Each pour is a fixed Cartesian waypoint sequence, published as a `JointTrajectory` (Lab 3 style).
- Keep the tool axis vertical while carrying a cup.
- Grasp by the 3D-printed cup handle; handle orientation must be known.
- Pour by rotating about the cup lip; amount is open-loop from a calibrated (tilt, dwell) lookup.
- Mix: lift the shaker and trace a small horizontal circle.
- Clamp Z above the table plane; return home between ingredients.

## Open Questions

- Amount units: grams, bead count, or scoops?
- Camera mount: wrist (assumed) or fixed overhead?
- Can the gripper hold the shaker, or does it need a handle too?
- Handle orientation: fixed by convention or detected?
