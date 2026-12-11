"""Planner: sweep the table, find the cups and the shaker, then run a recipe.

What happens, in order:
  1. Sweep. The base joint swings the wrist camera over the table in one
     move, from left to right, without stopping. The camera looks straight
     down from high enough that the swing takes in the whole table.
  2. Find. We ask the vision node roughly where everything on the table is.
  3. Refine. The camera goes straight above each of those places in turn. Each
     time it gets there we tell the vision node, which answers with what is
     there (a cup of some color, or the shaker) and exactly where it is.
  4. Spoon. If the spoon stands on the table it is picked up, turned bowl
     down and dropped in the shaker.
  5. Recipe. For each color in the chosen recipe we pick that cup up by its
     lip, carry it to the shaker in one move, tip it a little, bring its lip
     down over the shaker's mouth, pour, and put it back.
  6. Mix. The spoon standing in the shaker is caught and stirred with.

Camera images are passed on to the vision node all the way through 1 to 3.

The tool points straight down the whole time. Pouring is the only exception.

This node decides where the arm goes. The execution node (arm_executor) does
the IK, the MoveIt planning and the moving: we send it one pose at a time and
it tells us when the arm has arrived. The vision node does all the looking:
we only choose where the camera goes and pass its images on.

Like lab 5, the node works through a queue of jobs one at a time.
"""
import math
import sys
from dataclasses import dataclass

import rclpy
import yaml
from bartender_interfaces.action import GoToPose
from cup_interfaces.action import FindCups, RefineCup
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from path_planning.moveit_check import MoveItCheck
from path_planning.run_events import EVENTS_TOPIC, encode, job_fields

# ---------------------------------------------------------------------------
# The table, in the base_link frame, in meters. Placeholders: measure these!
# The sweep swings about the base from the low-x side to the high-x side, so
# the table must not reach over the base: (0, 0) has to be outside it.
# ---------------------------------------------------------------------------
TABLE_CENTER = (0.0, 0.55)  # (x, y) of the middle of the area to search
TABLE_SIZE = (0.70, 0.40)   # (x length, y length) of the area to search
# Height of the table top. Only the first guess: the sweep runs at a height
# worked out from it, and the vision node then measures the real height from
# the depth images of the sweep. Everything after the sweep uses that.
# -0.175 is what the vision node measured on the lab table. Keep it close: if
# the table is lower than this says, the sweep is that much further from it,
# and everything looks smaller and is found less often.
TABLE_Z = -0.175
TABLE_Z_TRUST = 0.30        # a measured height further than this from TABLE_Z is not believed

# ---------------------------------------------------------------------------
# The cups and the shaker. Placeholders: measure these!
# The vision node gives us the (x, y) of the middle of each one. The heights
# and widths come from here.
# ---------------------------------------------------------------------------
CUP_LIP_DIAMETER = 0.09  # across the top of a cup, measured
CUP_HEIGHT = 0.12        # from the table to the lip, measured
# The inside of a cup, for working out how far to tip it. They must match the
# vision node's cup_inner_top_diameter, cup_inner_bottom_diameter and
# cup_height - cup_floor_thickness: the bead height it reports is in a cup
# of that shape.
# From the cup's measured 9 cm top, 5.5 cm bottom and 12 cm height: the
# walls are taken as thin, and the floor as 1 cm thick (cup_floor_thickness)
CUP_INNER_TOP = 0.09      # across the inside at the lip
CUP_INNER_BOTTOM = 0.055  # across the inside floor
CUP_INNER_DEPTH = 0.11    # from the inside floor up to the lip
SHAKER_DIAMETER = 0.085  # across the rim of the shaker, measured
SHAKER_HEIGHT = 0.165    # from the table to the top of the shaker, as the vision yaml has it

# ---------------------------------------------------------------------------
# Looking at the table. How high the sweep runs, how far from the base and
# between which angles are worked out from the table size and the camera's
# intrinsics, not set here.
# ---------------------------------------------------------------------------
# Slack for the arm being up to a centimeter off and the camera mount being a
# little out. The sweep takes in the table plus this much on every side.
SWEEP_MARGIN = 0.03
# The sweep runs this much higher than it needs to to take in the table, so a
# thing on the edge of the table, or a table that is not quite where
# TABLE_CENTER says, is still whole in the images. Each 10 cm up shows about
# 7 cm more at the front and back of the table and 4 cm more at each end. Things look
# smaller from higher up, but the sweep only has to find them roughly. If the
# arm cannot reach that high the sweep comes down 2 cm at a time until it can.
SWEEP_EXTRA_HEIGHT = 0.10
# The sweep is one straight line of the camera along the table, without
# stopping: the vision node reads the images as they come. This is the top
# speed of any joint on the way, in rad/s (about 0.25 m/s of the camera;
# was 0.25 rad/s).
# Slower gives the vision node more and sharper images of each thing. It only
# uses sweep images taken slower than its sweep_max_speed and
# sweep_max_turn_rate_deg, so raise those too if you raise this.
SWEEP_JOINT_SPEED = 0.40
# On the robot the sweep never gets near that speed: it ran at 4 cm/s, the
# fastest joint at 0.08 rad/s, 14 s for 58 cm. Its pace is set by the
# acceleration: the executor slows a whole move to its sharpest bend, and the
# line through the points on the way is not quite straight in joint space.
# This is the hardest any joint speeds up on the sweep, rad/s^2. The pace
# goes with its square root: 12 is twice as fast as the executor's usual 3.
# At that the vision node still gets each thing in 7 to 12 images (it had 15
# to 25, and needs 3). Lower it if the sweep misses things
SWEEP_JOINT_ACCEL = 12.0
SWEEP_VIA_STEP = 0.05  # the line is held by passing through points this far apart, m
LOOK_SEC = 1.0        # hold still this long at each end of the sweep
# The empty gripper's move from one cup (or the end of the closer looks) to
# above the next cup's lip: twice what the executor's own max_joint_speed and
# max_joint_accel were (0.8 and 2.0; now 1.2 and 3.0). Lower both if it is
# too fast. The executor caps them at its joint_speed_limit and joint_accel_limit.
CUP_TO_CUP_SPEED = 2.4   # was 1.6
CUP_TO_CUP_ACCEL = 6.0   # was 4.0
# Every move made clear of the table runs at twice the executor's usual pace
# (its max_joint_speed 1.2 rad/s and max_joint_accel 3.0 rad/s^2): to above a
# place, lifting, tipping and carrying a cup, laying the gripper level,
# letting go and rising. These are also the most the executor lets a move ask
# for in speed (joint_speed_limit). Moves that come down onto something (a
# lip, the spoon's stem, the table, into the shaker) and the sweep keep the
# usual pace. FAST is what such a Move is given
FAST_SPEED = 2.4
FAST_ACCEL = 6.0
FAST = {'speed': FAST_SPEED, 'accel': FAST_ACCEL}
# The moves with a cup in the hand (lifting it, carrying and tipping it, the
# way back) run twice as fast again. Tipping and carrying go through poses
# on the way, and the pace of such a move is set by the acceleration (the
# executor slows it to its sharpest bend) and goes with its square root: four
# times the acceleration, twice as fast. The speed asked for is over the
# executor's cap (joint_speed_limit 2.4 rad/s, kept under what the arm's
# big joints can do), so no joint goes over that; a straight lift runs
# CUP_SPEED over 1.2 times as fast as a line usually does. Lower CUP_ACCEL
# if beads leave a cup on the way
CUP_SPEED = 4.8
CUP_ACCEL = 24.0
CUP_FAST = {'speed': CUP_SPEED, 'accel': CUP_ACCEL}
# Lifting a cup, carrying it to the shaker (tipping on the way) and bringing
# it back run 1.5 times as fast again; tipping it to pour, at the shaker,
# stays at CUP_SPEED and CUP_ACCEL. 1.5 times the pace of a move through
# poses takes 2.25 times the acceleration, and the executor's cap is raised
# to this (joint_accel_limit). Hard on the arm and on a cup of beads: lower
# CUP_CARRY_ACCEL if beads leave the cup or the arm stops itself
CUP_CARRY_SPEED = 7.2
CUP_CARRY_ACCEL = 54.0
CUP_CARRY = {'speed': CUP_CARRY_SPEED, 'accel': CUP_CARRY_ACCEL}
# The moves to above each place for its closer look run twice as fast as
# FAST: they are short, so their pace is set by the acceleration, four times
# FAST_ACCEL. The speed asked for is over the executor's cap, which holds.
# If the vision node then gets too few still images (`Only N usable images`),
# the arm is still shaking when it looks: lower REFINE_ACCEL
REFINE_SPEED = 4.8
REFINE_ACCEL = 24.0
# A sphere of this radius round the camera lens is fixed to the wrist in
# MoveIt's planning scene, so nothing is planned that folds the arm onto the
# camera or its mount, or puts them through the table. The camera fits in a
# sphere 10 cm across; this one is 20 cm across, for a wider margin. Lower it
# if moves near the table or the shaker are refused for the camera.
CAMERA_GUARD_RADIUS = 0.05
REFINE_HEIGHT = 0.40  # how high the camera is above the table for the closer look
# The sweep can take more than one place for the same thing (two "shakers",
# say). The best seen gets the closer look. If that turns out not to be it, or
# cannot be reached, this many of the others are tried, best seen first.
REFINE_BACKUPS = 2

# ---------------------------------------------------------------------------
# Picking up and carrying a cup. Placeholders: measure these!
# ---------------------------------------------------------------------------
GRIPPER_LENGTH = 0.14   # fingertips are this far below wrist_3_link (from lab 5)
HOVER_CLEARANCE = 0.10  # fingertips stop this far above a lip before coming down
# How far below the lip the fingertips go, as CUP_HEIGHT and GRIPPER_LENGTH
# have it. With CUP_HEIGHT 0.10 a depth of 0.01 gripped well (0.02 caught on
# the cup, 0 was too high). The cup is 0.12 tall, and with 0.01 the fingers
# stopped 2 to 3 cm above its lip, so the lip sits about 2 cm lower in the
# arm's frame than CUP_HEIGHT says (GRIPPER_LENGTH 2 cm long, or the table
# measured 2 cm high). 0.03 puts the fingertips where 0.01 did before, and
# keeps the lip where the pour geometry takes it to be, relative to the wrist.
GRASP_DEPTH = 0.03
CARRY_LIFT = 0.15       # how far the cup is lifted for the carry: its lip must clear the shaker
# Which way the fingers close when the tool points down and has not been
# turned, as an angle from the base_link x axis. Check this on the gripper.
FINGER_ANGLE_AT_ZERO_YAW = 0.0
# A straight line longer than this is sent to the executor as stops this far
# apart. Keep it under the executor's straight_line_max (0.25 m): up to that
# the executor runs a move as one straight line of the wrist.
LINE_STEP = 0.20

# ---------------------------------------------------------------------------
# Pouring. The cup is turned about the point of its lip nearest the shaker,
# so that lip stays put while the rest tips over it toward the shaker.
# An upright cup cannot get its lip over the shaker's mouth: the cup is in
# the way of the shaker. So the cup is first tipped by CARRY_TILT_DEG, right
# where it was lifted. Tipped, its lip is its lowest point on the shaker's
# side, and it is carried like that, in one move, until that lip is
# POUR_INSIDE inside the shaker's rim and POUR_ABOVE above its top. The rest
# of the tipping happens there. So: tip, carry, tip.
# How much comes out is worked out, not measured. The vision node reports how
# high the beads stand in each cup. Beads in a tipped cup run out until their
# surface, which settles at the beads' angle of repose to the horizontal,
# just reaches the pouring lip, or the wall below that lip slopes down to it
# (see WALL_SLIDE_DEG). With the shape of the cup that gives what is left
# in it at any tilt, and so the tilt that leaves 1 - amount of what was there
# (see beads_left and pour_tilt).
# The angle of repose of each color's beads, measured with repose_test in a
# cup filled level to the brim (the cup's tilt when the first beads spilt):
# the big craft beads 50, 58, 58; the small ones 40, 48, 34. Beads this big
# cannot be levelled exactly, so a reading is good to about 5 degrees.
BEAD_REPOSE_DEG = {'red': 55.0, 'green': 55.0, 'blue': 41.0}
ANGLE_OF_REPOSE_DEG = 55.0  # for a color not in BEAD_REPOSE_DEG
# Past the tilt at which the wall below the pouring lip slopes down to it
# (90 degrees less the wall's lean, about 81), the beads roll out along it
# however low they stand: 3 cm of big beads in the full cup came out at a
# cup tilt of 82, where the heap's surface would not reach the lip until
# about 120. So the model takes the cup to be empty by this many degrees past
# that point. A guess from that one reading: MEASURE with pours.
WALL_SLIDE_DEG = 1.0
# The cup's walls lean out (about 9 degrees with CUP_INNER_*). The fingers
# press the gripped wall flat against them, and the lifted cup hangs this
# far off the gripper (measured): held by the lip across from the pouring
# lip it hangs tipped toward that lip, held by the pouring lip itself, away
# from it. The pour model wants the cup's own tilt, so the gripper is tipped
# this much less (or more), and the pouring lip, which hangs lower, is taken
# where it is. It is the angle between the gripper and the lifted cup's axis.
CUP_GRIP_TILT_DEG = 12.0
POUR_HOLD_SEC = 2.0       # how long the cup is held tipped for the beads to run out
# For now every cup is poured out whole, whatever the recipe's amount: with
# the measured angles of repose a tilt alone cannot measure out part of a
# cup (nothing comes out until the wall slides, then all of it; see
# WALL_SLIDE_DEG). The cup is tipped to DUMP_TILT_DEG and held DUMP_HOLD_SEC.
# False: tip as far as the model says for the amount.
DUMP_WHOLE_CUP = True
# At 105 the wall below the pouring lip slopes 24 degrees down to it and the
# floor is past vertical, 23 degrees past where the beads were seen to roll
# out (wall_out). Was 95: not deep enough on the robot, beads stayed in.
# Raise it if beads still stay in.
DUMP_TILT_DEG = 105.0
DUMP_HOLD_SEC = 2.0  # was 4.0, then 1.0: a second was not quite enough on the robot
# The cup is carried tipped at least this many degrees short of the tilt at
# which the first beads would come out
SPILL_MARGIN_DEG = 8.0
# Only if the vision node gave no bead height for a cup: a recipe amount
# (0 to 1) is turned into how far to tip and how long to hold it there by
# interpolating this table. Placeholders.
# ---------------------------------------------------------------------------
#             (amount, tilt in degrees, hold in seconds)
POUR_TABLE = [(0.00, 45.0, 0.0),
              (0.25, 80.0, 1.0),
              (0.50, 95.0, 1.5),
              (0.75, 110.0, 2.0),
              (1.00, 130.0, 3.0)]
# How far the cup is tipped for the carry, from upright: 60 leaves it 30
# degrees above lying flat. Nothing may come out at this tilt: if beads spill
# on the way to the shaker, lower it.
CARRY_TILT_DEG = 60.0
CARRY_VIA_STEP = 0.05   # the tipped carry passes through points this far apart, m
# Each tipping is one move through poses this many degrees apart, so the cup
# turns about its lip without stopping. If the executor cannot do that, the
# tilt is sent as stops POUR_STEP_DEG apart instead.
POUR_VIA_DEG = 5.0
POUR_STEP_DEG = 15.0
# The lip the cup pours over is this far inside the shaker's rim, and this far
# above its top (was 0.045; lowered 3 cm so the beads fall less far).
# Further inside needs more height: carried in tipped less than 90 degrees,
# the cup's wall runs down and away from that lip, so it passes over the rim
# lower than the lip. Where that would put the wall less than
# POUR_WALL_CLEARANCE over the rim (a nearly full cup, carried more upright),
# the lip is raised just enough (see wall_drop). The wall's thickness is not
# in that model: raise POUR_WALL_CLEARANCE if the cup scrapes the rim.
POUR_INSIDE = 0.035
POUR_ABOVE = 0.015
POUR_WALL_CLEARANCE = 0.0
# The fallback pour, for when the pour above cannot be planned by either lip,
# or one of its moves fails on the arm even in steps: the cup is always
# poured from this side of the shaker, the direction (radians in base_link)
# from the shaker to the cup as it pours. 0 = +x, the robot's right, where
# the arm reaches over the shaker most easily. The cup is held and tipped
# along that direction, carried over the shaker at the height it was lifted
# to, and lowered to the pouring point.
FALLBACK_POUR_SIDE = 0.0

# ---------------------------------------------------------------------------
# Mixing, after the last ingredient: stir with the spoon that stands in the
# shaker. Where on the rim the spoon leans is not known, so the open gripper
# is laid level, pointing away from the robot with the camera on top, and
# swept across the top of the shaker from the near side to the far side. The
# fingers pass either side of the spoon's handle, wherever it is. They close
# on it, bring it back to the middle and move it round in circles.
# Set MIX_TURNS to 0 to leave mixing out. Placeholders: try these on the robot!
# ---------------------------------------------------------------------------
MIX_TURNS = 8             # was 4
# of the circle the gripper moves the handle round, in meters. Was 0.02: a
# little wider. The shaker's mouth is 4.25 cm from its middle to its rim
MIX_RADIUS = 0.0235
MIX_POINTS_PER_TURN = 16  # poses per circle that the executor passes through
# The middle of the level gripper is this far above the shaker's top: 1 cm
# below it. Was 0.03, then 0.0: too high to catch the handle well on the
# robot. The fingers sweep across at the rim's height: raise this if they
# catch it
STIR_ABOVE = -0.01
STIR_SHORT = 0.03         # the sweep starts with the fingertips this far short of the rim
# The sweep ends once the fingertips are this far past the rim on the far
# side, and the gripper closes there. A handle the fingers did not pass is
# pushed along by the palm, so keep this under the length of the fingers:
# the palm then stops short of the far rim, with the handle resting on the
# rim at most, and does not push the shaker over.
STIR_PAST = 0.02
# After closing, the handle is taken to be in the fingertips, at the far rim,
# and is pulled back this far to the middle of the shaker
STIR_BACK = SHAKER_DIAMETER / 2.0
# If the tape on the spoon's base was seen (see TAPE_LABEL), the gripper does
# not sweep across the whole mouth: the tape says roughly where the handle
# is, and the gripper goes straight forward to it, pointing out from the
# robot (else turned by SPOON_HEADINGS_DEG). Its middle is then
# this far above the shaker's top; below 0 is under it, as SHAKER_HEIGHT has
# it. Was 0.02, then 0.035: 6 cm too high on the robot, the spoon leans in
# the shaker and its handle ends lower. Then -0.025: 2 cm too low on the
# handle, and -0.005: half a centimeter too high. The shaker is not in
# MoveIt's scene, so nothing stops the fingers meeting the lip: raise this
# if they do
GRAB_ABOVE = -0.01
# It closes once the fingertips are this far past the handle; below 0 they
# stop short of it. Was 0.02 (STIR_PAST), then 0.0: still a centimeter too
# deep on the robot
GRAB_PAST = -0.005
# The handle is taken to cross that height this far out from the shaker's
# middle: it rests on the rim and leans out a little above it
GRAB_HANDLE_RADIUS = SHAKER_DIAMETER / 2.0
# The spoon leans outward in the shaker, about this many degrees from
# upright. The gripper can take its handle from the inside of the shaker
# outward, pointing the way the spoon leans and down from level by this
# much: its axis is then square to the handle. Tried pointing straight along
# the lean and turned by each of GRAB_TILT_HEADINGS_DEG from that. Pointing
# down, the wrist is higher than the fingertips, over the shaker's mouth
GRAB_TILT_DEG = 17.0
GRAB_TILT_HEADINGS_DEG = (0.0, 30.0, -30.0)
# Tape seen closer than this to the shaker's middle does not say which side
# the spoon leans on: the mouth is swept as without it
TAPE_MIN_OFFSET = 0.015
STIR_ENTRY = 0.10         # the gripper is laid level this far above where the sweep starts
STIR_LIFT = 0.10          # and goes straight up this far after letting the spoon go
# Once the fingers have closed on the spoon in the shaker, the gripper goes
# up this far as it brings the handle to the middle, and stirs there: held
# where it was caught, the bowl jammed against the bottom of the shaker.
# Was 0.015: a centimeter more
STIR_RAISE = 0.025
# How hard the stirring goes: the most any joint does, in rad/s and rad/s^2.
# The executor caps them at its joint_speed_limit and joint_accel_limit (2.4
# and 54.0). The small circles are all bends, so the acceleration sets the
# pace: the time goes with 1 over its square root. Were 1.0 and 3.0, then
# 1.3 and 4.0, then 2.4 and 9.0: twice as fast needs four times the
# acceleration. 36 is hard on the arm and the shaker: if the arm stops itself
# (a protective stop) or the shaker is dragged about, lower MIX_ACCEL
MIX_SPEED = 2.4
MIX_ACCEL = 36.0

# ---------------------------------------------------------------------------
# The spoon standing on the table, on its flat disc with the bowl up. If the
# vision node finds it there, it is put in the shaker bowl first, before any
# cup is poured (SpoonDrop): the level gripper, camera on top, closes on the stem low down, lifts
# the spoon high above everything and turns it end over end there (the camera
# swings underneath), carries it over the shaker and lets it drop in. With the
# hand empty the camera is turned back on top, and after the pours the stirring
# above catches the spoon's handle sticking out of the shaker. So the camera is never under
# the gripper near the shaker or the table. With no spoon on the table, the
# spoon is taken to be in the shaker already. MEASURE the spoon.
# ---------------------------------------------------------------------------
SPOON_LABEL = 'spoon'
# from the disc it stands on to the tip of the bowl; spoon_height in the
# vision yaml must match. MEASURE
SPOON_LENGTH = 0.225
# The fingers close on the stem this high above the table. Was 0.08: lower
# than about 15 cm, a shoulder of the arm ran at the table's edge on the
# robot. 0.15 is right on the robot
SPOON_GRIP_HEIGHT = 0.15
# If MoveIt cannot lay the gripper level that low (the wrist meets the table),
# the grip is tried this much higher each time, up to SPOON_GRIP_MAX_HEIGHT:
# keep that under where the bowl starts
SPOON_GRIP_STEP = 0.01
SPOON_GRIP_MAX_HEIGHT = 0.16
# The level gripper comes down in line with the stem with its fingertips this
# far short of it. Was 0.03: moved back 2 cm with SPOON_PAST
SPOON_SHORT = 0.05
# It closes once the fingertips (GRIPPER_LENGTH from the wrist) are this far
# past the stem; below 0 they stop short of it. Was 0.02, then 0.0 and
# -0.02: -0.01 is right on the robot for the spoon standing on the table
# (the real fingers reach further than GRIPPER_LENGTH says)
SPOON_PAST = -0.01
SPOON_ENTRY = 0.10        # it is laid level this far above where it comes in
# How the gripper gets level (for the spoon, on the table or in the shaker):
# in two moves, so the executor never has to plan a path of its own, which
# once swung the arm round behind the robot. First to above the place with
# the tool still pointing down, high enough that the fingertips clear the
# tallest thing on the table by LEVEL_TURN_CLEARANCE. Then, on the spot, the
# tool is tipped up to level through poses this many degrees apart. Was 15:
# near level, with the gripper pointing off to one side of the arm, the wrist
# joints turn several times faster than the tool, and the executor refused
# the move (a joint turning 0.76 rad between two poses, over what was then
# its limit of 0.5, VIA_MAX_STEP). The planner checks the same thing first
LEVEL_TURN_STEP_DEG = 5.0
VIA_MAX_STEP = 1.0  # rad: the executor's (was 0.5), keep the two the same
LEVEL_TURN_CLEARANCE = 0.03
# If the tool has to turn more than this about the vertical to get there, it
# does so in steps of at most this: a direct move may not turn a joint over
# 2 rad (the executor's direct_max_turn)
LEVEL_YAW_STEP_DEG = 90.0
# Turning the held spoon bowl down takes the last joint (wrist_3) half a turn
# further, and it only goes one turn either way (360 degrees). Which of two
# angles a whole turn apart it stands at for the same pose is left over from
# how the arm got there. If it would lay the gripper level with wrist_3
# above this (degrees), the half turn would run it into its limit: the IK
# then jumped to another way of holding the arm, and the move was refused
# (or, before the base was limited, went the long way round). So the tool is
# turned a whole turn the other way on the way to the spoon first. Below
# WRIST_3_MIN_DEG it is turned a whole turn back likewise
WRIST_3_MAX_DEG = 150.0
WRIST_3_MIN_DEG = -340.0
LAST_JOINT = 'wrist_3_joint'
# The level gripper comes at the spoon's stem, and at the shaker to stir,
# pointing straight out from the robot if it can, else turned this many
# degrees from that, tried in this order. The only rule for the level
# gripper is that the camera is on top; pointing out is only the first choice.
SPOON_HEADINGS_DEG = (0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0)
# The gripper takes the spoon's stem level if it can, else tipped this many
# degrees from level, tried in this order at each heading (positive: the
# fingers point down). The stem is held at that angle to the fingers, and the
# gripper is tipped the other way when the spoon goes into the shaker so the
# stem hangs straight down there.
SPOON_PITCHES_DEG = (0.0, 10.0, -10.0, 20.0, -20.0)
# An IK answer with the base further than this (rad) from facing the goal is
# the arm reaching back over its shoulder: the executor refuses those
# (its ik_max_base_off, keep the two the same), so the planner does too
IK_MAX_BASE_OFF = 1.2
# The executor keeps the base joint within PAN_LIMIT_DEG of PAN_FRONT_DEG
# (its pan_limit_deg and pan_front_deg, keep them the same), so the arm
# never swings round to the back: the planner passes over a way whose first
# pose needs the base further round than that. Nor does the shoulder
# (shoulder_lift, -90 upright) lean further back than LIFT_BACK_LIMIT_DEG
# (the executor's lift_back_limit_deg)
PAN_FRONT_DEG = 285.0
PAN_LIMIT_DEG = 50.0
LIFT_BACK_LIMIT_DEG = -75.0
LIFT_JOINT = 'shoulder_lift_joint'
# The turning spoon, and the camera's guard sphere, stay this far above the
# tallest thing on the table
SPOON_CLEARANCE = 0.05
# The bowl's tip is let go this far above the shaker's top; below 0 is inside
# the shaker. Set from the shaker's height and where the spoon is gripped
# only, not the camera's place. Was 0.015 (the cups' POUR_ABOVE): 5 cm too
# high on the robot
SPOON_DROP_GAP = -0.035
# The turn passes through poses this many degrees apart. It is all wrist_3, and
# the executor refuses a move that turns a joint more than 0.5 rad (29 degrees,
# its VIA_MAX_STEP, then; now 1.0) between two poses: keep this well under that. 30 was refused
SPOON_TURN_STEP_DEG = 20.0
# Once the spoon is let go, the empty gripper is turned back with the camera
# on top while it rises: the most any joint does on that move, rad/s and
# rad/s^2. These are the executor's own caps (joint_speed_limit,
# joint_accel_limit); at its usual 1.2 and 3.0 the turn was too slow
SPOON_RETURN_SPEED = 2.4
SPOON_RETURN_ACCEL = 6.0
# The same for the move that turns the held spoon bowl down on the way to
# the shaker. Also the executor's caps; lower them if the spoon slips in the
# fingers or swings on the way
SPOON_FLIP_SPEED = 2.4
SPOON_FLIP_ACCEL = 6.0
SPOON_SETTLE_SEC = 1.0    # wait this long for the dropped spoon to come to rest

# ---------------------------------------------------------------------------
# Safety
# ---------------------------------------------------------------------------
MOVE_TIMEOUT_SEC = 60.0   # give up if the executor has not finished a move by then
TABLE_THICKNESS = 0.05    # of the box put in the MoveIt planning scene for the table

# ---------------------------------------------------------------------------
# Names shared with the other nodes
# ---------------------------------------------------------------------------
# What happens in a run is published on EVENTS_TOPIC for run_logger to keep.
# Latched, so a logger that starts late still gets the first ones.
EVENTS_QOS = QoSProfile(depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)
BASE_FRAME = 'base_link'
WRIST_FRAME = 'wrist_3_link'
PAN_JOINT = 'shoulder_pan_joint'
CAMERA_FRAME = 'camera_color_optical_frame'  # broadcast by bringup.launch.py

CAMERA_IMAGE_TOPIC = '/camera/camera/color/image_raw'   # from the RealSense driver
CAMERA_INFO_TOPIC = '/camera/camera/color/camera_info'  # its intrinsics
SWEEP_IMAGE_TOPIC = '/sweep/image_raw'                  # to the vision node
FIND_CUPS_ACTION = '/find_cups'                         # served by the vision node
REFINE_CUP_ACTION = '/refine_cup'
GOTO_POSE_ACTION = '/bartender/goto_pose'               # served by the execution node
OPEN_GRIPPER_SERVICE = '/bartender/open_gripper'
CLOSE_GRIPPER_SERVICE = '/bartender/close_gripper'

# What the vision node calls the shaker. Any other label is a cup color.
SHAKER_LABEL = 'shaker'
# The blue tape on the base of the spoon, on top once it stands in the
# shaker: asked for from the vision node (RefineCup's `want`) before stirring
TAPE_LABEL = 'tape'
# how the Move that tips the gripper up to level is labeled (see level_approach)
LEVEL_LABEL = 'lay the gripper level'


# ---------------------------------------------------------------------------
# Jobs
# ---------------------------------------------------------------------------
@dataclass
class Move:
    """Put wrist_3_link at (x, y, z) with the tool pointing straight down."""

    x: float
    y: float
    z: float
    label: str
    yaw: float = 0.0        # turn about vertical, the tool still points straight down
    optional: bool = False  # True: if we can't get there, skip it and carry on
    quat: tuple = None      # (x, y, z, w) to use instead of straight down; only for pouring
    # True: one smooth move, a straight line in joint space, instead of a
    # straight line of the wrist. The tool stays pointing down on the way.
    direct: bool = False
    speed: float = 0.0      # top joint speed of a direct move in rad/s, 0 = the executor's own
    accel: float = 0.0      # and its hardest speeding up in rad/s^2, 0 = the executor's own
    # Points a direct move passes through on the way without stopping: each
    # (x, y, z), with the same orientation as the end, or (x, y, z, quat)
    via: tuple = ()
    # Jobs to do instead if this move cannot be done. Only for a move that
    # leaves the arm where it was when it fails, as a direct move with via does.
    fallback: tuple = ()
    group: str = ''  # the pour (or set-down) it belongs to: see Recover


@dataclass
class Look:
    """Hold still for a moment so the vision node gets sharp images from here."""


@dataclass
class Wait:
    """Hold still for a time, e.g. while a tipped cup empties."""

    seconds: float
    label: str
    group: str = ''  # as for Move


@dataclass
class Find:
    """Ask the vision node roughly where everything on the table is."""


@dataclass
class Refine:
    """Tell the vision node the camera is now above (x, y) and get what is there."""

    x: float
    y: float
    label: str = ''  # what the sweep took it for: a bead color or the shaker
    want: str = ''   # TAPE_LABEL: look only for the tape on the spoon in the shaker


@dataclass
class StartRecipe:
    """The looking is over: queue an Ingredient for each color in the recipe."""


@dataclass
class Ingredient:
    """Add one color to the shaker. Turned into the jobs below when its turn comes."""

    color: str
    amount: float  # 0 to 1, from the recipe
    fallback: bool = False  # True: only the fallback pour, from FALLBACK_POUR_SIDE


@dataclass
class Grip:
    """Open or close the gripper."""

    open: bool
    group: str = ''  # the way of a step it belongs to: see Drop


@dataclass
class Pour:
    """Tip the held cup toward the shaker and back. The only job that tilts the tool.

    Expands into tilted Moves and a Wait when its turn comes.
    """

    color: str
    amount: float
    toward: float  # direction from the cup to the shaker, radians in base_link
    wrist: tuple   # (x, y, z) of wrist_3_link when the tipping starts: the cup just lifted
    yaw: float     # tool turn about vertical when the tipping starts
    pivot: tuple   # (x, y, z) of the point of the lip the cup is turned about
    pour_pivot: tuple  # where that point of the lip is carried to for the pouring itself
    bead_height: float = math.nan  # how deep the beads stand in the cup, NaN if not known
    # points the lip passes through between pivot and pour_pivot (the
    # fallback pour goes over the shaker, then down to the pouring point)
    carry_via: tuple = ()
    hang: float = 0.0  # how far the gripped cup hangs off the gripper (grip_hang)
    fallback: bool = False  # this is the fallback pour (see FALLBACK_POUR_SIDE)


@dataclass
class Recover:
    """A move of a pour failed even in steps: undo it and try the fallback pour.

    The rest of that pour is dropped. `back` is every pose the cup reached
    in the pour so far, first to last: the cup is taken back through them to
    upright where it was lifted (once poured, `back` is only the pose it is
    at), and the set-down that follows puts it down.
    Unless `poured` (the beads are out already) or this was the fallback
    pour, the color is then picked up again for the fallback pour.
    """

    pour: Pour
    back: tuple
    poured: bool


@dataclass
class SpoonDrop:
    """Put the spoon standing on the table in the shaker, before the pours.

    Expands into the jobs that do it (plan_spoon_drop). If MoveIt cannot
    solve them the spoon stays on the table and the stirring is left out.
    `skip` is how many ways were tried and refused by the executor.
    """

    skip: int = 0


@dataclass
class Mix:
    """Stir the shaker. Expands into the jobs that catch the spoon in it and stir with it.

    First into a look at the shaker from above for the tape on the spoon's
    base, which says which side the spoon leans on, and a second Mix with
    looked True. `skip` is how many ways of catching the spoon were tried
    and refused by the executor: the next one is planned.
    """

    looked: bool = False
    skip: int = 0


@dataclass
class Drop:
    """Take every queued job of `group` off the queue: what is left of a way that was refused.

    The move that lays the gripper level falls back to this and a new
    SpoonDrop or Mix that skips the ways tried so far.
    """

    group: str


class NoPath(Exception):
    """MoveIt could not solve the moves for a way of holding a cup."""


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def check_recipe(name, recipe):
    """Raise ValueError unless recipe is {color: amount} with every amount 0 to 1."""
    if not isinstance(recipe, dict) or not recipe:
        raise ValueError(f'Recipe {name!r} must be a non-empty {{color: amount}} map')
    for color, amount in recipe.items():
        if isinstance(amount, bool) or not isinstance(amount, (int, float)) \
                or not 0.0 <= amount <= 1.0:
            raise ValueError(f'Recipe {name!r} has {color}: {amount}, amounts must be 0 to 1')
    return {str(color): float(amount) for color, amount in recipe.items()}


def load_recipe(path, name):
    """Return {color: amount} for the recipe called `name` in the YAML file."""
    with open(path, encoding='utf-8') as f:
        recipes = {str(r['name']): r['amount'] for r in yaml.safe_load(f)['recipes']}
    if name not in recipes:
        raise ValueError(f'No recipe named {name!r} in {path}, choices are {sorted(recipes)}')
    return check_recipe(name, recipes[name])


def parse_recipe(text):
    """Return {color: amount} from a string like "{red: 0.5, blue: 0.25}"."""
    try:
        recipe = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ValueError(f'custom_recipe {text!r} is not a {{color: amount}} map: {error}')
    return check_recipe('custom_recipe', recipe)


def beads_in_cup(height):
    """Return the volume of beads standing `height` deep and level in a cup, in m^3."""
    h = min(max(height, 0.0), CUP_INNER_DEPTH)
    bottom = CUP_INNER_BOTTOM / 2.0
    top = bottom + (CUP_INNER_TOP - CUP_INNER_BOTTOM) / 2.0 * h / CUP_INNER_DEPTH
    return math.pi * h * (bottom * bottom + bottom * top + top * top) / 3.0


def repose_for(color):
    """Return the angle of repose in degrees of the beads of `color` (BEAD_REPOSE_DEG)."""
    return BEAD_REPOSE_DEG.get(color, ANGLE_OF_REPOSE_DEG)


def wall_out():
    """Return the cup tilt in radians by which the beads have rolled out along the wall.

    The wall below the pouring lip leans out by atan of the cup's taper; it
    is level at 90 degrees less that, and the beads are out WALL_SLIDE_DEG
    later.
    """
    lean = math.atan((CUP_INNER_TOP - CUP_INNER_BOTTOM) / 2.0 / CUP_INNER_DEPTH)
    return math.pi / 2.0 - lean + math.radians(WALL_SLIDE_DEG)


def beads_left(tilt, slices=200, repose_deg=None):
    """Return the most beads a cup tipped by `tilt` (radians from upright) can hold, in m^3.

    The surface of the beads is a plane through the pouring lip, sloping
    `repose_deg` (ANGLE_OF_REPOSE_DEG if None) down from it into the cup. Seen from the cup, that
    plane is tipped tilt - repose from the plane of the lip. The cup is cut
    into `slices` discs from the floor to the lip: of each, the part behind
    the plane still holds beads. Past wall_out() it holds none.
    """
    if repose_deg is None:
        repose_deg = ANGLE_OF_REPOSE_DEG
    if tilt >= wall_out():
        return 0.0
    slope = tilt - math.radians(repose_deg)
    if slope <= 0.0:
        return beads_in_cup(CUP_INNER_DEPTH)  # the surface is above the lip all round
    if slope >= math.pi / 2.0:
        return 0.0
    lip, volume, dz = CUP_INNER_TOP / 2.0, 0.0, CUP_INNER_DEPTH / slices
    for i in range(slices):
        z = (i + 0.5) * dz
        r = (CUP_INNER_BOTTOM + (CUP_INNER_TOP - CUP_INNER_BOTTOM) * z / CUP_INNER_DEPTH) / 2.0
        # beads are on the lip's side of this line across the disc
        edge = lip - (CUP_INNER_DEPTH - z) / math.tan(slope)
        if edge <= -r:
            volume += math.pi * r * r * dz
        elif edge < r:
            volume += (r * r * math.acos(edge / r) - edge * math.sqrt(r * r - edge * edge)) * dz
    return volume


def tilt_that_leaves(volume, repose_deg=None):
    """Return the tilt in radians at which a cup holds just `volume` (m^3) of beads.

    With the beads' angle of repose `repose_deg` (ANGLE_OF_REPOSE_DEG if None).
    """
    if repose_deg is None:
        repose_deg = ANGLE_OF_REPOSE_DEG
    low, high = math.radians(repose_deg), math.radians(repose_deg) + math.pi / 2
    for _ in range(40):
        middle = (low + high) / 2.0
        if beads_left(middle, repose_deg=repose_deg) > volume:
            low = middle
        else:
            high = middle
    return (low + high) / 2.0


def repose_from_first_out(first_out, bead_height):
    """Return the angle of repose in degrees that makes the first beads come out at `first_out`.

    `first_out` is the tilt in radians from upright at which beads first left
    a cup in which they stood `bead_height` (m) deep and level. It inverts
    the pour model (beads_left), so ANGLE_OF_REPOSE_DEG set to the answer
    makes the planner expect the first beads at that tilt. For a cup full to
    the lip it is the tilt itself. NaN if no angle from 1 to 89 degrees fits.
    """
    there = beads_in_cup(bead_height)
    low, high = 1.0, 89.0
    if first_out >= wall_out() - 1e-6:
        return math.nan  # they rolled out along the wall: says nothing of the heap
    if not (tilt_that_leaves(there, low) <= first_out <= tilt_that_leaves(there, high)):
        return math.nan
    for _ in range(30):  # a steeper heap holds the beads in longer
        middle = (low + high) / 2.0
        if tilt_that_leaves(there, middle) < first_out:
            low = middle
        else:
            high = middle
    return (low + high) / 2.0


def pour_tilt(bead_height, amount, repose_deg=None):
    """Return (tilt, first) in radians to pour `amount` (0 to 1) of the beads in a cup.

    `bead_height` is how deep the beads stand in it, in meters, `repose_deg`
    their angle of repose (ANGLE_OF_REPOSE_DEG if None). `tilt` leaves
    1 - amount of them in the cup. `first` is the tilt at which the first
    beads come out: short of it, nothing is spilt.
    """
    there = beads_in_cup(bead_height)
    amount = min(max(amount, 0.0), 1.0)
    return (tilt_that_leaves(there * (1.0 - amount), repose_deg),
            tilt_that_leaves(there, repose_deg))


def pour_settings(amount, bead_height=math.nan, repose_deg=None):
    """Return (tilt in radians, hold in seconds, first) for a recipe amount.

    From the bead height if there is one (see pour_tilt; `repose_deg` is the
    beads' angle of repose), and from POUR_TABLE if it is NaN. `first` is the
    tilt at which the first beads come out. With DUMP_WHOLE_CUP the tilt and
    hold are DUMP_TILT_DEG and DUMP_HOLD_SEC, whatever the amount.
    """
    if DUMP_WHOLE_CUP:
        if math.isnan(bead_height):
            first = math.radians(POUR_TABLE[0][1])
        else:
            first = tilt_that_leaves(beads_in_cup(bead_height), repose_deg)
        return math.radians(DUMP_TILT_DEG), DUMP_HOLD_SEC, first
    if not math.isnan(bead_height):
        tilt, first = pour_tilt(bead_height, amount, repose_deg)
        return tilt, POUR_HOLD_SEC, first
    tilt, hold = table_settings(amount)
    return tilt, hold, math.radians(POUR_TABLE[0][1])


def table_settings(amount):
    """Return (tilt in radians, hold in seconds) for a recipe amount, from POUR_TABLE."""
    amount = min(max(amount, POUR_TABLE[0][0]), POUR_TABLE[-1][0])
    for (a0, t0, h0), (a1, t1, h1) in zip(POUR_TABLE, POUR_TABLE[1:]):
        if amount <= a1:
            f = 0.0 if a1 == a0 else (amount - a0) / (a1 - a0)
            return math.radians(t0 + f * (t1 - t0)), h0 + f * (h1 - h0)
    return math.radians(POUR_TABLE[-1][1]), POUR_TABLE[-1][2]


def pre_tilt(tilt, first):
    """Return how far the cup is tipped for the carry to the shaker, in radians.

    CARRY_TILT_DEG, but no more than the whole tilt of the pour, and
    SPILL_MARGIN_DEG short of `first`, the tilt at which beads come out.
    """
    return max(0.0, min(math.radians(CARRY_TILT_DEG), tilt,
                        first - math.radians(SPILL_MARGIN_DEG)))


def grip_hang(across):
    """Return how far a gripped cup hangs tipped toward its pouring lip, in radians.

    `across` is True if it is held by the lip across from the pouring lip,
    False if by the pouring lip itself (see CUP_GRIP_TILT_DEG).
    """
    return math.radians(CUP_GRIP_TILT_DEG) * (1.0 if across else -1.0)


def tool_tilt(cup_tilt, hang):
    """Return how far to tip the gripper for the cup to be tipped `cup_tilt` (radians).

    Upright (0) is the gripper straight, as the cup was lifted, whichever
    way the cup hangs.
    """
    return 0.0 if cup_tilt <= 0.0 else max(0.0, cup_tilt - hang)


def hanging_lip(lip, toward, hang, across):
    """Return where the pouring lip is when the gripped cup hangs `hang` off the gripper.

    `lip` is where it would be with the cup hanging straight, `toward` the
    direction it pours toward (radians in base_link). Held across from it,
    it turns `hang` about the gripped lip: CUP_LIP_DIAMETER sin(hang) lower,
    and a little back. Held by it, it stays put.
    """
    if not across:
        return lip
    back = CUP_LIP_DIAMETER * (1.0 - math.cos(hang))
    return (lip[0] - back * math.cos(toward), lip[1] - back * math.sin(toward),
            lip[2] - CUP_LIP_DIAMETER * math.sin(hang))


def tilt_steps(start, end, apart):
    """Return the tilts from start to end, `apart` degrees apart, without start itself."""
    count = max(1, math.ceil(math.degrees(abs(end - start)) / apart - 1e-9))
    return [start + (end - start) * i / count for i in range(1, count + 1)]


def path_points(points, step):
    """Return points along the polyline through `points`, at most `step` apart, not the first."""
    out = []
    for a, b in zip(points, points[1:]):
        count = max(1, math.ceil(math.dist(a, b) / step))
        out += [tuple(p + (q - p) * i / count for p, q in zip(a, b)) for i in range(1, count + 1)]
    return out


def pour_group(color):
    """Return the group name of the moves and waits of one color's pour."""
    return f'pour {color}'


def cup_order(places, shaker):
    """Return the colors of {color: (x, y)} in the order to pour them.

    The cup furthest from the shaker, at (x, y) `shaker`, first, and so on
    down to the nearest.
    """
    return sorted(places, key=lambda color: -math.dist(places[color], shaker))


def wall_drop(tilt):
    """Return how far below the pouring lip the cup's wall is, POUR_INSIDE from it.

    The cup is tipped `tilt` radians about that lip toward the shaker. The
    wall on the lip's side runs from the lip (CUP_LIP_DIAMETER across) to the
    edge of the floor (about CUP_INNER_BOTTOM across), CUP_HEIGHT lower.
    Tipped under 90 degrees it runs down and away from the lip, so at the
    rim, POUR_INSIDE out from the lip, it is this much lower. 0 if it rises.
    """
    taper = (CUP_LIP_DIAMETER - CUP_INNER_BOTTOM) / 2.0
    out = taper * math.cos(tilt) + CUP_HEIGHT * math.sin(tilt)  # away from the lip
    down = CUP_HEIGHT * math.cos(tilt) - taper * math.sin(tilt)
    if out <= 0.0 or down <= 0.0:
        return 0.0
    return down / out * POUR_INSIDE


def shifted(point, start, end):
    """Return `point` moved by the same amount that takes `start` to `end`."""
    return tuple(p + e - s for p, s, e in zip(point, start, end))


def tool_down_quat(yaw=0.0):
    """Return (x, y, z, w) for the tool pointing straight down, turned by yaw about vertical.

    With yaw = 0 this is (0, 1, 0, 0), the default from lab 5.
    """
    return (-math.sin(yaw / 2.0), math.cos(yaw / 2.0), 0.0, 0.0)


def heading(point, name):
    """Return the unit (x, y) from the robot base out to `point`, which has .x and .y.

    Raises NoPath if `point` (the `name` thing) is at the base itself.
    """
    reach = math.hypot(point.x, point.y)
    if reach == 0.0:
        raise NoPath(f'The {name} is at the robot base')
    return point.x / reach, point.y / reach


def level_quat(toward, camera_y=1.0):
    """Return (x, y, z, w) for the tool lying level, pointing along `toward`, camera on top.

    `toward` is an angle in base_link. The fingers close sideways, as they do
    along base_link x with the tool straight down and not turned. The camera
    sits off to the tool's y side: `camera_y` is where, in the wrist_3_link
    frame, and only its sign matters. That side of the tool is turned up.
    """
    point = (math.cos(toward), math.sin(toward), 0.0)   # the tool's z axis
    up = (0.0, 0.0, 1.0 if camera_y >= 0.0 else -1.0)   # the tool's y axis
    side = (up[1] * point[2] - up[2] * point[1],        # x = y cross z
            up[2] * point[0] - up[0] * point[2],
            up[0] * point[1] - up[1] * point[0])
    matrix = [[side[i], up[i], point[i]] for i in range(3)]
    return tuple(float(v) for v in Rotation.from_matrix(matrix).as_quat())


def pitched_quat(quat, angle):
    """Return `quat` tipped by `angle` about the tool's x axis: positive points the tool down.

    For a level tool from level_quat, whose y axis is up.
    """
    turned = Rotation.from_quat(quat) * Rotation.from_rotvec((angle, 0.0, 0.0))
    return tuple(float(v) for v in turned.as_quat())


def rolled_quat(quat, angle):
    """Return `quat` turned by `angle` about the tool's own pointing axis (its z)."""
    turned = Rotation.from_quat(quat) * Rotation.from_rotvec((0.0, 0.0, angle))
    return tuple(float(v) for v in turned.as_quat())


def finger_yaw(angle):
    """Return the tool turn that has the fingers close along `angle` (radians in base_link).

    The two fingers are interchangeable, so of the two turns that work this
    is the smaller, -90 to 90 degrees.
    """
    return (angle - FINGER_ANGLE_AT_ZERO_YAW + math.pi / 2.0) % math.pi - math.pi / 2.0


def tilted_pose(wrist, yaw, pivot, toward, angle):
    """Return ((x, y, z), quat) of wrist_3_link with the held cup tipped by `angle`.

    The tool starts pointing straight down, turned by `yaw`, with wrist_3_link
    at `wrist`. The whole tool and cup turn rigidly about the horizontal line
    through `pivot` that is square to the direction `toward` (radians in
    base_link), so the top of the cup tips toward that direction.
    """
    toward_vec = (math.cos(toward), math.sin(toward), 0.0)
    # z cross toward: turning about it by a small angle moves straight up toward `toward`
    axis = (-toward_vec[1], toward_vec[0], 0.0)
    turn = Rotation.from_rotvec([a * angle for a in axis])
    offset = [w - p for w, p in zip(wrist, pivot)]
    position = tuple(p + o for p, o in zip(pivot, turn.apply(offset)))
    quat = tuple(float(v) for v in (turn * Rotation.from_quat(tool_down_quat(yaw))).as_quat())
    return position, quat


def line_points(start, end):
    """Return points from start to end, at most LINE_STEP apart, without start itself."""
    count = max(1, math.ceil(math.dist(start, end) / LINE_STEP))
    return [tuple(a + (b - a) * i / count for a, b in zip(start, end))
            for i in range(1, count + 1)]


def line_moves(start, end, label, **pose):
    """Return the Moves along the straight line from start to end, at most LINE_STEP apart.

    `pose` is passed to each Move: yaw=... for the tool pointing down, or quat=...
    """
    return [Move(*point, label, **pose) for point in line_points(start, end)]


class Planner(Node):
    def __init__(self):
        super().__init__('planner')

        self.declare_parameter('recipe', 'A')
        self.declare_parameter('recipes_file', '')
        # e.g. "{red: 0.5, blue: 0.25}". If set, used instead of `recipe`.
        self.declare_parameter('custom_recipe', '')
        custom = self.get_parameter('custom_recipe').value
        if custom:
            recipe_name = 'custom'
            self.recipe = parse_recipe(custom)
        else:
            recipe_name = self.get_parameter('recipe').value
            self.recipe = load_recipe(self.get_parameter('recipes_file').value, recipe_name)
        self.get_logger().info(f'Making recipe {recipe_name}: {self.recipe}')
        self.recipe_name = recipe_name
        # For testing the looking without picking anything up: 'sweep' stops
        # once the vision node has said roughly where everything is, 'refine'
        # once every closer look is done. '' runs the whole thing.
        self.declare_parameter('stop_after', '')
        self.stop_after = self.get_parameter('stop_after').value
        if self.stop_after not in ('', 'sweep', 'refine'):
            raise ValueError(f"stop_after must be '', 'sweep' or 'refine', not {self.stop_after}")
        if self.stop_after:
            step = 'sweep' if self.stop_after == 'sweep' else 'closer looks'
            self.get_logger().info(f'Stopping after the {step}: nothing gets picked up')

        self.joint_state = None
        self.camera_info = None
        self.cups = {}      # color -> Point, as the vision node refined them
        self.bead_heights = {}  # color -> how deep the beads stand in that cup, m, if known
        self.shaker = None  # Point
        self.spoon = None   # Point: the top of the spoon standing on the table, if it is there
        self.spoon_on_table = False  # True once putting it in the shaker could not be planned
        # Which side of the shaker the spoon in it leans on, from the tape on
        # its base: radians in base_link from the shaker's middle. None if not seen
        self.spoon_side = None
        self.at = None  # the last Move that was done: where the arm is now
        self.backups = {}   # label -> [(x, y)]: other places the sweep took for it, best first

        # Worked out from the camera's intrinsics and its mount, once both are known
        # Tool turn that lays the image's long side along y, which is the way
        # out from the base when the camera is on the y axis
        self.sweep_yaw = 0.0
        self.camera_mount = None   # (x, y, z) of the lens in the wrist_3_link frame
        self.tan_across = None     # tan of half the field of view out from the base
        self.tan_along = None      # and round the base, the way the sweep goes

        self.job_queue = []
        self.started = False
        self.current = None     # the job we are in the middle of, if it needs remembering
        self.look_until = None  # when the current Look or Wait is over
        self.move_deadline = None  # when the current Move has taken too long
        self.goal_handle = None    # of the last action goal sent, to cancel a stuck move
        self.done = False          # set once we shut down, so late callbacks do nothing
        self.gave_up = False       # set if the run ended early: main then exits with 1
        self.stopping = False      # set when a stuck move is being cancelled
        self.streaming = False  # True while camera images are passed on to the vision node

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 1)
        self.create_subscription(
            CameraInfo, CAMERA_INFO_TOPIC, self.camera_info_callback, qos_profile_sensor_data)
        self.create_subscription(
            Image, CAMERA_IMAGE_TOPIC, self.image_callback, qos_profile_sensor_data)
        self.sweep_image_pub = self.create_publisher(Image, SWEEP_IMAGE_TOPIC, 10)
        self.events_pub = self.create_publisher(String, EVENTS_TOPIC, EVENTS_QOS)

        self.goto_cli = ActionClient(self, GoToPose, GOTO_POSE_ACTION)
        self.find_cli = ActionClient(self, FindCups, FIND_CUPS_ACTION)
        self.refine_cli = ActionClient(self, RefineCup, REFINE_CUP_ACTION)
        self.open_cli = self.create_client(Trigger, OPEN_GRIPPER_SERVICE)
        self.close_cli = self.create_client(Trigger, CLOSE_GRIPPER_SERVICE)

        self.moveit = MoveItCheck()  # waits here until MoveIt is up

        # Height of the table top: TABLE_Z until the vision node has measured it
        self.table_z = TABLE_Z
        self._add_table()

        # starts us off, then ends each Look when its time is up
        self.create_timer(0.1, self._tick)

    def _add_table(self):
        """Put the table in MoveIt's planning scene so no plan goes through it.

        The box covers the search area and its margin; its top is self.table_z.
        Adding it again moves it.
        """
        if not self.moveit.add_box(
                'table',
                (TABLE_CENTER[0], TABLE_CENTER[1], self.table_z - TABLE_THICKNESS / 2.0),
                (TABLE_SIZE[0] + 2.0 * SWEEP_MARGIN, TABLE_SIZE[1] + 2.0 * SWEEP_MARGIN,
                 TABLE_THICKNESS)):
            self.get_logger().warn('Could not add the table to the MoveIt planning scene, '
                                   'plans may go through it')

    # -----------------------------------------------------------------------
    # Callbacks
    # -----------------------------------------------------------------------
    def joint_state_callback(self, msg):
        self.joint_state = msg

    def camera_info_callback(self, msg):
        self.camera_info = msg

    def image_callback(self, msg):
        # The header is left alone, so the vision node can still look up where
        # the camera was when this image was taken.
        if self.streaming:
            self.sweep_image_pub.publish(msg)

    def _tick(self):
        if self.done:
            return
        if not self.started:
            if self._ready():
                self.started = True
                self._event('start', recipe_name=self.recipe_name, recipe=self.recipe,
                            stop_after=self.stop_after, table_center=TABLE_CENTER,
                            table_size=TABLE_SIZE, sweep_margin=SWEEP_MARGIN,
                            table_z=self.table_z, camera_mount=self.camera_mount,
                            sizes={'cup_lip_diameter': CUP_LIP_DIAMETER,
                                   'cup_height': CUP_HEIGHT,
                                   'shaker_diameter': SHAKER_DIAMETER,
                                   'shaker_height': SHAKER_HEIGHT,
                                   'gripper_length': GRIPPER_LENGTH,
                                   'camera_guard_radius': CAMERA_GUARD_RADIUS})
                self.queue_sweep()
                self.execute_jobs()
        elif isinstance(self.current, (Look, Wait)):
            if self.get_clock().now() > self.look_until:
                self._finish_current()
        elif isinstance(self.current, Move) and self.move_deadline is not None:
            if self.get_clock().now() > self.move_deadline:
                self.move_deadline = None
                reason = f'Moving to {self.current.label} took over {MOVE_TIMEOUT_SEC:.0f} s'
                if self.goal_handle is None:
                    self._give_up(reason)
                    return
                # stop the arm first, then shut down once the executor has answered
                self.stopping = True
                self.get_logger().error(f'{reason}, asking the execution node to stop')
                self.goal_handle.cancel_goal_async().add_done_callback(
                    lambda _: self._give_up(reason))

    def _event(self, kind, **fields):
        """Publish one event for run_logger (see run_events.py)."""
        self.events_pub.publish(String(data=encode('planner', kind, **fields)))

    # -----------------------------------------------------------------------
    # Starting up
    # -----------------------------------------------------------------------
    def _ready(self):
        if self.joint_state is None:
            waiting_for = '/joint_states'
        elif not self.goto_cli.server_is_ready():
            waiting_for = 'the execution node'
        elif self.camera_info is None:
            waiting_for = CAMERA_INFO_TOPIC
        elif not self._read_camera():
            waiting_for = f'the {WRIST_FRAME} -> {CAMERA_FRAME} transform'
        else:
            return True
        self.get_logger().info(f'Waiting for {waiting_for}...', throttle_duration_sec=2.0)
        return False

    def _read_camera(self):
        """Work out how the camera sees the table. False if its mount is not in TF yet."""
        try:
            tf = self.tf_buffer.lookup_transform(WRIST_FRAME, CAMERA_FRAME, Time())
        except TransformException:
            return False
        t, q = tf.transform.translation, tf.transform.rotation

        # Half the field of view each way, as a tangent, from the intrinsics
        # matrix K. The image center (cx, cy) is rarely dead center, so take
        # the narrower half: what we plan for is then seen on both sides.
        info = self.camera_info
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        tan_x = min(cx, info.width - cx) / fx
        tan_y = min(cy, info.height - cy) / fy

        # Does the image's x axis run along x when the tool is not turned? On the
        # y axis, x is the way the sweep goes and y the way out from the base.
        wrist_to_camera = Rotation.from_quat([q.x, q.y, q.z, q.w])
        image_x = (Rotation.from_quat(tool_down_quat()) * wrist_to_camera).apply([1.0, 0.0, 0.0])
        image_x_along_sweep = abs(image_x[0]) >= abs(image_x[1])

        # The wider side of the image should point out from the base, across
        # the sweep: the camera can then be lower and still take in the table.
        # Turn the tool a quarter turn if it does not already.
        wider_is_x = tan_x >= tan_y
        self.sweep_yaw = math.pi / 2.0 if wider_is_x == image_x_along_sweep else 0.0
        self.tan_across, self.tan_along = max(tan_x, tan_y), min(tan_x, tan_y)
        self.camera_mount = (t.x, t.y, t.z)
        # From here on no IK, plan or direct move may bring the arm or the
        # table within CAMERA_GUARD_RADIUS of the lens
        if self.moveit.attach_sphere('camera_guard', WRIST_FRAME, self.camera_mount,
                                     CAMERA_GUARD_RADIUS):
            self.get_logger().info(
                f'Guarding the camera: a sphere of {CAMERA_GUARD_RADIUS * 200:.0f} cm across '
                'round it is checked for collisions')
        else:
            self.get_logger().warn('Could not add the sphere round the camera to the MoveIt '
                                   'planning scene: the arm may fold onto the camera')
        return True

    # -----------------------------------------------------------------------
    # Filling the job queue
    # -----------------------------------------------------------------------
    def queue_sweep(self):
        """Queue one straight pass of the camera along the table that takes all of it in.

        The camera looks straight down and moves along x over the middle of
        the table, the long side of the image across the table, in one move
        without stopping.
        """
        # How far the lens has to be from the tops of the tallest things for
        # one image to span the table from front to back. Measured at the
        # tops, not at the table: they are closer to the camera, so less of
        # them fits in an image.
        distance = (TABLE_SIZE[1] + 2.0 * SWEEP_MARGIN) / (2.0 * self.tan_across)
        # the spoon may stand on the table, the tallest thing there
        lowest_z = self.table_z + max(CUP_HEIGHT, SHAKER_HEIGHT, SPOON_LENGTH) + distance
        y = TABLE_CENTER[1]
        half = TABLE_SIZE[0] / 2.0 + SWEEP_MARGIN

        def ends(extra):
            # The camera need not go all the way to the ends of the table: an
            # image reaches this far along the line to either side of its
            # middle, and a thing that far along is still whole in it.
            reach = (distance + extra) * self.tan_along \
                - max(CUP_LIP_DIAMETER, SHAKER_DIAMETER) / 2.0 - SWEEP_MARGIN
            run = max(0.0, half - max(0.0, reach))  # 0: one image takes in the whole table
            return TABLE_CENTER[0] - run, TABLE_CENTER[0] + run

        def camera_at(x, label, **kwargs):
            return self._camera_move(x, y, camera_z, self.sweep_yaw, label, **kwargs)

        # Go SWEEP_EXTRA_HEIGHT higher than that, to see past the edges of
        # the table, or as much higher as the arm can reach
        extra = SWEEP_EXTRA_HEIGHT
        while True:
            camera_z = lowest_z + extra
            x_start, x_end = ends(extra)
            if extra <= 0.0 or all(
                    self.moveit.compute_ik(self.joint_state, move.x, move.y, move.z,
                                           tool_down_quat(move.yaw)) is not None
                    for move in [camera_at(x, '') for x in (x_start, TABLE_CENTER[0], x_end)]):
                break
            extra = max(0.0, extra - 0.02)
        if extra < SWEEP_EXTRA_HEIGHT:
            self.get_logger().warn(
                f'The arm cannot reach {SWEEP_EXTRA_HEIGHT:.2f} m above the lowest sweep, '
                f'sweeping {extra:.2f} m above it instead')
        self.get_logger().info(
            f'Sweeping {x_end - x_start:.2f} m along the table in one move with the camera '
            f'{camera_z - self.table_z:.2f} m up')

        # One direct move through points close together on the line, so the
        # camera stays on it and level, and does not stop. If the executor
        # cannot do that, the same line in stops.
        last = camera_at(x_end, 'the end of the sweep', direct=True, speed=SWEEP_JOINT_SPEED,
                         accel=SWEEP_JOINT_ACCEL)
        count = max(1, math.ceil((x_end - x_start) / SWEEP_VIA_STEP))
        on_the_way = [camera_at(x_start + (x_end - x_start) * i / count, '')
                      for i in range(1, count)]
        last.via = tuple((m.x, m.y, m.z) for m in on_the_way)
        first = camera_at(x_start, 'the start of the sweep')
        last.fallback = tuple(
            self._camera_move(*point, self.sweep_yaw, 'along the sweep')
            for point in line_points((x_start, y, camera_z), (x_end, y, camera_z)))

        self.streaming = True
        self.job_queue += [first, Look(), last, Look(), Find()]

    def queue_refine(self, places):
        """Queue a closer look at each rough (x, y, label), from left to right.

        Left and right as the robot sees the table, the way the sweep runs:
        the base only ever turns one way from one place to the next.
        """
        middle = math.atan2(TABLE_CENTER[1], TABLE_CENTER[0])

        def to_the_left(place):
            # measured from the middle of the table, so it does not wrap at +-180 degrees
            angle = math.atan2(place[1], place[0]) - middle
            return (angle + math.pi) % (2.0 * math.pi) - math.pi

        for place in sorted(places, key=to_the_left, reverse=True):
            self.job_queue += self._closer_look(*place)
        self.job_queue.append(StartRecipe())

    def _closer_look(self, x, y, label):
        """Return the jobs that put the camera above (x, y) and ask what is there."""
        # Where the camera sits from the wrist, seen from above, tool not turned
        mount_x, mount_y, _ = self.camera_offset(tool_down_quat())
        # Turn the tool so the camera is on the far side of the wrist from the
        # robot. The arm then reaches less far to look at something than it
        # will to pick it up.
        yaw = math.atan2(y, x) - math.atan2(mount_y, mount_x)
        yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
        # A place out of reach is skipped, the rest still get their look. The
        # tool points down at both ends, so go in one direct move: the camera
        # then stays level on the way and the arm does not wander.
        # high enough for the camera's guard sphere to clear a standing spoon
        height = max(REFINE_HEIGHT, SPOON_LENGTH + CAMERA_GUARD_RADIUS + SPOON_CLEARANCE)
        name = f'above the {label or "thing"} at ({x:.2f}, {y:.2f})'
        look = self._camera_move(x, y, self.table_z + height, yaw, name, direct=True,
                                 speed=REFINE_SPEED, accel=REFINE_ACCEL)
        # For a thing close to the robot that puts the wrist nearly over the
        # base, where the shoulder has to lean back further than the executor
        # lets it (lift_back_limit_deg): a red cup 42 cm out was never looked
        # at. If the move is refused, look from the other side: the tool
        # turned half a turn, the wrist further out than the thing. The
        # vision node does not mind which way up the image is
        look.fallback = (self._camera_move(
            x, y, self.table_z + height, (yaw + 2.0 * math.pi) % (2.0 * math.pi) - math.pi,
            f'{name}, from its far side', optional=True, direct=True, speed=REFINE_SPEED,
            accel=REFINE_ACCEL),)
        return [look, Refine(x, y, label)]

    def _try_backup(self, label):
        """Queue a closer look at the next place the sweep took for `label`, if we lack it."""
        have = (self.shaker is not None if label == SHAKER_LABEL
                else self.spoon is not None if label == SPOON_LABEL else label in self.cups)
        if have or not self.backups.get(label):
            return
        x, y = self.backups[label].pop(0)
        self.get_logger().info(
            f'Still no {label}: looking at the next best place for it, ({x:.3f}, {y:.3f})')
        self.job_queue = self._closer_look(x, y, label) + self.job_queue

    def _camera_move(self, x, y, z, yaw, label, optional=False, **kwargs):
        """Return the Move that puts the camera lens at (x, y, z), looking straight down."""
        dx, dy, dz = self.camera_offset(tool_down_quat(yaw))
        return Move(x - dx, y - dy, z - dz, label, yaw=yaw, optional=optional, **kwargs)

    def queue_recipe(self):
        if self.shaker is None:
            self.get_logger().error('The shaker was not found, nowhere to pour')
            return
        wanted = []
        for color, amount in self.recipe.items():
            if amount <= 0.0:
                continue
            if color not in self.cups:
                self.get_logger().warn(f'Recipe wants {color} but that cup was not found')
                continue
            wanted.append(color)
        # Not in the order of the recipe: the cup furthest from the shaker
        # first, down to the nearest
        if wanted:
            wanted = cup_order({c: (self.cups[c].x, self.cups[c].y) for c in wanted},
                               (self.shaker.x, self.shaker.y))
            self.get_logger().info(f'Pouring in this order: {", ".join(wanted)}')
        # The spoon goes in the shaker first, while the gripper is empty and
        # the table round the shaker clear. Not seen on the table: it is taken
        # to be in the shaker already
        if MIX_TURNS > 0 and self.spoon is not None:
            self.job_queue.append(SpoonDrop())
        for color in wanted:
            self.job_queue.append(Ingredient(color, self.recipe[color]))
        if MIX_TURNS > 0:
            self.job_queue.append(Mix())

    def plan_ingredient(self, color, amount, far, fallback=False):
        """Return the jobs that add one color, holding the cup by its far or near lip.

        Picture a ray on the table from the shaker through the middle of the
        cup. It crosses the lip on the side facing the shaker (the near lip)
        and on the side facing away (the far lip). The gripper holds the cup
        at one of those two points, one finger inside and one outside.

        With `fallback`, the ray is not from the shaker to the cup but
        FALLBACK_POUR_SIDE: the cup is held and tipped along it, and poured
        from that side of the shaker (see FALLBACK_POUR_SIDE).
        Raises NoPath if MoveIt cannot solve the moves. Nothing moves in here.
        """
        cup, shaker = self.cups[color], self.shaker
        side = 'far' if far else 'near'
        name = f'the {color} cup'
        set_down = f'set down {color}'  # Recover puts the fallback pour after these

        # the ray from the shaker to the cup
        dx, dy = cup.x - shaker.x, cup.y - shaker.y
        distance = math.hypot(dx, dy)
        if distance == 0.0:
            raise NoPath(f'The {color} cup is in the same place as the shaker')
        dx, dy = dx / distance, dy / distance
        if fallback:
            dx, dy = math.cos(FALLBACK_POUR_SIDE), math.sin(FALLBACK_POUR_SIDE)
            side = f'{side} (fallback)'
        ray_angle = math.atan2(dy, dx)

        # where the gripper is, along the ray from the middle of the cup
        along = CUP_LIP_DIAMETER / 2.0 if far else -CUP_LIP_DIAMETER / 2.0
        pick_x, pick_y = cup.x + along * dx, cup.y + along * dy

        # Turn the tool so the fingers close along the ray
        yaw = finger_yaw(ray_angle)
        quat = tool_down_quat(yaw)

        # heights of wrist_3_link
        grasp_z = self.table_z + CUP_HEIGHT - GRASP_DEPTH + GRIPPER_LENGTH
        hover_z = self.table_z + CUP_HEIGHT + HOVER_CLEARANCE + GRIPPER_LENGTH
        carry_z = grasp_z + CARRY_LIFT

        above = (pick_x, pick_y, hover_z)      # over the lip, about to come down
        hold = (pick_x, pick_y, grasp_z)       # fingers around the lip
        lifted = (pick_x, pick_y, carry_z)     # cup off the table

        # The cup is tipped about the point of its lip nearest the shaker,
        # right where it was lifted: its lip is CARRY_LIFT above where it stood,
        # or lower as the lifted cup hangs off the gripper (CUP_GRIP_TILT_DEG)
        toward = ray_angle + math.pi  # from the cup to the shaker
        hang = grip_hang(far)
        pivot = hanging_lip((cup.x - CUP_LIP_DIAMETER / 2.0 * dx,
                             cup.y - CUP_LIP_DIAMETER / 2.0 * dy,
                             self.table_z + CUP_HEIGHT + CARRY_LIFT), toward, hang, far)
        # Tipped, it is carried until that point of the lip is here, just
        # inside the shaker's rim and just above its top
        bead_height = self.bead_heights.get(color, math.nan)
        tilt, _, first = pour_settings(amount, bead_height, repose_for(color))
        # high enough that the cup's wall, carried in at the carry tilt, clears the rim
        lip_above = max(POUR_ABOVE, wall_drop(pre_tilt(tilt, first)) + POUR_WALL_CLEARANCE)
        if lip_above > POUR_ABOVE + 0.001:
            self.get_logger().info(
                f'Pouring {name} with its lip {lip_above * 100:.1f} cm over the shaker, not '
                f'{POUR_ABOVE * 100:.1f}: carried in more upright, its wall would hit the rim')
        lip_in = SHAKER_DIAMETER / 2.0 - POUR_INSIDE
        pour_pivot = (shaker.x + lip_in * dx, shaker.y + lip_in * dy,
                      self.table_z + SHAKER_HEIGHT + lip_above)
        # The fallback pour may come from the far side of the shaker: over it
        # at the lifted height, then straight down to the pouring point
        carry_via = ()
        if fallback:
            carry_via = ((pour_pivot[0], pour_pivot[1], max(pivot[2], pour_pivot[2])),)

        # Can MoveIt get above the lip, and from there follow straight lines
        # down and up with the tool vertical all the way?
        self._check_path(above, [hold, lifted], quat,
                         f'Cannot reach above the {side} lip of {name}',
                         f'the straight-line lift of {name} by its {side} lip')

        # Can the arm tip the cup where it was lifted, hold it like that over
        # the shaker, and tip it there as far as this amount needs?
        over_shaker = shifted(lifted, pivot, pour_pivot)
        checks = [(lifted, pivot, pre_tilt(tilt, first)),
                  (over_shaker, pour_pivot, pre_tilt(tilt, first)),
                  (over_shaker, pour_pivot, tilt)]
        checks += [(shifted(lifted, pivot, via), via, pre_tilt(tilt, first)) for via in carry_via]
        for wrist, about, angle in checks:
            tipped, tipped_quat = tilted_pose(wrist, yaw, about, toward,
                                              tool_tilt(angle, hang))
            if self.moveit.compute_ik(self.joint_state, *tipped, tipped_quat) is None:
                raise NoPath(f'Cannot tip {name} {math.degrees(angle):.0f} degrees '
                             f'when holding it by its {side} lip')

        return [
            # pick it up
            Grip(open=True),
            Move(*above, f'above the {side} lip of {name}', yaw=yaw, direct=True,
                 speed=CUP_TO_CUP_SPEED, accel=CUP_TO_CUP_ACCEL),
            *line_moves(above, hold, f'the {side} lip of {name}', yaw=yaw),
            Grip(open=False),
            *line_moves(hold, lifted, f'lift {name}', yaw=yaw, **CUP_CARRY),
            # tip it, carry it to the shaker, pour, and bring it back upright
            Pour(color, amount, toward=toward, wrist=lifted, yaw=yaw, pivot=pivot,
                 pour_pivot=pour_pivot, bead_height=bead_height, carry_via=carry_via,
                 fallback=fallback, hang=hang),
            # put it back where it was
            *line_moves(lifted, hold, f'set {name} down', yaw=yaw, group=set_down),
            Grip(open=True),
            *line_moves(hold, above, f'let go of {name}', yaw=yaw, group=set_down, **FAST),
        ]

    def plan_mix(self, skip=0):
        """Return (number, jobs): the jobs that catch the spoon in the shaker and stir with it.

        The ways, in order: if the tape said which side the spoon leans on
        (spoon_side), from the inside of the shaker outward, the way the
        spoon leans and turned by each of GRAB_TILT_HEADINGS_DEG, pointing
        GRAB_TILT_DEG down; then level, straight forward to the handle,
        pointing out from the robot and turned by each of SPOON_HEADINGS_DEG
        (see grab_at); then sweeping across the mouth, pointing straight out
        from the robot and turned by each of SPOON_HEADINGS_DEG (see
        stir_at). The
        first `skip` are left out (the executor refused them), and the first
        of the rest that MoveIt can solve is returned with its number.
        Raises NoPath if none can be. Nothing moves in here.
        """
        forward = 'going forward to the spoon\'s handle where the tape put it, the gripper level'
        outward = (f'taking the spoon\'s handle from the inside of the shaker outward, the '
                   f'gripper pointing {GRAB_TILT_DEG:.0f} degrees down')
        ways = []
        if self.spoon_side is not None:
            # first the way that lines the gripper up with the leaning handle
            ways += [(self.grab_at, turn, True, outward) for turn in GRAB_TILT_HEADINGS_DEG]
            ways += [(self.grab_at, turn, False, forward) for turn in SPOON_HEADINGS_DEG]
        ways += [(self.stir_at, turn, False, 'sweeping across the mouth of the shaker, the '
                  'gripper level') for turn in SPOON_HEADINGS_DEG]
        first = None
        for number, (plan, turn, lean, what) in enumerate(ways):
            if number < skip:
                continue
            where = (f'turned {turn:+.0f} degrees from '
                     + ('the way the spoon leans' if lean else 'pointing straight out from '
                        'the robot'))
            try:
                jobs = plan(math.radians(turn), True) if lean else plan(math.radians(turn))
            except NoPath as error:
                first = first or error
                self._event('no_path', what=f'{what}, {where}', why=str(error))
                continue
            self.get_logger().info(f'Stirring by {what}, {where}')
            return number, jobs
        raise NoPath(f'{first or "The executor refused every way of catching the spoon"}, '
                     'and no other way of catching the spoon can be solved')

    def level_approach(self, point, quat, where, unwind=False):
        """Return (top, jobs): the jobs that lay the gripper level as `quat`, above `point`.

        In two moves (see LEVEL_TURN_STEP_DEG). The tool goes, pointing
        straight down, to `top`: straight above `point`, at least as high,
        and high enough for the fingertips to clear the tallest thing on the
        table. It gets there turned about the vertical so that tipping it up
        about the fingers' closing axis alone lays it as `quat`, in steps of
        LEVEL_YAW_STEP_DEG if that is a big turn from how it is now. Then it
        is tipped up on the spot, in one move through poses on the way that
        the executor either does or refuses without moving.

        If the tool is pointing down now (the arm has just had a closer
        look), all of that is one move instead: the wrist goes straight to
        `top` while the tool turns about the vertical and tips up, each in
        step with the way gone, and the two moves above are what is done if
        the executor refuses it. With `unwind`, the tool is turned a whole
        turn more about the vertical on the way if wrist_3 would otherwise
        be left too near its limit to turn a spoon over (WRIST_3_MAX_DEG).

        Raises NoPath if MoveIt has no answer for the tool-down pose.
        """
        clear = (self.table_z + max(CUP_HEIGHT, SHAKER_HEIGHT) + LEVEL_TURN_CLEARANCE
                 + GRIPPER_LENGTH)
        top = (point[0], point[1], max(point[2], clear))
        # how far the tool points from straight down, and the pose with that undone
        axis = Rotation.from_quat(quat).apply((0.0, 0.0, 1.0))
        angle = math.acos(max(-1.0, min(1.0, -float(axis[2]))))
        down = pitched_quat(quat, angle)
        state = self._facing_ik(top, down)
        if state is None:
            raise NoPath(f'Cannot get above the place beside {where} with the tool pointing down')
        steps = max(2, math.ceil(math.degrees(angle) / LEVEL_TURN_STEP_DEG))
        tipping = tuple((*top, pitched_quat(quat, angle * (1.0 - i / steps)))
                        for i in range(1, steps))
        # As the executor will: each pose solved from the one before, and no
        # joint may turn more than VIA_MAX_STEP between two of them
        for pose in (*tipping, (*top, quat)):
            after = self.moveit.compute_ik(state, *pose[:3], pose[3])
            if after is None:
                raise NoPath(f'Cannot tip the gripper up to level beside {where}')
            before, state = state, after
            if not (hasattr(before, 'position') and hasattr(after, 'position')):
                continue
            was = dict(zip(before.name, before.position))
            turn = max((abs(angle_now - was[name])
                        for name, angle_now in zip(after.name, after.position) if name in was),
                       default=0.0)
            if turn > VIA_MAX_STEP:
                raise NoPath(f'Tipping the gripper up to level beside {where} would turn a '
                             f'joint {turn:.2f} rad between two poses')

        tip_level = Move(*top, f'{LEVEL_LABEL} beside {where}', quat=quat, direct=True,
                         via=tipping, **FAST)
        at_top = Move(*top, f'above the place beside {where}, tool down', quat=down,
                      direct=True, **FAST)
        if not (isinstance(self.at, Move) and self.at.quat is None):
            return top, [at_top, tip_level]

        # How far the tool has to turn about the vertical from how it is now.
        # tool_down_quat(yaw) turns the tool by -yaw about its own axis
        yaw_now = self.at.yaw
        yaw_then = -float((Rotation.from_quat(tool_down_quat(0.0)).inv()
                           * Rotation.from_quat(down)).as_rotvec()[2])
        turn = (yaw_then - yaw_now + math.pi) % (2.0 * math.pi) - math.pi
        last = dict(zip(getattr(self.joint_state, 'name', ()),
                        getattr(self.joint_state, 'position', ()))).get(LAST_JOINT)
        if unwind and last is not None:
            # with the tool down, wrist_3 goes down as the tool's yaw goes up
            after = math.degrees(last - turn)
            whole = 2.0 * math.pi if after > WRIST_3_MAX_DEG else \
                -2.0 * math.pi if after < WRIST_3_MIN_DEG else 0.0
            if whole:
                self.get_logger().info(
                    f'wrist_3 would be at {after:.0f} degrees beside {where}, too near its '
                    'limit to turn the spoon over from: turning the tool a whole turn the '
                    'other way on the way there')
                turn += whole

        # the two moves, for when the one move is refused
        count = max(1, math.ceil(math.degrees(abs(turn)) / LEVEL_YAW_STEP_DEG))
        in_steps = [Move(*top, f'above the place beside {where}, turning the tool',
                         quat=tool_down_quat(yaw_now + turn * i / count), direct=True, **FAST)
                    for i in range(1, count)] + [at_top, tip_level]

        # the one move: there, turning and tipping up in step with the way gone
        here = (self.at.x, self.at.y, self.at.z)
        count = max(2, steps, math.ceil(math.dist(here, top) / CARRY_VIA_STEP),
                    math.ceil(math.degrees(abs(turn)) / SPOON_TURN_STEP_DEG))
        on_the_way = tuple(
            (*(a + (b - a) * i / count for a, b in zip(here, top)),
             pitched_quat(tool_down_quat(yaw_now + turn * i / count), -angle * i / count))
            for i in range(1, count))
        there = Move(*top, f'to beside {where}, laying the gripper level on the way',
                     quat=quat, direct=True, via=on_the_way, **FAST)
        there.fallback = tuple(in_steps)
        return top, [there]

    def grab_at(self, turn=0.0, lean=False):
        """Return the jobs that take the spoon's handle where it leans on the rim, and stir.

        For when the tape on the spoon's base said which side of the shaker
        it leans on (spoon_side). The handle is taken to be
        GRAB_HANDLE_RADIUS out from the shaker's middle on that side: the
        tape only says roughly where. The gripper lies level, camera on top,
        its middle GRAB_ABOVE over the shaker's top, and goes forward along
        its own axis to the handle, pointing away from the robot along the
        line from its base to the handle, turned by `turn` (rad,
        counterclockwise seen from above) about the handle. With `lean` it
        comes from the inside of the shaker outward instead: pointing the
        way the spoon leans (from the shaker's middle to the handle), turned
        by `turn`, and down from level by GRAB_TILT_DEG, square to the
        leaning handle, the wrist over the shaker's mouth. Open, it stops
        with the fingertips GRAB_PAST past the handle, closes, carries the
        handle to the middle of the shaker and stirs as stir_at does.

        Raises NoPath if MoveIt cannot solve the moves. Nothing moves in here.
        """
        shaker = self.shaker
        side = self.spoon_side
        handle = (shaker.x + GRAB_HANDLE_RADIUS * math.cos(side),
                  shaker.y + GRAB_HANDLE_RADIUS * math.sin(side))
        # the way the gripper points: out from the robot toward the handle, or
        # the way the spoon leans, and then down as far as it leans
        out = (side if lean else math.atan2(handle[1], handle[0])) + turn
        pitch = math.radians(GRAB_TILT_DEG) if lean else 0.0
        dx, dy = math.cos(out), math.sin(out)
        quat = pitched_quat(level_quat(out, self.camera_mount[1]), pitch)
        # the tool's axis, from wrist_3_link out through the fingers
        axis = (math.cos(pitch) * dx, math.cos(pitch) * dy, -math.sin(pitch))
        shaker_top = self.table_z + SHAKER_HEIGHT
        # as in stir_at: the camera's guard sphere must clear the shaker's top
        z = max(shaker_top + GRAB_ABOVE,
                shaker_top + CAMERA_GUARD_RADIUS - self.camera_offset(quat)[2])
        if z > self.table_z + SPOON_LENGTH - STIR_PAST:
            raise NoPath(f'The spoon ({SPOON_LENGTH:.2f} m, SPOON_LENGTH) does not stand high '
                         'enough out of the shaker to be caught with the camera clear of it')

        def wrist(tips):
            """wrist_3_link with the fingertips `tips` past the handle, along the tool's axis."""
            along = tips - GRIPPER_LENGTH
            return (handle[0] + along * axis[0], handle[1] + along * axis[1],
                    z + along * axis[2])

        near = wrist(-STIR_SHORT)  # fingertips just short of the handle
        hold = wrist(GRAB_PAST)    # the handle between the fingers
        # the handle carried from the rim to the middle of the shaker
        middle = (hold[0] + shaker.x - handle[0], hold[1] + shaker.y - handle[1],
                  hold[2] + STIR_RAISE)
        entry = (near[0], near[1], near[2] + STIR_ENTRY)
        done = (middle[0], middle[1], middle[2] + STIR_LIFT)

        circle = []
        for i in range(MIX_TURNS * MIX_POINTS_PER_TURN + 1):
            angle = out + 2.0 * math.pi * i / MIX_POINTS_PER_TURN
            circle.append((middle[0] + MIX_RADIUS * math.cos(angle),
                           middle[1] + MIX_RADIUS * math.sin(angle), middle[2]))

        top, approach = self.level_approach(entry, quat, 'the spoon\'s handle')
        self._check_path(top, [near, hold, middle, *circle, middle, done], quat,
                         'Cannot lay the gripper level beside the spoon\'s handle',
                         'the path to the handle and round', facing=True)

        return [
            Grip(open=True),
            *approach,
            *line_moves(top, near, 'level with the spoon\'s handle', quat=quat),
            Move(*hold, 'forward to the spoon\'s handle', quat=quat),
            Grip(open=False),
            Move(*middle, 'lift the spoon a little and bring it to the middle of the shaker',
                 quat=quat),
            # as in stir_at: one move round the circles; if it cannot be done, let go
            Move(*middle, 'stir with the spoon', quat=quat, optional=True, direct=True,
                 speed=MIX_SPEED, accel=MIX_ACCEL, via=tuple(circle)),
            Grip(open=True),
            Move(*done, 'let go of the spoon', quat=quat, **FAST),
        ]

    def stir_at(self, turn=0.0, pitch=0.0):
        """Return the jobs that catch the spoon in the shaker and stir, the gripper turned `turn`.

        The gripper lies level, pointing away from the robot turned by `turn`
        (rad, counterclockwise seen from above), its fingertips
        STIR_ABOVE over the shaker's top and the camera on top. With `pitch`
        (rad) it points down from level by that much: the fingertips go
        where they did, the wrist is higher and further back. Open, it
        sweeps across the top from the near side to the far side, closes on
        the spoon's handle, pulls it back to the middle and moves it round
        MIX_TURNS circles of MIX_RADIUS in one move. Then it lets go and
        goes straight up.

        Raises NoPath if MoveIt cannot solve the moves. Nothing moves in here.
        """
        shaker = self.shaker
        reach = math.hypot(shaker.x, shaker.y)
        out = math.atan2(*reversed(heading(shaker, 'shaker'))) + turn
        dx, dy = math.cos(out), math.sin(out)  # the way the gripper points
        quat = pitched_quat(level_quat(out, self.camera_mount[1]), pitch)
        z = self.table_z + SHAKER_HEIGHT + STIR_ABOVE
        # The camera, on top of the level gripper, passes over the shaker: its
        # guard sphere must clear the shaker's top, so the gripper goes higher
        # if it has to and catches the handle further up
        shaker_top = self.table_z + SHAKER_HEIGHT
        clear_z = shaker_top + CAMERA_GUARD_RADIUS - self.camera_offset(quat)[2]
        if clear_z > z:
            self.get_logger().info(
                f'Catching the spoon {(clear_z - shaker_top) * 100:.0f} cm above the shaker, '
                f'not {STIR_ABOVE * 100:.0f} cm, so the camera clears it')
            z = clear_z
        if z > self.table_z + SPOON_LENGTH - STIR_PAST:
            raise NoPath(f'The spoon ({SPOON_LENGTH:.2f} m, SPOON_LENGTH) does not stand high '
                         'enough out of the shaker to be caught with the camera clear of it')
        radius = SHAKER_DIAMETER / 2.0

        def wrist(tips):
            """wrist_3_link with the fingertips at height z, `tips` out from the middle."""
            back = GRIPPER_LENGTH * math.cos(pitch)  # from the fingertips, seen from above
            return (shaker.x + (tips - back) * dx, shaker.y + (tips - back) * dy,
                    z + GRIPPER_LENGTH * math.sin(pitch))

        near = wrist(-radius - STIR_SHORT)   # fingertips just short of the shaker
        far = wrist(radius + STIR_PAST)      # swept across, the handle between the fingers
        middle = wrist(radius + STIR_PAST - STIR_BACK)
        middle = (middle[0], middle[1], middle[2] + STIR_RAISE)
        entry = (near[0], near[1], near[2] + STIR_ENTRY)
        done = (middle[0], middle[1], middle[2] + STIR_LIFT)

        circle = []
        for i in range(MIX_TURNS * MIX_POINTS_PER_TURN + 1):
            angle = out + 2.0 * math.pi * i / MIX_POINTS_PER_TURN
            circle.append((middle[0] + MIX_RADIUS * math.cos(angle),
                           middle[1] + MIX_RADIUS * math.sin(angle), middle[2]))

        # The wrist and forearm come in low between the robot and the shaker
        for color, cup in self.cups.items() if not pitch else ():
            along = cup.x * dx + cup.y * dy
            across = abs(cup.x * dy - cup.y * dx)
            if 0.0 < along < reach and across < 0.15:
                self.get_logger().warn(
                    f'The {color} cup stands between the robot and the shaker: the arm may '
                    'knock it over when it reaches for the spoon')

        top, approach = self.level_approach(entry, quat, 'the shaker')
        self._check_path(top, [near, far, middle, *circle, middle, done], quat,
                         'Cannot lay the gripper level beside the shaker', 'the stirring path',
                         facing=True)

        return [
            Grip(open=True),
            *approach,
            *line_moves(top, near, 'level with the top of the shaker', quat=quat),
            Move(*far, 'sweep across the top of the shaker', quat=quat),
            Grip(open=False),
            Move(*middle, 'lift the spoon a little and bring it to the middle of the shaker',
                 quat=quat),
            # One move out to the circle, round it every time and back to the
            # middle, without stopping. If the executor cannot do it, let go.
            Move(*middle, 'stir with the spoon', quat=quat, optional=True, direct=True,
                 speed=MIX_SPEED, accel=MIX_ACCEL, via=tuple(circle)),
            Grip(open=True),
            Move(*done, 'let go of the spoon', quat=quat, **FAST),
        ]

    def camera_offset(self, quat):
        """Return (x, y, z) of the camera lens from wrist_3_link, in base_link, for a tool turn."""
        return tuple(float(v) for v in Rotation.from_quat(quat).apply(self.camera_mount))

    def plan_spoon_drop(self, skip=0):
        """Return (number, jobs): the jobs that take the spoon off the table into the shaker.

        The ways, in order: gripping the stem SPOON_GRIP_HEIGHT above the
        table, then SPOON_GRIP_STEP higher each time up to
        SPOON_GRIP_MAX_HEIGHT; at each height every heading of
        SPOON_HEADINGS_DEG, and at each heading every tilt of
        SPOON_PITCHES_DEG (see spoon_drop_at). The first `skip` are left out
        (the executor refused them), and the first of the rest that MoveIt
        can solve is returned with its number. Raises NoPath if none can be.
        Nothing moves in here.
        """
        heights, height = [], SPOON_GRIP_HEIGHT
        while height <= SPOON_GRIP_MAX_HEIGHT + 1e-9:
            heights.append(height)
            height += SPOON_GRIP_STEP
        ways = [(h, t, p) for h in heights for t in SPOON_HEADINGS_DEG
                for p in SPOON_PITCHES_DEG]
        first = None
        for number, (height, turn, pitch) in enumerate(ways):
            if number < skip:
                continue
            what = (f'the spoon gripped {height * 100:.0f} cm up, turned {turn:+.0f} degrees, '
                    f'tipped {pitch:+.0f}')
            try:
                jobs = self.spoon_drop_at(height, math.radians(turn), math.radians(pitch))
            except NoPath as error:
                first = first or error
                self._event('no_path', what=what, why=str(error))
                continue
            if number:
                self.get_logger().warn(
                    f'Taking {what} (degrees from pointing straight out from the robot, and '
                    'from level, fingers down): the ways before it cannot be done')
            return number, jobs
        raise NoPath(f'{first or "The executor refused every way of gripping the spoon"}, and '
                     'no other way of gripping the spoon can be solved')

    def spoon_drop_at(self, grip_height, turn=0.0, pitch=0.0):
        """Return the jobs that drop the spoon in the shaker, gripping it `grip_height` up.

        The gripper lies level, camera on top, pointing away from the robot
        turned by `turn` (rad, counterclockwise seen from above) and tipped
        `pitch` (rad, positive points the fingers down), and comes along its
        own axis in to the stem `grip_height` above the table, as the
        stirring does to the handle. Holding it, it goes straight up until the
        spoon, turned end over end about the fingers, and the camera's guard
        sphere, turned with it, clear the tallest thing on the table by
        SPOON_CLEARANCE. At that height it goes over the shaker, and on the
        way turns the tool half a turn about its own axis: the bowl is then
        down and the camera under the gripper, the tool tipped `pitch` the
        other way so the stem hangs straight down. It comes down until the bowl's tip is
        SPOON_DROP_GAP above the shaker's top and lets go. With the hand
        empty it goes straight up until the fingers are clear of the spoon's
        top, then on up while the gripper is levelled and the camera turned
        back on top, at SPOON_RETURN_SPEED.

        Raises NoPath if MoveIt cannot solve the moves. Nothing moves in here.
        """
        spoon, shaker = self.spoon, self.shaker
        camera_y = self.camera_mount[1]
        held = GRIPPER_LENGTH - SPOON_PAST  # from wrist_3_link out to the stem in the fingers

        out = math.atan2(*reversed(heading(spoon, 'spoon'))) + turn
        dx, dy = math.cos(out), math.sin(out)  # the way the gripper points
        up = pitched_quat(level_quat(out, camera_y), pitch)
        down = rolled_quat(up, math.pi)
        sx, sy = heading(shaker, 'shaker')
        up_at_shaker = level_quat(math.atan2(sy, sx), camera_y)
        down_at_shaker = rolled_quat(up_at_shaker, math.pi)
        # Rolled half a turn, the tool's tip is the other way: tipped by the
        # same angle in the tool's own frame, the stem hangs straight down
        drop_quat = pitched_quat(down_at_shaker, pitch)
        # the tool's axis, from wrist_3_link out through the fingers
        axis = (math.cos(pitch) * dx, math.cos(pitch) * dy, -math.sin(pitch))

        grip_z = self.table_z + grip_height

        def wrist(tips):
            """wrist_3_link with the fingertips `tips` past the stem, along the tool's axis."""
            along = tips - GRIPPER_LENGTH
            return (spoon.x + along * axis[0], spoon.y + along * axis[1],
                    grip_z + along * axis[2])

        start = wrist(-SPOON_SHORT)
        entry = (start[0], start[1], start[2] + SPOON_ENTRY)
        hold = wrist(SPOON_PAST)

        # Turning about the fingers, the spoon reaches this far from them
        # either way, and the camera's sphere this far from the tool's axis
        below = SPOON_LENGTH - grip_height  # the bowl, once it is down
        camera_reach = math.hypot(*self.camera_mount[:2]) + CAMERA_GUARD_RADIUS
        tallest = self.table_z + max(CUP_HEIGHT, SHAKER_HEIGHT)
        shaker_top = self.table_z + SHAKER_HEIGHT
        # where the stem is held, over the middle of the shaker; the tool,
        # tipped up by `pitch` there, reaches it from the wrist
        grip_at_drop = shaker_top + SPOON_DROP_GAP + below
        flat = held * math.cos(pitch)
        drop_z = grip_at_drop - held * math.sin(pitch)
        turn_z = max(tallest + SPOON_CLEARANCE + max(below, grip_height, camera_reach),
                     drop_z)
        lifted = (hold[0], hold[1], turn_z)
        drop = (shaker.x - flat * sx, shaker.y - flat * sy, drop_z)
        over = (drop[0], drop[1], turn_z)

        steps = max(2, math.ceil(180.0 / SPOON_TURN_STEP_DEG))
        turning = tuple((*lifted, rolled_quat(up, math.pi * i / steps)) for i in range(1, steps))
        back = tuple((*over, rolled_quat(down_at_shaker, -math.pi * i / steps))
                     for i in range(1, steps))

        top, approach = self.level_approach(entry, up, 'the spoon', unwind=True)
        self._check_path(top, [start, hold, lifted], up,
                         'Cannot lay the gripper level beside the spoon',
                         'the way in to the spoon and up', facing=True)
        checks = [(lifted, down, 'turn the spoon over'),
                  (over, up_at_shaker, 'turn the camera back on top')]
        if pitch:
            checks.append((over, down_at_shaker, 'level the empty gripper over the shaker'))
        for point, quat, what in checks:
            if self.moveit.compute_ik(self.joint_state, *point, quat) is None:
                raise NoPath(f'Cannot {what}')
        self._check_path(over, [drop, over], drop_quat, 'Cannot hold it over the shaker',
                         'the way down to the shaker')
        level_again = [Move(*over, 'level the empty gripper', quat=down_at_shaker,
                            direct=True, **FAST)] if pitch else []
        # The spoon is turned bowl down on the way to the shaker, in one
        # move: from `lifted` to `over`, both at the height where the turning
        # spoon and the camera clear everything, the tool swings round to
        # face the shaker, rolls the half turn about its own axis and tips
        # from `pitch` one way to `pitch` the other, each in step with the
        # way gone. Every joint then turns steadily: a straight line in joint
        # space, with no corner to slow it. If the executor cannot do that:
        # the half turn where the spoon was lifted, then the carry
        swing = (math.atan2(sy, sx) - out + math.pi) % (2.0 * math.pi) - math.pi
        flipping = tuple(
            (*(a + (b - a) * i / steps for a, b in zip(lifted, over)),
             rolled_quat(pitched_quat(level_quat(out + swing * i / steps, camera_y),
                                      pitch * (1.0 - 2.0 * i / steps)), math.pi * i / steps))
            for i in range(1, steps))
        flip = Move(*over, 'turn the spoon bowl down on the way over the shaker',
                    quat=drop_quat, direct=True, via=flipping,
                    speed=SPOON_FLIP_SPEED, accel=SPOON_FLIP_ACCEL)
        flip.fallback = (
            Move(*lifted, 'turn the spoon bowl down', quat=down, direct=True, via=turning,
                 speed=SPOON_FLIP_SPEED, accel=SPOON_FLIP_ACCEL),
            Move(*over, 'carry the spoon over the shaker', quat=drop_quat, direct=True, **FAST),
        )
        # Away from the shaker in two moves. First straight up, the open
        # fingers still either side of the stem, until they are
        # SPOON_CLEARANCE above the spoon's top. Then on up while the tool is
        # levelled and turned back, so the camera is on top again when it
        # gets to `over`: every joint turns steadily all the way, which is a
        # straight line in joint space and so runs at full speed. (As one
        # move the corner between the two slowed all of it: the executor
        # slows a whole move to the pace of its sharpest bend.) If the
        # executor cannot do the second: up, level, and turn back there
        free_z = min(turn_z, max(drop_z, self.table_z + SPOON_LENGTH + SPOON_CLEARANCE))
        free = (drop[0], drop[1], free_z)
        clear = [Move(*free, 'up clear of the spoon', quat=drop_quat, direct=True,
                      speed=SPOON_RETURN_SPEED, accel=SPOON_RETURN_ACCEL)] \
            if free_z > drop_z + 1e-6 else []
        leaving = tuple(
            (drop[0], drop[1], free_z + (turn_z - free_z) * i / steps, pitched_quat(
                rolled_quat(down_at_shaker, -math.pi * i / steps), pitch * (1.0 - i / steps)))
            for i in range(1, steps))
        away = Move(*over, 'up from the shaker, turning the camera back on top',
                    quat=up_at_shaker, direct=True, via=leaving,
                    speed=SPOON_RETURN_SPEED, accel=SPOON_RETURN_ACCEL)
        away.fallback = (
            *line_moves(free, over, 'up from the shaker', quat=drop_quat, **FAST),
            *level_again,
            Move(*over, 'turn the camera back on top', quat=up_at_shaker, direct=True,
                 via=back, speed=SPOON_RETURN_SPEED, accel=SPOON_RETURN_ACCEL),
        )

        return [
            Grip(open=True),
            *approach,
            *line_moves(top, start, 'in line with the spoon\'s stem'
                        + (f', tipped {math.degrees(pitch):+.0f} degrees' if pitch else ''),
                        quat=up),
            Move(*hold, 'fingers round the spoon\'s stem', quat=up),
            Grip(open=False),
            *line_moves(hold, lifted, 'lift the spoon', quat=up, **FAST),
            flip,
            *line_moves(over, drop, 'lower the spoon to the shaker', quat=drop_quat),
            Grip(open=True),
            *clear,
            away,
            Wait(SPOON_SETTLE_SEC, 'let the spoon settle in the shaker'),
        ]

    def _check_path(self, start, points, quat, cannot_reach, path, facing=False):
        """Raise NoPath unless MoveIt can reach `start` and go in straight lines through `points`.

        The tool keeps the orientation `quat` all the way. `cannot_reach` is
        the NoPath message if `start` has no IK solution; `path` names the
        lines in the message if only part of them can be solved. With
        `facing`, `start` is solved as the executor solves a move's goal (see
        _facing_ik), and an answer it would refuse is no answer.
        """
        if facing:
            state = self._facing_ik(start, quat)
        else:
            state = self.moveit.compute_ik(self.joint_state, *start, quat)
        if state is None:
            raise NoPath(cannot_reach)
        solved = self.moveit.straight_line_fraction(state, points, quat)
        if solved < 0.999:
            raise NoPath(f'Only {solved:.0%} of {path} can be solved')

    def _facing_ik(self, point, quat):
        """Return the IK answer at `point` with the base facing it, or None.

        As the executor does: the IK starts from the current joints with the
        base turned so the wrist points at `point`, and an answer with the
        base more than IK_MAX_BASE_OFF from that is the arm reaching back
        over its shoulder, which the executor would refuse to go to. Without
        the wrist's place in TF the answer is taken as it is.
        """
        seed = self.joint_state
        names = list(getattr(seed, 'name', []))
        try:
            tf = self.tf_buffer.lookup_transform(BASE_FRAME, WRIST_FRAME, Time())
        except TransformException:
            tf = None
        if tf is None or PAN_JOINT not in names:
            return self.moveit.compute_ik(seed, *point, quat)
        wrist = tf.transform.translation
        if math.hypot(wrist.x, wrist.y) < 0.05 or math.hypot(*point[:2]) < 0.05:
            return self.moveit.compute_ik(seed, *point, quat)
        turn = math.atan2(point[1], point[0]) - math.atan2(wrist.y, wrist.x)
        turn = (turn + math.pi) % (2.0 * math.pi) - math.pi
        pan = names.index(PAN_JOINT)
        turned = JointState()
        turned.header = seed.header
        turned.name = names
        turned.position = [p + turn if i == pan else p for i, p in enumerate(seed.position)]
        answer = self.moveit.compute_ik(turned, *point, quat)
        if answer is None or PAN_JOINT not in list(answer.name):
            return answer
        answer_pan = answer.position[list(answer.name).index(PAN_JOINT)]
        from_front = abs((answer_pan - math.radians(PAN_FRONT_DEG) + math.pi)
                         % (2.0 * math.pi) - math.pi)
        if PAN_LIMIT_DEG > 0.0 and from_front > math.radians(PAN_LIMIT_DEG):
            return None
        lift = dict(zip(answer.name, answer.position)).get(LIFT_JOINT)
        if LIFT_BACK_LIMIT_DEG < 0.0 and lift is not None \
                and lift > math.radians(LIFT_BACK_LIMIT_DEG):
            return None
        off = abs(answer_pan - turned.position[pan])
        return answer if off <= IK_MAX_BASE_OFF else None

    # -----------------------------------------------------------------------
    # Working through the job queue
    # -----------------------------------------------------------------------
    def execute_jobs(self):
        if self.done:
            return
        if not self.job_queue:
            self._event('done')
            self.get_logger().info('No jobs left, shutting down.')
            self.done = True
            rclpy.try_shutdown()
            return

        job = self.job_queue.pop(0)
        self._event('job', job=type(job).__name__, left=len(self.job_queue), **job_fields(job))
        if isinstance(job, Move):
            self._move(job)
        elif isinstance(job, Look):
            self._look(job)
        elif isinstance(job, Find):
            self._find()
        elif isinstance(job, Refine):
            self._refine(job)
        elif isinstance(job, StartRecipe):
            self._start_recipe()
        elif isinstance(job, Ingredient):
            self._start_ingredient(job)
        elif isinstance(job, Grip):
            self._grip(job)
        elif isinstance(job, Pour):
            self._pour(job)
        elif isinstance(job, Recover):
            self._recover(job)
        elif isinstance(job, Wait):
            self._wait(job)
        elif isinstance(job, SpoonDrop):
            self._spoon_drop(job)
        elif isinstance(job, Drop):
            self.job_queue = [j for j in self.job_queue if getattr(j, 'group', '') != job.group]
            self.execute_jobs()
        elif isinstance(job, Mix):
            self._mix(job)
        else:
            self._give_up(f'Do not know how to do {job}')

    def _finish_current(self):
        self.current = None
        self.move_deadline = None
        self.execute_jobs()

    def _give_up(self, reason):
        if self.done:
            return
        self.done = True
        self.gave_up = True
        self._event('gave_up', reason=reason)
        self.get_logger().error(f'{reason}, giving up')
        rclpy.try_shutdown()

    def _send_goal(self, client, name, goal, on_done, on_refused):
        """Send an action goal. Calls on_done(result) at the end, or on_refused()."""
        if not client.wait_for_server(timeout_sec=5.0):
            self._give_up(f'{name} is not available')
            return

        def finished(result_future):
            if self.done or self.stopping:
                return
            response = result_future.result()
            if response is None:
                self._give_up(f'{name} sent back no result')
                return
            on_done(response.result)

        def accepted(future):
            if self.done:
                return
            goal_handle = future.result()
            if goal_handle is None or not goal_handle.accepted:
                on_refused()
                return
            self.goal_handle = goal_handle
            goal_handle.get_result_async().add_done_callback(finished)

        client.send_goal_async(goal).add_done_callback(accepted)

    # ---- Move --------------------------------------------------------------
    def _move(self, job):
        self.get_logger().info(f'Moving to {job.label}')

        goal = GoToPose.Goal()
        goal.pose.header.frame_id = BASE_FRAME
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.direct = job.direct
        goal.max_joint_speed = float(job.speed)
        goal.max_joint_accel = float(job.accel)
        position = goal.pose.pose.position
        position.x, position.y, position.z = float(job.x), float(job.y), float(job.z)
        quat = goal.pose.pose.orientation
        quat.x, quat.y, quat.z, quat.w = job.quat if job.quat else tool_down_quat(job.yaw)
        for x, y, z, *own in job.via:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
            orientation = pose.orientation
            orientation.x, orientation.y, orientation.z, orientation.w = (
                own[0] if own else (quat.x, quat.y, quat.z, quat.w))
            goal.via.append(pose)

        self.current = job
        self.move_deadline = self.get_clock().now() + Duration(seconds=MOVE_TIMEOUT_SEC)
        self._send_goal(
            self.goto_cli, GOTO_POSE_ACTION, goal, self._on_moved,
            lambda: self._move_failed('the execution node turned the goal down'))

    def _on_moved(self, result):
        # the execution node only reports success once the wrist is within 1 cm
        if result.success:
            self._event('moved', label=self.current.label)
            self.at = self.current
            self._finish_current()
        else:
            self._move_failed(result.message)

    def _move_failed(self, why):
        job = self.current
        self._event('move_failed', label=job.label, why=why,
                    then='fallback' if job.fallback else 'skip' if job.optional else 'give up')
        if job.fallback:
            if isinstance(job.fallback[0], Drop):
                self.get_logger().warn(
                    f'Could not {job.label} ({why}): the arm has not moved, trying the next way')
            elif isinstance(job.fallback[0], Recover):
                self.get_logger().warn(f'Could not reach {job.label} ({why})')
            elif getattr(job.fallback[0], 'label', '').endswith('from its far side'):
                self.get_logger().warn(
                    f'Could not get {job.label} ({why}): looking from its far side instead')
            else:
                self.get_logger().warn(
                    f'Could not reach {job.label} in one move ({why}), going in steps')
            self.job_queue = list(job.fallback) + self.job_queue
            self._finish_current()
            return
        if not job.optional:
            self._give_up(f'Could not reach {job.label} ({why})')
            return
        self.get_logger().warn(f'Could not reach {job.label} ({why}), skipping it')
        # the Look or Refine that follows only makes sense from there
        if self.job_queue and isinstance(self.job_queue[0], (Look, Refine)):
            skipped = self.job_queue.pop(0)
            if isinstance(skipped, Refine):
                self._try_backup(skipped.label)
        self._finish_current()

    # ---- Look --------------------------------------------------------------
    def _look(self, job):
        self.current = job
        self.look_until = self.get_clock().now() + Duration(seconds=LOOK_SEC)
        # _tick moves on once look_until has passed

    # ---- Find --------------------------------------------------------------
    def _find(self):
        self._send_goal(
            self.find_cli, FIND_CUPS_ACTION, FindCups.Goal(), self._on_found,
            lambda: self._give_up('The vision node turned down the find request'))

    def _on_found(self, result):
        self._event('found', table_measured=result.table_measured, table_z=result.table_z,
                    places=[(p.x, p.y) for p in result.positions], labels=list(result.labels))
        # The vision node measures the table height from the depth images of
        # the sweep. Every height from here on is worked out from it.
        if not result.table_measured:
            self.get_logger().warn(
                f'The vision node did not measure the table height, using TABLE_Z = {TABLE_Z:.3f}')
        elif abs(result.table_z - TABLE_Z) > TABLE_Z_TRUST:
            self.get_logger().warn(
                f'The vision node puts the table top at z = {result.table_z:.3f}, over '
                f'{TABLE_Z_TRUST:.2f} m from TABLE_Z = {TABLE_Z:.3f}. Not believing it')
        else:
            self.table_z = result.table_z
            self.get_logger().info(
                f'Table top measured at z = {self.table_z:.3f} (TABLE_Z was {TABLE_Z:.3f})')
            self._add_table()

        # the vision node may pick up things beside the table, which are not ours
        x_reach = TABLE_SIZE[0] / 2.0 + SWEEP_MARGIN
        y_reach = TABLE_SIZE[1] / 2.0 + SWEEP_MARGIN
        # They come best seen first. There is one cup of each color and one
        # shaker, so the first place with a label gets the closer look, and
        # the next few with that label are kept in case it is not there.
        first, self.backups = [], {}
        labels = list(result.labels) + [''] * (len(result.positions) - len(result.labels))
        for p, label in zip(result.positions, labels):
            if abs(p.x - TABLE_CENTER[0]) > x_reach or abs(p.y - TABLE_CENTER[1]) > y_reach:
                self.get_logger().warn(f'Ignoring ({p.x:.2f}, {p.y:.2f}), it is off the table')
            elif not label or label not in self.backups:
                first.append((p.x, p.y, label))
                self.backups.setdefault(label, [])
            elif len(self.backups[label]) < REFINE_BACKUPS:
                self.backups[label].append((p.x, p.y))
        self.get_logger().info(f'{len(first)} things on the table to look at more closely')
        for x, y, label in first:
            others = len(self.backups.get(label, []))
            self.get_logger().info(
                f'  {label or "something"} roughly at ({x:.3f}, {y:.3f})'
                + (f', and {others} more places it could be' if others else ''))

        self._event('to_look_at', first=first, backups=self.backups, table_z=self.table_z)
        if self.stop_after == 'sweep':
            self.streaming = False
        else:
            self.queue_refine(first)
        self.execute_jobs()

    # ---- Refine ------------------------------------------------------------
    def _refine(self, job):
        # the arm has just stopped with the camera straight above this place
        goal = RefineCup.Goal()
        goal.rough.x, goal.rough.y = float(job.x), float(job.y)
        goal.want = job.want

        self.current = job
        self._send_goal(
            self.refine_cli, REFINE_CUP_ACTION, goal, self._on_refined,
            lambda: self._give_up('The vision node turned down the refine request'))

    def _on_refined(self, result):
        job, p = self.current, result.position
        self._event('refined', rough=(job.x, job.y), expected=job.label, found=result.found,
                    label=result.label, position=(p.x, p.y, p.z),
                    bead_height=getattr(result, 'bead_height', math.nan))
        if job.want == TAPE_LABEL:
            self._on_tape(job, result)
            return
        if not result.found:
            self.get_logger().warn(f'Nothing at ({job.x:.2f}, {job.y:.2f}) on the closer look')
        elif job.label == SPOON_LABEL and result.label == SHAKER_LABEL and self.spoon is None:
            # The vision node's spoon test misses the spoon more often than not
            # but has never taken anything else for it, so the sweep is trusted
            self.spoon = p
            self.get_logger().warn(
                f'The sweep saw the spoon here but the closer look did not: taking the thing '
                f'at ({p.x:.3f}, {p.y:.3f}) for the spoon. If it is the shaker, raise '
                'spoon_min_seen in vision_params.yaml')
        elif job.label == SHAKER_LABEL and result.label == SPOON_LABEL and self.shaker is None:
            # A few mixed readings on the closer look can make the shaker
            # look like the spoon; the sweep, from many more images, said shaker
            self.shaker = p
            self.get_logger().warn(
                f'The sweep saw the shaker here but the closer look said spoon: taking the '
                f'thing at ({p.x:.3f}, {p.y:.3f}) for the shaker. If it is the spoon, raise '
                'shaker_min_share in vision_params.yaml')
        elif result.label == SHAKER_LABEL and self.shaker is not None:
            # there is one shaker, so this is most likely a cup whose beads were not seen
            self.get_logger().warn(
                f'Another shaker at ({p.x:.3f}, {p.y:.3f}), keeping the first at '
                f'({self.shaker.x:.3f}, {self.shaker.y:.3f})')
        elif result.label == SHAKER_LABEL:
            self.shaker = p
            self.get_logger().info(f'Shaker at ({p.x:.3f}, {p.y:.3f})')
        elif result.label == SPOON_LABEL and self.spoon is not None:
            self.get_logger().warn(
                f'Another spoon at ({p.x:.3f}, {p.y:.3f}), keeping the first at '
                f'({self.spoon.x:.3f}, {self.spoon.y:.3f})')
        elif result.label == SPOON_LABEL:
            self.spoon = p
            self.get_logger().info(f'Spoon standing on the table at ({p.x:.3f}, {p.y:.3f})')
        elif result.label in self.cups:
            self.get_logger().warn(
                f'Another {result.label} cup at ({p.x:.3f}, {p.y:.3f}), keeping the first')
        else:
            self.cups[result.label] = p
            deep = getattr(result, 'bead_height', math.nan)
            if math.isnan(deep):
                beads = 'bead height not known'
            else:
                self.bead_heights[result.label] = deep
                beads = f'beads {deep * 100:.1f} cm deep'
            self.get_logger().info(
                f'{result.label} cup at ({p.x:.3f}, {p.y:.3f}), {beads}')
        # if what the sweep saw here was not here after all, look where else it might be
        self._try_backup(job.label)
        self._finish_current()

    def _on_tape(self, job, result):
        """Keep which side of the shaker the spoon leans on, from where its tape was seen."""
        p = result.position
        offset = math.hypot(p.x - job.x, p.y - job.y) if result.found else 0.0
        if not result.found:
            self.get_logger().warn(
                'The tape on the spoon was not seen in the shaker: sweeping across the whole '
                'mouth for the handle')
        elif offset < TAPE_MIN_OFFSET:
            self.get_logger().warn(
                f'The tape on the spoon is {offset * 100:.1f} cm from the middle of the shaker, '
                'too close to tell which side it leans on (TAPE_MIN_OFFSET): sweeping across '
                'the whole mouth')
        else:
            self.spoon_side = math.atan2(p.y - job.y, p.x - job.x)
            self.get_logger().info(
                f'The spoon leans on the shaker\'s rim {math.degrees(self.spoon_side):.0f} '
                f'degrees round from +x (tape {offset * 100:.1f} cm from the middle)')
        self._finish_current()

    # ---- StartRecipe -------------------------------------------------------
    def _start_recipe(self):
        self.streaming = False  # the vision node has everything it needs
        if self.stop_after == 'refine':
            where = 'not found' if self.shaker is None \
                else f'at ({self.shaker.x:.3f}, {self.shaker.y:.3f})'
            self.get_logger().info(f'Closer looks done. Shaker {where}')
            if self.spoon is not None:
                self.get_logger().info(
                    f'  spoon standing at ({self.spoon.x:.3f}, {self.spoon.y:.3f})')
            for color, p in self.cups.items():
                self.get_logger().info(f'  {color} cup at ({p.x:.3f}, {p.y:.3f})')
        else:
            self.queue_recipe()
        self.execute_jobs()

    # ---- Ingredient --------------------------------------------------------
    def _start_ingredient(self, job):
        # Holding the far lip is what we want: the cup then pours inward, into
        # the shaker. If MoveIt cannot solve that, hold the near lip instead,
        # and if not that either, pour from FALLBACK_POUR_SIDE of the shaker.
        tries = [(False, True), (False, False), (True, True), (True, False)]
        if job.fallback:
            tries = tries[2:]
        jobs = []
        for fallback, far in tries:
            what = f"{job.color} by the {'far' if far else 'near'} lip" + (
                ' from the fallback side' if fallback else '')
            try:
                jobs = self.plan_ingredient(job.color, job.amount, far=far, fallback=fallback)
            except NoPath as error:
                self._event('no_path', what=what, why=str(error))
                self.get_logger().warn(f'{error}')
                continue
            if fallback:
                self.get_logger().warn(
                    f'Pouring {what}: the cup goes over the shaker to its '
                    f'{math.degrees(FALLBACK_POUR_SIDE):.0f} degree side and pours from there')
            break
        else:
            self._event('no_path', what=job.color, why='no pour can be planned',
                        then=f'leaving {job.color} out')
            self.get_logger().error(f'No pour of {job.color} can be planned. Leaving it out')

        self.job_queue = jobs + self.job_queue
        self.execute_jobs()

    # ---- Grip --------------------------------------------------------------
    def _grip(self, job):
        client = self.open_cli if job.open else self.close_cli
        if not client.wait_for_service(timeout_sec=5.0):
            self._give_up('The gripper services are not available, is the execution node up?')
            return
        client.call_async(Trigger.Request()).add_done_callback(self._on_gripped)

    def _on_gripped(self, future):
        if self.done:
            return
        response = future.result()
        if response is None or not response.success:
            self._give_up('The gripper did not respond')
            return
        self.execute_jobs()

    # ---- Pour --------------------------------------------------------------
    def _pour(self, job):
        """Tip the lifted cup, carry it tipped to the shaker, pour, and undo it all.

        Six moves: tip, carry, tip, and the same back. Each tipping passes
        through poses POUR_VIA_DEG apart, so the cup turns about its lip
        rather than swinging through whatever joint-space path MoveIt picks.
        """
        tilt, hold, spills = pour_settings(job.amount, job.bead_height, repose_for(job.color))
        first = pre_tilt(tilt, spills)
        if DUMP_WHOLE_CUP:
            how = 'the whole cup: DUMP_WHOLE_CUP, the amount is not measured out'
            if not math.isnan(job.bead_height):
                self.bead_heights.pop(job.color, None)
        elif math.isnan(job.bead_height):
            how = 'the bead height is not known, so the tilt is from POUR_TABLE'
        else:
            how = (f'beads {job.bead_height * 100:.1f} cm deep, angle of repose '
                   f'{repose_for(job.color):.0f}, '
                   f'{beads_in_cup(job.bead_height) * 1e6:.0f} ml, first out at '
                   f'{math.degrees(spills):.0f} degrees')
            self.bead_heights.pop(job.color, None)  # no longer what is in the cup
        self.get_logger().info(
            f'Pouring {"all" if DUMP_WHOLE_CUP else f"{job.amount:.2f}"} of {job.color}: '
            f'tipping {math.degrees(first):.0f} degrees '
            f'for the carry and {math.degrees(tilt):.0f} degrees for {hold:.1f} s ({how})')
        self._event('pour', color=job.color, amount=job.amount, bead_height=job.bead_height,
                    carry_tilt_deg=math.degrees(first), tilt_deg=math.degrees(tilt),
                    hold_sec=hold, first_out_deg=math.degrees(spills))

        group = pour_group(job.color)
        cup = f'the {job.color} cup'
        deg = math.degrees
        # every pose the cup gets to on the way, so a Recover can take it back
        self.pour_trail = [self._tipped(job, job.pivot, 0.0, 'upright')]
        if job.carry_via:
            # the fallback pour goes over the shaker and down: tipped where it
            # was lifted first, so the cup's wall is never low over the rim
            jobs = [
                self._tip(job, job.pivot, 0.0, first, f'tip {cup} {deg(first):.0f} degrees',
                          group, False),
                self._carry(job, [job.pivot, *job.carry_via, job.pour_pivot], first,
                            f'carry {cup} to the shaker', group, False),
            ]
        else:
            # tipped on the way to the shaker, in one move
            jobs = [self._tip_carry(job, [job.pivot, job.pour_pivot], 0.0, first,
                                    f'carry {cup} to the shaker, tipping it '
                                    f'{deg(first):.0f} degrees', group, False)]
        if tilt > first:
            jobs.append(self._tip(job, job.pour_pivot, first, tilt,
                                  f'tip {cup} {deg(tilt):.0f} degrees', group, False))
        jobs.append(Wait(hold, f'let the {job.color} beads pour', group=group))
        # back, ending upright where it was lifted, above where it stood
        if job.carry_via:
            # the fallback pour: the way it came
            if tilt > first:
                jobs.append(self._tip(job, job.pour_pivot, tilt, first,
                                      f'tip {cup} back to {deg(first):.0f} degrees',
                                      group, True))
            jobs += [
                self._carry(job, [job.pour_pivot, *reversed(job.carry_via), job.pivot], first,
                            f'carry {cup} back', group, True),
                self._tip(job, job.pivot, first, 0.0, f'{cup} upright', group, True)]
        else:
            # in one move, turned upright on the way from the pouring tilt:
            # the set-down that follows only lowers it
            jobs.append(self._tip_carry(job, [job.pour_pivot, job.pivot], tilt, 0.0,
                                        f'carry {cup} back, turning it upright', group, True,
                                        carry=first))
        del self.pour_trail

        self.job_queue = jobs + self.job_queue
        self.execute_jobs()

    def _tipped(self, pour, pivot, angle, label, group=''):
        """Return the Move that has the cup tipped `angle` about its lip at `pivot`.

        `angle` is the cup's own tilt: the gripper is tipped CUP_GRIP_TILT_DEG
        less when the cup hangs off it toward the lip (see tool_tilt).
        """
        wrist = shifted(pour.wrist, pour.pivot, pivot)  # the gripper upright, lip at pivot
        position, quat = tilted_pose(wrist, pour.yaw, pivot, pour.toward,
                                     tool_tilt(angle, pour.hang))
        return Move(*position, label, yaw=pour.yaw, quat=quat, group=group)

    def _stops(self, pour, poses, group, poured):
        """Return `poses` as Moves one after the other, each falling back to a Recover.

        The Recover of each knows every pose reached before it (pour_trail),
        or once `poured` only the last one.
        """
        stops = []
        for pose in poses:
            pose.group = group
            # once poured, the poses behind are the pour itself: go straight home
            back = self.pour_trail[-1:] if poured else self.pour_trail
            pose.fallback = (Recover(pour, tuple(back), poured),)
            stops.append(pose)
            self.pour_trail.append(pose)
        return tuple(stops)

    def _tip(self, pour, pivot, start, end, label, group, poured):
        """Return the one Move that turns the cup about its lip at `pivot`, start to end.

        It passes through poses POUR_VIA_DEG apart, so the cup turns about its
        lip rather than swinging through whatever joint-space path MoveIt
        picks. If the executor cannot do that, the tilt goes in stops
        POUR_STEP_DEG apart, and if one of those fails too, Recover.
        """
        move = self._tipped(pour, pivot, end, label, group)
        on_the_way = tilt_steps(start, end, POUR_VIA_DEG)[:-1]
        move.via = tuple((m.x, m.y, m.z, m.quat)
                         for m in (self._tipped(pour, pivot, a, label) for a in on_the_way))
        move.direct = True
        move.speed, move.accel = CUP_SPEED, CUP_ACCEL
        move.fallback = self._stops(
            pour, [self._tipped(pour, pivot, a, label)
                   for a in tilt_steps(start, end, POUR_STEP_DEG)], group, poured)
        return move

    def _tip_carry(self, pour, lips, start, end, label, group, poured, carry=None):
        """Return the one Move that carries the cup's lip from lips[0] to lips[1] while tipping it.

        The tilt goes from `start` to `end` in step with the way gone, so the
        cup turns and travels at once and every joint turns steadily: one
        move with no corner in it. It passes through poses CARRY_VIA_STEP
        and POUR_VIA_DEG apart at most. If the executor cannot do that, it
        goes in stops: tipped from `start` to `carry` at lips[0], carried
        like that, and tipped from `carry` to `end` at lips[1]; if one of
        those fails too, Recover. `carry` is the tilt for that carry: the
        greater of `start` and `end` unless given.
        """
        a, b = lips
        count = max(1, math.ceil(math.dist(a, b) / CARRY_VIA_STEP),
                    math.ceil(math.degrees(abs(end - start)) / POUR_VIA_DEG - 1e-9))

        def pose(share, angle=None):
            lip = tuple(p + (q - p) * share for p, q in zip(a, b))
            return self._tipped(pour, lip, start + (end - start) * share
                                if angle is None else angle, label)

        move = self._tipped(pour, b, end, label, group)
        move.via = tuple((m.x, m.y, m.z, m.quat)
                         for m in (pose(i / count) for i in range(1, count)))
        move.direct = True
        move.speed, move.accel = CUP_CARRY_SPEED, CUP_CARRY_ACCEL
        carry = max(start, end) if carry is None else carry
        stops = max(1, math.ceil(math.dist(a, b) / LINE_STEP))
        poses = [pose(i / stops, carry) for i in range(1, stops + 1)]
        if abs(carry - start) > 1e-9:
            poses = [pose(0.0, angle)
                     for angle in tilt_steps(start, carry, POUR_STEP_DEG)] + poses
        if abs(end - carry) > 1e-9:
            poses += [pose(1.0, angle) for angle in tilt_steps(carry, end, POUR_STEP_DEG)]
        move.fallback = self._stops(pour, poses, group, poured)
        return move

    def _carry(self, pour, lips, angle, label, group, poured):
        """Return the one Move that takes the tipped cup's lip through the points `lips`."""
        wrists = [shifted(pour.wrist, pour.pivot, lip) for lip in lips]
        move = self._tipped(pour, lips[-1], angle, label, group)
        # A direct move only keeps the tool as it is at its two ends, so give
        # it points close together on the way to pass through: the cup then
        # stays tipped as it is all the way.
        pa, pb = self._tipped(pour, lips[0], angle, label), move
        offset = [b - w for b, w in zip((pb.x, pb.y, pb.z), wrists[-1])]
        path = [tuple(w + o for w, o in zip(wrist, offset)) for wrist in wrists]
        assert math.dist(path[0], (pa.x, pa.y, pa.z)) < 1e-9
        move.via = tuple(path_points(path, CARRY_VIA_STEP)[:-1])
        move.direct = True
        move.speed, move.accel = CUP_CARRY_SPEED, CUP_CARRY_ACCEL
        # if the executor cannot do that, go along the same path in stops
        move.fallback = self._stops(
            pour, [Move(*point, label, yaw=pour.yaw, quat=move.quat)
                   for point in path_points(path, LINE_STEP)], group, poured)
        return move

    # ---- Recover -----------------------------------------------------------
    def _recover(self, job):
        pour = job.pour
        group = pour_group(pour.color)
        self.job_queue = [j for j in self.job_queue if getattr(j, 'group', '') != group]
        again = not (job.poured or pour.fallback)
        then = ('taking the cup back, then pouring it from the fallback side' if again
                else 'taking the cup back' + ('' if job.poured else
                                              f', and leaving {pour.color} out'))
        self._event('pour_recover', color=pour.color, poured=job.poured,
                    fallback=pour.fallback, then=then)
        self.get_logger().warn(f'The {pour.color} pour cannot go on as planned: {then}')
        # back through every pose reached so far, to upright where it was lifted
        back = list(reversed(job.back))
        home = Move(*pour.wrist, f'the {pour.color} cup back upright', yaw=pour.yaw,
                    direct=True)
        home.via = tuple((m.x, m.y, m.z, m.quat) for m in back[:-1])
        home.fallback = tuple(Move(m.x, m.y, m.z, f'the {pour.color} cup back',
                                   yaw=pour.yaw, quat=m.quat) for m in back[:-1]) + (
            Move(*pour.wrist, f'the {pour.color} cup back upright', yaw=pour.yaw),)
        self.job_queue.insert(0, home)
        if again:
            # after the cup is set down and let go of
            set_down = f'set down {pour.color}'
            last = max((i for i, j in enumerate(self.job_queue)
                        if getattr(j, 'group', '') == set_down), default=0)
            self.job_queue.insert(last + 1, Ingredient(pour.color, pour.amount, fallback=True))
        self.execute_jobs()

    # ---- Wait --------------------------------------------------------------
    def _wait(self, job):
        self.get_logger().info(f'Waiting {job.seconds:.1f} s to {job.label}')
        self.current = job
        self.look_until = self.get_clock().now() + Duration(seconds=job.seconds)
        # _tick moves on once look_until has passed

    # ---- Mix ---------------------------------------------------------------
    def _one_way(self, jobs, group, again):
        """Tag `jobs`, one way of a step, so that a refused tipping goes on to the next way.

        Every job gets `group`. The move that tips the gripper up to level is
        the one the executor may refuse, without moving: it falls back to
        dropping the rest of the way and `again`, the job that plans the
        next one.
        """
        for job in jobs:
            # and the moves it falls back to: the tipping may be one of them
            for move in (job, *getattr(job, 'fallback', ())):
                if not isinstance(move, (Move, Grip, Wait)):
                    continue
                move.group = group
                if isinstance(move, Move) and move.label.startswith(LEVEL_LABEL) \
                        and not move.fallback:
                    move.fallback = (Drop(group), again)
        return jobs

    def _spoon_drop(self, job):
        try:
            number, jobs = self.plan_spoon_drop(job.skip)
        except NoPath as error:
            self.spoon_on_table = True
            self._event('no_path', what='the spoon drop', why=str(error),
                        then='pouring the cups, leaving the mixing out')
            self.get_logger().error(f'{error}. The spoon stays on the table: the cups are '
                                    'poured and the mixing will be left out')
            jobs = []
        else:
            self.get_logger().info('Putting the spoon from the table in the shaker, bowl first')
            jobs = self._one_way(jobs, 'spoon drop', SpoonDrop(skip=number + 1))
        self.job_queue = jobs + self.job_queue
        self.execute_jobs()

    def _mix(self, job):
        if self.spoon_on_table:
            self._event('no_path', what='the mixing', why='the spoon is still on the table',
                        then='leaving it out')
            self.get_logger().error('Leaving the mixing out: the spoon is on the table, not '
                                    'in the shaker')
            self.execute_jobs()
            return
        if not job.looked:
            # Look straight down at the shaker with the camera on again: the
            # tape on the spoon's base says which side the spoon leans on. If
            # the camera cannot get there the look is skipped
            shaker = self.shaker
            self.get_logger().info('Looking into the shaker for the tape on the spoon')
            self.streaming = True
            look = self._closer_look(shaker.x, shaker.y, 'spoon in the shaker')
            look[-1].label, look[-1].want = TAPE_LABEL, TAPE_LABEL
            self.job_queue = look + [Mix(looked=True)] + self.job_queue
            self.execute_jobs()
            return
        self.streaming = False
        try:
            number, jobs = self.plan_mix(job.skip)
        except NoPath as error:
            self._event('no_path', what='the mixing', why=str(error), then='leaving it out')
            self.get_logger().error(f'{error}. Leaving the mixing out')
            jobs = []
        else:
            self.get_logger().info(
                f'Stirring: {MIX_TURNS} circles of {MIX_RADIUS * 100:.0f} cm with the spoon')
            jobs = self._one_way(jobs, 'stir', Mix(looked=True, skip=number + 1))
        self.job_queue = jobs + self.job_queue
        self.execute_jobs()


def main(args=None):
    rclpy.init(args=args)
    node = Planner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.moveit.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
    # The launch file tucks the arm away only after a run that finished: one
    # that gave up may be holding a cup or have the gripper at the shaker
    if node.gave_up:
        sys.exit(1)


if __name__ == '__main__':
    main()
