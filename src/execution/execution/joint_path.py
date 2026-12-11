"""Smooth moves in joint space, and how fast to run along them. No ROS in here.

A path is a list of knots, each a list of joint angles in radians: where the
arm is now, then where it has to be. With two knots the arm goes in a straight
line in joint space: every joint turns at a steady share of the way. With
more, it follows a smooth curve through all of them. Either way it is one move
that starts slowly, runs, and slows to a stop once, at the last knot.

A straight line in joint space is not a straight line of the wrist: the wrist
swings on a gentle curve. But with the tool pointing straight down at every
knot it points straight down all the way. For this arm "tool down" pins
wrist_2 and the sum of shoulder_lift, elbow and wrist_1, and any point on the
path is a weighted mean of knots that all keep those, so it keeps them too.
So a held cup stays upright.
"""
import math

# The speed along the path rises from 0 to its top value over a ramp, as
# 3u^2 - 2u^3 does for u from 0 to 1, holds there, and falls the same way. A
# ramp of that shape has no jolt at either end, and its hardest acceleration
# is RAMP_TOP_ACCEL times the top speed over the time the ramp takes.
RAMP_TOP_ACCEL = 1.5


def ramp_distance(u):
    """Return how far a ramp has gone a fraction u through it, as a share of speed * time."""
    return u * u * u * (1.0 - u / 2.0)


def distance_at(t, total, speed, max_accel):
    """Return (how far along a path of length `total` we are at time t, the time it all takes).

    The speed ramps up to `speed`, holds, and ramps down, never speeding up
    harder than max_accel. A path too short to reach `speed` only ramps up
    and down.
    """
    ramp = RAMP_TOP_ACCEL * speed / max_accel
    if speed * ramp > total:  # the two ramps alone would overshoot
        speed = math.sqrt(total * max_accel / RAMP_TOP_ACCEL)
        ramp = RAMP_TOP_ACCEL * speed / max_accel
    duration = total / speed + ramp
    if t <= ramp:
        return speed * ramp * ramp_distance(t / ramp), duration
    if t >= duration - ramp:
        return total - speed * ramp * ramp_distance(max(0.0, duration - t) / ramp), duration
    return speed * (ramp / 2.0 + t - ramp), duration


def segment_lengths(knots):
    """Return, for each step between knots, the biggest change of any one joint."""
    return [max(abs(b - a) for a, b in zip(start, end)) for start, end in zip(knots, knots[1:])]


def curve_point(knots, i, f):
    """Return the joint angles a fraction f of the way from knot i to knot i + 1.

    With two knots this is the straight line between them. With more it is a
    smooth curve through all of them (a Catmull-Rom spline), so a path
    through many knots, a circle say, has no corners to slow down for. Each
    point on it is a weighted mean of knots, so what holds for every knot
    (the tool pointing down) holds along the curve too.
    """
    p1, p2 = knots[i], knots[i + 1]
    # past either end, carry on as the first or last step goes
    p0 = knots[i - 1] if i > 0 else [2.0 * a - b for a, b in zip(p1, p2)]
    p3 = knots[i + 2] if i + 2 < len(knots) else [2.0 * b - a for a, b in zip(p1, p2)]
    return [0.5 * (2.0 * b + (c - a) * f + (2.0 * a - 5.0 * b + 4.0 * c - d) * f * f
                   + (3.0 * b - a - 3.0 * c + d) * f * f * f)
            for a, b, c, d in zip(p0, p1, p2, p3)]


def point_at(knots, lengths, distance):
    """Return the joint angles `distance` along the path, measured as segment_lengths does."""
    for i, length in enumerate(lengths):
        if distance <= length and length > 0.0:
            return curve_point(knots, i, distance / length)
        distance -= length
    return list(knots[-1])


def states_to_check(knots, step):
    """Return joint angles along the path, about `step` radians apart at most.

    Every knot is in the list. These are the states to check for collisions.
    """
    states = [list(knots[0])]
    for i, length in enumerate(segment_lengths(knots)):
        count = max(1, math.ceil(length / step))
        states += [curve_point(knots, i, j / count) for j in range(1, count)]
        states.append(list(knots[i + 1]))
    return states


def timed_path(knots, max_speed, max_accel, dt=0.05, pace=None):
    """Return (times, positions, velocities) that run the path as one smooth move.

    The arm starts and ends at rest. No joint goes faster than max_speed
    (rad/s) or speeds up harder than max_accel (rad/s^2): where the path
    bends, the whole move is slowed until the bend is gentle enough. Points
    are dt seconds apart, close enough that the controller's spline through
    them stays on the path.

    `pace` gives each joint its own share of those limits: a joint with
    pace 2 may go twice as fast and speed up twice as hard as max_speed and
    max_accel say. The path itself is the same.
    """
    if pace is not None:
        # time the path with each joint's angle divided by its pace: the
        # limits then hold for those, and the real joint does `pace` times that
        slowed = [[angle / p for angle, p in zip(knot, pace)] for knot in knots]
        times, positions, velocities = timed_path(slowed, max_speed, max_accel, dt)
        positions = [[angle * p for angle, p in zip(point, pace)] for point in positions]
        velocities = [[v * p for v, p in zip(point, pace)] for point in velocities]
        positions[0], positions[-1] = list(knots[0]), list(knots[-1])
        return times, positions, velocities
    lengths = segment_lengths(knots)
    total = sum(lengths)
    if total < 1e-6:  # already there, but the controller needs two points and a time
        return [0.0, 2.0 * dt], [list(knots[0]), list(knots[-1])], [[0.0] * len(knots[0])] * 2

    top_speed = max_speed
    for _ in range(8):
        duration = max(distance_at(0.0, total, top_speed, max_accel)[1], 4.0 * dt)
        count = math.ceil(duration / dt)
        h = duration / count
        times = [h * k for k in range(count + 1)]
        positions = [point_at(knots, lengths, distance_at(t, total, top_speed, max_accel)[0])
                     for t in times]
        positions[0], positions[-1] = list(knots[0]), list(knots[-1])
        still = [0.0] * len(knots[0])
        velocities = [still] + [
            [(after - before) / (2.0 * h) for before, after in zip(positions[k - 1],
                                                                  positions[k + 1])]
            for k in range(1, count)] + [still]
        speed = max(abs(v) for point in velocities for v in point)
        accel = max(abs(positions[k + 1][j] - 2.0 * positions[k][j] + positions[k - 1][j])
                    for k in range(1, count) for j in range(len(still))) / (h * h)
        slower = max(speed / max_speed, math.sqrt(accel / max_accel))
        if slower <= 1.02:
            break
        top_speed /= slower
    return times, positions, velocities
