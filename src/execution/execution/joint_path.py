"""Straight lines in joint space, and how fast to run along them. No ROS in here.

A path is a list of knots, each a list of joint angles in radians: where the
arm is now, then where it has to be. The arm goes from knot to knot in a
straight line in joint space: every joint turns at a steady share of the way,
so the whole thing is one move that starts slowly, runs, and slows to a stop
once, at the last knot.

A straight line in joint space is not a straight line of the wrist: the wrist
swings on a gentle curve. But with the tool pointing straight down at both
ends it points straight down all the way. For this arm "tool down" pins
wrist_2 and the sum of shoulder_lift, elbow and wrist_1, and a straight line
between two sets of angles that both keep those keeps them too. So a held cup
stays upright.
"""
import math

# s(u) = 10u^3 - 15u^4 + 6u^5 goes from 0 to 1 with no speed or acceleration
# at either end. Its top speed and top acceleration, for u going 0 to 1 in 1 s:
SMOOTH_TOP_SPEED = 1.875
SMOOTH_TOP_ACCEL = 5.7735


def smooth(u):
    """Return how far along we are, 0 to 1, a fraction u of the way through the time."""
    return u * u * u * (10.0 + u * (6.0 * u - 15.0))


def segment_lengths(knots):
    """Return, for each step between knots, the biggest change of any one joint."""
    return [max(abs(b - a) for a, b in zip(start, end)) for start, end in zip(knots, knots[1:])]


def point_at(knots, lengths, distance):
    """Return the joint angles `distance` along the path, measured as segment_lengths does."""
    for start, end, length in zip(knots, knots[1:], lengths):
        if distance <= length and length > 0.0:
            f = distance / length
            return [a + (b - a) * f for a, b in zip(start, end)]
        distance -= length
    return list(knots[-1])


def states_to_check(knots, step):
    """Return joint angles along the path, no joint moving more than `step` between them.

    Every knot is in the list. These are the states to check for collisions.
    """
    states = [list(knots[0])]
    for start, end, length in zip(knots, knots[1:], segment_lengths(knots)):
        count = max(1, math.ceil(length / step))
        states += [[a + (b - a) * i / count for a, b in zip(start, end)]
                   for i in range(1, count + 1)]
    return states


def timed_path(knots, max_speed, max_accel, dt=0.05):
    """Return (times, positions, velocities) that run the path as one smooth move.

    The arm starts and ends at rest. No joint goes faster than max_speed
    (rad/s) or speeds up harder than max_accel (rad/s^2): where the path
    turns a corner at a knot, the whole move is slowed until the corner is
    gentle enough. Points are dt seconds apart, close enough that the
    controller's spline through them rounds each corner a little and
    otherwise stays on the path.
    """
    lengths = segment_lengths(knots)
    total = sum(lengths)
    if total < 1e-6:  # already there, but the controller needs two points and a time
        return [0.0, 2.0 * dt], [list(knots[0]), list(knots[-1])], [[0.0] * len(knots[0])] * 2

    duration = max(SMOOTH_TOP_SPEED * total / max_speed,
                   math.sqrt(SMOOTH_TOP_ACCEL * total / max_accel), 4.0 * dt)
    for _ in range(8):
        count = math.ceil(duration / dt)
        h = duration / count
        times = [h * k for k in range(count + 1)]
        positions = [point_at(knots, lengths, total * smooth(k / count)) for k in range(count + 1)]
        positions[-1] = list(knots[-1])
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
        duration *= slower
    return times, positions, velocities
