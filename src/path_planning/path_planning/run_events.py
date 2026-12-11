"""What happened in a run, as lines of JSON, and the folder they are kept in. No ROS in here.

The planner and the vision node each publish one std_msgs/String on
EVENTS_TOPIC for every thing worth keeping: a job started, a move done or
failed, what the vision node saw in an image, what /find_cups and
/refine_cup answered, a way of holding something that MoveIt could not solve.
Each is one JSON object (see encode) with at least `t` (seconds, wall clock),
`source` and `kind`.

run_logger keeps them, with the wrist's path and the vision node's debug
images, in a folder of its own for each run (see RunRecorder), and
scripts/plot_run.py draws a run from that folder without ROS.
"""
import csv
import dataclasses
import json
import math
import os
import time

EVENTS_TOPIC = '/bartender/events'

EVENTS_FILE = 'events.jsonl'   # one JSON object per line
WRIST_FILE = 'wrist.csv'       # where wrist_3_link, the camera and the joints were, over time
IMAGES_DIR = 'images'          # the vision node's debug images
# The arm's joints, in radians, as /joint_states names them: a base swing or
# a wrist flip shows in these where the wrist's pose may not
ARM_JOINTS = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
              'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
WRIST_COLUMNS = ('t', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw',
                 'camera_x', 'camera_y', 'camera_z', 'gripper', *ARM_JOINTS)


def plain(value):
    """Return `value` as something json can write: tuples as lists, NaN and inf as None.

    numpy numbers and arrays come out as Python numbers and lists, and a
    dataclass as a dict of its fields.
    """
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {f.name: plain(getattr(value, f.name)) for f in dataclasses.fields(value)}
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if hasattr(value, 'tolist'):  # numpy number or array
        return plain(value.tolist())
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if hasattr(value, 'x') and hasattr(value, 'y'):  # a geometry_msgs Point and the like
        return [plain(getattr(value, a)) for a in ('x', 'y', 'z') if hasattr(value, a)]
    return str(value)


def encode(source, kind, **fields):
    """Return one event as a line of JSON (no newline)."""
    event = {'t': round(time.time(), 3), 'source': source, 'kind': kind}
    event.update({k: plain(v) for k, v in fields.items()})
    return json.dumps(event, separators=(',', ':'))


def job_fields(job):
    """Return what to keep of a planner job (one of its dataclasses).

    A move's `via` keeps only the positions, and its `fallback` (and a
    Recover's `back`) only how many jobs it holds: enough to draw it, not
    every orientation. They are counted before anything is copied: each pour
    stop's fallback holds the stops before it, each with its own fallback.
    A Next's `jobs`, the next way, which holds the ways after it, is counted
    the same way.
    """
    if not dataclasses.is_dataclass(job) or isinstance(job, type):
        return {}
    fields = {}
    for field in dataclasses.fields(job):
        value = getattr(job, field.name)
        if field.name in ('fallback', 'back', 'jobs') and isinstance(value, (list, tuple)):
            fields[field.name] = len(value)
        elif dataclasses.is_dataclass(value):
            fields[field.name] = job_fields(value)
        else:
            fields[field.name] = plain(value)
    if 'via' in fields:
        fields['via'] = [point[:3] for point in fields['via']]
    return fields


def run_folder(root, now=None):
    """Return a new, empty folder for one run under `root`, named by the time it started."""
    stamp = time.strftime('%Y-%m-%d_%H-%M-%S', time.localtime(now))
    folder = os.path.join(os.path.expanduser(root), stamp)
    suffix = 1
    while os.path.exists(folder):  # two runs in the same second
        suffix += 1
        folder = os.path.join(os.path.expanduser(root), f'{stamp}_{suffix}')
    os.makedirs(os.path.join(folder, IMAGES_DIR))
    return folder


class RunRecorder:
    """Writes one run's events, wrist path and images into its folder.

    Every line is written out at once, so whatever was recorded is on disk
    when the launch stops everything at the end of the run, or if it crashes.
    """

    def __init__(self, folder):
        self.folder = folder
        self.events = open(os.path.join(folder, EVENTS_FILE), 'a', encoding='utf-8')
        new = not os.path.exists(os.path.join(folder, WRIST_FILE))
        self.wrist_file = open(os.path.join(folder, WRIST_FILE), 'a', newline='',
                               encoding='utf-8')
        self.wrist_writer = csv.writer(self.wrist_file)
        if new:
            self.wrist_writer.writerow(WRIST_COLUMNS)
            self.wrist_file.flush()
        self.gripper = ''   # 'open' or 'closed' once the planner has said
        self.images = 0

    def event(self, line):
        """Keep one event (a line of JSON, as encode gives). Returns it decoded, or None."""
        try:
            event = json.loads(line)
        except ValueError:
            return None
        if event.get('kind') == 'job' and event.get('job') == 'Grip':
            self.gripper = 'open' if event.get('open') else 'closed'
        self.events.write(line.rstrip('\n') + '\n')
        self.events.flush()
        return event

    def wrist(self, t, position, quat, camera=None, joints=None):
        """Keep where wrist_3_link (and the camera lens, joints, if known) was at time t.

        `joints` is a dict of joint name to angle; ARM_JOINTS are kept.
        """
        camera = camera if camera is not None else (None, None, None)
        row = [round(t, 3)] + [round(float(v), 5) for v in (*position, *quat)]
        row += ['' if v is None else round(float(v), 5) for v in camera]
        joints = joints or {}
        row += [self.gripper] + ['' if joints.get(name) is None else round(float(joints[name]), 4)
                                 for name in ARM_JOINTS]
        self.wrist_writer.writerow(row)
        self.wrist_file.flush()

    def image(self, t, jpeg_bytes):
        """Keep one JPEG, named by its number and time. Returns its path."""
        self.images += 1
        path = os.path.join(self.folder, IMAGES_DIR, f'{self.images:05d}_{t:.1f}.jpg')
        with open(path, 'wb') as f:
            f.write(jpeg_bytes)
        return path

    def close(self):
        self.events.close()
        self.wrist_file.close()


def read_run(folder):
    """Return (events, wrist rows) of a run folder: a list of dicts each.

    Lines that are not JSON (a run cut off mid-line) are skipped. Wrist rows
    have numbers as floats, and None where a value is missing.
    """
    events = []
    path = os.path.join(folder, EVENTS_FILE)
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            for line in f:
                try:
                    events.append(json.loads(line))
                except ValueError:
                    continue
    rows = []
    path = os.path.join(folder, WRIST_FILE)
    if os.path.exists(path):
        with open(path, newline='', encoding='utf-8') as f:
            for row in csv.DictReader(f):
                rows.append({k: (v if k == 'gripper' else (float(v) if v else None))
                             for k, v in row.items()})
    return events, rows
