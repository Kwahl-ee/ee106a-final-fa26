#!/usr/bin/env python3
"""Draw one recorded run, without ROS.

    python3 scripts/plot_run.py ~/bartender_runs/2026-12-10_14-03-22
    python3 scripts/plot_run.py ~/bartender_runs/<run> --show      # also open a window

Reads the folder run_logger wrote (events.jsonl, wrist.csv) and writes, into
the same folder:

  run.png      from above: the table, every place the vision node saw
               something in the sweep (small dots) and on the closer looks,
               what /find_cups reported (open circles) and what each closer
               look settled on (filled, with its label and bead height),
               every move's goal, and the path of the wrist (thick while the
               gripper is closed) and of the camera. Below, the heights of
               the wrist and the camera over time, with the table and the
               shaker's top, and every move that failed.
  summary.txt  the run as a timeline: each job, each move that failed and
               why, each way of holding something MoveIt could not solve,
               each pour's settings, and how the run ended.

Needs matplotlib (pip install matplotlib). Positions are in base_link,
meters.
"""
import argparse
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'path_planning'))

from path_planning.run_events import read_run  # noqa: E402

COLORS = {'red': '#d62728', 'green': '#2ca02c', 'blue': '#1f77b4', 'shaker': '#555555',
          'lid': '#000000', 'spoon': '#8c564b'}


def color(label):
    return COLORS.get(label, '#ff7f0e')


def events_of(events, kind, source=None):
    return [e for e in events if e.get('kind') == kind
            and (source is None or e.get('source') == source)]


def summary(events, rows):
    """Return the run as lines of text, one per thing worth reading."""
    if not events:
        return ['No events: was the planner running, and run_logger started with it?']
    t0 = events[0]['t']
    lines = []
    for e in events:
        at = f"{e['t'] - t0:7.1f} s  "
        kind = e.get('kind')
        if kind == 'start':
            lines.append(at + f"start: recipe {e.get('recipe_name')} {e.get('recipe')}, "
                              f"stop_after '{e.get('stop_after')}', table z {e.get('table_z')}")
        elif kind == 'job' and e.get('job') == 'Move':
            via = f", {len(e.get('via') or [])} via points" if e.get('via') else ''
            lines.append(at + f"move to {e.get('label')} ({e['x']:.3f}, {e['y']:.3f}, "
                              f"{e['z']:.3f}){' direct' if e.get('direct') else ''}{via}")
        elif kind == 'job' and e.get('job') == 'Grip':
            lines.append(at + ('open the gripper' if e.get('open') else 'close the gripper'))
        elif kind == 'job' and e.get('job') == 'Wait':
            lines.append(at + f"wait {e.get('seconds')} s: {e.get('label')}")
        elif kind == 'job' and e.get('job') in ('Ingredient', 'Mix', 'Lid', 'Find'):
            what = e.get('color') or ''
            lines.append(at + f"{e['job'].lower()} {what}".rstrip())
        elif kind == 'move_failed':
            lines.append(at + f"FAILED to reach {e.get('label')}: {e.get('why')} "
                              f"-> {e.get('then')}")
        elif kind == 'no_path':
            lines.append(at + f"NO PATH for {e.get('what')}: {e.get('why')}"
                         + (f" -> {e['then']}" if e.get('then') else ''))
        elif kind == 'found':
            lines.append(at + f"find: table z {e.get('table_z'):.3f} "
                              f"({'measured' if e.get('table_measured') else 'not measured'}), "
                              f"{len(e.get('places') or [])} places: {e.get('labels')}")
        elif kind == 'refined':
            if not e.get('found'):
                lines.append(at + f"closer look at {fmt(e.get('rough'))}: nothing there")
            else:
                deep = e.get('bead_height')
                beads = f', beads {deep * 100:.1f} cm deep' if deep is not None else ''
                lines.append(at + f"closer look at {fmt(e.get('rough'))}: {e.get('label')} at "
                                  f"{fmt(e.get('position'))}{beads}")
        elif kind == 'pour':
            lines.append(at + f"pour {e.get('amount')} of {e.get('color')}: carry tipped "
                              f"{e.get('carry_tilt_deg'):.0f} deg, pour at "
                              f"{e.get('tilt_deg'):.0f} deg for {e.get('hold_sec'):.1f} s")
        elif kind == 'pour_recover':
            which = 'fallback pour' if e.get('fallback') else 'pour'
            lines.append(at + f"POUR RECOVERY for the {e.get('color')} {which}: {e.get('then')}")
        elif kind == 'gave_up':
            lines.append(at + f"GAVE UP: {e.get('reason')}")
        elif kind == 'done':
            lines.append(at + 'done: no jobs left')
    if not any(e.get('kind') in ('done', 'gave_up') for e in events):
        lines.append('The run has no end recorded: it was stopped, or the last events were '
                     'lost as everything shut down.')
    seen = events_of(events, 'seen', 'vision')
    lines.append(f"{len(seen)} images used by the vision node, "
                 f"{sum(len(e.get('things') or []) for e in seen)} detections in them; "
                 f"{len(rows)} wrist positions recorded")
    return lines


def fmt(point):
    if not point:
        return '?'
    return '(' + ', '.join(f'{v:.3f}' for v in point[:2]) + ')'


def plot(folder, events, rows, show=False):
    import matplotlib
    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    fig, (top, side) = plt.subplots(2, 1, figsize=(10, 13),
                                    gridspec_kw={'height_ratios': [3, 1]})
    start = (events_of(events, 'start') or [{}])[0]
    sizes = start.get('sizes') or {}
    table_z = start.get('table_z')
    for e in events_of(events, 'found', 'planner'):
        if e.get('table_measured'):
            table_z = e.get('table_z')

    # the table the planner searched
    if start.get('table_center') and start.get('table_size'):
        (cx, cy), (sx, sy) = start['table_center'], start['table_size']
        top.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, fill=False,
                                edgecolor='#a0522d', linewidth=1.5, label='search area'))
    top.plot(0, 0, marker='s', color='black', markersize=10)
    top.annotate('robot base', (0, 0), textcoords='offset points', xytext=(8, -12))

    # everything the vision node saw: small dots, sweep fainter than closer looks
    for e in events_of(events, 'seen', 'vision'):
        sweep = e.get('phase') == 'sweep'
        for label, x, y, _ in e.get('things') or []:
            top.plot(x, y, '.', color=color(label), alpha=0.25 if sweep else 0.6,
                     markersize=3 if sweep else 5)

    # what /find_cups reported: open circles
    for e in events_of(events, 'found', 'planner'):
        for (x, y), label in zip(e.get('places') or [], e.get('labels') or []):
            top.plot(x, y, 'o', markerfacecolor='none', markeredgecolor=color(label),
                     markersize=12)

    # what the closer looks settled on: filled, to size, with label
    for e in events_of(events, 'refined', 'planner'):
        if not e.get('found') or not e.get('position'):
            continue
        x, y = e['position'][:2]
        label = e.get('label', '')
        diameter = sizes.get('shaker_diameter' if label in ('shaker', 'lid', 'spoon')
                             else 'cup_lip_diameter', 0.08)
        top.add_patch(Circle((x, y), diameter / 2, color=color(label), alpha=0.35))
        deep = e.get('bead_height')
        text = label + (f'\n{deep * 100:.1f} cm' if deep is not None else '')
        top.annotate(text, (x, y), ha='center', va='center', fontsize=8)

    # every move's goal, and the via points of the ones that have them
    for e in events_of(events, 'job', 'planner'):
        if e.get('job') != 'Move':
            continue
        via = e.get('via') or []
        if via:
            xs = [p[0] for p in via] + [e['x']]
            ys = [p[1] for p in via] + [e['y']]
            top.plot(xs, ys, '-', color='#bbbbbb', linewidth=0.8)
        top.plot(e['x'], e['y'], 'x', color='#444444', markersize=4)

    # failed moves
    failed = {e.get('label') for e in events_of(events, 'move_failed')}
    for e in events_of(events, 'job', 'planner'):
        if e.get('job') == 'Move' and e.get('label') in failed:
            top.plot(e['x'], e['y'], 'X', color='red', markersize=10)

    # the wrist, thick while the gripper is closed, and the camera
    t0 = events[0]['t'] if events else (rows[0]['t'] if rows else 0.0)
    if rows:
        for i in range(1, len(rows)):
            a, b = rows[i - 1], rows[i]
            closed = b.get('gripper') == 'closed'
            top.plot([a['x'], b['x']], [a['y'], b['y']], '-',
                     color='#ff7f0e' if closed else '#7f7f7f',
                     linewidth=2.5 if closed else 0.8)
        camera = [r for r in rows if r.get('camera_x') is not None]
        if camera:
            top.plot([r['camera_x'] for r in camera], [r['camera_y'] for r in camera], '--',
                     color='#17becf', linewidth=0.8, label='camera')
        top.plot([], [], '-', color='#7f7f7f', label='wrist, gripper open')
        top.plot([], [], '-', color='#ff7f0e', linewidth=2.5, label='wrist, gripper closed')

        times = [r['t'] - t0 for r in rows]
        side.plot(times, [r['z'] for r in rows], color='#7f7f7f', label='wrist z')
        if camera:
            side.plot([r['t'] - t0 for r in camera], [r['camera_z'] for r in camera], '--',
                      color='#17becf', label='camera z')
        for i in range(1, len(rows)):
            if rows[i].get('gripper') == 'closed':
                side.axvspan(times[i - 1], times[i], color='#ff7f0e', alpha=0.15, linewidth=0)
    if table_z is not None:
        side.axhline(table_z, color='#a0522d', linewidth=1, label='table')
        if sizes.get('shaker_height'):
            side.axhline(table_z + sizes['shaker_height'], color='#555555', linewidth=0.8,
                         linestyle=':', label="shaker's top")
    for e in events_of(events, 'move_failed'):
        side.axvline(e['t'] - t0, color='red', linewidth=1)
    for e in events_of(events, 'no_path'):
        side.axvline(e['t'] - t0, color='red', linewidth=1, linestyle=':')

    top.set_aspect('equal')
    top.set_xlabel('x (m, base_link)')
    top.set_ylabel('y (m)')
    top.set_title(f"{os.path.basename(os.path.normpath(folder))}: recipe "
                  f"{start.get('recipe_name', '?')} {start.get('recipe', '')}")
    top.legend(loc='upper right', fontsize=8)
    top.grid(alpha=0.3)
    side.set_xlabel('time since the run started (s)')
    side.set_ylabel('z (m)')
    side.legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=4, fontsize=8)
    side.grid(alpha=0.3)
    fig.tight_layout()
    path = os.path.join(folder, 'run.png')
    fig.savefig(path, dpi=120)
    if show:
        plt.show()
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('folder', help='a run folder written by run_logger')
    parser.add_argument('--show', action='store_true', help='also open the plot in a window')
    args = parser.parse_args()

    events, rows = read_run(args.folder)
    events.sort(key=lambda e: e.get('t', 0.0))
    lines = summary(events, rows)
    with open(os.path.join(args.folder, 'summary.txt'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    if not events and not rows:
        return
    try:
        path = plot(args.folder, events, rows, args.show)
    except ImportError:
        print('No plot: pip install matplotlib')
        return
    print(f'Wrote {path} and summary.txt')


if __name__ == '__main__':
    main()
