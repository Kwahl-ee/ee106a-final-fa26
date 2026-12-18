// Turns a run_logger record (wrist.csv + events.jsonl) into the small JSON the
// Results section plots. Run after adding a new run folder:
//
//   npm run make:data -- public/assets/appendix/<run folder>
//
// Default folder: public/assets/appendix/run-2026-12-09
import fs from 'node:fs';
import path from 'node:path';

const dir = path.resolve(process.argv[2] ?? 'public/assets/appendix/run-2026-12-09');
const csv = fs.readFileSync(path.join(dir, 'wrist.csv'), 'utf8').trim().split(/\r?\n/);
const events = fs
  .readFileSync(path.join(dir, 'events.jsonl'), 'utf8')
  .trim()
  .split(/\r?\n/)
  .map((line) => JSON.parse(line));

const header = csv[0].split(',');
const col = (name) => header.indexOf(name);
const rows = csv.slice(1).map((line) => line.split(','));
const t0 = Number(rows[0][col('t')]);

// Keep about 600 points: plenty for an SVG path, small enough to load instantly.
const step = Math.max(1, Math.floor(rows.length / 600));
const samples = [];
for (let i = 0; i < rows.length; i += step) {
  const r = rows[i];
  const g = r[col('gripper')];
  samples.push([
    +(Number(r[col('t')]) - t0).toFixed(1),
    +Number(r[col('x')]).toFixed(4),
    +Number(r[col('y')]).toFixed(4),
    +Number(r[col('z')]).toFixed(4),
    g === 'closed' ? 1 : g === 'open' ? 0 : -1,
  ]);
}

const start = events.find((e) => e.kind === 'start') ?? {};
const objects = events
  .filter((e) => e.kind === 'refined' && e.found)
  .map((e) => ({ label: e.label, x: +e.position[0].toFixed(4), y: +e.position[1].toFixed(4) }));
const phases = events
  .filter((e) => e.kind === 'job' && e.job === 'Move' && e.label)
  .map((e) => ({ t: +(e.t - t0).toFixed(1), label: e.label }));
const pours = events
  .filter((e) => e.kind === 'pour')
  .map((e) => ({ t: +(e.t - t0).toFixed(1), color: e.color, tiltDeg: +e.tilt_deg.toFixed(1) }));
const leftOut = events.filter((e) => e.kind === 'no_path' && e.then).map((e) => e.why);
const end = events.at(-1);

const out = {
  source: path.basename(dir),
  durationSec: +(end.t - t0).toFixed(1),
  recipe: start.recipe_name ?? null,
  table: { center: start.table_center ?? [0, 0.55], size: start.table_size ?? [0.7, 0.4] },
  objects,
  pours,
  leftOut,
  phases,
  samples,
};
fs.writeFileSync(path.join(dir, 'run.json'), JSON.stringify(out));
console.log(`Wrote ${path.join(dir, 'run.json')}: ${samples.length} samples, ${objects.length} objects.`);
