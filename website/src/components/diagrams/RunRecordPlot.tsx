/**
 * Interactive replay of a run record: the wrist's path from above, colored by
 * gripper state, with a scrubber. The data file is fetched only when the plot
 * scrolls near view. Generate it with `npm run make:data`.
 */
import { useEffect, useMemo, useRef, useState } from 'react';
import { assetUrl } from '../../content';

interface RunData {
  durationSec: number;
  recipe: string | null;
  table: { center: [number, number]; size: [number, number] };
  objects: { label: string; x: number; y: number }[];
  pours: { t: number; color: string; tiltDeg: number }[];
  leftOut: string[];
  phases: { t: number; label: string }[];
  /** [t, x, y, z, gripper(1 closed, 0 open, -1 unknown)] */
  samples: [number, number, number, number, number][];
}

const COLORS: Record<string, string> = {
  red: 'var(--bead-red)',
  green: 'var(--bead-green)',
  blue: 'var(--bead-blue)',
  shaker: 'var(--steel)',
};

export function RunRecordPlot({ src, title, caption }: { src: string; title: string; caption: string }) {
  const ref = useRef<HTMLDivElement>(null);
  const [run, setRun] = useState<RunData | null>(null);
  const [error, setError] = useState(false);
  const [i, setI] = useState(0);

  useEffect(() => {
    const el = ref.current;
    if (!el) return;
    const io = new IntersectionObserver(
      ([e]) => {
        if (!e.isIntersecting) return;
        io.disconnect();
        fetch(assetUrl(src))
          .then((r) => (r.ok ? r.json() : Promise.reject()))
          .then((d: RunData) => {
            setRun(d);
            setI(d.samples.length - 1);
          })
          .catch(() => setError(true));
      },
      { rootMargin: '300px' },
    );
    io.observe(el);
    return () => io.disconnect();
  }, [src]);

  const view = useMemo(() => {
    if (!run) return null;
    const [cx, cy] = run.table.center;
    const [w, h] = run.table.size;
    const pad = 0.08;
    const xs = run.samples.map((s) => s[1]).concat(cx - w / 2, cx + w / 2);
    const ys = run.samples.map((s) => s[2]).concat(cy - h / 2, cy + h / 2);
    const minX = Math.min(...xs) - pad;
    const maxX = Math.max(...xs) + pad;
    const minY = Math.min(...ys) - pad;
    const maxY = Math.max(...ys) + pad;
    const W = 600;
    const scale = W / (maxX - minX);
    const H = (maxY - minY) * scale;
    const px = (x: number) => (x - minX) * scale;
    const py = (y: number) => H - (y - minY) * scale;
    // split the path where the gripper changes, so each piece gets one color
    const segments: { closed: boolean; d: string }[] = [];
    let cur: { closed: boolean; pts: string[] } | null = null;
    run.samples.forEach(([, x, y, , g]) => {
      const closed = g === 1;
      const pt = `${px(x).toFixed(1)},${py(y).toFixed(1)}`;
      if (!cur || cur.closed !== closed) {
        if (cur) segments.push({ closed: cur.closed, d: `M${cur.pts.join('L')}` });
        cur = { closed, pts: cur ? [cur.pts[cur.pts.length - 1], pt] : [pt] };
      } else cur.pts.push(pt);
    });
    if (cur) segments.push({ closed: (cur as { closed: boolean }).closed, d: `M${(cur as { pts: string[] }).pts.join('L')}` });
    return { W, H, px, py, scale, segments, table: { x: px(cx - w / 2), y: py(cy + h / 2), w: w * scale, h: h * scale } };
  }, [run]);

  const sample = run?.samples[i];
  const phase = run && sample ? [...run.phases].reverse().find((p) => p.t <= sample[0]) : undefined;

  return (
    <div className="run" ref={ref}>
      <div className="run__head">
        <div>
          <h3 className="card-title">{title}</h3>
          <p className="caption">{caption}</p>
        </div>
        {run && (
          <dl className="run__facts mono">
            <div>
              <dt>duration</dt>
              <dd>{Math.round(run.durationSec)} s</dd>
            </div>
            <div>
              <dt>poured</dt>
              <dd>{run.pours.map((p) => p.color).join(', ') || '—'}</dd>
            </div>
            <div>
              <dt>left out</dt>
              <dd>{run.leftOut.length}</dd>
            </div>
          </dl>
        )}
      </div>

      {error && <p className="caption">Run data not found. Run `npm run make:data`.</p>}
      {!run && !error && <div className="run__loading mono">Loading run record…</div>}

      {run && view && sample && (
        <>
          <svg className="run__svg" viewBox={`0 0 ${view.W} ${view.H.toFixed(0)}`} role="img" aria-label="Top view of the wrist path during the run">
            <rect x={view.table.x} y={view.table.y} width={view.table.w} height={view.table.h} fill="none" stroke="var(--accent-line)" strokeDasharray="5 4" />
            {view.segments.map((s, k) => (
              <path key={k} d={s.d} fill="none" stroke={s.closed ? 'var(--accent)' : 'var(--text-3)'} strokeWidth={s.closed ? 1.8 : 1} opacity={s.closed ? 0.95 : 0.6} />
            ))}
            {run.objects.map((o) => (
              <g key={o.label}>
                <circle cx={view.px(o.x)} cy={view.py(o.y)} r={(o.label === 'shaker' ? 0.0425 : 0.045) * view.scale} fill="none" stroke={COLORS[o.label] ?? 'var(--text-2)'} strokeWidth={1.6} />
                <text x={view.px(o.x)} y={view.py(o.y) - 0.055 * view.scale} className="run__label" textAnchor="middle">
                  {o.label}
                </text>
              </g>
            ))}
            <circle cx={view.px(sample[1])} cy={view.py(sample[2])} r={6} fill="var(--text)" stroke="var(--bg)" strokeWidth={2} />
          </svg>
          <div className="run__scrub">
            <input
              type="range"
              min={0}
              max={run.samples.length - 1}
              value={i}
              onChange={(e) => setI(Number(e.target.value))}
              aria-label="Time in run"
            />
            <div className="run__readout mono">
              <span>t = {sample[0].toFixed(0)} s</span>
              <span>z = {sample[3].toFixed(3)} m</span>
              <span>gripper {sample[4] === 1 ? 'closed' : sample[4] === 0 ? 'open' : '—'}</span>
              <span className="run__phase">{phase?.label ?? ''}</span>
            </div>
          </div>
          <p className="run__legend mono">
            <span><i className="lg lg--action" /> gripper closed</span>
            <span><i className="lg lg--muted" /> gripper open</span>
            <span><i className="lg lg--dash" /> search area</span>
          </p>
        </>
      )}
    </div>
  );
}
