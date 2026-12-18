/**
 * Top view of the work cell, in base_link meters (x right, y away from the
 * robot). Object positions are the refined positions from the recorded run of
 * 2026-12-09; the search area is TABLE_CENTER / TABLE_SIZE from the planner.
 */
const PX = 400; // pixels per meter
const X0 = 170; // svg x of base_link x = 0
const Y0 = 300; // svg y of base_link y = 0
const sx = (x: number) => X0 + x * PX;
const sy = (y: number) => Y0 - y * PX;

const OBJECTS = [
  { label: 'green', x: 0.048, y: 0.423, color: 'var(--bead-green)', r: 0.045 },
  { label: 'red', x: 0.284, y: 0.477, color: 'var(--bead-red)', r: 0.045 },
  { label: 'blue', x: 0.296, y: 0.626, color: 'var(--bead-blue)', r: 0.045 },
];
const SHAKER = { x: 0.121, y: 0.597, r: 0.0425 };

export function HardwareSchematic() {
  return (
    <svg className="schematic" viewBox="0 -24 340 352" role="img" aria-label="Top view: robot base at the front, the search area on the table in front of it with three cups, the shaker and the spoon">
      <defs>
        <marker id="hs-arrow" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
          <path d="M0 0 L8 4 L0 8 Z" fill="var(--text-3)" />
        </marker>
      </defs>

      {/* bench */}
      <rect x={4} y={-20} width={332} height={344} rx={4} fill="var(--surface-2)" stroke="var(--border)" />
      {/* search area */}
      <rect x={sx(-0.35)} y={sy(0.75)} width={0.7 * PX} height={0.4 * PX} fill="none" stroke="var(--accent-line)" strokeDasharray="5 4" />
      <text x={sx(-0.35) + 6} y={sy(0.75) + 14} className="schematic__label">search area 70 × 40 cm</text>

      {/* reach */}
      <path d={`M ${sx(-0.62)} ${Y0} A ${0.62 * PX} ${0.62 * PX} 0 0 1 ${sx(0.62)} ${Y0}`} fill="none" stroke="var(--border-strong)" strokeDasharray="2 5" />

      {/* sweep line */}
      <line x1={sx(-0.3)} y1={sy(0.55)} x2={sx(0.3)} y2={sy(0.55)} stroke="var(--accent)" strokeWidth={1} markerEnd="url(#hs-arrow)" opacity={0.7} />
      <text x={sx(-0.3)} y={sy(0.55) - 6} className="schematic__label">camera sweep</text>

      {OBJECTS.map((o) => (
        <g key={o.label}>
          <circle cx={sx(o.x)} cy={sy(o.y)} r={o.r * PX} fill="none" stroke="var(--steel)" strokeWidth={1.2} />
          <circle cx={sx(o.x)} cy={sy(o.y)} r={o.r * PX * 0.62} fill={o.color} opacity={0.8} />
          <text x={sx(o.x)} y={sy(o.y) + o.r * PX + 12} className="schematic__label" textAnchor="middle">
            {o.label} cup
          </text>
        </g>
      ))}

      <circle cx={sx(SHAKER.x)} cy={sy(SHAKER.y)} r={SHAKER.r * PX} fill="var(--surface)" stroke="var(--steel)" strokeWidth={1.6} />
      <circle cx={sx(SHAKER.x)} cy={sy(SHAKER.y)} r={SHAKER.r * PX * 0.7} fill="none" stroke="var(--steel)" strokeWidth={0.6} />
      <text x={sx(SHAKER.x)} y={sy(SHAKER.y) - SHAKER.r * PX - 6} className="schematic__label" textAnchor="middle">shaker</text>

      {/* spoon */}
      <circle cx={sx(-0.22)} cy={sy(0.68)} r={9} fill="none" stroke="var(--steel)" />
      <circle cx={sx(-0.22)} cy={sy(0.68)} r={3} fill="var(--steel)" />
      <text x={sx(-0.22)} y={sy(0.68) + 20} className="schematic__label" textAnchor="middle">spoon (anywhere)</text>

      {/* robot */}
      <circle cx={X0} cy={Y0} r={26} fill="var(--surface)" stroke="var(--text-2)" strokeWidth={1.4} />
      <circle cx={X0} cy={Y0} r={12} fill="none" stroke="var(--text-3)" />
      <path d={`M ${X0} ${Y0} L ${sx(-0.02)} ${sy(0.26)} L ${sx(-0.05)} ${sy(0.38)}`} fill="none" stroke="var(--text-2)" strokeWidth={7} strokeLinecap="round" opacity={0.35} />
      <rect x={sx(-0.05) - 7} y={sy(0.38) - 5} width={14} height={10} rx={2} fill="var(--accent)" opacity={0.9} />
      <text x={sx(-0.05) - 12} y={sy(0.38) + 4} className="schematic__label" textAnchor="end">wrist camera</text>
      <text x={X0} y={Y0 + 3} className="schematic__label" textAnchor="middle">UR7e</text>

      {/* axes */}
      <g transform={`translate(${16} ${Y0 - 6})`}>
        <line x1={0} y1={0} x2={28} y2={0} stroke="var(--text-3)" markerEnd="url(#hs-arrow)" />
        <line x1={0} y1={0} x2={0} y2={-28} stroke="var(--text-3)" markerEnd="url(#hs-arrow)" />
        <text x={32} y={4} className="schematic__label">x</text>
        <text x={-3} y={-32} className="schematic__label">y</text>
      </g>
      {/* scale bar */}
      <g transform={`translate(${250} ${Y0 - 6})`}>
        <line x1={0} y1={0} x2={0.1 * PX} y2={0} stroke="var(--text-3)" />
        <line x1={0} y1={-3} x2={0} y2={3} stroke="var(--text-3)" />
        <line x1={0.1 * PX} y1={-3} x2={0.1 * PX} y2={3} stroke="var(--text-3)" />
        <text x={0.05 * PX} y={-6} className="schematic__label" textAnchor="middle">10 cm</text>
      </g>
    </svg>
  );
}
