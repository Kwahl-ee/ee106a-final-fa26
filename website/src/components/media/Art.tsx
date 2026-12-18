/**
 * Original technical line drawings used as thumbnails and as stand-ins until
 * real photos are added. All are 240 × 180 and drawn with theme colors.
 */
import type { ArtKey } from '../../content/types';

const S = { fill: 'none', stroke: 'var(--art-line)', strokeWidth: 1.4, strokeLinejoin: 'round', strokeLinecap: 'round' } as const;
const THIN = { ...S, strokeWidth: 0.8, stroke: 'var(--art-dim)' } as const;
const ACC = { ...S, stroke: 'var(--accent)' } as const;

function Grid() {
  const lines = [];
  for (let x = 20; x < 240; x += 20) lines.push(<line key={`x${x}`} x1={x} y1={0} x2={x} y2={180} />);
  for (let y = 20; y < 180; y += 20) lines.push(<line key={`y${y}`} x1={0} y1={y} x2={240} y2={y} />);
  return <g stroke="var(--art-grid)" strokeWidth={0.5}>{lines}</g>;
}

function Dim({ x1, x2, y, label }: { x1: number; x2: number; y: number; label: string }) {
  return (
    <g>
      <line {...THIN} x1={x1} y1={y} x2={x2} y2={y} />
      <line {...THIN} x1={x1} y1={y - 4} x2={x1} y2={y + 4} />
      <line {...THIN} x1={x2} y1={y - 4} x2={x2} y2={y + 4} />
      <text x={(x1 + x2) / 2} y={y - 5} className="art-label" textAnchor="middle">
        {label}
      </text>
    </g>
  );
}

const DRAWINGS: Record<ArtKey, () => JSX.Element> = {
  arm: () => (
    <g>
      <rect {...S} x={40} y={140} width={50} height={14} rx={2} />
      <rect {...S} x={52} y={118} width={26} height={22} rx={3} />
      <path {...S} d="M65 118 L100 62" strokeWidth={10} stroke="var(--art-fill)" />
      <path {...S} d="M65 118 L100 62" />
      <circle {...S} cx={65} cy={118} r={7} />
      <circle {...S} cx={100} cy={62} r={7} />
      <path {...S} d="M100 62 L160 72" strokeWidth={9} stroke="var(--art-fill)" />
      <path {...S} d="M100 62 L160 72" />
      <circle {...S} cx={160} cy={72} r={6} />
      <path {...S} d="M160 72 L168 98" />
      <rect {...S} x={160} y={98} width={18} height={10} rx={2} />
      <path {...ACC} d="M163 108 v12 M175 108 v12" />
      <circle {...THIN} cx={65} cy={118} r={30} strokeDasharray="3 4" />
      <text x={200} y={168} className="art-label">UR7e</text>
    </g>
  ),
  gripper: () => (
    <g>
      <rect {...S} x={95} y={30} width={50} height={40} rx={3} />
      <rect {...S} x={85} y={70} width={70} height={14} rx={2} />
      <path {...S} d="M92 84 v50 h12 v-50 M136 84 v50 h12 v-50" />
      <path {...ACC} d="M104 120 h32" strokeDasharray="3 3" />
      <Dim x1={104} x2={136} y={150} label="stroke" />
    </g>
  ),
  camera: () => (
    <g>
      <rect {...S} x={50} y={70} width={140} height={40} rx={8} />
      <circle {...S} cx={85} cy={90} r={10} />
      <circle {...S} cx={155} cy={90} r={10} />
      <circle {...ACC} cx={120} cy={90} r={7} />
      <path {...THIN} d="M120 110 L70 170 M120 110 L170 170" strokeDasharray="3 4" />
      <text x={120} y={60} className="art-label" textAnchor="middle">RGB-D</text>
    </g>
  ),
  cup: () => (
    <g>
      <path {...S} d="M80 40 h80 l-12 110 h-56 Z" />
      <ellipse {...S} cx={120} cy={40} rx={40} ry={7} />
      <path {...THIN} d="M86 90 h68" />
      <g fill="var(--bead-red)" opacity={0.85}>
        {[96, 108, 120, 132, 144].map((x) => (
          <circle key={x} cx={x} cy={100} r={4.5} />
        ))}
        {[102, 114, 126, 138].map((x) => (
          <circle key={x} cx={x} cy={110} r={4.5} />
        ))}
      </g>
      <Dim x1={80} x2={160} y={22} label="9 cm" />
      <path {...ACC} d="M160 40 l20 -14" strokeDasharray="3 3" />
    </g>
  ),
  shaker: () => (
    <g>
      <path {...S} d="M92 30 h56 l8 120 h-72 Z" />
      <ellipse {...S} cx={120} cy={30} rx={28} ry={5} />
      <path {...THIN} d="M100 45 l-4 90 M140 45 l4 90" />
      <path {...ACC} d="M138 10 L110 120" />
      <circle {...ACC} cx={138} cy={10} r={5} />
      <Dim x1={92} x2={148} y={165} label="8.5 cm" />
    </g>
  ),
  spoon: () => (
    <g>
      <path {...S} d="M60 120 L190 50" />
      <path {...S} d="M64 122 L194 52" />
      <ellipse {...S} cx={48} cy={130} rx={16} ry={9} transform="rotate(-28 48 130)" />
      <circle {...S} cx={198} cy={48} r={7} fill="var(--bead-blue)" fillOpacity={0.6} />
      <text x={186} y={76} className="art-label">tape</text>
      <path {...ACC} d="M100 150 a 30 10 0 1 0 60 0 a 30 10 0 1 0 -60 0" strokeDasharray="4 4" />
    </g>
  ),
  vision: () => (
    <g>
      <rect {...S} x={20} y={20} width={200} height={140} rx={4} />
      <path {...THIN} d="M36 32 L210 40 L204 150 L30 148 Z" stroke="var(--ok)" />
      <circle cx={70} cy={70} r={18} fill="none" stroke="var(--bead-blue)" strokeWidth={1.6} />
      <circle cx={70} cy={70} r={9} fill="var(--bead-blue)" opacity={0.5} />
      <circle cx={150} cy={64} r={18} fill="none" stroke="var(--bead-red)" strokeWidth={1.6} />
      <circle cx={150} cy={64} r={9} fill="var(--bead-red)" opacity={0.5} />
      <circle cx={170} cy={124} r={18} fill="none" stroke="var(--bead-green)" strokeWidth={1.6} />
      <circle cx={170} cy={124} r={9} fill="var(--bead-green)" opacity={0.5} />
      <circle cx={88} cy={122} r={20} fill="none" stroke="var(--accent)" strokeWidth={1.6} />
      <text x={88} y={152} className="art-label" textAnchor="middle">shaker</text>
      <path {...THIN} d="M150 64 h40 M190 64 v-14" />
      <text x={192} y={46} className="art-label">(x, y)</text>
    </g>
  ),
  planning: () => (
    <g>
      {['Find', 'Refine', 'Grip', 'Pour', 'Mix'].map((t, i) => (
        <g key={t}>
          <rect {...(i === 3 ? ACC : S)} x={30} y={20 + i * 30} width={84} height={22} rx={3} />
          <text x={72} y={35 + i * 30} className="art-label" textAnchor="middle">
            {t}
          </text>
          {i < 4 && <path {...THIN} d={`M72 ${42 + i * 30} v8`} />}
        </g>
      ))}
      <circle {...THIN} cx={175} cy={70} r={6} />
      <circle {...THIN} cx={190} cy={120} r={6} />
      <path {...ACC} d="M114 111 C 150 111, 150 70, 169 70" />
      <path {...ACC} d="M181 74 L188 114" strokeDasharray="3 3" />
      <text x={150} y={160} className="art-label">checked path</text>
    </g>
  ),
  execution: () => (
    <g>
      <path {...THIN} d="M20 150 H220 M20 150 V20" />
      <path {...ACC} d="M20 150 C 60 150, 60 60, 100 60 L 150 60 C 190 60, 190 150, 220 150" />
      <path {...S} d="M20 150 C 50 150, 70 100, 120 100 C 170 100, 190 150, 220 150" strokeDasharray="4 4" />
      <text x={100} y={52} className="art-label">cruise</text>
      <text x={24} y={30} className="art-label">q̇</text>
      <text x={204} y={166} className="art-label">t</text>
      <circle {...ACC} cx={100} cy={60} r={2.5} fill="var(--accent)" />
      <circle {...ACC} cx={150} cy={60} r={2.5} fill="var(--accent)" />
    </g>
  ),
  portrait: () => (
    <g>
      <circle {...S} cx={120} cy={72} r={30} />
      <path {...S} d="M58 168 C 62 128, 88 112, 120 112 C 152 112, 178 128, 182 168" />
      <path {...THIN} d="M90 72 h60 M120 42 v60" strokeDasharray="2 4" />
    </g>
  ),
  video: () => (
    <g>
      <rect {...S} x={40} y={40} width={160} height={100} rx={6} />
      <path {...ACC} d="M108 72 L140 90 L108 108 Z" />
      <path {...THIN} d="M40 152 H200" />
      <circle cx={92} cy={152} r={3} fill="var(--accent)" />
    </g>
  ),
  document: () => (
    <g>
      <path {...S} d="M70 20 h70 l30 30 v110 h-100 Z" />
      <path {...S} d="M140 20 v30 h30" />
      {[70, 82, 94, 106, 118, 130].map((y, i) => (
        <path key={y} {...THIN} d={`M84 ${y} h${i % 3 === 2 ? 50 : 72}`} />
      ))}
    </g>
  ),
  chart: () => (
    <g>
      <rect {...S} x={30} y={30} width={180} height={120} rx={3} />
      {[54, 78, 102, 126].map((y) => (
        <path key={y} {...THIN} d={`M30 ${y} H210`} />
      ))}
      <path {...THIN} d="M90 30 V150 M160 30 V150" />
      {[42, 66, 90, 114, 138].map((y, i) => (
        <circle key={y} cx={186} cy={y} r={3.5} fill={i === 3 ? 'var(--bad)' : 'var(--ok)'} />
      ))}
    </g>
  ),
};

export function Art({ name, grid = true, label }: { name: ArtKey; grid?: boolean; label?: string }) {
  const Drawing = DRAWINGS[name] ?? DRAWINGS.document;
  return (
    <svg className="art" viewBox="0 0 240 180" role="img" aria-label={label ?? `${name} illustration`} preserveAspectRatio="xMidYMid meet">
      {grid && <Grid />}
      <Drawing />
    </svg>
  );
}
