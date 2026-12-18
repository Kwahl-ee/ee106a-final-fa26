// Builds a one-page PDF of the requirements chart from src/content/data/intro.json,
// with a "SAMPLE" watermark, so the PDF viewer has something real to show
// until the team's own chart is exported. No dependencies: it writes PDF syntax
// directly.
//
//   npm run make:sample-pdf
//
// Replace public/assets/documents/requirements-chart-sample.pdf with the final
// chart (or point intro.json's requirements.pdf at a new file) when it exists.
import fs from 'node:fs';
import path from 'node:path';

const intro = JSON.parse(fs.readFileSync('src/content/data/intro.json', 'utf8'));
const meta = JSON.parse(fs.readFileSync('src/content/data/meta.json', 'utf8'));
const req = intro.requirements;
const outFile = path.join('public', req.pdf);

const W = 792; // US Letter, landscape
const H = 612;
const M = 40;
const cols = [
  { key: 'requirement', title: 'Requirement', w: 130 },
  { key: 'kind', title: 'Type', w: 50 },
  { key: 'target', title: 'Target', w: 175 },
  { key: 'approach', title: 'How we meet it', w: 300 },
  { key: 'status', title: 'Status', w: 57 },
];

const esc = (s) => String(s).replace(/\\/g, '\\\\').replace(/\(/g, '\\(').replace(/\)/g, '\\)').replace(/[^\x20-\x7e]/g, (c) => ({ '°': '\\260', '–': '-', '—': '-', '·': '\\267', '’': "'", '“': '"', '”': '"' })[c] ?? '?');

// Helvetica is about 0.5 em wide on average; good enough to wrap a table.
function wrap(text, width, size) {
  const max = Math.floor(width / (size * 0.5));
  const words = String(text).split(/\s+/);
  const lines = [];
  let line = '';
  for (const w of words) {
    if ((line + ' ' + w).trim().length > max) {
      if (line) lines.push(line);
      line = w;
    } else line = (line + ' ' + w).trim();
  }
  if (line) lines.push(line);
  return lines;
}

const ops = [];
const text = (x, y, s, size = 9, font = 'F1', gray = 0.1) =>
  ops.push(`${gray} g BT /${font} ${size} Tf ${x.toFixed(1)} ${y.toFixed(1)} Td (${esc(s)}) Tj ET`);
const line = (x1, y1, x2, y2, gray = 0.75, w = 0.5) =>
  ops.push(`${gray} G ${w} w ${x1} ${y1} m ${x2} ${y2} l S`);

// watermark first, so the table draws over it
ops.push('0.93 g BT /F2 120 Tf 0.8660 0.5 -0.5 0.8660 190 150 Tm (SAMPLE) Tj ET');

text(M, H - M - 4, req.title, 18, 'F2', 0.05);
text(M, H - M - 22, `${meta.siteTitle} - ${meta.courseLine}`, 9, 'F1', 0.35);
text(M, H - M - 36, 'Draft generated from the project content. Replace with the final chart.', 8, 'F1', 0.45);

let y = H - M - 62;
let x = M;
for (const c of cols) {
  text(x + 4, y, c.title.toUpperCase(), 7.5, 'F2', 0.3);
  x += c.w;
}
y -= 8;
line(M, y, W - M, y, 0.2, 0.8);

for (const row of req.rows) {
  const cells = cols.map((c) => wrap(row[c.key], c.w - 8, 8.5));
  const n = Math.max(...cells.map((l) => l.length));
  x = M;
  cols.forEach((c, i) => {
    cells[i].forEach((l, k) => text(x + 4, y - 13 - k * 11, l, 8.5, i === 0 || i === 4 ? 'F2' : 'F1', 0.12));
    x += c.w;
  });
  y -= 13 + n * 11;
  line(M, y, W - M, y);
}

const content = ops.join('\n');
const objects = [
  '<< /Type /Catalog /Pages 2 0 R >>',
  '<< /Type /Pages /Kids [3 0 R] /Count 1 >>',
  `<< /Type /Page /Parent 2 0 R /MediaBox [0 0 ${W} ${H}] /Resources << /Font << /F1 4 0 R /F2 5 0 R >> >> /Contents 6 0 R >>`,
  '<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>',
  '<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold /Encoding /WinAnsiEncoding >>',
  `<< /Length ${Buffer.byteLength(content, 'latin1')} >>\nstream\n${content}\nendstream`,
];

let pdf = '%PDF-1.4\n';
const offsets = [];
objects.forEach((o, i) => {
  offsets.push(Buffer.byteLength(pdf, 'latin1'));
  pdf += `${i + 1} 0 obj\n${o}\nendobj\n`;
});
const xref = Buffer.byteLength(pdf, 'latin1');
pdf += `xref\n0 ${objects.length + 1}\n0000000000 65535 f \n`;
pdf += offsets.map((o) => `${String(o).padStart(10, '0')} 00000 n \n`).join('');
pdf += `trailer\n<< /Size ${objects.length + 1} /Root 1 0 R >>\nstartxref\n${xref}\n%%EOF\n`;

fs.mkdirSync(path.dirname(outFile), { recursive: true });
fs.writeFileSync(outFile, pdf, 'latin1');
console.log(`Wrote ${outFile}`);
