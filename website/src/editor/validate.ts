/**
 * Checks run before saving or importing. Errors block the save; warnings are
 * shown but allowed (e.g. a placeholder with an empty link).
 */
import type { Portfolio, SectionKey } from '../content/types';

export interface Issue {
  level: 'error' | 'warning';
  where: string;
  message: string;
}

const SECTION_KEYS: SectionKey[] = ['meta', 'intro', 'design', 'implementation', 'results', 'conclusion', 'team', 'appendix'];
const PATH_FIELDS = new Set(['src', 'poster', 'pdf', 'data']);
const ID_RE = /^[a-z0-9][a-z0-9-]*$/;

function walk(value: unknown, path: string, visit: (key: string, v: unknown, path: string, parent: Record<string, unknown>) => void) {
  if (Array.isArray(value)) value.forEach((v, i) => walk(v, `${path}[${i}]`, visit));
  else if (value && typeof value === 'object') {
    const obj = value as Record<string, unknown>;
    Object.entries(obj).forEach(([k, v]) => {
      visit(k, v, `${path}.${k}`, obj);
      walk(v, `${path}.${k}`, visit);
    });
  }
}

export function validatePortfolio(data: Portfolio): Issue[] {
  const issues: Issue[] = [];
  const seen = new Map<string, string>();

  for (const key of SECTION_KEYS) {
    if (!data[key] || typeof data[key] !== 'object') {
      issues.push({ level: 'error', where: key, message: 'Section is missing.' });
      continue;
    }
    walk(data[key], key, (k, v, path, parent) => {
      if (k === 'id') {
        if (typeof v !== 'string' || !ID_RE.test(v)) {
          issues.push({ level: 'error', where: path, message: 'Ids must be lowercase letters, digits and dashes.' });
        } else if (seen.has(v)) {
          issues.push({ level: 'error', where: path, message: `Id "${v}" is also used at ${seen.get(v)}.` });
        } else seen.set(v, path);
      }
      if (PATH_FIELDS.has(k) && typeof v === 'string' && v) {
        if (!/^(assets\/|https:\/\/)/.test(v) || v.includes('..')) {
          issues.push({ level: 'error', where: path, message: 'File paths must start with "assets/" (or be an https:// URL).' });
        }
      }
      if (k === 'href' && typeof v === 'string') {
        if (!v && !parent.placeholder) issues.push({ level: 'warning', where: path, message: 'Empty link (mark the entry as placeholder or add a URL).' });
        if (v && !/^(https:\/\/|http:\/\/|mailto:|repo:|repo-tree:|assets\/)/.test(v)) {
          issues.push({ level: 'error', where: path, message: 'Links must be https://, repo:, repo-tree: or assets/ paths.' });
        }
        if (/^javascript:/i.test(v)) issues.push({ level: 'error', where: path, message: 'Script links are not allowed.' });
      }
      if (k === 'youtubeId' && typeof v === 'string' && v && !/^[A-Za-z0-9_-]{11}$/.test(v)) {
        issues.push({ level: 'error', where: path, message: 'A YouTube id is the 11 characters after "v=".' });
      }
      if ((k === 'title' || k === 'name') && v === '') {
        issues.push({ level: 'warning', where: path, message: 'Empty title.' });
      }
    });
  }
  return issues;
}

/** Shape check for an imported file before it replaces the draft. */
export function parseImport(text: string): Portfolio {
  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch {
    throw new Error('That file is not valid JSON.');
  }
  if (!parsed || typeof parsed !== 'object') throw new Error('Expected an object with the site sections.');
  const obj = parsed as Record<string, unknown>;
  const missing = SECTION_KEYS.filter((k) => !obj[k] || typeof obj[k] !== 'object');
  if (missing.length) throw new Error(`The file is missing: ${missing.join(', ')}.`);
  const extra = Object.keys(obj).filter((k) => !SECTION_KEYS.includes(k as SectionKey));
  if (extra.length) throw new Error(`Unknown sections in file: ${extra.join(', ')}.`);
  return obj as unknown as Portfolio;
}

/** Warns about asset paths that do not resolve on the dev server. */
export async function findMissingAssets(data: Portfolio): Promise<Issue[]> {
  const paths = new Map<string, string>();
  walk(data, 'site', (k, v, path) => {
    if ((PATH_FIELDS.has(k) || k === 'href') && typeof v === 'string' && v.startsWith('assets/')) paths.set(v, path);
  });
  const issues: Issue[] = [];
  await Promise.all(
    [...paths].map(async ([p, where]) => {
      try {
        const res = await fetch(`${import.meta.env.BASE_URL}${p}`, { method: 'HEAD' });
        const type = res.headers.get('content-type') ?? '';
        if (!res.ok || type.startsWith('text/html')) issues.push({ level: 'warning', where, message: `File not found: ${p}` });
      } catch {
        issues.push({ level: 'warning', where, message: `Could not check ${p}` });
      }
    }),
  );
  return issues;
}
