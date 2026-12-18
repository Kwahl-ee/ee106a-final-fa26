/**
 * Client for the development-only save/upload endpoints served by
 * dev/portfolio-editor-plugin.ts. These URLs do not exist in the built site.
 */
import type { Portfolio, SectionKey } from '../content/types';

const HEADERS = { 'X-Portfolio-Editor': '1' };

export const UPLOAD_RULES: Record<string, { maxMb: number; label: string }> = {
  png: { maxMb: 15, label: 'image' },
  jpg: { maxMb: 15, label: 'image' },
  jpeg: { maxMb: 15, label: 'image' },
  webp: { maxMb: 15, label: 'image' },
  gif: { maxMb: 30, label: 'GIF' },
  mp4: { maxMb: 150, label: 'video' },
  webm: { maxMb: 150, label: 'video' },
  pdf: { maxMb: 40, label: 'PDF' },
};

export type AssetFolder = 'intro' | 'design' | 'implementation' | 'results' | 'team' | 'appendix' | 'documents' | 'uploads';

async function readError(res: Response): Promise<string> {
  try {
    const body = (await res.json()) as { error?: string };
    return body.error ?? `HTTP ${res.status}`;
  } catch {
    return `HTTP ${res.status}`;
  }
}

export async function saveSections(data: Portfolio, keys: SectionKey[]): Promise<void> {
  const files: Partial<Record<SectionKey, unknown>> = {};
  keys.forEach((k) => (files[k] = data[k]));
  const res = await fetch('/__portfolio/save', {
    method: 'POST',
    headers: { ...HEADERS, 'Content-Type': 'application/json' },
    body: JSON.stringify({ files }),
  });
  if (!res.ok) throw new Error(await readError(res));
}

/** Checks the file in the browser first, then uploads; returns "assets/<folder>/<name>". */
export async function uploadAsset(file: File, folder: AssetFolder, accept?: string[]): Promise<string> {
  const ext = file.name.split('.').pop()?.toLowerCase() ?? '';
  const rule = UPLOAD_RULES[ext];
  if (!rule || (accept && !accept.includes(ext))) {
    const allowed = (accept ?? Object.keys(UPLOAD_RULES)).join(', ');
    throw new Error(`".${ext}" files are not allowed here. Use: ${allowed}.`);
  }
  if (file.size > rule.maxMb * 1024 * 1024) {
    throw new Error(`That ${rule.label} is ${(file.size / 1048576).toFixed(1)} MB; the limit is ${rule.maxMb} MB.`);
  }
  const url = `/__portfolio/upload?category=${encodeURIComponent(folder)}&filename=${encodeURIComponent(file.name)}`;
  const res = await fetch(url, { method: 'POST', headers: { ...HEADERS, 'Content-Type': 'application/octet-stream' }, body: file });
  if (!res.ok) throw new Error(await readError(res));
  const body = (await res.json()) as { path: string };
  return body.path;
}
