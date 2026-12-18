/**
 * Development-only file saving for Developer Mode.
 *
 * Adds two endpoints to the Vite dev server (never to the production build,
 * because of `apply: 'serve'`):
 *
 *   POST /__portfolio/save    body: { files: { <section>: <json object> } }
 *        Writes src/content/data/<section>.json for known section names only.
 *
 *   POST /__portfolio/upload?category=<dir>&filename=<name>   body: raw bytes
 *        Writes public/assets/<dir>/<safe name> for known asset folders and
 *        allowed file types only, and returns { path: "assets/<dir>/<name>" }.
 *
 * Every request must come from the loopback interface, carry a localhost Host
 * header, a same-origin Origin header (if any), and the custom header
 * `X-Portfolio-Editor: 1`. A custom header forces a CORS preflight from any
 * other website, which this server never answers, so a page on the internet
 * cannot write to your project while the dev server runs.
 */
import fs from 'node:fs';
import path from 'node:path';
import type { IncomingMessage, ServerResponse } from 'node:http';
import type { Plugin } from 'vite';

const SECTION_FILES = [
  'meta',
  'intro',
  'design',
  'implementation',
  'results',
  'conclusion',
  'team',
  'appendix',
] as const;

const ASSET_DIRS = [
  'intro',
  'design',
  'implementation',
  'results',
  'team',
  'appendix',
  'documents',
  'uploads',
] as const;

/** Allowed upload types and their size limits in bytes. SVG is left out on purpose: it can carry scripts. */
const UPLOAD_TYPES: Record<string, number> = {
  '.png': 15e6,
  '.jpg': 15e6,
  '.jpeg': 15e6,
  '.webp': 15e6,
  '.gif': 30e6,
  '.mp4': 150e6,
  '.webm': 150e6,
  '.pdf': 40e6,
};

const MAX_JSON_BYTES = 2e6;

function isLoopback(req: IncomingMessage): boolean {
  const addr = req.socket.remoteAddress ?? '';
  return addr === '127.0.0.1' || addr === '::1' || addr === '::ffff:127.0.0.1';
}

function isLocalHostHeader(value: string | undefined): boolean {
  if (!value) return false;
  const host = value.replace(/:\d+$/, '').replace(/^\[|\]$/g, '');
  return host === 'localhost' || host === '127.0.0.1' || host === '::1';
}

function checkRequest(req: IncomingMessage): string | null {
  if (req.method !== 'POST') return 'Only POST is allowed.';
  if (!isLoopback(req)) return 'Requests must come from this computer.';
  if (!isLocalHostHeader(req.headers.host)) return 'Bad Host header.';
  const origin = req.headers.origin;
  if (origin) {
    try {
      if (!isLocalHostHeader(new URL(origin).host)) return 'Cross-origin request refused.';
    } catch {
      return 'Bad Origin header.';
    }
  }
  if (req.headers['x-portfolio-editor'] !== '1') return 'Missing editor header.';
  return null;
}

function readBody(req: IncomingMessage, limit: number): Promise<Buffer> {
  return new Promise((resolve, reject) => {
    const chunks: Buffer[] = [];
    let size = 0;
    req.on('data', (chunk: Buffer) => {
      size += chunk.length;
      if (size > limit) {
        reject(new Error(`File is larger than ${Math.round(limit / 1e6)} MB.`));
        req.destroy();
        return;
      }
      chunks.push(chunk);
    });
    req.on('end', () => resolve(Buffer.concat(chunks)));
    req.on('error', reject);
  });
}

function send(res: ServerResponse, status: number, body: unknown) {
  res.statusCode = status;
  res.setHeader('Content-Type', 'application/json');
  res.end(JSON.stringify(body));
}

/** Lower-case, hyphenated, no path parts: "My Photo (1).JPG" -> "my-photo-1.jpg". */
function safeFileName(name: string): { base: string; ext: string } | null {
  const ext = path.extname(name).toLowerCase();
  const base = path
    .basename(name, path.extname(name))
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '-')
    .replace(/^-+|-+$/g, '')
    .slice(0, 60);
  if (!base || !(ext in UPLOAD_TYPES)) return null;
  return { base, ext };
}

/** Resolve `child` under `root` and refuse anything that escapes it. */
function inside(root: string, child: string): string | null {
  const full = path.resolve(root, child);
  const rel = path.relative(root, full);
  if (rel.startsWith('..') || path.isAbsolute(rel)) return null;
  return full;
}

export function portfolioEditorPlugin(): Plugin {
  let root = process.cwd();
  /** Files this plugin just wrote: their change must not reload the page under the editor. */
  const justWritten = new Map<string, number>();

  return {
    name: 'portfolio-editor',
    apply: 'serve',
    configResolved(config) {
      root = config.root;
    },
    handleHotUpdate(ctx) {
      const writtenAt = justWritten.get(path.resolve(ctx.file));
      if (writtenAt && Date.now() - writtenAt < 5000) return [];
      return undefined;
    },
    configureServer(server) {
      const dataDir = path.join(root, 'src', 'content', 'data');
      const assetsDir = path.join(root, 'public', 'assets');

      server.middlewares.use('/__portfolio/save', async (req, res) => {
        const refusal = checkRequest(req);
        if (refusal) return send(res, 403, { error: refusal });
        try {
          const raw = await readBody(req, MAX_JSON_BYTES);
          const parsed = JSON.parse(raw.toString('utf8')) as { files?: Record<string, unknown> };
          const files = parsed.files;
          if (!files || typeof files !== 'object') return send(res, 400, { error: 'Expected { files }.' });

          const names = Object.keys(files);
          for (const name of names) {
            if (!(SECTION_FILES as readonly string[]).includes(name)) {
              return send(res, 400, { error: `Unknown content file "${name}".` });
            }
            const value = files[name];
            if (!value || typeof value !== 'object' || Array.isArray(value)) {
              return send(res, 400, { error: `"${name}" must be a JSON object.` });
            }
          }
          for (const name of names) {
            const target = inside(dataDir, `${name}.json`);
            if (!target) return send(res, 400, { error: 'Bad destination.' });
            justWritten.set(path.resolve(target), Date.now());
            fs.writeFileSync(target, JSON.stringify(files[name], null, 2) + '\n', 'utf8');
          }
          send(res, 200, { saved: names });
        } catch (err) {
          send(res, 400, { error: err instanceof Error ? err.message : 'Could not save.' });
        }
      });

      server.middlewares.use('/__portfolio/upload', async (req, res) => {
        const refusal = checkRequest(req);
        if (refusal) return send(res, 403, { error: refusal });
        try {
          const url = new URL(req.url ?? '', 'http://localhost');
          const category = url.searchParams.get('category') ?? 'uploads';
          const fileName = url.searchParams.get('filename') ?? '';
          if (!(ASSET_DIRS as readonly string[]).includes(category)) {
            return send(res, 400, { error: `Unknown asset folder "${category}".` });
          }
          const safe = safeFileName(fileName);
          if (!safe) {
            return send(res, 400, {
              error: `Unsupported file type. Allowed: ${Object.keys(UPLOAD_TYPES).join(', ')}`,
            });
          }
          const body = await readBody(req, UPLOAD_TYPES[safe.ext]);
          if (body.length === 0) return send(res, 400, { error: 'Empty file.' });

          const dir = inside(assetsDir, category);
          if (!dir) return send(res, 400, { error: 'Bad destination.' });
          fs.mkdirSync(dir, { recursive: true });
          // Never overwrite: add -2, -3, ... until the name is free.
          let name = `${safe.base}${safe.ext}`;
          for (let i = 2; fs.existsSync(path.join(dir, name)); i++) name = `${safe.base}-${i}${safe.ext}`;
          const target = inside(dir, name);
          if (!target) return send(res, 400, { error: 'Bad destination.' });
          fs.writeFileSync(target, body);
          send(res, 200, { path: `assets/${category}/${name}`, bytes: body.length });
        } catch (err) {
          send(res, 400, { error: err instanceof Error ? err.message : 'Upload failed.' });
        }
      });
    },
  };
}
