/**
 * A generic form for any JSON content: strings, numbers, booleans, nested
 * objects and lists (add, duplicate, delete, move up/down). Field behavior is
 * picked from the key name (see FIELD_HINTS), so new content fields work in
 * the editor without new code.
 */
import { useRef, useState } from 'react';
import { ArrowDown, ArrowUp, ChevronRight, Copy, Plus, Trash2, Upload } from 'lucide-react';
import { assetUrl } from '../content';
import { uploadAsset, type AssetFolder } from './api';

type Json = string | number | boolean | null | Json[] | { [k: string]: Json };

/** Keys whose text is long enough for a multi-line box. */
const MULTILINE = new Set(['bio', 'summary', 'text', 'note', 'caption', 'lead', 'description', 'approach', 'code', 'oneLiner', 'footer', 'short']);
/** Keys that hold file paths and get an upload button. */
const FILE_KEYS: Record<string, string[] | undefined> = {
  src: ['png', 'jpg', 'jpeg', 'webp', 'gif', 'mp4', 'webm'],
  poster: ['png', 'jpg', 'jpeg', 'webp'],
  pdf: ['pdf'],
};
/** Suggested values for enumerated fields. */
const OPTIONS: Record<string, string[]> = {
  kind: ['image', 'gif', 'video', 'youtube', 'art', 'link', 'pdf', 'file', 'github', 'linkedin', 'website', 'docs', 'topic', 'action', 'service', 'tf', 'data'],
  status: ['Met', 'Partial', 'Not met', 'Not attempted'],
  role: ['ours', 'external', 'data'],
  fit: ['cover', 'contain'],
  art: ['arm', 'gripper', 'camera', 'cup', 'shaker', 'spoon', 'vision', 'planning', 'execution', 'portrait', 'video', 'document', 'chart'],
};

function newId(base: string) {
  const stem = base.replace(/-[a-z0-9]{4}$/, '') || 'item';
  return `${stem}-${Math.random().toString(36).slice(2, 6)}`;
}

/** Deep copy with every `id` made new, so duplicates never collide. */
function cloneWithNewIds(value: Json): Json {
  if (Array.isArray(value)) return value.map(cloneWithNewIds);
  if (value && typeof value === 'object') {
    const out: { [k: string]: Json } = {};
    Object.entries(value).forEach(([k, v]) => {
      out[k] = k === 'id' && typeof v === 'string' ? newId(v) : cloneWithNewIds(v);
    });
    return out;
  }
  return value;
}

/** An emptied copy of an existing entry, used as the template for "Add". */
function blankLike(value: Json): Json {
  if (Array.isArray(value)) return [];
  if (value && typeof value === 'object') {
    const out: { [k: string]: Json } = {};
    Object.entries(value).forEach(([k, v]) => {
      if (k === 'id' && typeof v === 'string') out[k] = newId(v);
      else if (k === 'kind' || k === 'role' || k === 'status' || k === 'fit' || k === 'art') out[k] = v;
      else out[k] = blankLike(v);
    });
    return out;
  }
  if (typeof value === 'string') return '';
  if (typeof value === 'number') return 0;
  if (typeof value === 'boolean') return false;
  return null;
}

function itemLabel(v: Json, i: number): string {
  if (v && typeof v === 'object' && !Array.isArray(v)) {
    const o = v as Record<string, Json>;
    const label = o.title ?? o.name ?? o.label ?? o.requirement ?? o.heading ?? o.alt ?? o.value ?? o.id;
    if (typeof label === 'string' && label) return label;
  }
  if (typeof v === 'string') return v.length > 70 ? `${v.slice(0, 70)}…` : v || '(empty)';
  return `Item ${i + 1}`;
}

function humanize(key: string) {
  return key.replace(/([a-z])([A-Z])/g, '$1 $2').replace(/^./, (c) => c.toUpperCase());
}

interface Props {
  value: Json;
  onChange: (v: Json) => void;
  name: string;
  path: string;
  folder: AssetFolder;
  depth?: number;
}

export function ObjectEditor({ value, onChange, name, path, folder, depth = 0 }: Props) {
  if (Array.isArray(value)) return <ListField value={value} onChange={onChange} name={name} path={path} folder={folder} depth={depth} />;
  if (value && typeof value === 'object') {
    const entries = Object.entries(value);
    const body = (
      <div className="oe-fields">
        {entries.map(([k, v]) => (
          <ObjectEditor
            key={k}
            name={k}
            path={`${path}.${k}`}
            value={v}
            folder={folder}
            depth={depth + 1}
            onChange={(nv) => onChange({ ...(value as Record<string, Json>), [k]: nv })}
          />
        ))}
      </div>
    );
    if (depth === 0) return body;
    return (
      <details className="oe-group" open={depth < 2}>
        <summary>
          <ChevronRight size={14} className="oe-caret" aria-hidden /> {humanize(name)}
        </summary>
        {body}
      </details>
    );
  }
  return <ScalarField value={value} onChange={onChange} name={name} path={path} folder={folder} />;
}

function ScalarField({ value, onChange, name, path, folder }: Omit<Props, 'depth'>) {
  const id = `oe-${path.replace(/[^a-z0-9]/gi, '-')}`;
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const fileRef = useRef<HTMLInputElement>(null);

  if (typeof value === 'boolean') {
    return (
      <label className="oe-check" htmlFor={id}>
        <input id={id} type="checkbox" checked={value} onChange={(e) => onChange(e.target.checked)} /> {humanize(name)}
      </label>
    );
  }
  if (typeof value === 'number') {
    return (
      <label className="field" htmlFor={id}>
        <span className="field__label">{humanize(name)}</span>
        <input id={id} type="number" value={value} step="any" onChange={(e) => onChange(e.target.value === '' ? 0 : Number(e.target.value))} />
      </label>
    );
  }

  const text = typeof value === 'string' ? value : '';
  const fileTypes = FILE_KEYS[name] ?? (name === 'href' || name === 'data' ? undefined : null);
  const showUpload = name in FILE_KEYS || name === 'href';
  const options = OPTIONS[name];
  const multiline = MULTILINE.has(name) || text.length > 90 || /\.(paragraphs|bullets|contributions)\[/.test(path);
  const listId = options ? `${id}-list` : undefined;
  const isImage = /\.(png|jpe?g|webp|gif)$/i.test(text);

  const onFile = async (file: File | undefined) => {
    if (!file) return;
    setBusy(true);
    setError(null);
    try {
      const target: AssetFolder = file.name.toLowerCase().endsWith('.pdf') ? 'documents' : folder;
      onChange(await uploadAsset(file, target, fileTypes ?? undefined));
    } catch (e) {
      setError(e instanceof Error ? e.message : 'Upload failed.');
    } finally {
      setBusy(false);
      if (fileRef.current) fileRef.current.value = '';
    }
  };

  return (
    <div className="field">
      <label className="field__label" htmlFor={id}>
        {humanize(name)}
      </label>
      <div className="oe-row">
        {multiline ? (
          <textarea id={id} value={text} rows={Math.min(8, Math.max(2, Math.ceil(text.length / 80)))} onChange={(e) => onChange(e.target.value)} />
        ) : (
          <input id={id} type="text" value={text} list={listId} onChange={(e) => onChange(e.target.value)} spellCheck={!showUpload} />
        )}
        {showUpload && (
          <>
            <button type="button" className="btn btn--ghost btn--sm" onClick={() => fileRef.current?.click()} disabled={busy}>
              <Upload size={13} /> {busy ? 'Uploading…' : 'Upload'}
            </button>
            <input
              ref={fileRef}
              type="file"
              hidden
              accept={(fileTypes ?? ['png', 'jpg', 'jpeg', 'webp', 'gif', 'mp4', 'webm', 'pdf']).map((t) => `.${t}`).join(',')}
              onChange={(e) => void onFile(e.target.files?.[0])}
            />
          </>
        )}
      </div>
      {options && (
        <datalist id={listId}>
          {options.map((o) => (
            <option key={o} value={o} />
          ))}
        </datalist>
      )}
      {isImage && text.startsWith('assets/') && <img className="oe-thumb" src={assetUrl(text)} alt="" />}
      {error && <p className="oe-error">{error}</p>}
    </div>
  );
}

function ListField({ value, onChange, name, path, folder, depth = 0 }: Props & { value: Json[] }) {
  const move = (i: number, d: -1 | 1) => {
    const j = i + d;
    if (j < 0 || j >= value.length) return;
    const next = [...value];
    [next[i], next[j]] = [next[j], next[i]];
    onChange(next);
  };
  const add = () => {
    // A new entry copies the shape of the last one; an empty list gets text.
    const template = value.length ? blankLike(value[value.length - 1]) : '';
    onChange([...value, template]);
  };
  const isStrings = value.every((v) => typeof v === 'string');

  return (
    <details className="oe-group oe-list" open={depth < 2}>
      <summary>
        <ChevronRight size={14} className="oe-caret" aria-hidden /> {humanize(name)} <span className="oe-count mono">{value.length}</span>
      </summary>
      <ol className="oe-items">
        {value.map((item, i) => (
          <li key={i} className="oe-item">
            <div className="oe-item__bar">
              <span className="oe-item__label">{itemLabel(item, i)}</span>
              <span className="oe-item__tools">
                <button type="button" className="icon-btn icon-btn--sm" onClick={() => move(i, -1)} disabled={i === 0} aria-label="Move up">
                  <ArrowUp size={13} />
                </button>
                <button type="button" className="icon-btn icon-btn--sm" onClick={() => move(i, 1)} disabled={i === value.length - 1} aria-label="Move down">
                  <ArrowDown size={13} />
                </button>
                <button type="button" className="icon-btn icon-btn--sm" onClick={() => onChange([...value.slice(0, i + 1), cloneWithNewIds(item), ...value.slice(i + 1)])} aria-label="Duplicate">
                  <Copy size={13} />
                </button>
                <button
                  type="button"
                  className="icon-btn icon-btn--sm icon-btn--danger"
                  onClick={() => {
                    if (window.confirm(`Remove "${itemLabel(item, i)}"?`)) onChange(value.filter((_, j) => j !== i));
                  }}
                  aria-label="Remove"
                >
                  <Trash2 size={13} />
                </button>
              </span>
            </div>
            {isStrings ? (
              <ScalarField name={name} path={`${path}[${i}]`} value={item} folder={folder} onChange={(nv) => onChange(value.map((v, j) => (j === i ? nv : v)))} />
            ) : (
              <ObjectEditor name={name} path={`${path}[${i}]`} value={item} folder={folder} depth={0} onChange={(nv) => onChange(value.map((v, j) => (j === i ? nv : v)))} />
            )}
          </li>
        ))}
      </ol>
      <button type="button" className="btn btn--ghost btn--sm" onClick={add}>
        <Plus size={13} /> Add
      </button>
    </details>
  );
}

export type { Json };
