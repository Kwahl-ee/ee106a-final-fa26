/**
 * Developer Mode. Loaded only by the dev server (see App.tsx); the production
 * build contains none of this file.
 *
 * Edits change a draft held in memory; the page re-renders from it at once.
 * Save writes the changed sections to src/content/data/*.json through the
 * dev-only endpoint, so they are in the files after a restart and in the
 * next build. Discard returns to the last saved state.
 */
import { useEffect, useMemo, useRef, useState, type ReactNode } from 'react';
import { Download, Eye, EyeOff, FileUp, LogOut, RotateCcw, Save, Settings2 } from 'lucide-react';
import type { Portfolio, SectionKey } from '../content/types';
import { SECTIONS } from '../content';
import { usePortfolio } from '../state/PortfolioContext';
import { EditorBridge, type EditorActions } from '../state/editorBridge';
import { useModal } from '../components/modal/ModalProvider';
import { ObjectEditor, type Json } from './ObjectEditor';
import { saveSections, type AssetFolder } from './api';
import { findMissingAssets, parseImport, validatePortfolio, type Issue } from './validate';
import '../styles/editor.css';

const FOLDER: Record<SectionKey, AssetFolder> = {
  meta: 'uploads',
  intro: 'intro',
  design: 'design',
  implementation: 'implementation',
  results: 'results',
  conclusion: 'uploads',
  team: 'team',
  appendix: 'appendix',
};

function labelOf(key: SectionKey) {
  return key === 'meta' ? 'Site settings' : (SECTIONS.find((s) => s.key === key)?.label ?? key);
}

/** The form inside a section's edit modal. Reads and writes the live draft. */
function SectionForm({ sectionKey }: { sectionKey: SectionKey }) {
  const { data, saved, setSection } = usePortfolio();
  const value = data[sectionKey] as unknown as Json;
  const changed = JSON.stringify(data[sectionKey]) !== JSON.stringify(saved[sectionKey]);
  return (
    <div className="oe">
      <p className="oe-hint">
        Changes show on the page behind this window as you type. They are kept in the draft until you press <strong>Save</strong> in the
        Developer Mode bar. {changed && <span className="oe-dirty">This section has unsaved changes.</span>}
      </p>
      <ObjectEditor
        name={sectionKey}
        path={sectionKey}
        value={value}
        folder={FOLDER[sectionKey]}
        onChange={(v) => setSection(sectionKey, v as unknown as Portfolio[typeof sectionKey])}
      />
      {changed && (
        <button type="button" className="btn btn--ghost btn--sm" onClick={() => setSection(sectionKey, saved[sectionKey])}>
          <RotateCcw size={13} /> Undo changes in this section
        </button>
      )}
    </div>
  );
}

function IssueList({ issues }: { issues: Issue[] }) {
  return (
    <ul className="issues">
      {issues.map((i, n) => (
        <li key={n} className={`issues__item issues__item--${i.level}`}>
          <span className="mono">{i.where}</span> {i.message}
        </li>
      ))}
    </ul>
  );
}

function EditorBar() {
  const { data, dirty, editor, setEditor, markSaved, discard, replaceAll } = usePortfolio();
  const modal = useModal();
  const [status, setStatus] = useState<{ tone: 'ok' | 'bad' | 'info'; text: string } | null>(null);
  const [saving, setSaving] = useState(false);
  const importRef = useRef<HTMLInputElement>(null);

  useEffect(() => {
    if (!status || status.tone === 'bad') return;
    const t = window.setTimeout(() => setStatus(null), 4000);
    return () => window.clearTimeout(t);
  }, [status]);

  const save = async () => {
    const issues = validatePortfolio(data);
    const errors = issues.filter((i) => i.level === 'error');
    if (errors.length) {
      setStatus({ tone: 'bad', text: `Not saved: ${errors.length} problem${errors.length > 1 ? 's' : ''}.` });
      modal.open({ title: 'Fix these before saving', kicker: 'Validation', size: 'md', render: () => <IssueList issues={issues} /> });
      return;
    }
    setSaving(true);
    try {
      await saveSections(data, dirty);
      markSaved(data);
      setStatus({ tone: 'ok', text: `Saved ${dirty.map(labelOf).join(', ')}.` });
      const missing = await findMissingAssets(data);
      if (missing.length) setStatus({ tone: 'info', text: `Saved. ${missing.length} file path(s) do not resolve; see Check.` });
    } catch (e) {
      setStatus({ tone: 'bad', text: `Save failed: ${e instanceof Error ? e.message : 'unknown error'}` });
    } finally {
      setSaving(false);
    }
  };

  const check = async () => {
    const issues = [...validatePortfolio(data), ...(await findMissingAssets(data))];
    modal.open({
      title: issues.length ? `${issues.length} note${issues.length > 1 ? 's' : ''}` : 'No problems found',
      kicker: 'Check',
      size: 'md',
      render: () => (issues.length ? <IssueList issues={issues} /> : <p>Every id is unique, every path is valid and every asset file exists.</p>),
    });
  };

  const exportJson = () => {
    const blob = new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `portfolio-content-${new Date().toISOString().slice(0, 10)}.json`;
    a.click();
    URL.revokeObjectURL(a.href);
  };

  const importJson = async (file: File | undefined) => {
    if (!file) return;
    if (file.size > 2 * 1024 * 1024) return setStatus({ tone: 'bad', text: 'Import file is larger than 2 MB.' });
    try {
      const next = parseImport(await file.text());
      const errors = validatePortfolio(next).filter((i) => i.level === 'error');
      if (errors.length) throw new Error(`${errors.length} problem(s), e.g. ${errors[0].where}: ${errors[0].message}`);
      replaceAll(next);
      setStatus({ tone: 'info', text: 'Imported into the draft. Review, then Save to keep it.' });
    } catch (e) {
      setStatus({ tone: 'bad', text: `Import failed: ${e instanceof Error ? e.message : 'unknown error'}` });
    } finally {
      if (importRef.current) importRef.current.value = '';
    }
  };

  const exit = () => {
    if (dirty.length && !window.confirm('Leave Developer Mode? Unsaved changes stay in the draft until you reload.')) return;
    setEditor({ enabled: false, preview: false });
  };

  return (
    <div className="editor-bar" role="region" aria-label="Developer Mode">
      <div className="editor-bar__inner">
        <span className="editor-bar__state mono">
          <span className={`editor-bar__dot${dirty.length ? ' is-dirty' : ''}`} aria-hidden />
          Developer Mode {editor.preview ? '· preview' : ''}
          {dirty.length > 0 ? ` · ${dirty.length} unsaved` : ' · saved'}
        </span>
        {status && <span className={`editor-bar__status editor-bar__status--${status.tone}`} role="status">{status.text}</span>}
        <span className="editor-bar__spacer" />
        <button type="button" className="btn btn--primary btn--sm" onClick={() => void save()} disabled={!dirty.length || saving}>
          <Save size={13} /> {saving ? 'Saving…' : 'Save'}
        </button>
        <button
          type="button"
          className="btn btn--ghost btn--sm"
          disabled={!dirty.length}
          onClick={() => window.confirm('Discard all unsaved changes?') && discard()}
        >
          <RotateCcw size={13} /> Discard
        </button>
        <button type="button" className="btn btn--ghost btn--sm" onClick={() => setEditor({ preview: !editor.preview })} aria-pressed={editor.preview}>
          {editor.preview ? <EyeOff size={13} /> : <Eye size={13} />} {editor.preview ? 'Edit' : 'Preview'}
        </button>
        <button
          type="button"
          className="btn btn--ghost btn--sm"
          onClick={() => modal.open({ title: 'Site settings', kicker: 'Edit · meta.json', size: 'lg', render: () => <SectionForm sectionKey="meta" /> })}
        >
          <Settings2 size={13} /> Site
        </button>
        <button type="button" className="btn btn--ghost btn--sm" onClick={() => void check()}>
          Check
        </button>
        <button type="button" className="btn btn--ghost btn--sm" onClick={exportJson}>
          <Download size={13} /> Export
        </button>
        <button type="button" className="btn btn--ghost btn--sm" onClick={() => importRef.current?.click()}>
          <FileUp size={13} /> Import
        </button>
        <input ref={importRef} type="file" accept=".json,application/json" hidden onChange={(e) => void importJson(e.target.files?.[0])} />
        <button type="button" className="btn btn--ghost btn--sm" onClick={exit}>
          <LogOut size={13} /> Exit
        </button>
      </div>
    </div>
  );
}

export default function EditorRoot({ children }: { children: ReactNode }) {
  const { editor, dirty } = usePortfolio();
  const modal = useModal();

  // Warn before closing the tab with unsaved edits.
  useEffect(() => {
    if (!dirty.length) return;
    const onUnload = (e: BeforeUnloadEvent) => {
      e.preventDefault();
      e.returnValue = '';
    };
    window.addEventListener('beforeunload', onUnload);
    return () => window.removeEventListener('beforeunload', onUnload);
  }, [dirty.length]);

  const actions = useMemo<EditorActions>(
    () => ({
      editSection: (key) =>
        modal.open({
          title: `Edit ${labelOf(key)}`,
          kicker: `content/data/${key}.json`,
          size: 'lg',
          render: () => <SectionForm sectionKey={key} />,
        }),
    }),
    [modal],
  );

  return (
    <EditorBridge.Provider value={actions}>
      <div className={editor.enabled ? 'has-editor-bar' : undefined}>{children}</div>
      {editor.enabled && <EditorBar />}
    </EditorBridge.Provider>
  );
}
