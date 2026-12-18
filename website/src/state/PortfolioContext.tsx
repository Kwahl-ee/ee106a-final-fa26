/**
 * Holds the portfolio content the page renders.
 *
 * Visitors always see the content bundled at build time. In local Developer
 * Mode the editor swaps in a draft through `setSection`, and the page
 * re-renders from it immediately; nothing is permanent until the editor saves.
 */
import { createContext, useCallback, useContext, useMemo, useState, type ReactNode } from 'react';
import { initialPortfolio } from '../content';
import type { Portfolio, SectionKey } from '../content/types';

export interface EditorUiState {
  /** Developer Mode is on (local dev server only). */
  enabled: boolean;
  /** Edit chrome hidden to preview what visitors see. */
  preview: boolean;
}

interface PortfolioContextValue {
  data: Portfolio;
  saved: Portfolio;
  setSection: <K extends SectionKey>(key: K, value: Portfolio[K]) => void;
  replaceAll: (next: Portfolio) => void;
  markSaved: (next: Portfolio) => void;
  discard: () => void;
  dirty: SectionKey[];
  editor: EditorUiState;
  setEditor: (next: Partial<EditorUiState>) => void;
  /** True while edit icons should be drawn. */
  editing: boolean;
}

const Ctx = createContext<PortfolioContextValue | null>(null);

export function PortfolioProvider({ children }: { children: ReactNode }) {
  const [saved, setSaved] = useState<Portfolio>(initialPortfolio);
  const [data, setData] = useState<Portfolio>(initialPortfolio);
  const [editor, setEditorState] = useState<EditorUiState>({ enabled: false, preview: false });

  const setSection = useCallback(<K extends SectionKey>(key: K, value: Portfolio[K]) => {
    setData((prev) => ({ ...prev, [key]: value }));
  }, []);

  const value = useMemo<PortfolioContextValue>(() => {
    const dirty = (Object.keys(data) as SectionKey[]).filter(
      (k) => JSON.stringify(data[k]) !== JSON.stringify(saved[k]),
    );
    return {
      data,
      saved,
      setSection,
      replaceAll: (next) => setData(next),
      markSaved: (next) => {
        setSaved(next);
        setData(next);
      },
      discard: () => setData(saved),
      dirty,
      editor,
      setEditor: (next) => setEditorState((prev) => ({ ...prev, ...next })),
      editing: editor.enabled && !editor.preview,
    };
  }, [data, saved, editor, setSection]);

  return <Ctx.Provider value={value}>{children}</Ctx.Provider>;
}

export function usePortfolio(): PortfolioContextValue {
  const value = useContext(Ctx);
  if (!value) throw new Error('usePortfolio must be used inside PortfolioProvider');
  return value;
}

/**
 * Filters out placeholder entries when meta.showPlaceholders is false, and
 * says whether "Draft"/"Sample" tags should be drawn.
 */
export function usePlaceholders() {
  const { data } = usePortfolio();
  const show = data.meta.showPlaceholders;
  return useMemo(
    () => ({
      show,
      visible: <T extends { placeholder?: boolean }>(items: T[]): T[] =>
        show ? items : items.filter((i) => !i.placeholder),
    }),
    [show],
  );
}
