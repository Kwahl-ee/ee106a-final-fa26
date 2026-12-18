/**
 * One modal system for the whole site.
 *
 *   const modal = useModal();
 *   modal.open({ title: 'Vision node', size: 'lg', render: () => <DetailView ... /> });
 *
 * Modals stack: a document opened from inside a modal sits on top of it, and
 * Escape closes only the topmost. While any modal is open the page behind
 * cannot scroll and keeps its position; focus is trapped in the top modal
 * and returns to the element that opened it on close.
 */
import {
  createContext,
  useCallback,
  useContext,
  useEffect,
  useMemo,
  useRef,
  useState,
  type ReactNode,
} from 'react';
import { createPortal } from 'react-dom';
import { X } from 'lucide-react';

export type ModalSize = 'sm' | 'md' | 'lg' | 'xl' | 'full';

export interface ModalOptions {
  title: string;
  /** Small mono line above the title, e.g. "Step 3" or "PDF". */
  kicker?: string;
  size?: ModalSize;
  /** Extra controls drawn in the header next to the close button. */
  actions?: ReactNode;
  /** Full-bleed body without padding (lightboxes, PDF viewer). */
  bare?: boolean;
  render: (close: () => void) => ReactNode;
}

interface Entry extends ModalOptions {
  key: number;
  closing: boolean;
  returnFocus: HTMLElement | null;
}

interface ModalApi {
  open: (options: ModalOptions) => number;
  close: (key?: number) => void;
}

const ModalCtx = createContext<ModalApi | null>(null);
const EXIT_MS = 180;
const FOCUSABLE =
  'a[href], button:not([disabled]), input:not([disabled]), select:not([disabled]), textarea:not([disabled]), [tabindex]:not([tabindex="-1"])';

let nextKey = 1;

export function ModalProvider({ children }: { children: ReactNode }) {
  const [stack, setStack] = useState<Entry[]>([]);
  const stackRef = useRef(stack);
  stackRef.current = stack;

  const close = useCallback((key?: number) => {
    const target = key ?? stackRef.current.filter((e) => !e.closing).at(-1)?.key;
    if (target === undefined) return;
    setStack((s) => s.map((e) => (e.key === target ? { ...e, closing: true } : e)));
    const reduce = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    window.setTimeout(
      () => {
        const entry = stackRef.current.find((e) => e.key === target);
        setStack((s) => s.filter((e) => e.key !== target));
        entry?.returnFocus?.focus({ preventScroll: true });
      },
      reduce ? 0 : EXIT_MS,
    );
  }, []);

  const open = useCallback((options: ModalOptions) => {
    const key = nextKey++;
    const active = document.activeElement instanceof HTMLElement ? document.activeElement : null;
    setStack((s) => [...s, { ...options, key, closing: false, returnFocus: active }]);
    return key;
  }, []);

  // Lock page scroll while anything is open, without jumping the page.
  const anyOpen = stack.length > 0;
  useEffect(() => {
    if (!anyOpen) return;
    const html = document.documentElement;
    const gap = window.innerWidth - html.clientWidth;
    const prev = { overflow: html.style.overflow, pad: document.body.style.paddingRight };
    html.style.overflow = 'hidden';
    if (gap > 0) document.body.style.paddingRight = `${gap}px`;
    return () => {
      html.style.overflow = prev.overflow;
      document.body.style.paddingRight = prev.pad;
    };
  }, [anyOpen]);

  // Escape closes the topmost modal only.
  useEffect(() => {
    if (!anyOpen) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        close();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [anyOpen, close]);

  const api = useMemo(() => ({ open, close }), [open, close]);

  return (
    <ModalCtx.Provider value={api}>
      {children}
      {createPortal(
        stack.map((entry, i) => (
          <ModalFrame
            key={entry.key}
            entry={entry}
            isTop={i === stack.length - 1}
            depth={i}
            onClose={() => close(entry.key)}
          />
        )),
        document.body,
      )}
    </ModalCtx.Provider>
  );
}

function ModalFrame({
  entry,
  isTop,
  depth,
  onClose,
}: {
  entry: Entry;
  isTop: boolean;
  depth: number;
  onClose: () => void;
}) {
  const panelRef = useRef<HTMLDivElement>(null);
  const titleId = `modal-title-${entry.key}`;

  // Move focus into the dialog when it opens.
  useEffect(() => {
    const panel = panelRef.current;
    if (!panel) return;
    const first = panel.querySelector<HTMLElement>('[data-autofocus]') ?? panel.querySelector<HTMLElement>(FOCUSABLE);
    (first ?? panel).focus({ preventScroll: true });
  }, []);

  // Keep Tab inside the topmost dialog.
  const onKeyDown = (e: React.KeyboardEvent) => {
    if (e.key !== 'Tab' || !isTop || !panelRef.current) return;
    const items = Array.from(panelRef.current.querySelectorAll<HTMLElement>(FOCUSABLE)).filter(
      (el) => el.offsetParent !== null,
    );
    if (items.length === 0) return;
    const first = items[0];
    const last = items[items.length - 1];
    if (e.shiftKey && document.activeElement === first) {
      e.preventDefault();
      last.focus();
    } else if (!e.shiftKey && document.activeElement === last) {
      e.preventDefault();
      first.focus();
    }
  };

  return (
    <div
      className={`modal-layer${entry.closing ? ' is-closing' : ''}`}
      style={{ zIndex: 1000 + depth * 2 }}
      aria-hidden={!isTop}
    >
      <div className="modal-backdrop" onClick={onClose} />
      <div
        ref={panelRef}
        className={`modal modal--${entry.size ?? 'md'}${entry.bare ? ' modal--bare' : ''}`}
        role="dialog"
        aria-modal="true"
        aria-labelledby={titleId}
        tabIndex={-1}
        onKeyDown={onKeyDown}
      >
        <header className="modal__head">
          <div className="modal__titles">
            {entry.kicker && <span className="modal__kicker mono">{entry.kicker}</span>}
            <h2 id={titleId} className="modal__title">
              {entry.title}
            </h2>
          </div>
          <div className="modal__actions">
            {entry.actions}
            <button type="button" className="icon-btn" onClick={onClose} aria-label="Close">
              <X size={18} />
            </button>
          </div>
        </header>
        <div className="modal__body">{entry.render(onClose)}</div>
      </div>
    </div>
  );
}

export function useModal(): ModalApi {
  const api = useContext(ModalCtx);
  if (!api) throw new Error('useModal must be used inside ModalProvider');
  return api;
}
